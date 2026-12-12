#include <Geode/Geode.hpp>
#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <string>
#include "core.hpp"

using namespace geode::prelude;

namespace {

struct Cache {  // one level at a time; replaced when the level changes
    size_t hash = 0;
    cndf::Table table;
} g_cache;

struct State {
    PlayLayer* layer = nullptr;
    long tick = 0;            // physics ticks since reset
    bool held = false;        // input currently applied to the game
    bool simulating = false;  // solver is driving the game
    bool inStep = false;
    bool passInput = false;
    bool dead = false, won = false;
    bool ready = false;
    bool wasPractice = false;
    cndf::InputQueue queue;
    CCNode* overlay = nullptr;
    CCLabelBMFont* title = nullptr;
    CCLabelBMFont* detail = nullptr;
} g;

bool enabled() { return Mod::get()->getSettingValue<bool>("enabled"); }
int setting(char const* name) { return static_cast<int>(Mod::get()->getSettingValue<int64_t>(name)); }

void sendInput(GJBaseGameLayer* layer, bool down) {
    g.passInput = true;
    layer->handleButton(down, 1, true);
    g.passInput = false;
    g.held = down;
}

uint64_t mix(uint64_t h, int64_t v) {
    return (h ^ static_cast<uint64_t>(v)) * 1099511628211ull;
}

uint64_t hashPlayer(uint64_t h, PlayerObject* p) {
    auto pos = p->getPosition();
    h = mix(h, std::llround(pos.x * 10));
    h = mix(h, std::llround(pos.y * 10));
    h = mix(h, std::llround(p->m_yVelocity * 100));
    h = mix(h, std::llround(p->m_playerSpeed * 100));
    h = mix(h, std::llround(p->m_vehicleSize * 100));
    int flags = p->m_isShip | p->m_isBird << 1 | p->m_isBall << 2 | p->m_isDart << 3 |
                p->m_isRobot << 4 | p->m_isSpider << 5 | p->m_isSwing << 6 |
                p->m_isUpsideDown << 7 | p->m_isOnGround << 8 | p->m_isDashing << 9;
    return mix(h, flags);
}

uint64_t stateKey(PlayLayer* pl) {
    uint64_t h = 1469598103934665603ull;
    h = mix(h, g.tick);
    h = mix(h, g.held);
    h = hashPlayer(h, pl->m_player1);
    if (pl->m_gameState.m_isDualMode) h = hashPlayer(h, pl->m_player2);
    return cndf::fixKey(h);
}

// Uses the game itself as the physics engine.
struct GameSim : cndf::Sim {
    struct Snapshot {
        Ref<CheckpointObject> checkpoint;
        long tick;
        bool held;
    };
    PlayLayer* pl;
    explicit GameSim(PlayLayer* layer) : pl(layer) {}

    Snap save() override {
        auto s = std::make_shared<Snapshot>();
        s->checkpoint = pl->createCheckpoint();
        s->tick = g.tick;
        s->held = g.held;
        return s;
    }

    void load(Snap const& p) override {
        auto s = std::static_pointer_cast<Snapshot>(p);
        pl->m_checkpointArray->addObject(s->checkpoint);
        pl->resetLevel();
        pl->m_checkpointArray->removeLastObject();
        g.tick = s->tick;
        sendInput(pl, s->held);
        g.dead = g.won = false;
    }

    cndf::Step step(bool hold) override {
        if (hold != g.held) sendInput(pl, hold);
        g.dead = g.won = false;
        long before = g.tick;
        g.inStep = true;
        for (int i = 0; i < 8 && g.tick == before && !g.dead && !g.won; ++i)
            pl->GJBaseGameLayer::update(1.f / 240.f);
        g.inStep = false;
        // A game that does not advance must not be searched forever.
        if (g.dead || (g.tick == before && !g.won)) return cndf::Step::Dead;
        return g.won ? cndf::Step::Complete : cndf::Step::Alive;
    }

    uint64_t key() override { return stateKey(pl); }

    bool holdMode() override {
        auto p = pl->m_player1;
        return p->m_isShip || p->m_isDart || p->m_isSwing;
    }
};

std::unique_ptr<GameSim> g_sim;
std::unique_ptr<cndf::Solver> g_solver;

size_t levelHash(GJGameLevel* level) {
    std::string s = level->m_levelString;
    s += '|' + std::to_string(level->m_levelID.value());
    for (auto name : {"granularity", "horizon", "max-states"}) s += '|' + std::to_string(setting(name));
    return std::hash<std::string>{}(s);
}

void removeOverlay() {
    if (g.overlay) g.overlay->removeFromParent();
    g.overlay = nullptr;
}

// Ends the analysis and puts the level back at its start.
void stopAnalysis(PlayLayer* pl, std::string const& message) {
    g_solver.reset();
    g_sim.reset();
    g.simulating = false;
    pl->m_isPracticeMode = g.wasPractice;
    removeOverlay();
    pl->resetLevel();
    Notification::create(message, NotificationIcon::Info, 4.f)->show();
}

void showOverlay(PlayLayer* pl) {
    auto win = CCDirector::sharedDirector()->getWinSize();
    auto layer = CCLayerColor::create({0, 0, 0, 215});
    g.title = CCLabelBMFont::create("CNDF INITIALIZING", "goldFont.fnt");
    g.title->setPosition({win.width / 2, win.height / 2 + 40});
    g.detail = CCLabelBMFont::create("MAP SCANNING", "bigFont.fnt");
    g.detail->setScale(0.45f);
    g.detail->setPosition({win.width / 2, win.height / 2});
    layer->addChild(g.title);
    layer->addChild(g.detail);

    auto menu = CCMenu::create();
    menu->setPosition({win.width / 2, win.height / 2 - 55});
    auto cancel = CCMenuItemExt::createSpriteExtra(ButtonSprite::create("Cancel"), [](auto) {
        if (g.layer && g.simulating) stopAnalysis(g.layer, "CNDF: analysis cancelled");
    });
    menu->addChild(cancel);
    menu->setTouchPriority(-600);
    layer->addChild(menu);
    pl->addChild(layer, 10000);
    g.overlay = layer;
}

void startAnalysis(PlayLayer* pl) {
    g.queue.clear();
    g.ready = false;
    size_t hash = levelHash(pl->m_level);
    if (g_cache.hash == hash && !g_cache.table.empty()) {
        g.ready = true;
        Notification::create("CNDF READY (cached)", NotificationIcon::Success)->show();
        return;
    }
    g_cache = {};
    g_cache.hash = hash;

    pl->resetLevel();
    g.wasPractice = pl->m_isPracticeMode;
    pl->m_isPracticeMode = true;
    g.simulating = true;

    cndf::Config cfg;
    cfg.granularity = setting("granularity");
    cfg.horizon = setting("horizon");
    cfg.maxStates = static_cast<size_t>(setting("max-states")) * 1000;
    cfg.snapEvery = 24;  // fewer checkpoints: less memory on phones
    g_sim = std::make_unique<GameSim>(pl);
    g_solver = std::make_unique<cndf::Solver>(*g_sim, cfg);
    showOverlay(pl);
}

// Called once per rendered frame: a short slice of work so the UI stays responsive.
void analyzeSlice(PlayLayer* pl) {
    using Clock = std::chrono::steady_clock;
    auto end = Clock::now() + std::chrono::milliseconds(12);
    bool more = true;
    while (more && Clock::now() < end) more = g_solver->work();

    float length = std::max(1.f, pl->m_levelLength);
    bool branches = g_solver->phase() == cndf::Phase::Branches;
    double done = branches
        ? static_cast<double>(g_solver->branchTick()) / std::max<size_t>(1, g_solver->routeTicks())
        : std::min(1.0, pl->m_player1->getPositionX() / static_cast<double>(length));
    int percent = static_cast<int>(branches ? 50 + done * 50 : done * 50);
    g.title->setString(fmt::format("CNDF PRELOADING: {}%", percent).c_str());
    g.detail->setString(fmt::format(
        "{}\nstates {}  furthest tick {}",
        branches ? "SURVIVAL DATA GENERATION" : "PHYSICS SIMULATION",
        g_solver->table().size(), g_solver->furthestTick()).c_str());

    if (more) return;
    bool failed = g_solver->phase() == cndf::Phase::Failed;
    bool full = g_solver->memoryFull();
    size_t furthest = g_solver->furthestTick();
    size_t covered = g_solver->branchTick();
    size_t total = g_solver->routeTicks();
    if (failed) {
        g_cache = {};
        stopAnalysis(pl, fmt::format("CNDF FAILED: no route past tick {}{}", furthest,
                                     full ? " (state limit)" : ""));
        return;
    }
    g_cache.table = g_solver->takeTable();
    g.ready = true;
    stopAnalysis(pl, full ? fmt::format("CNDF PARTIAL: analyzed {} of {} ticks", covered, total)
                          : "CNDF READY TO PLAY");
}

}  // namespace

class $modify(CNDFGameLayer, GJBaseGameLayer) {
    void update(float dt) {
        if (g.simulating && !g.inStep && g.layer &&
            static_cast<GJBaseGameLayer*>(g.layer) == this) {
            analyzeSlice(g.layer);
            return;  // the level is frozen until analysis ends
        }
        GJBaseGameLayer::update(dt);
    }

    void handleButton(bool down, int button, bool isPlayer1) {
        bool mine = g.layer && static_cast<GJBaseGameLayer*>(g.layer) == this;
        if (!mine || g.passInput || button != 1 || !isPlayer1) {
            GJBaseGameLayer::handleButton(down, button, isPlayer1);
            return;
        }
        if (g.simulating) return;  // ignore the player while analyzing
        if (!g.ready || !enabled() || g.layer->m_isPracticeMode) {
            GJBaseGameLayer::handleButton(down, button, isPlayer1);
            g.held = down;
            return;
        }
        int scale = setting("frame-ticks");
        if (g.queue.push(down, g.tick, g_cache.table, stateKey(g.layer),
                         setting("window") * scale, setting("risk") * scale)) {
            GJBaseGameLayer::handleButton(down, button, isPlayer1);
            g.held = down;
        }
    }

    void processCommands(float dt, bool isHalfTick, bool isLastTick) {
        bool mine = g.layer && static_cast<GJBaseGameLayer*>(g.layer) == this;
        if (mine && !g.simulating) {
            bool down;
            if (g.queue.pop(g.tick, down)) sendInput(this, down);
        }
        GJBaseGameLayer::processCommands(dt, isHalfTick, isLastTick);
        if (mine) ++g.tick;
    }
};

class $modify(CNDFPlayLayer, PlayLayer) {
    bool init(GJGameLevel* level, bool useReplay, bool dontCreateObjects) {
        g = {};
        g.layer = this;
        if (!PlayLayer::init(level, useReplay, dontCreateObjects)) return false;
        if (enabled()) m_isTestMode = true;  // safe mode: nothing is recorded
        return true;
    }

    void startGame() {
        PlayLayer::startGame();
        if (enabled() && !m_isPlatformer && !m_isPracticeMode && !g.simulating) startAnalysis(this);
    }

    void resetLevel() {
        g.tick = 0;
        g.held = false;
        g.queue.clear();
        PlayLayer::resetLevel();
    }

    void destroyPlayer(PlayerObject* player, GameObject* object) {
        if (g.simulating) {
            if (object != m_anticheatSpike) g.dead = true;
            return;  // no death effects, attempts or statistics while analyzing
        }
        PlayLayer::destroyPlayer(player, object);
    }

    void levelComplete() {
        if (g.simulating) {
            g.won = true;
            return;
        }
        PlayLayer::levelComplete();
    }

    void onQuit() {
        g_solver.reset();
        g_sim.reset();
        g = {};
        PlayLayer::onQuit();
    }
};
