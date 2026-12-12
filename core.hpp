// CNDF core: search, survival table, 10F/6F decision. No game dependency (unit tested).
#pragma once
#include <algorithm>
#include <cstdint>
#include <deque>
#include <memory>
#include <unordered_map>
#include <vector>

namespace cndf {

enum class Step { Alive, Dead, Complete };
enum class Verdict : uint8_t { Unknown, Alive, Dead };

// Special edge values. Real state keys must not use these (see fixKey).
constexpr uint64_t kNone = 0, kDead = 1, kWin = 2;
inline uint64_t fixKey(uint64_t k) { return k < 3 ? k + 3 : k; }

struct Sim {
    using Snap = std::shared_ptr<void>;
    virtual ~Sim() = default;
    virtual Snap save() = 0;
    virtual void load(Snap const&) = 0;
    virtual Step step(bool hold) = 0;  // advance exactly one physics tick
    virtual uint64_t key() = 0;        // must include tick index and held input
    virtual bool holdMode() { return false; }  // ship / wave / swing
};

struct Node {
    uint64_t next[2] = {kNone, kNone};  // [released, held]
    Verdict verdict = Verdict::Unknown;
    bool tapMode = false;  // a 1-tick tap was probed from this state
};
using Table = std::unordered_map<uint64_t, Node>;

struct Config {
    int granularity = 4;          // search may change input every N ticks
    int horizon = 120;            // ticks checked after leaving the main route
    int snapEvery = 8;            // checkpoint spacing
    size_t maxStates = 1'500'000; // memory guard
    int probe = 120;              // ticks a single tap is followed with no further input
};

enum class Phase { Route, Branches, Done, Failed };

// Iterative DFS so the game can run it a few milliseconds per frame.
class Solver {
    struct Frame { uint64_t key; bool hold; uint8_t tried; Sim::Snap snap; };
    Sim& m_sim;
    Config m_cfg;
    Table m_table;
    std::vector<Frame> m_stack;   // m_stack[i] = state after i ticks
    std::vector<Frame> m_route;
    Phase m_phase = Phase::Route;
    size_t m_simAt = 0;           // stack index the simulator is at
    bool m_synced = true;
    size_t m_branch = 0, m_furthest = 0;
    bool m_memoryFull = false;
    bool m_inBranch = false;

    void seek(size_t i) {
        if (m_synced && m_simAt == i) return;
        size_t s = i;
        while (!m_stack[s].snap) --s;  // index 0 always has one
        m_sim.load(m_stack[s].snap);
        for (size_t j = s; j < i; ++j) m_sim.step(m_stack[j + 1].hold);
        m_simAt = i;
        m_synced = true;
    }

    void markAlive(size_t from) {
        for (size_t i = from; i < m_stack.size(); ++i)
            m_table[m_stack[i].key].verdict = Verdict::Alive;
    }

    void finishRoute() {
        markAlive(0);
        m_route = m_stack;
        m_phase = Phase::Branches;
        m_branch = 0;
        m_stack.resize(1);
        m_synced = false;
    }

    // Press for one tick at state `i`, then release and watch what happens.
    void probeTap(size_t i) {
        seek(i);
        if (m_sim.holdMode()) return;
        uint64_t parent = m_stack[i].key;
        m_table[parent].tapMode = true;
        m_synced = false;
        for (int t = 0; t < m_cfg.probe; ++t) {
            bool h = t == 0;
            Step r = m_sim.step(h);
            if (r != Step::Alive) {
                m_table[parent].next[h] = r == Step::Dead ? kDead : kWin;
                return;
            }
            uint64_t k = fixKey(m_sim.key());
            m_table[parent].next[h] = k;
            m_table[k];
            parent = k;
        }
    }

    // Tries one input from the top of the stack. base = first index owned by this search.
    // Returns false when the search below `base` is over (found or exhausted).
    bool expand(size_t base) {
        size_t i = m_stack.size() - 1;
        Frame& f = m_stack[i];
        bool mayChange = i % m_cfg.granularity == 0 || i == base;
        bool h;
        if (!(f.tried & (1 << f.hold))) h = f.hold;
        else if (mayChange && !(f.tried & (1 << !f.hold))) h = !f.hold;
        else {
            // A state whose other input was never tried (between granularity steps)
            // is only "dead for this search": leave it Unknown.
            if (f.tried == 3 && !(m_phase == Phase::Branches && i == base)) m_table[f.key].verdict = Verdict::Dead;
            if (i == base) return false;
            m_stack.pop_back();
            return true;
        }
        f.tried |= 1 << h;
        seek(i);
        Step r = m_sim.step(h);
        ++m_simAt;
        uint64_t parent = f.key;
        if (r == Step::Dead) {
            m_table[parent].next[h] = kDead;
            m_synced = false;
            return true;
        }
        if (r == Step::Complete) {
            m_table[parent].next[h] = kWin;
            if (m_phase == Phase::Route) finishRoute();
            else { markAlive(base); m_synced = false; }
            return m_phase == Phase::Route;
        }
        uint64_t k = fixKey(m_sim.key());
        m_table[parent].next[h] = k;
        Node const& child = m_table[k];
        if (child.verdict == Verdict::Dead) { m_synced = false; return true; }
        bool deepEnough = m_phase == Phase::Branches && i + 1 >= base + m_cfg.horizon;
        if (child.verdict == Verdict::Alive || deepEnough) {
            m_table[k].verdict = Verdict::Alive;
            if (m_phase == Phase::Route) {  // cannot happen with tick in key, kept safe
                m_stack.push_back({k, h, 0, nullptr});
                finishRoute();
                return true;
            }
            markAlive(base);
            m_synced = false;
            return false;
        }
        Sim::Snap snap;
        if ((i + 1) % m_cfg.snapEvery == 0) snap = m_sim.save();
        m_stack.push_back({k, h, 0, snap});
        m_furthest = std::max(m_furthest, i + 1);
        return true;
    }

public:
    Solver(Sim& sim, Config cfg) : m_sim(sim), m_cfg(cfg) {
        m_cfg.granularity = std::max(1, m_cfg.granularity);
        m_cfg.snapEvery = std::max(1, m_cfg.snapEvery);
        uint64_t k = fixKey(sim.key());
        m_stack.push_back({k, false, 0, sim.save()});
        m_table[k];
    }

    // Runs one unit of work. Returns false once Done or Failed.
    bool work() {
        if (m_phase == Phase::Done || m_phase == Phase::Failed) return false;
        if (m_table.size() >= m_cfg.maxStates) {
            m_memoryFull = true;
            m_phase = m_route.empty() ? Phase::Failed : Phase::Done;
            return false;
        }
        if (m_phase == Phase::Route) {
            if (!expand(0) && m_phase == Phase::Route) m_phase = Phase::Failed;
            return true;
        }
        // Branches: at every route tick, try the input the route did NOT use.
        size_t base = m_branch;
        if (base + 1 >= m_route.size()) { m_phase = Phase::Done; return false; }
        if (m_stack.size() <= base) {  // next branch point: extend along the route
            m_stack.push_back(m_route[m_stack.size()]);
            return true;
        }
        if (!m_inBranch) {
            m_inBranch = true;
            m_stack[base] = m_route[base];
            m_stack[base].tried = 1 << m_route[base + 1].hold;
            probeTap(base);
        }
        if (!expand(base)) {
            m_stack.resize(base + 1);
            m_synced = false;
            ++m_branch;
            m_inBranch = false;
        }
        return true;
    }

    Phase phase() const { return m_phase; }
    Table const& table() const { return m_table; }
    Table takeTable() { return std::move(m_table); }
    size_t furthestTick() const { return m_furthest; }
    size_t routeTicks() const { return m_route.size(); }
    size_t branchTick() const { return m_branch; }
    bool memoryFull() const { return m_memoryFull; }
};

// ---------- runtime lookup ----------

inline Verdict outcome(Table const& t, Node const& n, bool input) {
    uint64_t e = n.next[input];
    if (e == kDead) return Verdict::Dead;
    if (e == kWin) return Verdict::Alive;
    if (e == kNone) return Verdict::Unknown;
    auto it = t.find(e);
    return it == t.end() ? Verdict::Unknown : it->second.verdict;
}

// Ticks until death when `input` is kept; -1 if no death within `limit` (or unknown).
inline int deathIn(Table const& t, uint64_t key, bool input, int limit) {
    for (int i = 1; i <= limit; ++i) {
        auto it = t.find(key);
        if (it == t.end()) return -1;
        key = it->second.next[input];
        if (key == kDead) return i;
        if (key == kWin || key == kNone) return -1;
    }
    return -1;
}

enum class Why { Unknown, AlreadySafe, Corrected, NoSafeFrame };
struct Decision {
    int delay = 0;
    Why why = Why::Unknown;
    bool urgent10F = false;  // not acting dies within `window` ticks
    bool risk6F = false;     // acting now dies `riskFrom` or more ticks later
};

// Ticks after which a single tap from this state dies; -1 if it does not (or not probed).
inline int tapDeath(Table const& t, Node const& n, int limit) {
    if (!n.tapMode) return -1;
    if (n.next[1] == kDead) return 1;
    if (n.next[1] < 3) return -1;
    int r = deathIn(t, n.next[1], false, limit);
    return r < 0 ? -1 : r + 1;
}

// What happens if `input` is applied now: the state must be survivable, and a
// tap must not kill the player on its own.
inline Verdict applied(Table const& t, Node const& n, bool input) {
    if (input && tapDeath(t, n, 1 << 20) > 0) return Verdict::Dead;
    return outcome(t, n, input);
}

// window = 10F correction range, riskFrom = 6F label threshold (both in ticks).
// A click can only be moved later: earlier ticks have already been played.
inline Decision decide(Table const& t, uint64_t key, bool input, int window, int riskFrom) {
    Decision d;
    auto it = t.find(key = fixKey(key));
    if (it == t.end()) return d;
    Verdict now = applied(t, it->second, input);
    if (now == Verdict::Alive) { d.why = Why::AlreadySafe; return d; }
    if (now == Verdict::Unknown) return d;

    int wait = deathIn(t, key, !input, window);
    d.urgent10F = wait > 0;
    int death = input ? tapDeath(t, it->second, 1 << 20) : -1;
    if (death < 0) death = deathIn(t, key, input, 240);
    d.risk6F = death >= riskFrom;
    d.why = Why::NoSafeFrame;
    uint64_t k = key;
    for (int i = 1; i <= window; ++i) {
        k = t.at(k).next[!input];
        if (k == kDead || k == kWin || k == kNone) break;
        auto n = t.find(k);
        if (n == t.end() || n->second.verdict == Verdict::Dead) break;
        if (applied(t, n->second, input) == Verdict::Alive) {
            d.delay = i;
            d.why = Why::Corrected;
            break;
        }
    }
    return d;
}

// Holds back a corrected input until its tick, keeping press/release order.
class InputQueue {
    struct Item { bool down; long due; };
    std::deque<Item> m_q;
public:
    void clear() { m_q.clear(); }
    // Returns true if the input should be applied right now.
    bool push(bool down, long tick, Table const& t, uint64_t key, int window, int riskFrom,
              Decision* out = nullptr) {
        if (!m_q.empty()) {
            m_q.push_back({down, std::max(tick, m_q.back().due + 1)});
            return false;
        }
        Decision d = decide(t, key, down, window, riskFrom);
        if (out) *out = d;
        if (d.delay == 0) return true;
        m_q.push_back({down, tick + d.delay});
        return false;
    }
    // Call before simulating `tick`; returns true and sets `down` if an input is due.
    bool pop(long tick, bool& down) {
        if (m_q.empty() || m_q.front().due > tick) return false;
        down = m_q.front().down;
        m_q.pop_front();
        return true;
    }
};

}  // namespace cndf
