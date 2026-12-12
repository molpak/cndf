#include "../src/core.hpp"
#include <cstdio>
#include <cstdlib>
#include <set>
using namespace cndf;

#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); std::exit(1); } } while (0)

// Toy cube: jumps for 24 ticks while held on the ground; spikes kill a grounded cube.
struct Cube : Sim {
    struct S { int tick = 0, air = 0; bool hold = false; } s;
    std::set<int> spikes;
    int length = 400;
    Snap save() override { return std::make_shared<S>(s); }
    void load(Snap const& p) override { s = *std::static_pointer_cast<S>(p); }
    Step step(bool hold) override {
        s.hold = hold;
        if (s.air == 0 && hold) s.air = 24;
        ++s.tick;
        if (s.air > 0) --s.air;
        if (s.air == 0 && spikes.count(s.tick)) return Step::Dead;
        return s.tick >= length ? Step::Complete : Step::Alive;
    }
    uint64_t key() override { return (uint64_t(s.tick) << 16) | (s.air << 1) | s.hold | 1ull << 40; }
};

static Solver solve(Cube& c, Config cfg = {}) {
    Solver s(c, cfg);
    while (s.work()) {}
    return s;
}

// Plays the level with the player pressing during [from, from+len). Returns death tick or -1.
static int play(Cube& c, Table const& t, int from, int len, bool assist) {
    c.s = {};
    InputQueue q;
    bool applied = false, want = false;
    for (int tick = 0; tick < c.length; ++tick) {
        bool now = tick >= from && tick < from + len;
        if (now != want) {
            want = now;
            if (!assist || q.push(now, tick, t, c.key(), 10, 6)) applied = now;
        }
        bool down;
        if (q.pop(tick, down)) applied = down;
        if (c.step(applied) == Step::Dead) return tick + 1;
    }
    return -1;
}

int main() {
    // One spike at tick 100: the jump must start in ticks 77..99.
    Cube c;
    c.spikes = {100};
    Solver s = solve(c);
    CHECK(s.phase() == Phase::Done);
    CHECK(s.routeTicks() == 400);  // states 0..399, last step completes
    Table const& t = s.table();

    CHECK(play(c, t, 80, 2, false) == -1);   // good click stays good
    CHECK(play(c, t, 80, 2, true) == -1);
    CHECK(play(c, t, 70, 2, false) == 100);  // 7 ticks early dies without help
    CHECK(play(c, t, 70, 2, true) == -1);    // ...and is delayed into the window
    CHECK(play(c, t, 40, 2, true) == 100);   // far outside 10F: not rescued

    // Never corrects an input that is already safe, across the whole window.
    for (int from = 77; from <= 99; ++from) CHECK(play(c, t, from, 1, true) == -1);

    // Several obstacles.
    Cube m;
    m.spikes = {60, 120, 121, 122, 200, 300};
    Solver sm = solve(m);
    CHECK(sm.phase() == Phase::Done);

    // Impossible: 30 spikes in a row is longer than one jump.
    Cube bad;
    for (int i = 100; i < 130; ++i) bad.spikes.insert(i);
    Solver sb = solve(bad);
    CHECK(sb.phase() == Phase::Failed);
    CHECK(sb.furthestTick() >= 90 && sb.furthestTick() < 130);

    // Memory guard.
    Cube big;
    Config small;
    small.maxStates = 50;
    Solver sg = solve(big, small);
    CHECK(sg.phase() == Phase::Failed && sg.memoryFull());

    std::printf("all tests passed (states: %zu)\n", t.size());
}
