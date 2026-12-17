// Runs the firmware's height filter (firmware/src/alt_est.hpp) through tinyflight's own tests
// (pkg/estimator/altitude/*_test.go, Apache-2.0), so the port is known to behave like the original.
//   c++ -std=c++17 -O2 -o /tmp/alt_est_check tools/alt_est_check.cpp && /tmp/alt_est_check
// testdata/tinyflight-sunlight.txt is their black box trace (sunlight blinded the ToF, the baro drifted meters).
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "../firmware/src/alt_est.hpp"

using alt_est::Config;
using alt_est::Filter;
static int Failed = 0;

static void check(bool ok, const char *what, double got) {
    printf("%s %-58s %.3f\n", ok ? "ok  " : "FAIL", what, got);
    if (!ok) Failed++;
}

struct Lcg {  // their noise(): the same numbers
    uint32_t seed = 7;
    float operator()() {
        seed = seed * 1664525u + 1013904223u;
        return float(seed >> 8) / float(1 << 24) - 0.5f;
    }
};

// TestStageEdge: hover 0.3 m above a 0.5 m stage and fly off its edge; the height must stay put
static void stage_edge() {
    struct { float first; int gap, ramp; } cases[] = {{0.5f, 0, 12}, {0.5f, 20, 1}, {0.5f, 20, 3}, {0.5f, 20, 6},
                                                      {0.5f, 40, 12}, {0.6f, 20, 1}, {0.6f, 20, 3}};
    for (auto c : cases) {
        Filter f;
        Lcg noise;
        f.update_range(0.3f, 1);
        float worst = 0;
        int n = 0;
        for (int i = 0; i < 6000; i++) {
            f.predict(noise(), 0.0025f);
            if (i % 13 == 0) {
                float r = 0.3f;
                if (i >= 1000) {
                    int k = n - c.gap;
                    n++;
                    r = k < 0 ? c.first : k < c.ramp ? c.first + (0.8f - c.first) * float(k + 1) / float(c.ramp) : 0.8f;
                }
                f.update_range(r + 0.01f * noise(), 1);
            }
            if (i % 50 == 0) f.update_baro(100 + 0.2f * noise());
            worst = fmaxf(worst, fabsf(f.z()));
        }
        char what[96];
        snprintf(what, sizeof what, "stage edge first %.1f gap %d ramp %d: worst height error", c.first, c.gap, c.ramp);
        check(worst <= 0.8f && f.range_active() && fabsf(f.ground_dist() - 0.8f) <= 0.05f, what, worst);
    }
}

// TestRampNoRunaway: the surface ramps over 1..16 readings; step detection must not run away
static void ramp_no_runaway() {
    for (int ramp = 1; ramp <= 16; ramp++) {
        Filter f;
        Lcg noise;
        f.update_range(0.3f, 1);
        float worst = 0;
        int n = 0;
        for (int i = 0; i < 6000; i++) {
            f.predict(noise(), 0.0025f);
            if (i % 13 == 0) {
                float r = 0.3f;
                if (i >= 1000) r = 0.3f + 0.5f * fminf(float(n++) / float(ramp), 1);
                f.update_range(r + 0.01f * noise(), 1);
            }
            if (i % 50 == 0) f.update_baro(100 + 0.2f * noise());
            worst = fmaxf(worst, fabsf(f.z()));
        }
        char what[96];
        snprintf(what, sizeof what, "ramp over %d readings: worst height error", ramp);
        check(worst <= 0.8f && fabsf(f.ground_dist() - 0.8f) <= 0.05f, what, worst);
    }
}

// TestRoughSteps: 30 s still over ground that steps at random like rocks. Their sim.Rand (xorshift, seed 3), so
// the same numbers; other seeds are shown for information only (their limits were set on seed 3)
struct XorRand {
    uint32_t state;
    explicit XorRand(uint32_t seed) : state(seed ? seed : 1) {}
    uint32_t next() { uint32_t x = state; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return state = x; }
    float uni() { return float(next() >> 8) / float(1 << 24); }
    float normal() { float s = 0; for (int i = 0; i < 12; i++) s += uni(); return s - 6; }
};

static void rough_steps() {
    struct { float rocks, noise, limit; } cases[] = {{0.15f, 0.005f, 0.2f}, {0.15f, 0.02f, 0.3f}, {0.4f, 0.005f, 0.15f}, {0.4f, 0.02f, 0.5f}};
    for (auto c : cases) {
        for (uint32_t seed : {3u, 1u, 2u, 4u, 5u}) {
            Filter f;
            XorRand rnd(seed);
            f.update_range(0.8f, 1);
            float surface = 0, worst = 0;
            for (int i = 0; i < 12000; i++) {
                f.predict(0.2f * rnd.normal(), 0.0025f);
                if (i % 13 == 0) {
                    if (i > 1000 && (i / 13) % 8 == 0) surface = c.rocks * rnd.uni();
                    f.update_range(0.8f - surface + c.noise * rnd.normal(), 1);
                }
                if (i % 50 == 0) f.update_baro(100 + 0.5f * rnd.normal());
                worst = fmaxf(worst, fabsf(f.z()));
            }
            char what[96];
            snprintf(what, sizeof what, "rough steps %.2f m noise %.3f seed %u (limit %.2f)", c.rocks, c.noise, seed, c.limit);
            if (seed == 3) check(worst <= c.limit, what, worst);
            else printf("info %-58s %.3f\n", what, worst);
        }
    }
}

// TestSunlightReplay: their real flight. Without the fixes one reading moves the height >3 m;
// with them the height goes stale 3.4-4.6 s and no reading moves it more than 0.2 m
struct Step { float t, accel, dt, rng, cos, baro; int flags; };

static void replay(const std::vector<Step> &steps, Config cfg, float &stale, float &jump) {
    Filter f(cfg);
    stale = jump = 0;
    for (auto &s : steps) {
        float before = f.z();
        if (s.flags & 4) f.update_baro(s.baro);
        if (s.flags & 1) f.update_range(s.rng, s.cos);
        jump = fmaxf(jump, fabsf(f.z() - before));
        f.set_on_ground(s.flags & 16);
        f.predict(s.accel, s.dt);
        if (stale == 0 && !f.fresh()) stale = s.t;
    }
}

static void sunlight(const char *path) {
    std::ifstream in(path);
    std::vector<Step> steps;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string tag;
        double v[13];
        ss >> tag;
        int n = 0;
        while (n < 13 && ss >> v[n]) n++;
        if (tag != "trace" || n != 13) continue;
        steps.push_back({float(v[0] * 1e-6), float(v[1] * 1e-3), float(v[2] * 1e-6), float(v[3] * 1e-3), float(v[4] * 1e-4),
                         float(v[5] * 1e-3), int(v[11])});
    }
    check(steps.size() == 2400, "sunlight trace steps (2400)", steps.size());
    Config def;
    def.RangeDelay = 0;  // their test runs params.Default(), without the StampFly board's 0.2 s
    Config old = def;
    old.FixTimeout = old.MaxPosSD = old.BaroClip = 0;
    float stale, jump;
    replay(steps, old, stale, jump);
    check(jump >= 3, "sunlight without the fixes: one reading moves the height >= 3 m", jump);
    replay(steps, def, stale, jump);
    check(stale >= 3.4f && stale <= 4.6f, "sunlight: height stale at (3.4-4.6 s)", stale);
    check(jump <= 0.2f, "sunlight: biggest move from one reading (<= 0.2 m)", jump);
}

int main(int argc, char **argv) {
    std::string here = argv[0];
    const char *trace = argc > 1 ? argv[1] : "tools/testdata/tinyflight-sunlight.txt";
    stage_edge();
    ramp_no_runaway();
    rough_steps();
    sunlight(trace);
    printf(Failed ? "%d FAILED\n" : "all passed\n", Failed);
    return Failed != 0;
}
