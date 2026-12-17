// Height and climb speed: a small Kalman filter, ported line for line from tinyflight 0.5.0
// (https://github.com/hybridgroup/tinyflight, pkg/estimator/axis and pkg/estimator/altitude, Apache-2.0,
// Copyright The Hybrid Group and friends; flown on the StampFly). Changes: C++, and the settings of their
// StampFly build (params.Default + boards/stampfly) as the defaults below.
//
// Vertical accel drives the prediction; the bottom ToF corrects it, 0.2 s late (delayed fusion as in PX4 EKF2).
// Furniture: when the ToF jumps more than the drone can have moved, the floor reference moves instead of the
// height (checkStep). The barometer only counts while the ToF is out, and then only slowly (BaroClip).
// Header only, so the Mac can run the same code: tools/alt_est_check.cpp.
//
// NED inside, like the original: Z is down. z_up() and vz_up() give height and climb speed, up positive.
#pragma once
#include <math.h>

namespace alt_est {

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

enum { Pos, Vel, Bias };

// One axis: position, speed and accel bias (pkg/estimator/axis)
struct Axis {
    float X[3];
    float P[3][3];

    void reset(float posVar, float velVar, float biasVar) {
        for (int i = 0; i < 3; i++) {
            X[i] = 0;
            for (int j = 0; j < 3; j++) P[i][j] = 0;
        }
        P[0][0] = posVar, P[1][1] = velVar, P[2][2] = biasVar;
    }

    void predict(float accel, float dt, float accelNoise, float biasNoise) {
        const float a = accel - X[Bias];
        X[Pos] += X[Vel] * dt + 0.5f * a * dt * dt;
        X[Vel] += a * dt;
        // P = F P Ft + Q with F = [[1, dt, -dt²/2], [0, 1, -dt], [0, 0, 1]]
        const float h      = 0.5f * dt * dt;
        const float fm[3][3] = {{1, dt, -h}, {0, 1, -dt}, {0, 0, 1}};
        float fp[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) fp[i][j] = fm[i][0] * P[0][j] + fm[i][1] * P[1][j] + fm[i][2] * P[2][j];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) P[i][j] = fp[i][0] * fm[j][0] + fp[i][1] * fm[j][1] + fp[i][2] * fm[j][2];
        // Accel noise enters through G = [dt²/2, dt, 0], bias noise as a random walk
        const float qa   = accelNoise * accelNoise;
        const float g[2] = {h, dt};
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++) P[i][j] += g[i] * g[j] * qa;
        P[Bias][Bias] += biasNoise * biasNoise * dt;
    }

    bool correct(int i, float innov, float sd, float gate) {
        const float s = P[i][i] + sd * sd;
        if (gate > 0 && innov * innov > gate * gate * s) return false;
        float k[3];
        for (int j = 0; j < 3; j++) {
            k[j] = P[j][i] / s;
            X[j] += k[j] * innov;
        }
        float row[3] = {P[i][0], P[i][1], P[i][2]};
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++) P[a][b] -= k[a] * row[b];
        return true;
    }

    // A reading of the position `delay` s ago
    bool correct_delayed(float innov, float sd, float gate, float delay) {
        const float back[3] = {1, -delay, -0.5f * delay * delay};
        float c[3];
        for (int j = 0; j < 3; j++) c[j] = P[j][0] * back[0] + P[j][1] * back[1] + P[j][2] * back[2];
        const float s = c[0] * back[0] + c[1] * back[1] + c[2] * back[2] + sd * sd;
        if (gate > 0 && innov * innov > gate * gate * s) return false;
        for (int a = 0; a < 3; a++) {
            X[a] += c[a] / s * innov;
            for (int b = 0; b < 3; b++) P[a][b] -= c[a] * c[b] / s;
        }
        return true;
    }
};

struct Config {
    float AccelNoise       = 1;     // m/s², accel noise density used in the prediction
    float GroundAccelNoise = 4;     // the same on the ground: liftoff bumps swung the accel ~1 g (their tethered tests)
    float BiasNoise        = 0.01f; // m/s², how fast the accel bias may wander per second
    float BaroNoise        = 0.5f;  // m
    float RangeNoise       = 0.03f; // m
    float Gate             = 5;     // reject readings this many standard deviations away
    float RangeMax         = 2;     // m, ignore range readings beyond this
    float RangeHold        = 0.3f;  // s, how long a range reading keeps the baro out of the filter
    float BaroTrack        = 0.02f; // how fast the baro offset follows while range is in use
    float RangeDelay       = 0.2f;  // s, ToF fits the accel best 0.2 s late (their flight 14)
    float StepGate         = 0.03f; // m the range may jump beyond the estimated movement before it is a new surface
    float FixTimeout       = 1;     // s without an accepted reading before the height is stale (sunlight-blinded ToF)
    float MaxPosSD         = 0.5f;  // m, height uncertainty cap, so a far off reading cannot pass the gate after a gap
    float BaroClip         = 0.25f; // one baro reading pulls at most this many standard deviations
};

// Step detection: stepWindow the longest gap in s between compared range readings, stepTrack how fast the
// surface level follows, stepNoise how fast its scatter does; no steps below stepMinHeight m
static const float stepWindow = 0.1f, stepTrack = 0.25f, stepNoise = 0.05f, stepSigmas = 4, stepMinHeight = 0.15f;
static const int historyLen = 128;  // past height changes kept for late range readings

class Filter {
   public:
    explicit Filter(const Config &c = Config()) : cfg(c) { reset(); }

    // The current position becomes height zero. Call it on the ground.
    void reset() {
        k.reset(1, 1, 0.1f);
        baroRefSet  = false;
        rangeRefSet = false;
        rangeAge    = cfg.RangeHold + 1;
        fixAge      = cfg.FixTimeout + 1;
        histN       = 0;
        lastValid   = false;
        levelVar    = cfg.RangeNoise * cfg.RangeNoise;
    }

    void set_on_ground(bool g) { ground = g; }
    float z() const { return k.X[Pos]; }        // NED: up is negative
    float vz() const { return k.X[Vel]; }
    float bias() const { return k.X[Bias]; }
    float z_up() const { return -k.X[Pos]; }    // m above the takeoff floor
    float vz_up() const { return -k.X[Vel]; }   // m/s, climbing positive
    float ground_dist() const { return rangeRef - k.X[Pos]; }  // m above the surface below, while range_active()
    bool range_active() const { return rangeAge <= cfg.RangeHold; }
    bool fresh() const { return cfg.FixTimeout <= 0 || fixAge <= cfg.FixTimeout; }

    // Earth frame vertical accel in m/s², gravity removed, NED (down positive)
    void predict(float accelZ, float dt) {
        const float noise = ground && cfg.GroundAccelNoise > 0 ? cfg.GroundAccelNoise : cfg.AccelNoise;
        const float before = k.X[Pos];
        k.predict(accelZ, dt, noise, cfg.BiasNoise);
        cap_pos();
        rangeAge += dt;
        fixAge += dt;
        lastAge += dt;
        history[histN % historyLen] = k.X[Pos] - before;
        histN++;
        lastDt = dt;
    }

    // Baro height in m above sea level (only its changes count)
    bool update_baro(float alt) {
        if (!baroRefSet) {
            baroRef    = alt + k.X[Pos];
            baroRefSet = true;
        }
        if (range_active()) {
            baroRef += cfg.BaroTrack * (alt + k.X[Pos] - baroRef);  // the baro drifts: only its offset is tracked
            return false;
        }
        float innov    = baroRef - alt - k.X[Pos];
        const float sd = cfg.BaroNoise;
        const float s  = sqrtf(k.P[Pos][Pos] + sd * sd);
        if (cfg.Gate > 0 && fabsf(innov) > cfg.Gate * s) return false;
        if (cfg.BaroClip > 0) innov = clampf(innov, -cfg.BaroClip * s, cfg.BaroClip * s);  // Huber style
        k.correct(Pos, innov, sd, 0);
        fixAge = 0;
        return true;
    }

    // Downward range reading in m and the cosine of the tilt
    bool update_range(float dist, float cosTilt) {
        if (dist <= 0 || dist > cfg.RangeMax || cosTilt < 0.7f) {
            lastValid = false;
            return false;
        }
        const float h = dist * cosTilt;
        check_step(h);
        if (!rangeRefSet) {
            // First reading after reset: on the ground at zero height
            rangeRef    = h;
            rangeRefSet = true;
            k.X[Pos]    = 0;
        } else if (!range_active()) {
            // Pick up from the current height so the estimate does not jump; let the range fix speed and bias quickly
            rangeRef = h + height_before();
            k.P[Vel][Vel]   = fmaxf(k.P[Vel][Vel], 1);
            k.P[Bias][Bias] = fmaxf(k.P[Bias][Bias], 0.1f);
        }
        const float delay = (float)delay_steps() * lastDt;
        if (!k.correct_delayed(-(h - rangeRef) - height_before(), cfg.RangeNoise, cfg.Gate, delay)) return false;
        rangeAge = 0;
        fixAge   = 0;
        return true;
    }

   private:
    Config cfg;
    Axis k;
    float baroRef = 0, rangeRef = 0, rangeAge = 0, fixAge = 0;
    bool baroRefSet = false, rangeRefSet = false;
    float history[historyLen] = {};
    int histN    = 0;
    float lastDt = 0;
    bool ground  = false;
    float lastH = 0, lastAge = 0;
    bool lastValid = false;
    float level = 0, levelVar = 0;

    void cap_pos() {
        const float m = cfg.MaxPosSD * cfg.MaxPosSD;
        if (m <= 0 || k.P[Pos][Pos] <= m) return;
        const float s = sqrtf(m / k.P[Pos][Pos]);
        for (int i = 0; i < 3; i++) {
            k.P[Pos][i] *= s;
            k.P[i][Pos] *= s;
        }
    }

    int delay_steps() const {
        if (cfg.RangeDelay <= 0 || lastDt <= 0) return 0;
        int n = (int)(cfg.RangeDelay / lastDt + 0.5f);
        if (n > historyLen) n = historyLen;
        if (n > histN) n = histN;
        return n;
    }

    // Where the current estimate puts the drone RangeDelay ago
    float height_before() const {
        float z = k.X[Pos];
        for (int i = 1; i <= delay_steps(); i++) z -= history[(histN - i) % historyLen];
        return z;
    }

    // Moves the range reference when the range jumps more than the drone can have moved (furniture edges)
    void check_step(float h) {
        const float lvl = h + height_before();
        if (cfg.StepGate <= 0 || !lastValid || lastAge >= stepWindow || !rangeRefSet || !range_active()) {
            level = lvl;
            lastH = h, lastAge = 0, lastValid = true;
            return;
        }
        const float step = lvl - level;
        const float gate = fmaxf(cfg.StepGate, stepSigmas * sqrtf(levelVar));
        // The raw range must jump too, or a wrong speed estimate would move the reference and run away
        const float jump = h - lastH;
        if (!ground && h > stepMinHeight && fabsf(step) > gate && fabsf(jump) > gate && step * jump > 0) {
            rangeRef += step;
            level = lvl;
        } else {
            level += stepTrack * step;
            const float c = fminf(fabsf(step), gate / 2);  // the steps themselves cannot widen the gate
            levelVar += stepNoise * (c * c - levelVar);
        }
        lastH = h, lastAge = 0, lastValid = true;
    }
};

}  // namespace alt_est
