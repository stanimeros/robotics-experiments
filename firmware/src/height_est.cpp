// See height_est.hpp.
#include "height_est.hpp"
#include <math.h>

// First values from replaying old flights; to be tuned on the flights recorded with it
#define HE_LATE_S   0.20f  // how old the ToF height is taken to be
#define HE_W        2.0f   // rad/s: how hard the ToF pulls
#define HE_BIAS     0.5f   // share of that pull that learns the accelerometer's offset
#define HE_BIAS_MAX 1.5f   // m/s^2
#define HE_STEP_S   0.01f  // spacing of the remembered heights
#define HE_N        21     // HE_LATE_S / HE_STEP_S + 1

volatile float Est_height = 0.0f;
volatile float Est_climb  = 0.0f;

static float Height = 0, Climb = 0, Bias = 0;
static float Past[HE_N] = {};  // ring, Pos = the newest
static int Pos = 0;
static float Since = 0, Sum_g = 0;
static int Count = 0;
static bool Started = false;

void height_est_reset(void) { Started = false; }

void height_est_update(float tof_m, float up_g, float dt) {
    if (!isfinite(tof_m) || !isfinite(up_g) || !(dt > 0.0f)) return;
    Sum_g += up_g;
    Count++;
    if (dt > 0.05f) dt = 0.05f;  // after a stall
    if (!Started) {
        Started = true;
        Height  = tof_m;
        Climb = Bias = Since = 0;
        for (int i = 0; i < HE_N; i++) Past[i] = tof_m;
    }
    const float err = tof_m - Past[(Pos + 1) % HE_N];  // the oldest one
    Climb += ((up_g - 1.0f) * 9.81f - Bias + HE_W * HE_W * err) * dt;
    Height += (Climb + 2.0f * HE_W * err) * dt;
    Bias -= HE_BIAS * HE_W * HE_W * err * dt;
    Bias = fmaxf(-HE_BIAS_MAX, fminf(HE_BIAS_MAX, Bias));
    for (Since += dt; Since >= HE_STEP_S; Since -= HE_STEP_S) {
        Pos       = (Pos + 1) % HE_N;
        Past[Pos] = Height;
    }
    Est_height = Height;
    Est_climb  = Climb;
}

float height_est_push_g(void) {
    const float g = Count ? Sum_g / Count : 0.0f;
    Sum_g = 0;
    Count = 0;
    return g;
}
