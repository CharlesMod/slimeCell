// SlimeCell Sensor Fusion Benchmark & Torture Test
// Compiles directly against vqf-c/src/vqf.c to measure yaw drift and
// magnetic disturbance rejection across realistic VR FBT scenarios.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../vqf-c/src/vqf.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD ((float)(M_PI / 180.0))
#define RAD2DEG ((float)(180.0 / M_PI))

// Deterministic PRNG (xorshift32) + Box-Muller Gaussian
static uint32_t rng_state = 0x12345678u;
static float rand_uniform(void) {
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return (float)(x & 0x00FFFFFFu) / (float)0x01000000u;
}
static float rand_gauss(void) {
    float u1 = rand_uniform();
    if (u1 < 1e-7f) u1 = 1e-7f;
    float u2 = rand_uniform();
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

static void q_mul(const float a[4], const float b[4], float out[4]) {
    float w = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    float x = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    float y = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    float z = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}
static void q_conj(const float q[4], float out[4]) {
    out[0] = q[0]; out[1] = -q[1]; out[2] = -q[2]; out[3] = -q[3];
}
static void q_norm(float q[4]) {
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n > 1e-9f) { q[0]/=n; q[1]/=n; q[2]/=n; q[3]/=n; }
}
static void q_rot(const float q[4], const float v[3], float out[3]) {
    // Rotate vector v by q (world -> sensor if q is conj, sensor -> world if q)
    float qv[4] = {0, v[0], v[1], v[2]};
    float qc[4], tmp[4], res[4];
    q_conj(q, qc);
    q_mul(q, qv, tmp);
    q_mul(tmp, qc, res);
    out[0] = res[1]; out[1] = res[2]; out[2] = res[3];
}
static void q_integrate(float q[4], const float omega[3], float dt) {
    float n = sqrtf(omega[0]*omega[0] + omega[1]*omega[1] + omega[2]*omega[2]);
    if (n > 1e-9f) {
        float a = n * dt * 0.5f;
        float s = sinf(a) / n;
        float dq[4] = {cosf(a), s*omega[0], s*omega[1], s*omega[2]};
        float out[4];
        q_mul(q, dq, out);
        q_norm(out);
        memcpy(q, out, sizeof(float)*4);
    }
}

// Compute yaw error (in degrees) between estimated q_est and ground truth q_true
// Error quaternion q_err = q_est * conj(q_true) in Earth frame; yaw is rotation around Earth Z.
static float yaw_error_deg(const float q_est[4], const float q_true[4]) {
    float qt_c[4], qe[4];
    q_conj(q_true, qt_c);
    q_mul(q_est, qt_c, qe);
    if (qe[0] < 0) { qe[0]=-qe[0]; qe[1]=-qe[1]; qe[2]=-qe[2]; qe[3]=-qe[3]; }
    float yaw = 2.0f * atan2f(qe[3], qe[0]);
    if (yaw > (float)M_PI) yaw -= 2.0f * (float)M_PI;
    if (yaw < -(float)M_PI) yaw += 2.0f * (float)M_PI;
    return yaw * RAD2DEG;
}

static void init_slimevr_params(vqf_params_t *params) {
    init_params(params);
#ifdef USE_SLIMECELL_TUNING
    // Tuned parameters for slimeCell V2 (LSM6DSV16X + BMM150)
    params->biasClip = 5.0f;
    params->tauMag = 10.0f;
    params->biasForgettingTime = 300.0f;
    params->biasSigmaInit = 1.5f;
    params->biasSigmaMotion = 0.25f;
    params->biasSigmaRest = 0.03f;
    params->biasVerticalForgettingFactor = 0.0001f;
    params->motionBiasEstEnabled = true;
    params->restBiasEstEnabled = true;
    params->restFilterTau = 0.8f;
    params->restMinT = 2.0f;
    params->restThAcc = 0.8f;
    params->restThGyr = 1.2f;
    params->tauAcc = 4.0f;
#else
    // Exact upstream SlimeVR-Tracker-nRF src/sensor/fusion/vqf/vqf.c parameters (VQF-SC disabled)
    params->biasClip = 5.0f;
    params->tauMag = 10.0f;
    params->biasForgettingTime = 136.579346f;
    params->biasSigmaInit = 3.219453f;
    params->biasSigmaMotion = 0.348501f;
    params->biasSigmaRest = 0.063616f;
    params->biasVerticalForgettingFactor = 0.007056f;
    params->motionBiasEstEnabled = true;
    params->restBiasEstEnabled = true;
    params->restFilterTau = 1.114532f;
    params->restMinT = 2.586910f;
    params->restThAcc = 1.418598f;
    params->restThGyr = 1.399189f;
    params->tauAcc = 4.337983f;
    params->magHeadingGateDeg = 0.0f;
    params->magHeadingRateThDps = 0.0f;
    params->magHardRejectEnabled = false;
    params->magYawBiasGain = 0.0f;
#endif
}

typedef struct {
    const char *name;
    float duration_s;
    float true_bias_dps[3];
    float init_yaw_offset_deg;
    int scenario_id;
} scenario_t;

static void run_scenario(const scenario_t *sc) {
    rng_state = 0x12345678u + (uint32_t)sc->scenario_id * 9973u;

    const float dt = 0.01f; // 100 Hz
    const int N = (int)(sc->duration_s / dt);

    vqf_params_t params;
    vqf_state_t state;
    vqf_coeffs_t coeffs;
    init_slimevr_params(&params);
    initVqf(&params, &state, &coeffs, dt, dt, dt);

    // Earth field (mid-latitude: 50 uT, dip = 60 deg -> horizontal=25 uT along +Y, vertical=-43.3 uT along -Z)
    const float mag_earth_clean[3] = {0.0f, 25.0f, -43.30127f};
    const float g_earth[3] = {0.0f, 0.0f, 9.80665f};

    float q_true[4] = {1, 0, 0, 0};
    float bias_rad[3] = {
        sc->true_bias_dps[0] * DEG2RAD,
        sc->true_bias_dps[1] * DEG2RAD,
        sc->true_bias_dps[2] * DEG2RAD
    };

    double sum_sq_err = 0.0;
    float max_abs_err = 0.0f;
    float end_err = 0.0f;
    int eval_count = 0;

    // Reference yaw offset measured after initial 5s settle (for 6D/relative drift tracking)
    float ref_offset = 0.0f;
    bool ref_set = false;

    for (int i = 0; i < N; i++) {
        float t = i * dt;

        // Synthesize realistic VR FBT motion
        float omega[3] = {0, 0, 0};
        if (sc->scenario_id == 4 || sc->scenario_id == 6) {
            // Upright chest/hip tracker (minimal roll/pitch, mostly yaw!)
            // 10s rest at start to learn bias, then 10 min of upright turning + standing
            if (t > 10.0f) {
                omega[0] = 0.04f * sinf(1.1f * t);
                omega[1] = 0.04f * cosf(0.9f * t);
                omega[2] = 0.85f * sinf(0.45f * t) + 0.40f * cosf(0.19f * t);
            }
        } else {
            // Normal VR play: 4s rest then continuous multi-axis motion with occasional pauses
            if (t > 4.0f && ((int)t % 45) < 40) {
                omega[0] = 0.50f * sinf(1.2f * t) + 0.20f * cosf(2.5f * t);
                omega[1] = 0.45f * cosf(0.9f * t) + 0.25f * sinf(1.9f * t);
                omega[2] = 0.75f * sinf(0.5f * t) + 0.35f * cosf(0.23f * t);
            }
        }

        q_integrate(q_true, omega, dt);

        // Rotate gravity and mag from Earth to sensor frame (q_conj)
        float q_inv[4];
        q_conj(q_true, q_inv);

        float acc_s[3], mag_w[3], mag_s[3], gyr_s[3];
        q_rot(q_inv, g_earth, acc_s);

        // Add sensor noise (LSM6DSV16X realistic noise levels)
        for (int k = 0; k < 3; k++) {
            gyr_s[k] = omega[k] + bias_rad[k] + 0.0012f * rand_gauss(); // ~0.07 deg/s RMS
            acc_s[k] += 0.03f * rand_gauss();
        }

        // Magnetic field model per scenario
        memcpy(mag_w, mag_earth_clean, sizeof(mag_w));
        bool use_mag = true;

        if (sc->scenario_id == 1) {
            // Scenario A: Clean 0-30s, Prolonged Desk Distortion 30-210s (+35% norm, +18 deg dip, +35 deg azimuth), Clean 210-270s
            if (t >= 30.0f && t <= 210.0f) {
                float ramp = 1.0f;
                if (t < 33.0f) ramp = (t - 30.0f) / 3.0f;
                else if (t > 207.0f) ramp = (210.0f - t) / 3.0f;
                float az = 35.0f * DEG2RAD * ramp;
                float h = 25.0f * (1.0f + 0.20f * ramp);
                mag_w[0] = h * sinf(az);
                mag_w[1] = h * cosf(az);
                mag_w[2] = -43.30127f * (1.0f + 0.42f * ramp);
            }
        } else if (sc->scenario_id == 2) {
            // Scenario B: Stealth Azimuth-Only Desk Distortion!
            // Norm and dip stay almost constant (<5% norm, <4 deg dip), but horizontal field bends 32 deg!
            if (t >= 30.0f && t <= 150.0f) {
                float ramp = 1.0f;
                if (t < 32.0f) ramp = (t - 30.0f) / 2.0f;
                else if (t > 148.0f) ramp = (150.0f - t) / 2.0f;
                float az = 32.0f * DEG2RAD * ramp;
                float h = 25.0f * (1.0f + 0.04f * ramp);
                mag_w[0] = h * sinf(az);
                mag_w[1] = h * cosf(az);
                mag_w[2] = -43.30127f * (1.0f + 0.03f * ramp);
            }
        } else if (sc->scenario_id == 3) {
            // Scenario C: Power-On on Desk (0-25s distorted by +28 deg azimuth, +25% norm), then move to clean room (25-120s)
            if (t <= 25.0f) {
                float ramp = (t > 22.0f) ? (25.0f - t) / 3.0f : 1.0f;
                float az = 28.0f * DEG2RAD * ramp;
                float h = 25.0f * (1.0f + 0.25f * ramp);
                mag_w[0] = h * sinf(az);
                mag_w[1] = h * cosf(az);
                mag_w[2] = -43.30127f * (1.0f + 0.25f * ramp);
            }
        } else if (sc->scenario_id == 4) {
            // Scenario D: 6D-only (no mag / mag disabled), testing Z-axis bias retention during upright motion
            use_mag = false;
        } else if (sc->scenario_id == 5) {
            // Scenario E: 10-min mixed session with thermal drift + two 45s desk visits (t=60..105, t=240..285)
            // Slow thermal drift ramp on Z bias
            float thermal = 0.05f * DEG2RAD * (t / 600.0f);
            gyr_s[2] += thermal;
            if ((t >= 60.0f && t <= 105.0f) || (t >= 240.0f && t <= 285.0f)) {
                float az = 30.0f * DEG2RAD;
                mag_w[0] = 28.0f * sinf(az);
                mag_w[1] = 28.0f * cosf(az);
                mag_w[2] = -58.0f;
            }
        } else if (sc->scenario_id == 6) {
            // Scenario F: Upright chest/hip tracker (minimal tilt) + strong thermal Z-bias shift (+0.12 dps)
            // Tests clean-mag vertical bias tracking while upright
            float thermal = 0.12f * DEG2RAD * (t / 600.0f);
            gyr_s[2] += thermal;
        }

        updateGyr(&params, &state, &coeffs, gyr_s);
        updateAcc(&params, &state, &coeffs, acc_s);
        if (use_mag) {
            q_rot(q_inv, mag_w, mag_s);
            for (int k = 0; k < 3; k++) mag_s[k] += 0.3f * rand_gauss(); // BMM150 ~0.3 uT noise
            updateMag(&params, &state, &coeffs, mag_s);
        }

        float q_est[4];
        if (use_mag) getQuat9D(&state, q_est);
        else getQuat6D(&state, q_est);

        float err = yaw_error_deg(q_est, q_true);
        if (!use_mag && t >= 10.0f && !ref_set) {
            ref_offset = err;
            ref_set = true;
        }
        if (sc->scenario_id == 3 && t >= 45.0f && !ref_set) {
            // For Scenario C, evaluate after user leaves desk (compare against true North = 0)
            ref_set = true;
        }

        if ((use_mag && t >= 15.0f && sc->scenario_id != 3) ||
            (sc->scenario_id == 3 && t >= 45.0f) ||
            (!use_mag && t >= 10.0f)) {
            float e = use_mag ? err : (err - ref_offset);
            if (e > 180.0f) e -= 360.0f;
            if (e < -180.0f) e += 360.0f;
            sum_sq_err += (double)e * (double)e;
            if (fabsf(e) > max_abs_err) max_abs_err = fabsf(e);
            end_err = e;
            eval_count++;
        }
    }

    float rms = (eval_count > 0) ? (float)sqrt(sum_sq_err / eval_count) : 0.0f;
    float est_bias[3];
    getBiasEstimate(&state, &coeffs, est_bias);
    printf("%-42s | RMS=%6.2f deg | Max=%6.2f deg | End=%+6.2f deg | BiasZ=%+.3f (true %+.3f) dps\n",
           sc->name, rms, max_abs_err, end_err, est_bias[2]*RAD2DEG, sc->true_bias_dps[2]);
}

int main(void) {
    printf("sizeof(vqf_state_t)=%zu, sizeof(vqf_coeffs_t)=%zu, total=%zu bytes (limit: 512)\n\n",
           sizeof(vqf_state_t), sizeof(vqf_coeffs_t), sizeof(vqf_state_t) + sizeof(vqf_coeffs_t));

    scenario_t scenarios[] = {
        {"A: Prolonged Desk Distortion (3 min)",     270.0f, {0.06f, -0.05f, 0.12f}, 0.0f, 1},
        {"B: Stealth Azimuth-Only Desk (2 min)",     210.0f, {0.05f, -0.04f, 0.10f}, 0.0f, 2},
        {"C: Power-On on Desk -> Clean Room",        120.0f, {0.05f, -0.05f, 0.10f}, 0.0f, 3},
        {"D: 6D Upright Motion + Z-Bias (10 min)",   600.0f, {0.08f, -0.06f, 0.18f}, 0.0f, 4},
        {"E: 10-Min Mixed + Thermal + 2x Desk",      600.0f, {0.06f, -0.04f, 0.12f}, 0.0f, 5},
        {"F: 9D Upright + Thermal Z-Drift (10m)",    600.0f, {0.06f, -0.04f, 0.12f}, 0.0f, 6},
    };
    int n = (int)(sizeof(scenarios) / sizeof(scenarios[0]));
    for (int i = 0; i < n; i++) {
        run_scenario(&scenarios[i]);
    }
    return 0;
}
