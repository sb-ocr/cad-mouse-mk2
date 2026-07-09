// Native simulation harness for the UKF MotionController.
//
// Generates synthetic sensor data from an independent dipole-field truth
// model (with per-stack moment mismatch, per-channel sensor offsets, and
// datasheet-level noise), runs the production filter on it, and checks that
// the estimated pose tracks the truth and that each HID axis responds with
// the expected sign and without cross-axis bleed.
//
// Build and run from firmware/ (no PlatformIO needed):
//   c++ -O2 -std=c++17 -I include -I test/native \
//       test/native_ukf_sim.cpp src/controllers/MotionController.cpp \
//       -o /tmp/ukf_sim && /tmp/ukf_sim

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "Config.h"
#include "controllers/MotionController.h"

namespace {

// ---------------------------------------------------------------- truth model

// Deliberately NOT the filter's parameters: moments differ from the seed by
// up to ~8% and each channel has a hard offset, exercising the rest-baseline
// moment fit and bias calibration.
const float kTrueMoment[3] = {-0.205f, -0.188f, -0.201f};  // A·m^2 (installed sign)
const float kTrueBias[9] = {0.6f, -0.4f, 1.1f, -0.8f, 0.3f, -0.9f,
                            0.2f, 0.7f, -0.5f};            // mT offsets
const float kNoiseXY = 0.25f;  // mT rms (datasheet)
const float kNoiseZ = 0.5f;    // mT rms

const float kSensorPos[3][3] = {
    {0.0f, -Config::UKF_SENSOR_RADIUS, 0.0f},
    {-0.86602540f * Config::UKF_SENSOR_RADIUS,
     0.5f * Config::UKF_SENSOR_RADIUS, 0.0f},
    {0.86602540f * Config::UKF_SENSOR_RADIUS,
     0.5f * Config::UKF_SENSOR_RADIUS, 0.0f},
};

unsigned rngState = 0x1234567u;
float uniform01() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return (rngState & 0xFFFFFF) / 16777216.0f;
}
float gauss(float sigma) {
  float u1 = uniform01(), u2 = uniform01();
  if (u1 < 1e-7f) u1 = 1e-7f;
  return sigma * sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

void truthRotation(const float ang[3], float R[3][3]) {
  const float cx = cosf(ang[0]), sx = sinf(ang[0]);
  const float cy = cosf(ang[1]), sy = sinf(ang[1]);
  const float cz = cosf(ang[2]), sz = sinf(ang[2]);
  R[0][0] = cz * cy; R[0][1] = cz * sy * sx - sz * cx; R[0][2] = cz * sy * cx + sz * sx;
  R[1][0] = sz * cy; R[1][1] = sz * sy * sx + cz * cx; R[1][2] = sz * sy * cx - cz * sx;
  R[2][0] = -sy;     R[2][1] = cy * sx;                R[2][2] = cy * cx;
}

// Exact dipole superposition for the true pose, with offsets and noise.
void truthMeasurement(const float pose[6], bool noisy, float out[9]) {
  float R[3][3];
  truthRotation(&pose[3], R);
  for (int s = 0; s < 3; s++) {
    float b[3] = {0, 0, 0};
    for (int i = 0; i < 3; i++) {
      const float lever[3] = {kSensorPos[i][0], kSensorPos[i][1],
                              Config::UKF_REST_HEIGHT - Config::UKF_PIVOT_Z};
      float p[3], mv[3];
      for (int a = 0; a < 3; a++) {
        p[a] = pose[a] + R[a][0] * lever[0] + R[a][1] * lever[1] +
               R[a][2] * lever[2];
        mv[a] = R[a][2] * kTrueMoment[i];
      }
      p[2] += Config::UKF_PIVOT_Z;
      const float r[3] = {kSensorPos[s][0] - p[0], kSensorPos[s][1] - p[1],
                          kSensorPos[s][2] - p[2]};
      const float r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
      const float invR3 = 1.0f / (r2 * sqrtf(r2));
      const float mdotr = mv[0] * r[0] + mv[1] * r[1] + mv[2] * r[2];
      const float c = 3.0f * mdotr / r2;
      for (int a = 0; a < 3; a++) {
        b[a] += 1.0e5f * invR3 * (c * r[a] - mv[a]);
      }
    }
    for (int a = 0; a < 3; a++) {
      float v = b[a] + kTrueBias[3 * s + a];
      if (noisy) v += gauss(a == 2 ? kNoiseZ : kNoiseXY);
      out[3 * s + a] = v;
    }
  }
}

// ------------------------------------------------------------------ test glue

int failures = 0;
void check(bool ok, const char* what) {
  printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) failures++;
}

bool anyNaN(const float* v, int n) {
  for (int i = 0; i < n; i++) {
    if (!(v[i] == v[i])) return true;
  }
  return false;
}

// Mirror of the production pose->HID curve, to compute the expected output
// magnitude for a known true pose.
float expectedOutput(float value, float dead, float scale) {
  const float absVal = fabsf(value);
  if (absVal <= dead) return 0.0f;
  const float n = (absVal - dead) / scale;
  return Config::AXIS_LIMIT * tanhf(powf(n, Config::UKF_CURVE_EXP));
}

}  // namespace

int main() {
  const float dt = 0.005f;  // 200 Hz

  // Calibration baseline: average of noisy rest samples, as the firmware does.
  float baseline[9] = {};
  for (int n = 0; n < Config::ZERO_SAMPLES; n++) {
    float rest[6] = {}, m[9];
    truthMeasurement(rest, true, m);
    for (int k = 0; k < 9; k++) baseline[k] += m[k] / Config::ZERO_SAMPLES;
  }
  printf("Rest Bz per sensor: %.1f %.1f %.1f mT\n", baseline[2], baseline[5],
         baseline[8]);

  MotionController mc;
  mc.reset();

  // --- rest: outputs must be exactly zero under sustained sensor noise.
  // The first 0.2s after calibration is a settle window (initial covariance
  // is deliberately wide), matching real use where calibration ends at rest.
  printf("\nRest hold:\n");
  {
    bool quiet = true;
    float pose[6] = {}, meas[9], out[6];
    for (int n = 0; n < 600; n++) {
      truthMeasurement(pose, true, meas);
      mc.compute(meas, baseline, dt, out);
      if (n < 40) continue;
      for (int i = 0; i < 6; i++) {
        if (out[i] != 0.0f) quiet = false;
      }
    }
    check(quiet, "all outputs zero at rest (noise inside dead zone)");
  }

  // --- per-axis deflections: sign, dominance, pose tracking ---
  const char* names[6] = {"TX", "TY", "TZ", "RX", "RY", "RZ"};
  for (int axis = 0; axis < 6; axis++) {
    const float peak = (axis < 3) ? 0.8f : 0.04f;  // mm / rad
    printf("\nAxis %s, true deflection %+0.3f:\n", names[axis], peak);
    mc.reset();

    float pose[6] = {}, meas[9], out[6] = {};
    // Ramp up over 0.25s, then hold 0.25s.
    for (int n = 0; n < 100; n++) {
      pose[axis] = peak * ((n < 50) ? (n / 50.0f) : 1.0f);
      truthMeasurement(pose, true, meas);
      mc.compute(meas, baseline, dt, out);
    }
    check(!anyNaN(out, 6), "no NaN in outputs");

    const float expectedSign = Config::UKF_SIGN_AXIS[axis];
    const float dominant = out[axis];
    float scale = (axis < 3) ? Config::UKF_SCALE_T : Config::UKF_SCALE_R;
    if (axis == 2) {
      scale = (peak > 0.0f) ? Config::UKF_SCALE_TZ_UP
                            : Config::UKF_SCALE_TZ_DOWN;
    }
    const float expectedMag = expectedOutput(
        peak, (axis < 3) ? Config::UKF_DEAD_T : Config::UKF_DEAD_R, scale);
    check(fabsf(dominant) > 0.6f * expectedMag &&
              fabsf(dominant) < 1.5f * expectedMag,
          "deflected axis matches the output curve for the true pose");
    check(dominant * expectedSign > 0.0f,
          "deflected axis has the expected HID sign");
    bool clean = true;
    for (int i = 0; i < 6; i++) {
      if (i != axis && fabsf(out[i]) > 0.15f * fabsf(dominant)) clean = false;
    }
    check(clean, "cross-axis bleed < 15% of dominant output");
    printf("    out: %+6.1f %+6.1f %+6.1f %+6.1f %+6.1f %+6.1f\n", out[0],
           out[1], out[2], out[3], out[4], out[5]);

    // Release: outputs must return to zero.
    for (int n = 0; n < 120; n++) {
      pose[axis] = peak * ((n < 50) ? (1.0f - n / 50.0f) : 0.0f);
      truthMeasurement(pose, true, meas);
      mc.compute(meas, baseline, dt, out);
    }
    bool zeroed = true;
    for (int i = 0; i < 6; i++) {
      if (out[i] != 0.0f) zeroed = false;
    }
    check(zeroed, "outputs return to zero after release");
  }

  // --- combined motion: push down while twisting (the old bleed case) ---
  printf("\nCombined TZ + RZ:\n");
  {
    mc.reset();
    float pose[6] = {}, meas[9], out[6] = {};
    for (int n = 0; n < 100; n++) {
      const float ramp = (n < 50) ? (n / 50.0f) : 1.0f;
      pose[2] = -0.6f * ramp;   // push down
      pose[5] = 0.03f * ramp;   // twist CCW
      truthMeasurement(pose, true, meas);
      mc.compute(meas, baseline, dt, out);
    }
    check(out[2] * Config::UKF_SIGN_AXIS[2] < 0.0f,
          "TZ responds with correct sign (down)");
    check(out[5] * Config::UKF_SIGN_AXIS[5] > 0.0f,
          "RZ responds with correct sign (CCW)");
    bool clean = true;
    for (int i = 0; i < 6; i++) {
      if (i != 2 && i != 5 && fabsf(out[i]) > 40.0f) clean = false;
    }
    check(clean, "other axes stay quiet during combined motion");
    printf("    out: %+6.1f %+6.1f %+6.1f %+6.1f %+6.1f %+6.1f\n", out[0],
           out[1], out[2], out[3], out[4], out[5]);
  }

  // --- timing (host-only, indicative) ---
  {
    mc.reset();
    float pose[6] = {0.3f, -0.2f, -0.4f, 0.02f, -0.01f, 0.02f};
    float meas[9], out[6];
    truthMeasurement(pose, true, meas);
    const auto t0 = std::chrono::steady_clock::now();
    const int reps = 20000;
    for (int n = 0; n < reps; n++) {
      mc.compute(meas, baseline, dt, out);
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double us =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / reps;
    printf("\nHost timing: %.1f us per update (RP2040 will be much slower)\n",
           us);
  }

  printf("\n%s (%d failure%s)\n", failures == 0 ? "ALL CHECKS PASSED" : "CHECKS FAILED",
         failures, failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}
