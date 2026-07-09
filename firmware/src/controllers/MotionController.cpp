#include "controllers/MotionController.h"

#include <math.h>

#include "Config.h"

namespace {

constexpr int kNumMagnets = 3;
constexpr int kStateDim = 6;
constexpr int kMeasDim = 9;
constexpr int kNumSigma = 2 * kStateDim;

enum AxisIndex {
  AXIS_TX = 0,
  AXIS_TY,
  AXIS_TZ,
  AXIS_RX,
  AXIS_RY,
  AXIS_RZ
};

// Device frame: origin at the sensor-triangle centroid, z = 0 at the sensor
// plane, +z toward the knob. Sensor order matches SensorController::readRaw:
// MAG1 = bottom, MAG2 = top left, MAG3 = top right. Each magnet stack rests
// directly above its sensor.
const float kSensorPos[kNumMagnets][3] = {
    {0.0f, -Config::UKF_SENSOR_RADIUS, 0.0f},
    {-0.86602540f * Config::UKF_SENSOR_RADIUS,
     0.5f * Config::UKF_SENSOR_RADIUS, 0.0f},
    {0.86602540f * Config::UKF_SENSOR_RADIUS,
     0.5f * Config::UKF_SENSOR_RADIUS, 0.0f},
};

// Dipole prefactor: with r in mm and m in A·m^2, B = 1e5 * f(m, r) / r^3 in mT.
const float kFieldScale = 1.0e5f;

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// R = Rz(rz) * Ry(ry) * Rx(rx)
void rotationFromAngles(const float ang[3], float R[3][3]) {
  const float cx = cosf(ang[0]), sx = sinf(ang[0]);
  const float cy = cosf(ang[1]), sy = sinf(ang[1]);
  const float cz = cosf(ang[2]), sz = sinf(ang[2]);
  R[0][0] = cz * cy;
  R[0][1] = cz * sy * sx - sz * cx;
  R[0][2] = cz * sy * cx + sz * sx;
  R[1][0] = sz * cy;
  R[1][1] = sz * sy * sx + cz * cx;
  R[1][2] = sz * sy * cx - cz * sx;
  R[2][0] = -sy;
  R[2][1] = cy * sx;
  R[2][2] = cy * cx;
}

// Predicts the 9 field components (mT) for a knob pose. All three stacks move
// as one rigid body: rotation about (0,0,UKF_PIVOT_Z) then translation. Each
// sensor sees the superposition of all three dipoles, which is where the
// inter-axis coupling comes from.
void predictField(const float state[6], const float moment[3], float out[9]) {
  float R[3][3];
  rotationFromAngles(&state[3], R);

  float magnetPos[kNumMagnets][3];
  float magnetMoment[kNumMagnets][3];
  for (int i = 0; i < kNumMagnets; i++) {
    const float lever[3] = {kSensorPos[i][0], kSensorPos[i][1],
                            Config::UKF_REST_HEIGHT - Config::UKF_PIVOT_Z};
    for (int a = 0; a < 3; a++) {
      magnetPos[i][a] = state[a] + R[a][0] * lever[0] + R[a][1] * lever[1] +
                        R[a][2] * lever[2];
      // Moment vector: signed stack moment along the rotated knob axis.
      magnetMoment[i][a] = R[a][2] * moment[i];
    }
    magnetPos[i][2] += Config::UKF_PIVOT_Z;
  }

  for (int s = 0; s < kNumMagnets; s++) {
    float b[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < kNumMagnets; i++) {
      const float r[3] = {kSensorPos[s][0] - magnetPos[i][0],
                          kSensorPos[s][1] - magnetPos[i][1],
                          kSensorPos[s][2] - magnetPos[i][2]};
      const float r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
      const float invR3 = 1.0f / (r2 * sqrtf(r2));
      const float mdotr = magnetMoment[i][0] * r[0] +
                          magnetMoment[i][1] * r[1] +
                          magnetMoment[i][2] * r[2];
      const float c = 3.0f * mdotr / r2;
      for (int a = 0; a < 3; a++) {
        b[a] += kFieldScale * invR3 * (c * r[a] - magnetMoment[i][a]);
      }
    }
    out[3 * s + 0] = b[0];
    out[3 * s + 1] = b[1];
    out[3 * s + 2] = b[2];
  }
}

// Lower-triangular Cholesky factor; returns false if not positive definite.
template <int N>
bool cholesky(const float A[N][N], float L[N][N]) {
  for (int i = 0; i < N; i++) {
    for (int j = 0; j <= i; j++) {
      float sum = A[i][j];
      for (int k = 0; k < j; k++) {
        sum -= L[i][k] * L[j][k];
      }
      if (i == j) {
        if (sum <= 1e-9f) return false;
        L[i][i] = sqrtf(sum);
      } else {
        L[i][j] = sum / L[j][j];
      }
    }
    for (int j = i + 1; j < N; j++) {
      L[i][j] = 0.0f;
    }
  }
  return true;
}

// Solves A * x = rhs given the Cholesky factor L of A (forward + back subst).
template <int N>
void choleskySolve(const float L[N][N], const float rhs[N], float x[N]) {
  float w[N];
  for (int i = 0; i < N; i++) {
    float sum = rhs[i];
    for (int k = 0; k < i; k++) {
      sum -= L[i][k] * w[k];
    }
    w[i] = sum / L[i][i];
  }
  for (int i = N - 1; i >= 0; i--) {
    float sum = w[i];
    for (int k = i + 1; k < N; k++) {
      sum -= L[k][i] * x[k];
    }
    x[i] = sum / L[i][i];
  }
}

// Dead zone + power curve + smooth (tanh) saturation, in physical units.
float mapAxis(float value, float dead, float scale, float sign) {
  const float absVal = fabsf(value);
  if (absVal <= dead) return 0.0f;

  const float normalized = (absVal - dead) / scale;
  float shaped;
  if (Config::UKF_CURVE_EXP == 3.0f) {
    shaped = normalized * normalized * normalized;
  } else if (Config::UKF_CURVE_EXP == 1.0f) {
    shaped = normalized;
  } else {
    shaped = powf(normalized, Config::UKF_CURVE_EXP);
  }

  const float direction = (value >= 0.0f) ? 1.0f : -1.0f;
  return sign * direction * Config::AXIS_LIMIT * tanhf(shaped);
}

}  // namespace

void MotionController::reset() {
  initialized_ = false;
  motionActive_ = false;
  resetStateAndCovariance();
}

void MotionController::resetStateAndCovariance() {
  for (int i = 0; i < kStateDim; i++) {
    x_[i] = 0.0f;
    for (int j = 0; j < kStateDim; j++) {
      P_[i][j] = 0.0f;
    }
    P_[i][i] = (i < 3) ? Config::UKF_P0_T : Config::UKF_P0_R;
  }
}

void MotionController::predictMeasurement(const float state[6],
                                          float out[9]) const {
  predictField(state, moment_, out);
  for (int k = 0; k < kMeasDim; k++) {
    out[k] += bias_[k];
  }
}

void MotionController::initFromBaseline(const float* baseline) {
  // The on-axis dipole field is parallel to the moment, so the rest Bz sign
  // gives the (installed) moment sign directly.
  const float meanBz =
      (baseline[2] + baseline[5] + baseline[8]) * (1.0f / 3.0f);
  const float sign = (meanBz >= 0.0f) ? 1.0f : -1.0f;
  for (int i = 0; i < kNumMagnets; i++) {
    moment_[i] = sign * Config::UKF_MOMENT_SEED;
  }

  // Refine each stack's magnitude against its rest Bz. The local Bz is linear
  // in the local moment, so a few fixed-point sweeps converge while absorbing
  // the neighbour cross-talk. Skipped if the rest field is implausibly weak.
  const float rest[kStateDim] = {0, 0, 0, 0, 0, 0};
  float predicted[kMeasDim];
  if (fabsf(meanBz) > 5.0f) {
    for (int iter = 0; iter < 3; iter++) {
      predictField(rest, moment_, predicted);
      for (int i = 0; i < kNumMagnets; i++) {
        const float predictedZ = predicted[3 * i + 2];
        if (fabsf(predictedZ) > 1.0f) {
          moment_[i] *= clampf(baseline[3 * i + 2] / predictedZ, 0.5f, 2.0f);
        }
      }
    }
    for (int i = 0; i < kNumMagnets; i++) {
      moment_[i] = sign * clampf(fabsf(moment_[i]),
                                 0.3f * Config::UKF_MOMENT_SEED,
                                 3.0f * Config::UKF_MOMENT_SEED);
    }
  }

  // Per-channel bias anchors the model to the calibration baseline: the
  // predicted rest measurement matches the measured one by construction. This
  // absorbs sensor offsets, ambient field, and residual geometry error.
  predictField(rest, moment_, predicted);
  for (int k = 0; k < kMeasDim; k++) {
    bias_[k] = baseline[k] - predicted[k];
  }

  resetStateAndCovariance();
  initialized_ = true;
}

void MotionController::compute(const float raw[9], const float* baseline,
                               float dt, float out[6]) {
  float filterDt = dt;
  if (!(filterDt > 0.0f)) {
    filterDt = 0.01f;
  }
  filterDt = clampf(filterDt, 0.001f, 0.1f);

  if (!initialized_) {
    initFromBaseline(baseline);
  }

  // Predict: random-walk pose, so the state is unchanged and only the
  // uncertainty grows with process noise.
  for (int i = 0; i < 3; i++) {
    P_[i][i] += Config::UKF_Q_T * filterDt;
  }
  for (int i = 3; i < kStateDim; i++) {
    P_[i][i] += Config::UKF_Q_R * filterDt;
  }

  // Cubature-style sigma points: x +/- sqrt(n) * (columns of chol(P)).
  float L[kStateDim][kStateDim];
  if (!cholesky<kStateDim>(P_, L)) {
    // Covariance lost positive definiteness (numerical) — restart it around
    // the current state. P0 is diagonal positive, so this cannot fail twice.
    const float xKeep[kStateDim] = {x_[0], x_[1], x_[2], x_[3], x_[4], x_[5]};
    resetStateAndCovariance();
    for (int i = 0; i < kStateDim; i++) x_[i] = xKeep[i];
    cholesky<kStateDim>(P_, L);
  }

  const float spread = sqrtf(static_cast<float>(kStateDim));
  float sigma[kNumSigma][kStateDim];
  float Y[kNumSigma][kMeasDim];
  for (int j = 0; j < kStateDim; j++) {
    for (int i = 0; i < kStateDim; i++) {
      const float d = spread * L[i][j];
      sigma[2 * j][i] = x_[i] + d;
      sigma[2 * j + 1][i] = x_[i] - d;
    }
  }
  for (int p = 0; p < kNumSigma; p++) {
    predictMeasurement(sigma[p], Y[p]);
  }

  const float w = 1.0f / static_cast<float>(kNumSigma);
  float yMean[kMeasDim] = {};
  for (int p = 0; p < kNumSigma; p++) {
    for (int k = 0; k < kMeasDim; k++) {
      yMean[k] += w * Y[p][k];
    }
  }

  // Innovation covariance (with measurement noise) and cross-covariance.
  float Pyy[kMeasDim][kMeasDim] = {};
  float Pxy[kStateDim][kMeasDim] = {};
  for (int k = 0; k < kMeasDim; k++) {
    Pyy[k][k] = (k % 3 == 2) ? Config::UKF_R_Z : Config::UKF_R_XY;
  }
  for (int p = 0; p < kNumSigma; p++) {
    float dy[kMeasDim];
    for (int k = 0; k < kMeasDim; k++) {
      dy[k] = Y[p][k] - yMean[k];
    }
    for (int k = 0; k < kMeasDim; k++) {
      const float wdy = w * dy[k];
      for (int l = k; l < kMeasDim; l++) {
        Pyy[k][l] += wdy * dy[l];
      }
    }
    for (int i = 0; i < kStateDim; i++) {
      const float wdx = w * (sigma[p][i] - x_[i]);
      for (int k = 0; k < kMeasDim; k++) {
        Pxy[i][k] += wdx * dy[k];
      }
    }
  }
  for (int k = 0; k < kMeasDim; k++) {
    for (int l = k + 1; l < kMeasDim; l++) {
      Pyy[l][k] = Pyy[k][l];
    }
  }

  // Kalman gain K = Pxy * Pyy^-1 via Cholesky solves (one per state row).
  float Ly[kMeasDim][kMeasDim];
  if (cholesky<kMeasDim>(Pyy, Ly)) {
    float K[kStateDim][kMeasDim];
    for (int i = 0; i < kStateDim; i++) {
      choleskySolve<kMeasDim>(Ly, Pxy[i], K[i]);
    }

    float innovation[kMeasDim];
    for (int k = 0; k < kMeasDim; k++) {
      innovation[k] = raw[k] - yMean[k];
    }
    for (int i = 0; i < kStateDim; i++) {
      float dx = 0.0f;
      for (int k = 0; k < kMeasDim; k++) {
        dx += K[i][k] * innovation[k];
      }
      x_[i] += dx;
    }

    // P -= K * Pyy * K^T == Pxy * K^T, then re-symmetrize.
    for (int i = 0; i < kStateDim; i++) {
      for (int j = i; j < kStateDim; j++) {
        float d = 0.0f;
        for (int k = 0; k < kMeasDim; k++) {
          d += Pxy[i][k] * K[j][k];
        }
        const float v = 0.5f * ((P_[i][j] - d) + (P_[j][i] - d));
        P_[i][j] = v;
        P_[j][i] = v;
      }
    }
  }
  // If Pyy was not positive definite the update is skipped for this cycle and
  // the predicted state carries through.

  // Divergence guard: a pose far outside anything physically reachable means
  // the filter has lost track (e.g. an external magnet). Restart the estimate;
  // this is a rare safety reset, not per-cycle output clamping — HID
  // saturation happens only in the pose->output mapping below.
  bool diverged = false;
  for (int i = 0; i < 3; i++) {
    if (fabsf(x_[i]) > 8.0f) diverged = true;
  }
  for (int i = 3; i < kStateDim; i++) {
    if (fabsf(x_[i]) > 0.6f) diverged = true;
  }
  if (diverged) {
    resetStateAndCovariance();
  }

  motionActive_ = false;
  for (int i = 0; i < kStateDim; i++) {
    const float dead = (i < 3) ? Config::UKF_DEAD_T : Config::UKF_DEAD_R;
    float scale = (i < 3) ? Config::UKF_SCALE_T : Config::UKF_SCALE_R;
    if (i == AXIS_TZ) {
      // Positive pose Tz = knob pulled up, away from the sensors.
      scale = (x_[i] > 0.0f) ? Config::UKF_SCALE_TZ_UP
                             : Config::UKF_SCALE_TZ_DOWN;
    }
    out[i] = mapAxis(x_[i], dead, scale, Config::UKF_SIGN_AXIS[i]);
    if (out[i] != 0.0f) {
      motionActive_ = true;
    }
  }
}

bool MotionController::hasMotionActivity() const { return motionActive_; }
