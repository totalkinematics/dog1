#include "gait.h"

#include <math.h>

#include "dog1_params.h"

namespace dog1 {
namespace {

constexpr float kTwoPi = 6.283185307179586f;

float phaseOffset(Leg leg) { return (leg == Leg::FL || leg == Leg::BR) ? 0.0f : 0.5f; }
float frac(float x) { return x - floorf(x); }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
bool finitef(float v) { return v == v && v - v == 0.0f; }
float orZero(float v) { return finitef(v) ? v : 0.0f; }

}  // namespace

Vec3 neutralFoot(Leg leg) {
  const float sx = legIsFront(leg) ? 1.0f : -1.0f;
  const float sy = static_cast<float>(legSide(leg));
  return {sx * (0.5f * param::BODY_LENGTH + param::GAIT_FOOT_NEUTRAL_OFFSET_X),
          sy * (param::ABAD_AXIS_Y + param::FOOT_ABAD_OFFSET),
          -param::STANDING_HEIGHT_NOM + param::FOOT_BALL_RADIUS};
}

void Gait::reset() {
  phase_ = 0.0f;
  moving_ = false;
  vx_ = 0.0f;
  vy_ = 0.0f;
  wz_ = 0.0f;
}

bool Gait::inSwing(Leg leg) const { return moving_ && frac(phase_ + phaseOffset(leg)) >= param::GAIT_DUTY; }

void Gait::step(float dt_s, const GaitCommand& cmd_in, float shift_x, float shift_y, Vec3 feet[kLegCount]) {
  // A NaN or infinite input, or a negative step, would make the filtered speed and the phase NaN for good: the
  // gait would never stop and every foot target would stay NaN (Neon review 2026-12-02, M24).
  if (!finitef(dt_s) || dt_s < 0.0f) dt_s = 0.0f;
  if (dt_s > param::GAIT_PERIOD_S) dt_s = param::GAIT_PERIOD_S;  // a huge step would overflow the phase (dog1-code-5 R3)
  const GaitCommand cmd{orZero(cmd_in.vx_mm_s), orZero(cmd_in.vy_mm_s), orZero(cmd_in.wz_rad_s), cmd_in.trot};
  shift_x = orZero(shift_x);
  shift_y = orZero(shift_y);
  const float vmax = param::GAIT_SPEED_MAX_MM_S;
  const float wmax = param::GAIT_YAW_RATE_MAX_RAD_S;
  float vx_t = 0.0f;
  float vy_t = 0.0f;
  if (cmd.trot && vmax > 0.0f) {
    // Limit the combined planar speed vector ||(vx, vy)||_2 <= vmax (scaling proportionally when
    // exceeded) instead of clamping vx and vy independently: diagonal (600, 600, 1) otherwise
    // overshoots the D12/D19 spread_max facet mid-swing on level ground (R16 M1).
    const float m = fmaxf(fabsf(cmd.vx_mm_s), fabsf(cmd.vy_mm_s));
    if (m > 0.0f) {
      const float sx = cmd.vx_mm_s / m;
      const float sy = cmd.vy_mm_s / m;
      const float unit = sqrtf(sx * sx + sy * sy);
      const float norm = m * unit;
      if (!(norm <= vmax)) {
        vx_t = (sx / unit) * vmax;
        vy_t = (sy / unit) * vmax;
      } else {
        vx_t = cmd.vx_mm_s;
        vy_t = cmd.vy_mm_s;
      }
    }
  }
  const float wz_t = cmd.trot ? clampf(cmd.wz_rad_s, -wmax, wmax) : 0.0f;
  const float a = dt_s / (param::GAIT_SPEED_FILTER_S + dt_s);
  vx_ += a * (vx_t - vx_);
  vy_ += a * (vy_t - vy_);
  wz_ += a * (wz_t - wz_);

  if (cmd.trot) moving_ = true;
  if (moving_) {
    const float before = phase_;
    phase_ += dt_s / param::GAIT_PERIOD_S;
    if (!cmd.trot) {
      // Stop at the next half-cycle boundary (all feet down) once the speed has decayed.
      const bool still = fabsf(vx_) < 5.0f && fabsf(vy_) < 5.0f && fabsf(wz_) < 0.02f;
      const float boundary = floorf(before * 2.0f + 1.0f) * 0.5f;
      if (still && phase_ >= boundary) {
        phase_ = boundary;
        moving_ = false;
        vx_ = 0.0f;
        vy_ = 0.0f;
        wz_ = 0.0f;
      }
    }
    phase_ = frac(phase_);
  }

  const float duty = param::GAIT_DUTY;
  const float half_t = 0.5f * param::GAIT_PERIOD_S * duty;
  for (uint8_t l = 0; l < kLegCount; ++l) {
    const Leg leg = static_cast<Leg>(l);
    const Vec3 n = neutralFoot(leg);
    float sx = (vx_ - wz_ * n.y) * half_t;
    float sy = (vy_ + wz_ * n.x) * half_t;
    const float mag = sqrtf(sx * sx + sy * sy);
    // The CoM shift spends part of the D19 reach, so the stride gives it back (D24): both components, since
    // the feet move by both (Neon review 2026-12-02, M24; only |shift_x| was given back).
    const float lim = fmaxf(0.0f, param::GAIT_STEP_HALF_MAX - sqrtf(shift_x * shift_x + shift_y * shift_y));
    if (mag > lim) {
      const float k = lim / mag;
      sx *= k;
      sy *= k;
    }
    float dx = 0.0f;
    float dy = 0.0f;
    float dz = 0.0f;
    if (moving_) {
      const float p = frac(phase_ + phaseOffset(leg));
      if (p < duty) {
        const float d = 1.0f - 2.0f * (p / duty);
        dx = sx * d;
        dy = sy * d;
      } else {
        const float u = (p - duty) / (1.0f - duty);
        const float d = 2.0f * (u - sinf(kTwoPi * u) / kTwoPi) - 1.0f;
        dx = sx * d;
        dy = sy * d;
        dz = param::GAIT_STEP_HEIGHT * 0.5f * (1.0f - cosf(kTwoPi * u));
      }
    }
    feet[l] = {n.x + dx - shift_x, n.y + dy - shift_y, n.z + dz};
  }
}

}  // namespace dog1
