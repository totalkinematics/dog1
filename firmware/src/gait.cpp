#include "gait.h"

#include <math.h>

#include "dog1_params.h"

namespace dog1 {
namespace {

constexpr float kTwoPi = 6.283185307179586f;

float phaseOffset(Leg leg) { return (leg == Leg::FL || leg == Leg::BR) ? 0.0f : 0.5f; }
float frac(float x) { return x - floorf(x); }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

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

void Gait::step(float dt_s, const GaitCommand& cmd, float shift_x, float shift_y, Vec3 feet[kLegCount]) {
  const float vmax = param::GAIT_SPEED_MAX_MM_S;
  const float wmax = param::GAIT_YAW_RATE_MAX_RAD_S;
  const float vx_t = cmd.trot ? clampf(cmd.vx_mm_s, -vmax, vmax) : 0.0f;
  const float vy_t = cmd.trot ? clampf(cmd.vy_mm_s, -vmax, vmax) : 0.0f;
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
    // The CoM shift spends part of the D19 reach, so the stride gives it back (D24).
    const float lim = fmaxf(0.0f, param::GAIT_STEP_HALF_MAX - fabsf(shift_x));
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
