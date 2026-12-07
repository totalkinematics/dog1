#include "kinematics.h"

#include <math.h>

#include "dog1_params.h"

namespace dog1 {
namespace {

constexpr float kDeg = 0.017453292519943295f;
constexpr float kPi = 3.14159265358979f;
constexpr float kC = param::LEG_UPPER_LINK_C;
constexpr float kD = param::LEG_LOWER_LINK_D;
constexpr float kM = param::FOOT_BALL_OFFSET_M;

// Pitch plane: u forward, w up, origin on the pitch axis. A "clock" angle is
// measured from straight down, positive toward +u.
struct V2 {
  float u;
  float w;
};

V2 add(V2 p, V2 q) { return {p.u + q.u, p.w + q.w}; }
V2 sub(V2 p, V2 q) { return {p.u - q.u, p.w - q.w}; }
V2 scale(V2 p, float s) { return {p.u * s, p.w * s}; }
float length(V2 p) { return sqrtf(p.u * p.u + p.w * p.w); }

// Counter-clockwise in (u, w).
V2 rotate(V2 p, float ang) {
  const float c = cosf(ang);
  const float s = sinf(ang);
  return {c * p.u - s * p.w, s * p.u + c * p.w};
}

V2 atClock(float r, float th) { return {r * sinf(th), -r * cosf(th)}; }
float clockOf(V2 p) { return atan2f(p.u, -p.w); }

float wrapPi(float a) {
  while (a > kPi) a -= 2.0f * kPi;
  while (a <= -kPi) a += 2.0f * kPi;
  return a;
}

float zeroHalf() { return param::ZERO_HALF_DEG * kDeg; }
float footPhi() { return param::FOOT_ANGLE_PHI_DEG * kDeg; }

// The rear crank tip, knee and foot form a rigid triangle: the foot is
// footReach() from the crank tip, footAlpha() off the distal link line.
float footAlpha() { return atan2f(kM * sinf(footPhi()), kD + kM * cosf(footPhi())); }
float footReach() { return sqrtf(kD * kD + kM * kM + 2.0f * kD * kM * cosf(footPhi())); }

// Knee: the intersection of the two distal link circles farther from the hip.
bool farKnee(V2 ea, V2 eb, V2& knee) {
  const V2 span = sub(eb, ea);
  const float dist = length(span);
  if (!(dist > 1e-3f) || !(dist < 2.0f * kD)) return false;
  const float h = sqrtf(kD * kD - 0.25f * dist * dist);
  const V2 mid = scale(add(ea, eb), 0.5f);
  const V2 n = {-span.w / dist, span.u / dist};
  const V2 k1 = add(mid, scale(n, h));
  const V2 k2 = sub(mid, scale(n, h));
  knee = length(k1) > length(k2) ? k1 : k2;
  return true;
}

// Crank clock angle whose tip lies `reach` from `target`. branch +1 is the
// front solution, -1 the rear one.
bool crankToward(V2 target, float reach, float branch, float& theta) {
  const float r = length(target);
  if (!(r > 1e-3f)) return false;
  const float cg = (kC * kC + r * r - reach * reach) / (2.0f * kC * r);
  if (!(cg >= -1.0f && cg <= 1.0f)) return false;
  theta = clockOf(target) + branch * acosf(cg);
  return true;
}

bool planarForward(float qa, float qb, V2& foot) {
  const V2 ea = atClock(kC, zeroHalf() + qa);
  const V2 eb = atClock(kC, -zeroHalf() + qb);
  V2 knee;
  if (!farKnee(ea, eb, knee)) return false;
  const V2 el = scale(sub(knee, eb), 1.0f / kD);
  const V2 en = {-el.w, el.u};
  foot = add(knee, add(scale(el, kM * cosf(footPhi())), scale(en, kM * sinf(footPhi()))));
  return true;
}

bool planarInverse(V2 foot, float& qa, float& qb) {
  float tb = 0.0f;
  float ta = 0.0f;
  if (!crankToward(foot, footReach(), -1.0f, tb)) return false;
  const V2 eb = atClock(kC, tb);
  const V2 toFoot = sub(foot, eb);
  const V2 el = rotate(scale(toFoot, 1.0f / length(toFoot)), -footAlpha());
  const V2 knee = add(eb, scale(el, kD));
  if (!crankToward(knee, kD, 1.0f, ta)) return false;
  qa = wrapPi(ta - zeroHalf());
  qb = wrapPi(tb + zeroHalf());
  return true;
}

}  // namespace

bool legIsFront(Leg leg) { return leg == Leg::FL || leg == Leg::FR; }

int legSide(Leg leg) { return (leg == Leg::FL || leg == Leg::BL) ? 1 : -1; }

Vec3 abadOrigin(Leg leg) {
  return {(legIsFront(leg) ? 0.5f : -0.5f) * param::BODY_LENGTH,
          static_cast<float>(legSide(leg)) * param::ABAD_AXIS_Y, param::ABAD_AXIS_Z};
}

bool jointPoseAllowed(Leg leg, const LegJoints& q) {
  const float ab = q.abad / kDeg;
  const float qa = q.a / kDeg;
  const float qb = q.b / kDeg;
  const float spread = 2.0f * param::ZERO_HALF_DEG + qa - qb;
  const float direction = 0.5f * (qa + qb);
  if (!(fabsf(ab) <= param::ABAD_RANGE_DEG)) return false;
  if (!(fabsf(qa) <= param::JOINT_A_RANGE_DEG)) return false;
  if (!(fabsf(qb) <= param::JOINT_B_RANGE_DEG)) return false;
  if (!(spread >= param::JOINT_SPREAD_MIN_DEG && spread <= param::JOINT_SPREAD_MAX_DEG)) return false;
  if (!(fabsf(direction) <= param::LEG_DIRECTION_MAX_DEG)) return false;
  if (legIsFront(leg)) return direction >= -param::LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG;
  return direction <= param::LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG;
}

bool forwardKinematics(Leg leg, const LegJoints& q, Vec3& foot) {
  if (!(q.abad - q.abad == 0.0f)) return false;
  V2 pf;
  if (!planarForward(q.a, q.b, pf)) return false;
  const float side = static_cast<float>(legSide(leg));
  const float ang = side * q.abad;
  const float yl = side * param::FOOT_ABAD_OFFSET;
  const Vec3 o = abadOrigin(leg);
  foot = {o.x + pf.u, o.y + yl * cosf(ang) - pf.w * sinf(ang), o.z + yl * sinf(ang) + pf.w * cosf(ang)};
  return true;
}

bool inverseKinematics(Leg leg, const Vec3& foot, LegJoints& q) {
  const Vec3 o = abadOrigin(leg);
  const float dx = foot.x - o.x;
  const float dy = foot.y - o.y;
  const float dz = foot.z - o.z;
  const float side = static_cast<float>(legSide(leg));
  const float lat = param::FOOT_ABAD_OFFSET;
  const float r2 = dy * dy + dz * dz - lat * lat;
  if (!(r2 > 1.0f)) return false;
  const float w = -sqrtf(r2);
  const float ang = wrapPi(atan2f(dz, dy) - atan2f(w, side * lat));
  float qa = 0.0f;
  float qb = 0.0f;
  if (!planarInverse({dx, w}, qa, qb)) return false;
  q = {side * ang, qa, qb};
  return true;
}

}  // namespace dog1
