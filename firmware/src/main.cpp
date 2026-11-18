// dog1 main controller (Teensy 4.1).
//
// Step F1: kinematics and joint limits with a startup self-test. CAN motor
// drivers, the command watchdog, gait, IMU, range sensor and foot contact are
// added in the following firmware steps.
#include <Arduino.h>

#include "dog1_params.h"
#include "kinematics.h"

namespace {

constexpr dog1::Leg kLegs[dog1::kLegCount] = {dog1::Leg::FL, dog1::Leg::FR, dog1::Leg::BL,
                                              dog1::Leg::BR};

// FK of the zero pose, IK back to the zero pose, FK again to the same foot,
// and the zero pose inside the limits, for every leg.
bool kinematicsSelfTest() {
  bool ok = true;
  for (dog1::Leg leg : kLegs) {
    const dog1::LegJoints zero{0.0f, 0.0f, 0.0f};
    dog1::Vec3 foot{};
    dog1::LegJoints back{};
    dog1::Vec3 again{};
    ok = ok && dog1::jointPoseAllowed(leg, zero) && dog1::forwardKinematics(leg, zero, foot) &&
         dog1::inverseKinematics(leg, foot, back) && dog1::forwardKinematics(leg, back, again) &&
         fabsf(back.abad) < 1e-3f && fabsf(back.a) < 1e-3f && fabsf(back.b) < 1e-3f &&
         fabsf(again.x - foot.x) + fabsf(again.y - foot.y) + fabsf(again.z - foot.z) < 0.05f;
  }
  return ok;
}

bool gSelfTestOk = false;

}  // namespace

void setup() {
  Serial.begin(115200);
  gSelfTestOk = kinematicsSelfTest();
}

void loop() {
  static uint32_t lastReport = 0;
  const uint32_t now = millis();
  if (now - lastReport >= 1000) {
    lastReport = now;
    Serial.print("dog1 kinematics self-test: ");
    Serial.println(gSelfTestOk ? "ok" : "FAILED");
  }
}
