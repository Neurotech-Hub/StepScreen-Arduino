// Screenshot scenes for examples/Bridge.
//
//   tools/screenshots/render.sh Bridge

#include <StepScreenShot.h>
#include <StepScreenSim.h>

#include "../../../../examples/Bridge/Bridge.ino"

namespace sim = StepScreenSim;
using StepScreenShot::expect;
using StepScreenShot::save;

namespace {

void pressButton(uint8_t pin) {
  sim::press(pin);
  sim::run(loop, 400);
}

} // namespace

void stepscreenScenes() {
  sim::hw().motorDriver = true;
  sim::setPin(PIN_AUX_IN, LOW);

  StepScreenShot::Frame splash;
  sim::onDisplay([&] {
    if (!StepScreenShot::lastFrame().blank()) {
      splash = StepScreenShot::lastFrame();
    }
  });
  setup();
  sim::onDisplay(nullptr);
  save("01-splash", splash);

  sim::run(loop, 400);
  expect(currentScreen == SCREEN_HOME && !isCalibrated, "boots uncalibrated");
  save("02-home-uncal");

  isCalibrated = true;
  motorPosition = (BRIDGE_TOP_FULL_STEPS * (int32_t)STEPSCREEN_MOTOR_MICROSTEPS) / 2;
  motorTarget = motorPosition;
  targetPercent = 50;
  sim::run(loop, 250);
  expect(isCalibrated && targetPercent == 50, "mid travel");
  save("03-home-mid");

  sim::turnEncoder(10);
  sim::run(loop, 300);
  expect(targetPercent == 60, "encoder raises target");
  save("04-home-target");

  sim::setPin(PIN_AUX_IN, HIGH);
  sim::run(loop, 200);
  save("05-home-mag");
  sim::setPin(PIN_AUX_IN, LOW);

  pressButton(PIN_BTN_BACK);
  expect(currentScreen == SCREEN_CAL, "Cal screen");
  save("06-cal");

  pressButton(PIN_BTN_BACK);
  expect(currentScreen == SCREEN_HOME, "back to Home");
  pressButton(PIN_BTN_PUSH);
  expect(currentScreen == SCREEN_JOG, "Jog screen");
  save("07-jog");
}
