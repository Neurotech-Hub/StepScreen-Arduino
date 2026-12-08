/*
  StepScreen ExtLedPulse

  Single-purpose gate driver for PIN_EXT_LED (A2):
    - Encoder sets activation time in milliseconds
    - Encoder push pulses EXT_LED HIGH for that duration

  Hardware (StepScreen board):
    EXT_LED → 220 Ω → N-MOSFET gate
    Gate also has 10 kΩ pulldown to GND
    HIGH turns the FET on

  Status LEDs: green/red boot dance at startup; green tracks EXT_LED
  during each pulse.

  Board: Adafruit Feather M0 Adalogger (or compatible).
*/

#include <StepScreen.h>
#include <StepScreenInterrupts.h>

#ifndef PULSE_MS_MIN
#define PULSE_MS_MIN 1
#endif
#ifndef PULSE_MS_MAX
#define PULSE_MS_MAX 10000
#endif
#ifndef PULSE_MS_DEFAULT
#define PULSE_MS_DEFAULT 10
#endif
#ifndef PULSE_MS_STEP
#define PULSE_MS_STEP 1 // ms per encoder detent
#endif

StepScreen screen;

int32_t pulseMs = PULSE_MS_DEFAULT;
bool pulseActive = false; // true only while drawing the in-pulse UI frame

void initStatusLeds() {
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
}

void playBootLedDance() {
  initStatusLeds();
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_GREEN, HIGH);
    delay(70);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_RED, HIGH);
    delay(70);
    digitalWrite(PIN_LED_RED, LOW);
    delay(50);
  }
  digitalWrite(PIN_LED_GREEN, HIGH);
  digitalWrite(PIN_LED_RED, HIGH);
  delay(100);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
}

// Drive the FET gate and mirror it on the onboard green LED.
void setExtLed(bool on) {
  digitalWrite(PIN_EXT_LED, on ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, on ? HIGH : LOW);
}

// Blocking pulse: OLED refresh was stretching "1 ms" to ~one frame
// (~30–50 ms) when OFF was deferred to the next loop().
void startPulse() {
  Serial.print(F("[EXT] HIGH "));
  Serial.print(pulseMs);
  Serial.println(F(" ms"));
  pulseActive = true;
  setExtLed(true);
  delay((uint32_t)pulseMs);
  setExtLed(false);
  pulseActive = false;
  Serial.println(F("[EXT] LOW"));
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_EXT_LED, OUTPUT);
  initStatusLeds();
  setExtLed(false);

  if (!screen.begin()) {
    Serial.println(F("ExtLedPulse: display not found"));
    while (1) {
      delay(100);
    }
  }

  // --- STEPSCREEN ENCODER ISR SETUP (copy into setup()) ---
  STEPSCREEN_ATTACH_ENCODER_ISRS();
  // --- END STEPSCREEN ENCODER ISR SETUP ---

  playBootLedDance();

  Serial.println(F("ExtLedPulse: turn encoder to set ms, push to fire A2"));
}

void loop() {
  StepScreenInput &in = screen.input();
  const uint8_t events = in.pollButtons();
  const int32_t enc = in.getEncoderDelta();

  if (enc != 0) {
    int32_t next = pulseMs + enc * (int32_t)PULSE_MS_STEP;
    if (next < PULSE_MS_MIN) {
      next = PULSE_MS_MIN;
    } else if (next > PULSE_MS_MAX) {
      next = PULSE_MS_MAX;
    }
    pulseMs = next;
  }

  if (events & STEPSCREEN_EVT_PUSH) {
    // Draw "Fire" first, then block for the timed HIGH edge.
    pulseActive = true;
    StepScreenDisplay &d = screen.display();
    d.clearDisplay();
    d.drawInfoBar("Ext LED");
    const StepScreenActionLabels fireLabels = {nullptr, "Fire", nullptr};
    d.drawActionColumn(fireLabels, false, true, false);
    d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 6);
    d.println("Activation");
    d.setTextSize(2);
    d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 22);
    d.print(pulseMs);
    d.println(" ms");
    d.setTextSize(1);
    d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 46);
    d.println("EXT_LED HIGH");
    d.display();

    startPulse();
  }

  StepScreenDisplay &d = screen.display();
  d.clearDisplay();
  d.drawInfoBar("Ext LED");
  const StepScreenActionLabels labels = {nullptr, "Go", nullptr};
  d.drawActionColumn(labels, false, in.readPush(), false);

  d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 6);
  d.println("Activation");
  d.setTextSize(2);
  d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 22);
  d.print(pulseMs);
  d.println(" ms");
  d.setTextSize(1);
  d.setCursor(STEPSCREEN_CONTENT_X, STEPSCREEN_CONTENT_Y + 46);
  d.println("push = pulse");

  d.display();
}
