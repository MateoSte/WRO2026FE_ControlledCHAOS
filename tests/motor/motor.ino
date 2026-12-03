// =====================================================================
//  motor.ino  -  Controlled C.H.A.O.S. v2
//  Bench test for the N20 drive motor, the TB6612 driver and the encoder
//  (rebuild procedure, step 7). Drives the pins directly, without the
//  Motor class, so it tests only the wiring and the hardware.
//
//  Serial Monitor 115200, line ending "Newline". Commands:
//    w            watch: motor OFF, push the robot by hand (or turn it),
//                 prints pulses, mm and A/B activity; any key stops
//    f [pct] [s]  forward  (default 40 % for 2 s, max 60 %, max 15 s)
//    b [pct] [s]  backward (same defaults)
//    t            full test: f 40 2, pause, b 40 2, then a verdict
//    z            zero all counters
//    h            help
//  Any key during a run stops the motor at once.
//
//  Wheels must be OFF THE GROUND for f, b and t.
//  Measure 3V3 during every run: it must stay at about 3.3-3.4 V.
// =====================================================================
#include "../../includes/includes.ino"

// ---- settings for this test ----
const int   TEST_MAX_PCT   = 60;      // never drive harder than this on the bench
const int   TEST_MAX_S     = 15;      // longest single run
const float VM_ESTIMATE_V  = 11.0f;   // battery voltage used only for the expected-pulse estimate
const float N20_RPM_AT_12V = 200.0f;  // no-load output speed from the motor's datasheet
const uint32_t CONFIRM_US  = 3;       // same spike filter as obstacle_run_v2

// ---- encoder counters (written in ISRs) ----
volatile long     mtPulses   = 0;     // filtered, signed (direction from B)
volatile uint32_t mtRawEdges = 0;     // every rising edge on A, also noise
volatile uint32_t mtRejected = 0;     // edges the filter threw away
volatile uint32_t mtBEdges   = 0;     // any change on B (proves B is alive)

// Rising edge on A: wait a few microseconds and confirm A is still high.
// A short PWM spike is gone by then and is counted as rejected.
void IRAM_ATTR mtIsrA() {
  mtRawEdges++;
  delayMicroseconds(CONFIRM_US);
  if (!digitalRead(PIN_ENC_A)) { mtRejected++; return; }
  int b = digitalRead(PIN_ENC_B) + digitalRead(PIN_ENC_B) + digitalRead(PIN_ENC_B);
  mtPulses += (b >= 2) ? 1 : -1;      // majority vote on B
}

void IRAM_ATTR mtIsrB() { mtBEdges++; }

// ---- motor, directly on the pins (IO4 = AIN1, IO5 = AIN2, IO7 = PWMA, IO10 = STBY) ----
void mtMotor(int pct) {               // -100 .. 100, 0 = stop (coast)
  pct = constrain(pct, -TEST_MAX_PCT, TEST_MAX_PCT);
  digitalWrite(PIN_AIN1, pct > 0);
  digitalWrite(PIN_AIN2, pct < 0);
  ledcWrite(PIN_PWMA, abs(pct) * 1023 / 100);
  digitalWrite(PIN_STBY, pct != 0);   // driver enabled only while driving
}

void mtZero() {
  noInterrupts();
  mtPulses = 0; mtRawEdges = 0; mtRejected = 0; mtBEdges = 0;
  interrupts();
}

float mtMm(long pulses) {
  return pulses * (WHEEL_CIRCUMFERENCE_MM / ENC_PULSES_PER_WHEEL_REV);
}

// Rough no-load estimate of filtered pulses per second at a given duty.
// Real values are lower (friction, differential), so the check is loose.
float mtExpectedPerS(int pct) {
  float rps = N20_RPM_AT_12V / 60.0f * (abs(pct) / 100.0f) * (VM_ESTIMATE_V / 12.0f);
  return rps * ENC_PULSES_PER_OUTPUT_REV;
}

bool mtKeyPressed() {
  if (!Serial.available()) return false;
  while (Serial.available()) Serial.read();
  return true;
}

// ---- one run: returns the filtered pulse count ----
long mtRun(int pct, int seconds) {
  seconds = constrain(seconds, 1, TEST_MAX_S);
  pct = constrain(pct, -TEST_MAX_PCT, TEST_MAX_PCT);
  mtZero();
  Serial.printf("\n>> motor %+d %% for %d s (any key = STOP). Measure 3V3 now.\n", pct, seconds);

  unsigned long t0 = millis(), lastPrint = 0;
  bool stopped = false;
  mtMotor(pct);
  while (millis() - t0 < (unsigned long)seconds * 1000UL) {
    if (mtKeyPressed()) { stopped = true; break; }
    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      Serial.printf("   t=%4.1f s  pulses %7ld  raw %7lu  rejected %6lu\n",
                    (millis() - t0) / 1000.0f, mtPulses, (unsigned long)mtRawEdges, (unsigned long)mtRejected);
    }
    delay(5);
  }
  mtMotor(0);
  float secs = (millis() - t0) / 1000.0f;
  delay(300);                          // let the wheel coast down, still counting

  long p = mtPulses;
  uint32_t raw = mtRawEdges, rej = mtRejected, bE = mtBEdges;
  float perS = abs(p) / secs;
  float expS = mtExpectedPerS(pct);

  Serial.printf("<< %s after %.1f s\n", stopped ? "STOPPED by key" : "done", secs);
  Serial.printf("   pulses %ld (%.0f mm), %.0f /s   expected about %.0f /s (no load, VM %.1f V)\n",
                p, mtMm(p), perS, expS, VM_ESTIMATE_V);
  Serial.printf("   raw edges on A %lu, rejected %lu (%.1f %%), changes on B %lu\n",
                (unsigned long)raw, (unsigned long)rej, raw ? 100.0f * rej / raw : 0.0f, (unsigned long)bE);

  // ---- verdict ----
  if (raw == 0)
    Serial.println("   FAIL: no edges on A at all. Wheel turning? If yes: encoder VCC, GND, A wire (IO13).\n"
                   "         If the wheel does NOT turn: measure AO1-AO2 and M1-M2 resistance (motor).");
  else if (perS < 0.05f * expS)
    Serial.println("   FAIL: almost no pulses. Did the wheel turn? If not: AO1-AO2 voltage, M1-M2 resistance.");
  else if (perS > 1.5f * expS)
    Serial.println("   WARN: far more pulses than possible -> PWM noise on A. Check the 100 nF capacitor\n"
                   "         on the motor terminals and keep encoder wires away from motor wires.");
  else if (raw > 0 && rej > raw / 20)
    Serial.println("   WARN: more than 5 % of edges rejected -> noise, the filter is hiding it.");
  else if (bE == 0)
    Serial.println("   FAIL: B never changes -> direction cannot be read. Check B wire (IO14).");
  else
    Serial.println("   OK");
  return p;
}

// ---- watch mode: motor off, push the robot by hand ----
void mtWatch() {
  mtMotor(0);
  mtZero();
  Serial.println("\n>> WATCH: motor off. Push the robot straight along a tape measure"
                 " (both rear wheels on the floor). Any key = end.");
  while (!mtKeyPressed()) {
    Serial.printf("   pulses %7ld  = %7.1f mm   A=%d B=%d   B changes %lu  rejected %lu\n",
                  mtPulses, mtMm(mtPulses), digitalRead(PIN_ENC_A), digitalRead(PIN_ENC_B),
                  (unsigned long)mtBEdges, (unsigned long)mtRejected);
    delay(250);
  }
  long p = mtPulses;
  Serial.printf("<< end: %ld pulses = %.1f mm with ENC_PULSES_PER_WHEEL_REV = %d\n",
                p, mtMm(p), (int)ENC_PULSES_PER_WHEEL_REV);
  Serial.println("   If you pushed exactly 500 mm: ENC_PULSES_PER_WHEEL_REV = |pulses| x 196.0 / 500");
}

// ---- full test ----
void mtFullTest() {
  long fwd = mtRun(40, 2);
  delay(1000);
  long bwd = mtRun(-40, 2);
  Serial.println("\n== TEST RESULT ==");
  Serial.printf("   +40 %% -> %ld pulses,  -40 %% -> %ld pulses\n", fwd, bwd);
  if (fwd == 0 || bwd == 0) {
    Serial.println("   FAIL: one direction gave no pulses (see the messages above).");
  } else if ((fwd > 0) == (bwd > 0)) {
    Serial.println("   FAIL: both directions have the SAME sign -> B is not read correctly (IO14, B wire).");
  } else {
    float ratio = (float)abs(fwd) / abs(bwd);
    Serial.printf("   signs opposite: OK.  |fwd| / |bwd| = %.2f %s\n", ratio,
                  (ratio > 0.8f && ratio < 1.25f) ? "(OK)" : "(WARN: directions differ a lot)");
    Serial.printf("   At +40 %% the count was %s.\n", fwd > 0 ? "POSITIVE" : "NEGATIVE");
    Serial.println("   Note which way the wheels turned at +40 % (forward or backward) and tell the mentor.");
  }
}

void mtHelp() {
  Serial.println("\nCommands: w = watch (push by hand) | f [pct] [s] | b [pct] [s] | t = full test | z = zero | h = help");
  Serial.println("Wheels OFF THE GROUND for f, b, t. Any key stops the motor.");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);        // driver off until a command
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  ledcAttach(PIN_PWMA, MOTOR_PWM_FREQ, 10);   // 20 kHz, 10 bits (0..1023)
  mtMotor(0);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), mtIsrA, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), mtIsrB, CHANGE);

  Serial.println("\n=== motor.ino: N20 + TB6612 + encoder ===");
  Serial.printf("Pins: AIN1=IO%d AIN2=IO%d PWMA=IO%d STBY=IO%d  ENC A=IO%d B=IO%d\n",
                PIN_AIN1, PIN_AIN2, PIN_PWMA, PIN_STBY, PIN_ENC_A, PIN_ENC_B);
  Serial.printf("Encoder at rest: A=%d B=%d\n", digitalRead(PIN_ENC_A), digitalRead(PIN_ENC_B));
  mtHelp();
}

void loop() {
  if (!Serial.available()) { delay(10); return; }
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char c = tolower(line.charAt(0));
  int pct = 40, secs = 2;
  if (line.length() > 1) {             // optional numbers: "f 50 5"
    int a = 0, b = 0;
    int n = sscanf(line.c_str() + 1, "%d %d", &a, &b);
    if (n >= 1) pct = abs(a);
    if (n >= 2) secs = b;
  }

  switch (c) {
    case 'w': mtWatch(); break;
    case 'f': mtRun(+pct, secs); break;
    case 'b': mtRun(-pct, secs); break;
    case 't': mtFullTest(); break;
    case 'z': mtZero(); Serial.println("counters zeroed"); break;
    default:  mtHelp(); break;
  }
}