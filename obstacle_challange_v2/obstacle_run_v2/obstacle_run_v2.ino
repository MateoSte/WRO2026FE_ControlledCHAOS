// =====================================================================
//  obstacle_run.ino  -  Controlled C.H.A.O.S. v2  -  WRO 2026 FE Obstacle Challenge
//
//  Tijek (START tipkalo ili 's' u Serial Monitoru, 115200):
//    1. Kalibracija ziroskopa (robot miruje u parkingu).
//    2. SMJER iz bocnih ToF-ova: blizi DESNI zid -> CCW, blizi LIJEVI -> CW.
//    3. SKEN: toranj na 3 kuta (CCW 170/215/260 st., CW 100/55/10 st.,
//       naprijed = 135). Na svakom kutu ESP32 javi kameri "snimi kut i",
//       kamera odgovori "gotovo" i tek onda se toranj okrece dalje.
//       Na kraju kamera posalje mapu 12 linija; ispis npr.
//           kamera (sirovo):  -RG-R-------
//           mapa (pravila):   -G--R-------
//    4. PLAN: iz mape traka IN ili OUT za svaku sekciju (obstacle_plan.h).
//    5. Izlazak iz parkinga (potezi iz tests/parking/parking.ino), prijelaz
//       preko staze u prvu traku, 3 kruga uz zid na LANE_WALL_MM, zaokreti
//       od 90 st. u zavojima i kod promjene trake (oko linije L1).
//    6. Stop na mjestu starta (TODO: parkiranje).
//
//  Ostale naredbe (Serial Monitor, "Newline"):
//    k             samo smjer + sken + mapa + plan (robot se ne mice)
//    m -R--G-R-G--R  rucno upisi mapu (12 znakova R/G/-/?) za testiranje voznje
//    r             voznja s rucno upisanom mapom (bez kamere)
//    x             samo izlazak iz parkinga (provjera smjera poteza)
//    q / qd        jedan zaokret 90 st. ulijevo / udesno - za mjerenje TURN_FWD_MM / TURN_SIDE_MM
//
//  Potrebno: includes/includes.ino, includes/ChaosCheck.h, obstacle_plan.h (ista mapa),
//            biblioteka "VL53L1X" by Pololu; na kameri ae3_mapa_i2c.py (kao main.py).
// =====================================================================

#include <Wire.h>
#include <stdarg.h>                   // va_list for the debug printouts
#include <WiFi.h>
#include <VL53L1X.h>
#include "../../includes/includes.ino"
#include "../../includes/ChaosCheck.h"
#include "obstacle_plan.h"

// ---------------- STAZA I ROBOT (mm) - vidi obstacle_plan.h ----------------
route::Geo G;                         // vrijednosti se postavljaju u setup() iz konstanti ispod
const float LANE_WALL_MM      = 150.0;  // traka: lice bocnog ToF-a -> zid
const float PARK_LANE_WALL_MM = 300.0;  // traka OUT u startnoj sekciji (parking je dubok 200)
const float SIDE_TO_CENTER_MM = 60.0;   //  izmjeriti: lice bocnog ToF-a -> sredina robota
const float FRONT_TO_CENTER_MM= 75.0;   //  izmjeriti: lice prednjeg ToF-a -> sredina robota
const float TURN_FWD_MM       = 210.0;  //  izmjeriti naredbom 'q' (teorija za R = 200: 200 - 53)
const float TURN_SIDE_MM      = 280.0;  //  izmjeriti naredbom 'q' (teorija za R = 200: 200 + 53)

// Polozaj sredine robota u parkingu (x od linije L0 startne sekcije u smjeru voznje,
// w od unutarnjeg zida). Parking je uz liniju L2 kad je smjer CCW, uz L0 kad je CW.
const float START_X_MM[2]  = {860.0, 140.0};   // [CCW, CW]  TODO provjeriti na stazi
const float START_W_MM     = 900.0;            // 1000 - 30 (razmak do zida) - 70 (pola sirine)
const float STOP_X_MM[2]   = {860.0, 140.0};   // nakon 3 kruga stani ovdje (TODO: parkiranje)
// Linije startne sekcije koje vrijede na POCETKU i na KRAJU (vidi obstacle_plan.h)
const int   START_FIRST_LINE[2]  = {2, 1};     // CCW: ispred robota samo L2; CW: L1 i L2
const int   FINISH_LAST_LINE[2]  = {1, 0};     // CCW: do stopa L0 i L1; CW: samo L0
const int   START_BLOCK_LINE[2]  = {-1, 0};    // CW: stup na L0 smeta prijelazu u IN odmah iza parkinga

// ---------------- TORANJ I KAMERA ----------------
const int   TOWER_FWD_DEG   = 135;             // kamera gleda naprijed (vidi napomenu o TOWER_CENTER)
const int   SCAN_ANGLES[3]  = {35, 80, 125};   // od "naprijed": CCW ulijevo (+), CW udesno (-)
const float TOWER_TOL_DEG   = 4.0;             // povratna veza: dosta blizu
const unsigned long TOWER_TIMEOUT_MS = 1500;   // ako povratna veza ne potvrdi (npr. ispod 90 st.)
const unsigned long TOWER_SETTLE_MS  = 200;    // nakon dolaska, da se toranj smiri
const unsigned long CAM_HELLO_MS     = 15000;  // koliko cekati da se kamera javi (pokretanje ~3 s)
const unsigned long CAM_VIEW_MS      = 8000;   // najdulje jedan kut (snimanje + mjerenje)

// Registri kamere (isti kao u ae3_mapa_i2c.py)
const uint8_t CR_MAGIC = 0, CR_STATUS = 2, CR_ACK = 3, CR_CMD = 16, CR_RAW = 32, CR_MAP = 48;
const uint8_t CAM_MAGIC = 0xC5;
const uint8_t CST_VIEW_DONE = 2, CST_MAP_DONE = 3, CST_ERROR = 4;
const uint8_t CCMD_SNAP = 1, CCMD_RESET = 2, CCMD_COMPOSE = 3;

// ---------------- VOZNJA ----------------
const int   DRIVE_PWM       = 150;     // uz zid (sporije nego open_challenge: preciznije okidanje zavoja)
const int   TURN_PWM        = 100;
const int   ACROSS_PWM      = 90;      // preko staze (prema prednjem zidu)
const float KP_DIST         = 0.08;    // kao open_challenge
const float KP_ANGLE        = 0.8;
const float KP_HEADING      = 1.0;
const int   WALL_MAX_MM     = 700;     // dalje = nema zida, drzi smjer
const int   WALL_REJECT_MM  = 120;     // ocitanje blize od (cilj - 120) nije zid (magenta element, stup)
const float CORNER_ARM_X_MM = 700.0;   // zavoj se smije okinuti tek od ovog x
const int   ACROSS_TOL_MM   = 15;      // preko staze: dovoljno blizu cilja
const float TURN_EARLY_DEG  = 6.0;     // kao open_challenge
const int   EMERGENCY_MM    = 150;     // zid ispred blize = HITNI STOP
const int   ENC_SIGN        = 1;       // TODO: +1 ako encCount RASTE u voznji naprijed (naredba 'q' ispisuje)
const float TOF_SPACING_R_MM = 120.0;  // TODO kao u open_challenge
const float TOF_SPACING_L_MM = 120.0;
const unsigned long STRAIGHT_TIMEOUT_MS = 10000;
const unsigned long TURN_TIMEOUT_MS     = 5000;

// ---------------- DEBUG - switch on/off here (or at run time, see loop()) ----------------
// DEBUG is the SUM of the flags you want:
//   DBG_STEP  every manoeuvre prints a START line (what it does, its target and trigger values)
//             and an END line (WHY it ended: distance reached, front ToF trigger, timeout ...).
//   DBG_LOOP  one line every DBG_PERIOD_MS from inside the control loops: pose (x, w, yaw),
//             front ToF, side ToF pair, wall accepted or not, steering command, motor command.
//   DBG_TOF   adds all five ToF sensors with their range status to every DBG_LOOP line.
//   DBG_LOG   stores the same loop data in RAM (works WITHOUT a USB cable during the run).
//             After the run send 'l': manoeuvre list + CSV table (paste into a spreadsheet).
// Examples: DBG_STEP + DBG_LOG (default, little serial traffic), DBG_STEP + DBG_LOOP (live, with cable).
const uint8_t DBG_STEP = 1, DBG_LOOP = 2, DBG_TOF = 4, DBG_LOG = 8;
uint8_t DEBUG = DBG_STEP + DBG_LOG;           // run time: "d 3" = DBG_STEP + DBG_LOOP, "d 0" = off
const unsigned long DBG_PERIOD_MS = 100;      // DBG_LOOP / DBG_LOG sample period (100 ms = 3000 samples in 5 min)
// STEP_MODE  true = before EVERY manoeuvre the robot brakes, prints its pose and the next step,
//            and waits for START or Enter. Slow, but you can look at the robot at every step.
bool STEP_MODE = false;                       // run time: "p" switches it on/off
// BEZ_MOTORA true = the drive motor never runs AND all timeouts are off. Steering, ToF, gyro,
//            odometry and all decisions work: push the robot by hand along the course and watch
//            what it decides (a turn ends when you rotate the robot to the target heading).
bool BEZ_MOTORA = false;                      // run time: "b" switches it on/off

// ---------------- PARKING EXIT (tests/parking/parking.ino) ----------------
// The parking exit is the manoeuvre the team already tested on the robot in
// tests/parking/parking.ino (it ends almost perpendicular to the parking lot).
// It runs with the SAME functions, steering() and driveMm(), and the same
// Motor / Servo objects from includes.ino ('drive', 'steer'), so the robot moves
// exactly as in that test. Only two things were added:
//   1. tick() inside their wait loops, so the gyro and the odometry keep
//      running during the manoeuvre (the plan needs the heading afterwards);
//   2. mirroring of the steering for the other driving direction.
// EXIT_TESTED_DIR = the direction in which parking.ino was tested on the mat:
//   -1 = CW (lane on the robot's right), +1 = CCW (lane on the robot's left).
// For the other direction every steering value changes sign; distances stay.
const int EXIT_TESTED_DIR = -1;               // TODO: confirm in which direction the test was done
struct ExitLeg { float steerDeg; float mm; };  // the calls from parking.ino setup(), in order
const ExitLeg EXIT_LEGS[] = {{-17, 25}, {17, -18},{-17, 22}, {17, -18},
                             {-17, 18}, {17, -18},{-17, 18}, {17, -18}, 
                             {17, -200}};



// Settings copied unchanged from tests/parking/parking.ino
const int   DRIVE_SPEED      = 100;           // drive.run(): 0..255
const int   SLOW_SPEED       = 50;            // last SLOW_ZONE_MM slower (less overshoot)
const float SLOW_ZONE_MM     = 15.0;
const int   DRIVE_SIGN       = 1;             // as in parking.ino
const unsigned long DRIVE_TIMEOUT_MS = 5000;
const int   STEER_MS_PER_DEG = 4;             // wait for the MG995 (~0.2 s / 60 deg)
const float MM_PER_DEG = WHEEL_CIRCUMFERENCE_MM / 360.0f
                       * (float)ENC_PULSES_PER_OUTPUT_REV / ENC_PULSES_PER_WHEEL_REV;

// Motor PWM: drive.begin() (classes.ino) sets 20 kHz with 10-bit resolution,
// so motor() below scales its 0..255 speed to 0..1023.
const int   MOTOR_DUTY_MAX   = 1023;

// =====================================================================
//  HARDVER (kopija iz open_challenge.ino)
// =====================================================================
struct Tof {
  VL53L1X s;
  uint8_t ch;
  int     last;    // zadnje valjano ocitanje (mm), -1 = nema cilja
  bool    fresh;   // upravo stiglo novo mjerenje
  uint8_t status;  // zadnji range_status (0 = valjano)
};
// Result of reading one side of the robot (decideDirection). Declared here, before
// the first function: the Arduino IDE inserts function prototypes above the first
// function, so a type used in a prototype must already be known there.
struct SideRead { int valid, nearCnt, farCnt, total; float avg; };

Tof tofRF = {VL53L1X(), MUX_TOF_RIGHT_FRONT, -1, false, 255};
Tof tofRR = {VL53L1X(), MUX_TOF_RIGHT_REAR,  -1, false, 255};
Tof tofLF = {VL53L1X(), MUX_TOF_LEFT_FRONT,  -1, false, 255};
Tof tofLR = {VL53L1X(), MUX_TOF_LEFT_REAR,   -1, false, 255};
Tof tofF  = {VL53L1X(), MUX_TOF_FRONT,       -1, false, 255};

float gyroBias = 0;
float yawDeg   = 0;                   // + = okret ulijevo
unsigned long lastYawUs = 0;
int imuErrors = 0;

int   lastMotorCmd = 0;                 // debug: last motor command (-255..255)
float lastSteerCmd = 0;                 // debug: last steering servo command (deg)

void motor(int speed) {               // + naprijed, - natrag
  if (BEZ_MOTORA) speed = 0;
  lastMotorCmd = speed;
  digitalWrite(STBY, HIGH);
  if (speed >= 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); }
  else            { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); speed = -speed; }
  ledcWrite(PWMA, constrain(speed, 0, 255) * MOTOR_DUTY_MAX / 255);   // 0..255 -> 10-bit duty
}
void brake()    { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); ledcWrite(PWMA, MOTOR_DUTY_MAX); }
void motorOff() { ledcWrite(PWMA, 0); digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); digitalWrite(STBY, LOW); }

// Steering through the Servo object 'steer' from includes.ino (same 500-2500 us
// mapping as before). Using one object everywhere keeps steer.angle() correct,
// which steering() from parking.ino needs for its wait time.
void steerTo(float deg) {
  lastSteerCmd = constrain(deg, (float)STEER_LEFT, (float)STEER_RIGHT);
  steer.angle(lastSteerCmd);
}

void mux(uint8_t ch) { Wire.beginTransmission(ADDR_MUX); Wire.write(1 << ch); Wire.endTransmission(); }

bool initTof(Tof &t, VL53L1X::DistanceMode mode, uint32_t budgetUs) {
  mux(t.ch);
  t.s.setTimeout(100);
  if (!t.s.init()) return false;
  t.s.setDistanceMode(mode);
  t.s.setMeasurementTimingBudget(budgetUs);
  t.s.setROISize(4, 4);
  t.s.setROICenter(199);
  t.s.startContinuous(budgetUs / 1000 + 7);
  return true;
}

int readTof(Tof &t) {                 // ne ceka
  mux(t.ch);
  t.fresh = false;
  if (t.s.dataReady()) {
    t.s.read(false);
    t.status = (uint8_t)t.s.ranging_data.range_status;
    t.last  = (t.s.ranging_data.range_status == VL53L1X::RangeValid) ? t.s.ranging_data.range_mm : -1;
    t.fresh = true;
  }
  return t.last;
}

void mpuWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(ADDR_MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
int16_t gyroZraw() {
  Wire.beginTransmission(ADDR_MPU);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)ADDR_MPU, (uint8_t)2) != 2) { imuErrors++; return (int16_t)gyroBias; }
  imuErrors = 0;
  uint8_t hi = Wire.read(), lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}
bool imuLost() { return imuErrors >= 5; }
void mpuInit() { mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08); delay(100); }

void halt(const char *why) {
  motorOff();
  Serial.print("GRESKA: "); Serial.println(why);
  while (true) delay(1000);
}

void gyroCalibrate() {
  long sum = 0;
  for (int i = 0; i < 500; i++) { sum += gyroZraw(); delay(2); }
  gyroBias = sum / 500.0;
  if (imuLost()) halt("MPU-6050 ne odgovara pri kalibraciji");
}

void updateYaw() {
  unsigned long now = micros();
  float dt = (now - lastYawUs) * 1e-6;
  lastYawUs = now;
  yawDeg += (gyroZraw() - gyroBias) / 65.5 * dt;
}

bool startPressed() {
  if (digitalRead(START_PIN) == LOW) return true;
  if (Serial.peek() == 's' || Serial.peek() == 'S') { Serial.read(); return true; }
  return false;
}

// =====================================================================
//  FILTERED ENCODER (29 Nov 2026)
//  Test 'v' showed that the Hall encoder lines pick up the 20 kHz motor PWM:
//  1 s forward counted 3768 mm (about 20 000 pulses = one per PWM period), 1 s
//  backward only 12 mm. The encoder ISR of the Motor class (classes.ino) counts
//  every spike. This sketch therefore replaces that ISR with its own:
//    - on a RISING edge of channel A it waits ENC_CONFIRM_US and reads A again;
//      a real Hall pulse is still HIGH (it lasts >100 us), a PWM spike is gone;
//    - channel B (direction) is read after the same wait, three times, majority.
//  Rejected spikes are counted (encRejected) so 'v' shows how noisy the lines are.
//  This is a safety net, not the cure: see the hardware notes in the reply / journal
//  (capacitors on the motor, external pull-ups, encoder wires away from motor wires).
// =====================================================================
const uint32_t ENC_CONFIRM_US = 3;            // spike must be gone after this time
volatile long     encFilt = 0;                // accepted pulses, signed by channel B
volatile uint32_t encRejected = 0;            // spikes ignored on channel A

void IRAM_ATTR encFilteredISR() {
  delayMicroseconds(ENC_CONFIRM_US);
  if (!digitalRead(ENC_A)) { encRejected++; return; }      // A already LOW again = spike
  int b = digitalRead(ENC_B) + digitalRead(ENC_B) + digitalRead(ENC_B);
  encFilt += (b >= 2) ? 1 : -1;
}

float encReadMm() {                           // distance from the filtered counter (sign: see ENC_SIGN)
  return encFilt * (WHEEL_CIRCUMFERENCE_MM / ENC_PULSES_PER_WHEEL_REV);
}

// =====================================================================
//  ODOMETRIJA u okviru sekcije: x = uzduz sekcije od linije L0 (u smjeru
//  voznje), w = udaljenost SREDINE robota od unutarnjeg zida.
//  Enkoder (put) + ziroskop (smjer); w se ispravlja ocitanjem zida.
// =====================================================================
int   dir    = 0;                     // +1 = CCW, -1 = CW
float course = 0;                     // smjer trenutne sekcije (st., isti okvir kao yawDeg)
float odoX = 0, odoW = 0;
float lastEncOdo = 0;                 // last encReadMm() used by tick()

void tick() {                         // zvati u svakoj petlji voznje
  updateYaw();
  float a = encReadMm();                               // filtered encoder (see above)
  float ds = ENC_SIGN * (a - lastEncOdo);
  lastEncOdo = a;
  float psi = (yawDeg - course) * DEG_TO_RAD;          // + = lijevo od smjera sekcije
  odoX += ds * cosf(psi);
  odoW -= dir * ds * sinf(psi);                        // CCW: lijevo = prema unutarnjem zidu
}

void waitTick(unsigned long ms) { unsigned long t0 = millis(); while (millis() - t0 < ms) { tick(); delay(2); } }

void stopHere() { brake(); waitTick(250); ledcWrite(PWMA, 0); }

bool fail(const char *why);           // defined after the debug module

// =====================================================================
//  DEBUG MODULE (settings at the top: DEBUG, STEP_MODE, BEZ_MOTORA)
// =====================================================================
const int DBG_MAX_PHASES = 80;                // manoeuvres remembered for 'l'
const int DBG_MAX_RECS   = 3000;              // loop samples remembered for 'l' (24 B each)
struct DbgRec {
  uint32_t t;                                 // ms since the start of the run
  int16_t  x, w, yaw10;                       // pose: mm, mm, 0.1 deg relative to the section course
  int16_t  front, sideF, sideR;               // ToF mm (-1 = no valid reading)
  int16_t  steer10, motor;                    // steering servo command (0.1 deg), motor command
  uint8_t  phase, wall;                       // manoeuvre number, 1 = wall reading accepted
};
DbgRec dbgRecs[DBG_MAX_RECS];
int    dbgRecCount = 0;
char   dbgPhases[DBG_MAX_PHASES][56];
int    dbgPhaseCount = 0;
unsigned long dbgT0 = 0, dbgLastSample = 0;
float  dbgPhaseX0 = 0;
bool   dbgEncWarned = false;

void dbgReset() {                             // call at the start of a run
  dbgRecCount = 0; dbgPhaseCount = 0; dbgT0 = millis(); dbgLastSample = 0; dbgEncWarned = false;
}

void dbgPose(const char *tag) {
  Serial.printf("%s t %5.1f s | x %5.0f w %4.0f yaw %6.1f | F %4d | volan %5.1f motor %4d\n", tag,
                (millis() - dbgT0) / 1000.0, odoX, odoW, yawDeg - course, tofF.last, lastSteerCmd, lastMotorCmd);
}

// Start of a manoeuvre: remember its name, print it (DBG_STEP), stop and wait in STEP_MODE.
void dbgBegin(const char *fmt, ...) {
  char buf[56];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
  if (dbgPhaseCount < DBG_MAX_PHASES) strcpy(dbgPhases[dbgPhaseCount++], buf);
  dbgPhaseX0 = odoX;
  if (DEBUG & DBG_STEP) { Serial.printf(">> #%d %s\n", dbgPhaseCount - 1, buf); dbgPose("   start"); }
  if (STEP_MODE) {                            // the manoeuvre starts its own motor again afterwards
    brake(); delay(200); ledcWrite(PWMA, 0); lastMotorCmd = 0;
    Serial.println("   STEP_MODE: START ili Enter = nastavi");
    while (Serial.available()) Serial.read();
    while (digitalRead(START_PIN) != LOW && !Serial.available()) waitTick(20);
    while (Serial.available()) Serial.read();
    while (digitalRead(START_PIN) == LOW) waitTick(20);   // button released
  }
}

// End of a manoeuvre: WHY it ended + pose.
void dbgEnd(const char *why) {
  if (DEBUG & DBG_STEP) { Serial.printf("<< kraj: %s\n", why); dbgPose("   kraj "); }
}

// One sample from inside a control loop (rate-limited to DBG_PERIOD_MS).
void dbgSample(int sideF, int sideR, bool wall) {
  if (!(DEBUG & (DBG_LOOP | DBG_LOG))) return;
  unsigned long now = millis();
  if (now - dbgLastSample < DBG_PERIOD_MS) return;
  dbgLastSample = now;
  float yawRel = yawDeg - course;
  if ((DEBUG & DBG_LOG) && dbgRecCount < DBG_MAX_RECS) {
    DbgRec &r = dbgRecs[dbgRecCount++];
    r.t = now - dbgT0; r.x = (int16_t)odoX; r.w = (int16_t)odoW; r.yaw10 = (int16_t)(yawRel * 10);
    r.front = tofF.last; r.sideF = sideF; r.sideR = sideR;
    r.steer10 = (int16_t)(lastSteerCmd * 10); r.motor = lastMotorCmd;
    r.phase = (uint8_t)(dbgPhaseCount > 0 ? dbgPhaseCount - 1 : 0); r.wall = wall;
  }
  if (DEBUG & DBG_LOOP) {
    Serial.printf("   #%d x %5.0f w %4.0f yaw %6.1f | F %4d | bok %4d %4d %s | volan %5.1f motor %4d",
                  dbgPhaseCount - 1, odoX, odoW, yawRel, tofF.last, sideF, sideR, wall ? "ZID " : "smjer",
                  lastSteerCmd, lastMotorCmd);
    if (DEBUG & DBG_TOF) {
      Tof *all[5] = {&tofRF, &tofRR, &tofLF, &tofLR, &tofF};
      const char *nm[5] = {"RF", "RR", "LF", "LR", "F"};
      for (int i = 0; i < 5; i++) { readTof(*all[i]); Serial.printf(" | %s %d/%u", nm[i], all[i]->last, all[i]->status); }
    }
    Serial.println();
  }
}

// Automatic check: driving FORWARD must increase x. If it falls, ENC_SIGN is wrong.
void dbgCheckEncoder(int motorDir) {
  if (dbgEncWarned || motorDir <= 0) return;
  if (odoX < dbgPhaseX0 - 80) {
    dbgEncWarned = true;
    Serial.println("!! UPOZORENJE: robot vozi NAPRIJED, a x PADA -> ENC_SIGN je krivog predznaka (naredba 'q')");
  }
}

// 'l': everything stored in RAM, as text a spreadsheet can read (separator ';').
void dbgPrintLog() {
  Serial.printf("\n=== MANEVRI (%d) ===\n", dbgPhaseCount);
  for (int i = 0; i < dbgPhaseCount; i++) Serial.printf("#%d;%s\n", i, dbgPhases[i]);
  Serial.printf("\n=== UZORCI (%d, svakih %lu ms) ===\n", dbgRecCount, DBG_PERIOD_MS);
  Serial.println("t_ms;manevar;x;w;yaw;F;bok_prednji;bok_zadnji;zid;volan;motor");
  for (int i = 0; i < dbgRecCount; i++) {
    const DbgRec &r = dbgRecs[i];
    Serial.printf("%lu;%u;%d;%d;%.1f;%d;%d;%d;%u;%.1f;%d\n", (unsigned long)r.t, r.phase, r.x, r.w, r.yaw10 / 10.0,
                  r.front, r.sideF, r.sideR, r.wall, r.steer10 / 10.0, r.motor);
  }
  Serial.println("=== KRAJ ===");
}

bool fail(const char *why) {
  brake(); delay(300); motorOff();
  steerTo(STEER_CENTER);
  Serial.print("STOP: "); Serial.println(why);
  if (DEBUG & DBG_STEP) dbgPose("   STOP ");
  if (DEBUG & DBG_LOG) Serial.println("   (naredba 'l' ispisuje zapis voznje)");
  return false;
}

// =====================================================================
//  TORANJ KAMERE (SER0046 270 st. + analogna povratna veza)
//  NAPOMENA: includes.ino definira TOWER_CENTER dvaput (135 pa 81) - vrijedi
//  zadnja (81). Ovdje se zato koristi TOWER_FWD_DEG = 135, a povratna veza se
//  racuna oko 135 st. jer je TOWER_MV_CENTER izmjeren na 135 st.
// =====================================================================
void towerWriteDeg(int deg) {
  deg = constrain(deg, 0, TOWER_MAX_DEG);
  long us = TOWER_MIN_US + (long)deg * (TOWER_MAX_US - TOWER_MIN_US) / TOWER_MAX_DEG;
  ledcWrite(TOWER_PIN, us * ((1L << SERVO_PWM_BITS) - 1) / 20000L);
}

float towerFeedbackDeg() {
  float mv = analogReadMilliVolts(FEEDBACK_PIN);
  return TOWER_FWD_DEG + (mv - TOWER_MV_CENTER) / TOWER_MV_PER_DEG;
}

// Okreni toranj i cekaj da povratna veza potvrdi kut (3 ocitanja zaredom).
// Povratna veza je izmjerena samo za 90-270 st.; ispod toga vrijedi timeout.
bool towerMoveTo(int deg) {
  towerWriteDeg(deg);
  unsigned long t0 = millis();
  int ok = 0;
  float fb = 0;
  while (millis() - t0 < TOWER_TIMEOUT_MS) {
    fb = towerFeedbackDeg();
    if (fabsf(fb - deg) <= TOWER_TOL_DEG) { if (++ok >= 3) break; } else ok = 0;
    delay(20);
  }
  bool confirmed = ok >= 3;
  delay(TOWER_SETTLE_MS);
  Serial.printf("  toranj %3d st.: povratna veza %.0f st. (%s, %lu ms)\n", deg, fb,
                confirmed ? "potvrdjeno" : (deg < 90 ? "izvan kalibracije, timeout" : "NIJE potvrdjeno"), millis() - t0);
  return true;                        // bez potvrde se ipak nastavlja (kamera javlja sto vidi)
}

// =====================================================================
//  KAMERA (OpenMV AE3, I2C 0x12 na kanalu MUX_CAMERA) - protokol u ae3_mapa_i2c.py
// =====================================================================
uint8_t camSeq = 0;

bool camWrite(uint8_t reg, const uint8_t *data, uint8_t n) {
  mux(MUX_CAMERA);
  Wire.beginTransmission(ADDR_AE3);
  Wire.write(reg);
  Wire.write(data, n);
  return Wire.endTransmission() == 0;
}

bool camRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  mux(MUX_CAMERA);
  Wire.beginTransmission(ADDR_AE3);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // ponovljeni start, kao kod MPU-a
  if (Wire.requestFrom((uint8_t)ADDR_AE3, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool camHello() {                     // ceka da skripta na kameri radi; preuzima zadnji ACK
  unsigned long t0 = millis();
  uint8_t b[4];
  while (millis() - t0 < CAM_HELLO_MS) {
    if (camRead(CR_MAGIC, b, 4) && b[0] == CAM_MAGIC) {
      camSeq = b[CR_ACK];
      Serial.printf("Kamera spremna (protokol v%d, %lu ms)\n", b[1], millis() - t0);
      return true;
    }
    delay(100);
  }
  return false;
}

// Posalje naredbu (smjer, kut i naredba u ISTOJ poruci, SEQ zadnji) i ceka ACK.
// Vraca STATUS kamere ili -1 kod timeouta.
int camCommand(uint8_t kut, uint8_t cmd, unsigned long timeoutMs) {
  camSeq = (camSeq % 255) + 1;        // 1..255, nikad 0
  uint8_t d[4] = {(uint8_t)(dir > 0 ? 'C' : 'W'), kut, cmd, camSeq};
  if (!camWrite(CR_CMD, d, 4)) { Serial.println("  kamera: pisanje nije uspjelo"); return -1; }
  unsigned long t0 = millis();
  uint8_t b[4];
  while (millis() - t0 < timeoutMs) {
    delay(20);
    if (camRead(CR_MAGIC, b, 4) && b[0] == CAM_MAGIC && b[CR_ACK] == camSeq) return b[CR_STATUS];
  }
  return -1;
}

// Cijeli sken: 3 kuta, pa mapa. map/raw = 12 znakova + '\0'.
bool scanCourse(char *outMap, char *raw) {
  Serial.println("\n--- SKEN STAZE ---");
  if (!camHello()) return fail("kamera se ne javlja (main.py na kameri? kabel na kanalu 5?)");
  camCommand(0, CCMD_RESET, 3000);    // the camera re-locks white balance here (~1.2 s)
  int status = -1;
  for (int k = 0; k < 3; k++) {
    int deg = TOWER_FWD_DEG + dir * SCAN_ANGLES[k];   // CCW 170/215/260, CW 100/55/10
    towerMoveTo(deg);
    unsigned long t0 = millis();
    status = camCommand(k, CCMD_SNAP, CAM_VIEW_MS);
    Serial.printf("  kut %d (%d st.): kamera status %d za %lu ms\n", k, deg, status, millis() - t0);
    if (status < 0)          { towerWriteDeg(TOWER_FWD_DEG); return fail("kamera nije odgovorila na kut"); }
    if (status == CST_ERROR) { towerWriteDeg(TOWER_FWD_DEG); return fail("kamera javlja gresku (vidi Serial Terminal u OpenMV IDE)"); }
  }
  towerWriteDeg(TOWER_FWD_DEG);       // natrag naprijed dok se cita mapa
  if (status != CST_MAP_DONE) status = camCommand(0, CCMD_COMPOSE, 2000);
  if (status != CST_MAP_DONE) return fail("kamera nije slozila mapu");
  uint8_t r[route::LINES], m[route::LINES];
  if (!camRead(CR_RAW, r, route::LINES) || !camRead(CR_MAP, m, route::LINES)) return fail("citanje mape nije uspjelo");
  for (int i = 0; i < route::LINES; i++) { raw[i] = (char)r[i]; outMap[i] = (char)m[i]; }
  raw[route::LINES] = outMap[route::LINES] = 0;
  return true;
}

// =====================================================================
//  ISPIS MAPE I PLANA
// =====================================================================
void printGrouped(const char *m) {
  for (int s = 0; s < 4; s++) Serial.printf("%c%c%c ", m[3 * s], m[3 * s + 1], m[3 * s + 2]);
}

void printMapAndPlan(const char *raw, const char *m, const route::Plan &p) {
  Serial.printf("\n=== MAPA PREPREKA  %s  (linija 0 = prva linija startne sekcije u smjeru voznje) ===\n",
                dir > 0 ? "CCW" : "CW");
  Serial.println("linija:           012345678901");
  if (raw) Serial.printf("kamera (sirovo):  %s\n", raw);
  Serial.printf("mapa (pravila):   %s\n", m);
  Serial.print  ("po sekcijama:     "); printGrouped(m); Serial.println();
  for (int s = 0; s < 4; s++)
    if (!route::tripletOk(m, s))   // allowed: "X--", "-X-", "--X", "X-Y" (rules, Figure 8c)
      Serial.printf("UPOZORENJE S%d: '%c%c%c' nije \"X--\", \"-X-\", \"--X\" ni \"X-Y\"\n", s, m[3 * s], m[3 * s + 1], m[3 * s + 2]);
  if (p.unknown) Serial.printf("UPOZORENJE: %d linija s '?' - za njih robot ne zna boju (zadrzava traku)\n", p.unknown);
  char buf[320];
  route::toText(p, buf, sizeof buf);
  Serial.printf("PLAN: %s\n", buf);
  Serial.println("      (> start, | kraj, * traka preuzeta iz sljedece sekcije, ! start prvo OUT)");
}

// =====================================================================
//  SMJER: blizi desni zid -> CCW, blizi lijevi -> CW
// =====================================================================
// U parkingu je bok robota ~3 cm od vanjskog zida - to je ispod najmanjeg
// dometa VL53L1X (~4 cm), pa senzor tada NE javlja RangeValid nego
// "MinRangeClipped" / "MinRangeFail". Takvo ocitanje znaci BLIZU (0 mm),
// a ne "nema cilja" - inace bi robot zakljucio da je zid daleko i krivo odabrao smjer.
// Direction from the side ToF sensors, robot in the parking lot.
// Two problems seen on the robot (29 Nov 2026):
//   - the side against the outer wall is only ~3 cm from it, below the VL53L1X minimum
//     range: it returns a MIX of small readings and invalid statuses;
//   - with the narrow 4x4 view used for wall-following, the side facing the track
//     often gets no signal at all from the far black wall (status 2), although
//     tof_view.ino (full 16x16 view) reads it fine.
// So for this one decision the four side sensors are switched to the full 16x16 view,
// and the decision looks for the WALL side: the side with readings under 150 mm (or
// "min range" statuses). The track side shows readings of several hundred mm.
void setSideRoi(uint8_t size) {
  Tof *side[4] = {&tofRF, &tofRR, &tofLF, &tofLR};
  for (int i = 0; i < 4; i++) {
    mux(side[i]->ch);
    side[i]->s.stopContinuous();
    side[i]->s.setROISize(size, size);
    side[i]->s.setROICenter(199);
    side[i]->s.startContinuous(40);
  }
  delay(120);                                            // first measurements with the new view
}

SideRead readSide(Tof &a, Tof &b) {
  SideRead r = {0, 0, 0, 0, 0};
  long sum = 0;
  int minMm = 9999;
  unsigned long t0 = millis();
  while (r.total < 20 && millis() - t0 < 1500) {
    Tof *t2[2] = {&a, &b};
    for (int i = 0; i < 2; i++) {
      readTof(*t2[i]);
      if (!t2[i]->fresh) continue;
      r.total++;
      int mm = t2[i]->last;
      if (mm > 0) {
        r.valid++; sum += mm; if (mm < minMm) minMm = mm;
        if (mm < 150) r.nearCnt++;
        if (mm >= 250) r.farCnt++;
      } else if (t2[i]->status == VL53L1X::RangeValidMinRangeClipped || t2[i]->status == VL53L1X::MinRangeFail) {
        r.nearCnt++;
      }
    }
    delay(5);
  }
  r.avg = r.valid ? sum / (float)r.valid : -1;
  Serial.printf("  ToF %d/%d: %d mjerenja | blizu (<150 mm) %d | daleko (>=250 mm) %d | valjanih %d, prosjek %.0f, min %d | status %u %u\n",
                a.ch, b.ch, r.total, r.nearCnt, r.farCnt, r.valid, r.avg, r.valid ? minMm : -1, a.status, b.status);
  return r;
}

int decideDirection() {
  setSideRoi(16);                                        // full view for this decision
  SideRead L = readSide(tofLF, tofLR);
  SideRead R = readSide(tofRF, tofRR);
  setSideRoi(4);                                         // back to the narrow view for wall-following
  int d;
  const char *why;
  if (L.nearCnt != R.nearCnt && max(L.nearCnt, R.nearCnt) >= 3) {
    d = (R.nearCnt > L.nearCnt) ? +1 : -1;
    why = "zid je na strani s ocitanjima ispod 150 mm";
  } else if (L.farCnt != R.farCnt && max(L.farCnt, R.farCnt) >= 3) {
    d = (L.farCnt > R.farCnt) ? +1 : -1;                 // far readings = track side; wall is the other side
    why = "staza je na strani s dalekim ocitanjima";
  } else if (L.valid && R.valid) {
    d = (R.avg < L.avg) ? +1 : -1;
    why = "NESIGURNO: usporedjeni prosjeci";
  } else {
    d = (R.valid < L.valid) ? +1 : -1;
    why = "NESIGURNO: malo valjanih ocitanja";
  }
  Serial.printf("Smjer: %s (%s)\n", d > 0 ? "CCW (zid desno)" : "CW (zid lijevo)", why);
  return d;
}

// =====================================================================
//  OSNOVNI POKRETI
// =====================================================================

// Pravac s ToF-om naprijed: uz zid trake 'lane' (ili samo smjer ako zida nema).
// Staje kad je odoX >= stopX (ako stopX > -1e8) ili kad je prednji ToF <= frontStop
// (ako frontStop > 0, i to tek od odoX >= armX).
bool followLane(int section, int8_t lane, float stopX, float frontStop, float armX) {
  int side = (lane == route::IN) ? -dir : dir;          // +1 desni zid, -1 lijevi (kao open_challenge)
  float target = (lane == route::OUT && section == 0) ? PARK_LANE_WALL_MM : LANE_WALL_MM;
  Tof &fr = (side > 0) ? tofRF : tofLF;
  Tof &re = (side > 0) ? tofRR : tofLR;
  float spacing = (side > 0) ? TOF_SPACING_R_MM : TOF_SPACING_L_MM;
  int nearCnt = 0;
  unsigned long t0 = millis();
  dbgBegin("S%d %s uz %s zid na %.0f mm | do %s", section, route::laneName(lane), side > 0 ? "DESNI" : "LIJEVI", target,
           stopX > -1e8 ? "x" : "F");
  if (DEBUG & DBG_STEP) {
    if (stopX > -1e8) Serial.printf("   cilj: x >= %.0f\n", stopX);
    if (frontStop > 0) Serial.printf("   cilj: F <= %.0f mm, tek od x >= %.0f\n", frontStop, armX);
  }
  const char *why = "?";
  motor(DRIVE_PWM);
  while (true) {
    tick();
    if (imuLost()) return fail("MPU-6050 ne odgovara");
    if (!BEZ_MOTORA && millis() - t0 > STRAIGHT_TIMEOUT_MS) return fail("timeout na pravcu");
    int f = readTof(tofF);
    if (tofF.fresh && f > 0 && f < EMERGENCY_MM) return fail("HITNO: zid ispred blize od 15 cm");
    dbgCheckEncoder(1);
    if (stopX > -1e8 && odoX >= stopX) { why = "x dosegnut"; break; }
    if (frontStop > 0 && odoX >= armX && tofF.fresh) {
      if (f > 0 && f <= frontStop) nearCnt++; else nearCnt = 0;
      if (nearCnt >= 2) { why = "prednji ToF dosegnuo okidac zavoja"; break; }   // 2 mjerenja zaredom
    }
    int dF = readTof(fr), dR = readTof(re);
    bool wall = dF > 0 && dR > 0 && dF < WALL_MAX_MM && dR < WALL_MAX_MM &&
                min(dF, dR) > target - WALL_REJECT_MM;
    float corr, dist = -1;
    if (wall) {
      float ang = atan2f((float)(dF - dR), spacing) * RAD_TO_DEG;   // + = nos bjezi od zida
      dist = (dF + dR) / 2.0 * cosf(ang * DEG_TO_RAD);
      corr = side * (KP_DIST * (dist - target) + KP_ANGLE * ang);
      float wMeas = dist + SIDE_TO_CENTER_MM;
      if (lane == route::OUT) wMeas = G.corridor - wMeas;
      odoW += 0.2f * (wMeas - odoW);                    // zid ispravlja odometriju
    } else {
      corr = KP_HEADING * (yawDeg - course);            // drzi smjer sekcije
    }
    steerTo(STEER_CENTER + corr);
    dbgSample(dF, dR, wall);
    delay(1);
  }
  dbgEnd(why);
  return true;
}

// Zaokret na punom zakretu do apsolutnog smjera 'target' (yaw, st.), naprijed.
bool turnToHeading(float target) {
  int d = (target > yawDeg) ? 1 : -1;
  dbgBegin("zaokret %s do %.0f st. (sada %.0f)", d > 0 ? "ULIJEVO" : "UDESNO", target, yawDeg);
  steerTo(d > 0 ? STEER_LEFT : STEER_RIGHT);
  waitTick(200);
  unsigned long t0 = millis();
  motor(TURN_PWM);
  while (d * (target - yawDeg) > TURN_EARLY_DEG) {
    if (!BEZ_MOTORA && millis() - t0 > TURN_TIMEOUT_MS) return fail("timeout u zaokretu");
    tick();
    if (imuLost()) return fail("MPU-6050 ne odgovara");
    readTof(tofF);
    dbgSample(-1, -1, false);
    delay(2);
  }
  steerTo(STEER_CENTER);
  dbgEnd("smjer dosegnut");
  return true;
}

// Ravno u smjeru 'heading' (naprijed ili natrag) dok prednji ToF ne pokaze frontTarget.
bool driveAcross(float heading, float frontTarget) {
  int f = -1;
  unsigned long t0 = millis();
  while (millis() - t0 < 300) { int x = readTof(tofF); if (tofF.fresh) f = x; tick(); delay(5); }
  int dirn = (f < 0 || f > frontTarget) ? 1 : -1;       // nema cilja = daleko = naprijed
  dbgBegin("preko staze: F %d -> %.0f mm %s, smjer %.0f", f, frontTarget, dirn > 0 ? "naprijed" : "NATRAG", heading);
  if (f > 0 && fabsf(f - frontTarget) <= ACROSS_TOL_MM) { dbgEnd("vec na cilju"); return true; }
  int ok = 0;
  t0 = millis();
  motor(dirn * ACROSS_PWM);
  while (true) {
    tick();
    if (imuLost()) return fail("MPU-6050 ne odgovara");
    if (!BEZ_MOTORA && millis() - t0 > STRAIGHT_TIMEOUT_MS) return fail("timeout preko staze");
    f = readTof(tofF);
    if (tofF.fresh) {
      // emergency stop only when driving FORWARD; reversing moves away from the front wall
      if (dirn > 0 && f > 0 && f < EMERGENCY_MM) return fail("HITNO: zid ispred blize od 15 cm");
      bool done = (dirn > 0) ? (f > 0 && f <= frontTarget) : (f < 0 || f >= frontTarget);
      if (done) { if (++ok >= 2) break; } else ok = 0;
    }
    steerTo(STEER_CENTER + dirn * KP_HEADING * (yawDeg - heading));   // unatrag: obrnuti predznak
    dbgSample(-1, -1, false);
    delay(1);
  }
  stopHere();
  dbgEnd("prednji ToF dosegnuo cilj");
  return true;
}

// ---------------------------------------------------------------------
//  steering() and driveMm() from tests/parking/parking.ino.
//  Unchanged except: delay() -> waitTick() / tick() (gyro + odometry keep
//  running) and BEZ_MOTORA (dry run without the drive motor).
// ---------------------------------------------------------------------
float steering(float deg) {           // wheels: 0 = straight, - = left, + = right (servo degrees)
  float target = constrain(STEER_CENTER + deg, (float)STEER_LEFT, (float)STEER_RIGHT);
  float change = fabsf(target - steer.angle());
  steer.angle(target);
  lastSteerCmd = target;
  waitTick(50 + (int)(change * STEER_MS_PER_DEG));
  return target - STEER_CENTER;
}

float driveMm(float mm) {             // drives 'mm' with the current wheel angle; returns mm driven
  if (mm == 0) return 0;
  int dirn = (mm > 0) ? 1 : -1;
  float target = fabsf(mm);
  float start = encReadMm();
  unsigned long t0 = millis();
  while (true) {
    float done = fabsf(encReadMm() - start);
    if (done >= target) break;
    if (!BEZ_MOTORA && millis() - t0 > DRIVE_TIMEOUT_MS) { Serial.println("driveMm: TIMEOUT"); break; }
    int speed = (target - done > SLOW_ZONE_MM) ? DRIVE_SPEED : SLOW_SPEED;
    lastMotorCmd = BEZ_MOTORA ? 0 : DRIVE_SIGN * dirn * speed;
    drive.run(lastMotorCmd);
    tick();
    readTof(tofF);
    dbgSample(-1, -1, false);
    delay(1);
  }
  drive.brake();
  waitTick(150);
  drive.stop();
  return fabsf(encReadMm() - start);
}

// =====================================================================
//  MANEVRI
// =====================================================================
bool exitParking() {
  int mirror = (dir == EXIT_TESTED_DIR) ? 1 : -1;      // other direction: mirrored steering
  dbgBegin("izlaz iz parkinga (%s)", mirror > 0 ? "kao u testu" : "zrcaljeno");
  digitalWrite(STBY, HIGH);           // drive.run() does not touch STBY; motorOff() may have cleared it
  for (const ExitLeg &l : EXIT_LEGS) {
    float wheels = steering(mirror * l.steerDeg);
    float done = driveMm(l.mm);
    Serial.printf("  kotaci %+4.0f st., %+5.0f mm -> prijedjeno %4.0f mm, smjer %5.1f st.\n",
                  wheels, l.mm, done, yawDeg - course);
  }
  steering(0);
  Serial.printf("  nakon izlaska: x %.0f w %.0f, smjer %.0f st. (ocekivano %d)\n", odoX, odoW, yawDeg - course, dir * 90);
  dbgEnd("svi potezi izvedeni");
  return true;
}

// Promjena trake usred sekcije: 90 st. prema novoj traci, preko staze, 90 st. natrag.
bool switchLane(int section, int8_t from, int8_t to) {
  float h1 = course + ((to == route::IN) ? dir : -dir) * 90.0f;   // prema unutarnjem zidu = lijevo u CCW
  dbgBegin("S%d PROMJENA TRAKE %s -> %s", section, route::laneName(from), route::laneName(to));
  if (!turnToHeading(h1)) return false;
  if (!driveAcross(h1, route::acrossFront(G, section, to))) return false;
  return turnToHeading(course);
}

// =====================================================================
//  CIJELI ZADATAK
// =====================================================================
char manualMap[route::LINES + 1] = "";

void printPose(const char *what) { Serial.printf("  %s: x %.0f w %.0f yaw %.1f\n", what, odoX, odoW, yawDeg - course); }

void runObstacle(bool useScan, bool doDrive) {
  Serial.println("\nNe diraj robota - kalibracija ziroskopa...");
  delay(500);
  gyroCalibrate();
  yawDeg = 0; lastYawUs = micros();
  course = 0;

  dir = decideDirection();
  int di = (dir > 0) ? 0 : 1;

  char obsMap[route::LINES + 1], raw[route::LINES + 1];
  if (useScan) {
    if (!scanCourse(obsMap, raw)) return;
  } else {
    if (strlen(manualMap) != route::LINES) { Serial.println("Nema rucne mape: 'm' + 12 znakova"); return; }
    strcpy(obsMap, manualMap);
  }
  route::Plan plan;
  route::build(plan, obsMap, dir, START_FIRST_LINE[di], FINISH_LAST_LINE[di], START_BLOCK_LINE[di]);
  printMapAndPlan(useScan ? raw : nullptr, obsMap, plan);
  if (!doDrive) { Serial.println("(samo sken - bez voznje)"); return; }

  // ---- debug: what the robot will use (compare with the ToF readings in the log) ----
  dbgReset();
  if (DEBUG & DBG_STEP) {
    Serial.printf("GEOMETRIJA: smjer %s | ENC_SIGN %d | TURN_FWD %.0f TURN_SIDE %.0f | traka IN w %.0f, OUT w %.0f (S0 %.0f)\n",
                  dir > 0 ? "CCW" : "CW", ENC_SIGN, G.turnFwd, G.turnSide, route::laneW(G, 1, route::IN),
                  route::laneW(G, 1, route::OUT), route::laneW(G, 0, route::OUT));
    Serial.printf("  start: F do unutarnjeg zida %.0f (prva traka %s) | zavoj u IN kod F %.0f, u OUT kod F %.0f | promjena trake od x %.0f\n",
                  route::startFront(G, plan.v[0].entry), route::laneName(plan.v[0].entry), route::cornerFront(G, 1, route::IN),
                  route::cornerFront(G, 1, route::OUT), route::switchStartX(G));
    Serial.printf("  DEBUG %d | STEP_MODE %d | BEZ_MOTORA %d\n", DEBUG, STEP_MODE, BEZ_MOTORA);
  }

  // ---- start ----
  odoX = START_X_MM[di]; odoW = START_W_MM;
  lastEncOdo = encReadMm();
  yawDeg = 0; lastYawUs = micros();   // smjer u parkingu = smjer voznje
  unsigned long t0 = millis();

  if (!exitParking()) return;
  // The exit must leave the robot facing the inner wall (about +-90 deg). If it does not,
  // driving on would only push the robot into a wall: stop and say why.
  float exitErr = (yawDeg - course) - dir * 90.0f;
  if (fabsf(exitErr) > 35.0f) {
    Serial.printf("Izlaz iz parkinga: smjer %.0f st., ocekivano %d st. (razlika %.0f)\n", yawDeg - course, dir * 90, exitErr);
    fail("robot nije izasao iz parkinga - provjeri EXIT_TESTED_DIR i smjer (CW/CCW)");
    return;
  }
  int8_t lane = plan.v[0].entry;
  float hIn = course + dir * 90.0f;   // lice prema unutarnjem zidu
  if (!driveAcross(hIn, route::startFront(G, lane))) return;
  if (!turnToHeading(course)) return;
  printPose("start u traci");

  // ---- 3 kruga ----
  for (int i = 0; i < route::VISITS; i++) {
    const route::Visit &v = plan.v[i];
    Serial.printf("[%2d] S%d %s%s%s  x %.0f w %.0f\n", i, v.section, route::laneName(v.entry),
                  v.midSwitch ? " -> " : "", v.midSwitch ? route::laneName(v.exit) : "", odoX, odoW);
    if (v.midSwitch) {
      float xs = route::switchStartX(G);
      if (odoX < xs) { if (!followLane(v.section, lane, xs, -1, 0)) return; }
      else Serial.printf("  (promjena trake kasni: x %.0f > %.0f)\n", odoX, xs);
      if (!switchLane(v.section, lane, v.exit)) return;
      lane = v.exit;
    }
    if (i == route::VISITS - 1) {
      if (!followLane(v.section, lane, STOP_X_MM[di], -1, 0)) return;
      fail("3 kruga gotova (TODO: parkiranje)");
      break;
    }
    const route::Visit &n = plan.v[i + 1];
    float fStop = route::cornerFront(G, n.section, n.entry);
    if (!followLane(v.section, lane, -1e9, fStop, CORNER_ARM_X_MM)) return;
    if (!turnToHeading(course + dir * 90.0f)) return;
    // novi okvir: stari unutarnji zid postaje linija L0, stari prednji zid novi vanjski
    float nx = -odoW, nw = odoX - 2.0f * G.lineStep;
    course += dir * 90.0f;
    odoX = nx; odoW = nw;
    lane = n.entry;
  }
  Serial.printf("Vrijeme: %.1f s\n", (millis() - t0) / 1000.0);
}

// 'v': drive-motor check, the robot stands on the mat.
// 1 s with drive.run() (the call driveMm() uses, as in parking.ino), then 1 s
// with motor() (the call the rest of this sketch uses). Prints the distance
// the encoder measured for each, so we see whether the motor turns and
// whether the encoder counts.
void motorCheck() {
  lastYawUs = micros();
  digitalWrite(STBY, HIGH);
  Serial.println("1/2: drive.run(+100) - kako vozi driveMm() u izlazu iz parkinga. GLEDAJ: naprijed ili natrag?");
  waitTick(1500);
  float a0 = encReadMm(); uint32_t r0 = encRejected;
  drive.run(DRIVE_SPEED);
  waitTick(1000);
  drive.brake(); waitTick(300); drive.stop();
  float a1 = encReadMm(); uint32_t r1 = encRejected;
  Serial.printf("     enkoder: %+.0f mm | odbaceno smetnji: %lu\n", a1 - a0, (unsigned long)(r1 - r0));
  Serial.println("2/2: motor(+100) - kako vozi ostatak programa (followLane, zaokreti). GLEDAJ: naprijed ili natrag?");
  waitTick(1500);
  motor(DRIVE_SPEED);
  waitTick(1000);
  brake(); waitTick(300); motorOff();
  float a2 = encReadMm(); uint32_t r2 = encRejected;
  Serial.printf("     enkoder: %+.0f mm | odbaceno smetnji: %lu\n", a2 - a1, (unsigned long)(r2 - r1));
  // drive.run(+) and motor(+) put OPPOSITE levels on AIN1/AIN2 (classes.ino: direction
  // COUNTERCLOCKWISE), so they turn the motor in opposite directions. A good encoder
  // gives two distances of similar size with OPPOSITE signs.
  float d1 = a1 - a0, d2 = a2 - a1;
  if (fabsf(d1) < 5 || fabsf(d2) < 5) Serial.println("     -> u jednom koraku (skoro) nista - motor ili kanal A");
  else if ((d1 > 0) == (d2 > 0)) Serial.println("     -> ISTI predznak: enkoder ne razlikuje smjer (kanal B, IO14)");
  else if (fabsf(d1) > 2.0f * fabsf(d2) || fabsf(d2) > 2.0f * fabsf(d1)) Serial.println("     -> suprotni predznaci, ali vrlo razlicite duljine - jos ima smetnji");
  else Serial.println("     -> u redu: suprotni predznaci, slicne duljine");
  Serial.println("     (ENC_SIGN: korak 2 = motor(+) = NAPRIJED; ako je njegov predznak +, ENC_SIGN = +1, inace -1)");
}

// 'e': encoder by hand. The motor stays OFF (no PWM = no noise). Turn the wheel
// slowly by hand for 10 s. Every 0.5 s: accepted pulses, rejected spikes and the
// current levels of channel A and B. A working encoder: the count changes and A/B
// change between 0 and 1. Nothing changes = no signal reaches IO13 / IO14.
void encoderHandTest() {
  motorOff();
  Serial.println("Motor ISKLJUCEN. 10 s polako okreci kotac rukom (pa na drugu stranu)...");
  long c0 = encFilt; uint32_t r0 = encRejected;
  int changesA = 0, changesB = 0, lastA = digitalRead(ENC_A), lastB = digitalRead(ENC_B);
  unsigned long t0 = millis(), lastPrint = 0;
  while (millis() - t0 < 10000) {
    int a = digitalRead(ENC_A), b = digitalRead(ENC_B);
    if (a != lastA) { changesA++; lastA = a; }
    if (b != lastB) { changesB++; lastB = b; }
    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      Serial.printf("  impulsi %+6ld (%+6.0f mm) | odbaceno %5lu | A=%d B=%d | promjena A %d, B %d\n",
                    encFilt - c0, (encFilt - c0) * (WHEEL_CIRCUMFERENCE_MM / ENC_PULSES_PER_WHEEL_REV),
                    (unsigned long)(encRejected - r0), a, b, changesA, changesB);
    }
  }
  if (changesA == 0 && changesB == 0) Serial.println("  -> A i B se NISU MIJENJALI: enkoder nema signal (napajanje, kabel, magnet na osovini motora)");
  else if (changesA == 0) Serial.println("  -> kanal A se ne mijenja (IO13)");
  else if (changesB == 0) Serial.println("  -> kanal B se ne mijenja (IO14)");
  else Serial.println("  -> oba kanala se mijenjaju: enkoder daje signal");
}

// 'q' / 'qd': one 90 deg turn from standstill, left ('q') or right ('qd'),
// with the same turnToHeading() the run uses. Used to measure TURN_FWD_MM
// (how far the robot centre moves in the OLD driving direction) and
// TURN_SIDE_MM (how far it moves sideways, towards the turn).
// The robot first drives forward for 150 ms to check the encoder sign, then
// waits until you have marked its centre: press START or send Enter.
void turnTest(int side) {             // side: +1 = left, -1 = right
  gyroCalibrate();
  yawDeg = 0; lastYawUs = micros(); course = 0; dir = side;
  float a0 = encReadMm();
  lastEncOdo = a0;
  motor(TURN_PWM); waitTick(150);
  bool grows = encReadMm() > a0;
  Serial.printf("Enkoder u voznji naprijed: %s (ENC_SIGN = %s)\n", grows ? "RASTE" : "PADA", grows ? "+1" : "-1");
  stopHere();
  Serial.println("Oznaci sredinu robota na podu, pa pritisni START ili posalji Enter.");
  while (Serial.available()) Serial.read();
  while (digitalRead(START_PIN) != LOW && !Serial.available()) waitTick(20);
  while (Serial.available()) Serial.read();
  waitTick(500);                      // hand away from the robot
  odoX = 0; odoW = 500;               // start the odometry here (w: any value, only the change counts)
  turnToHeading(side * 90.0f);
  stopHere();
  Serial.printf("Zaokret %s: smjer %.1f st. | odometrija: naprijed %.0f mm, bocno %.0f mm\n",
                side > 0 ? "ULIJEVO" : "UDESNO", yawDeg, odoX, fabsf(500 - odoW));
  Serial.println("IZMJERI rucno: TURN_FWD_MM = pomak sredine u starom smjeru, TURN_SIDE_MM = bocni pomak.");
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== obstacle_run ===");
  WiFi.mode(WIFI_OFF);                // pravilo 11: bez bezicne komunikacije (Bluetooth se nigdje ne pokrece)

  G.laneWall = LANE_WALL_MM; G.parkLaneWall = PARK_LANE_WALL_MM;
  G.sideToCenter = SIDE_TO_CENTER_MM; G.frontToCenter = FRONT_TO_CENTER_MM;
  G.turnFwd = TURN_FWD_MM; G.turnSide = TURN_SIDE_MM;

  // Motor and steering servo through the classes from includes.ino, exactly as
  // in tests/parking/parking.ino: drive.begin() sets the motor pins, 20 kHz /
  // 10-bit PWM and the encoder interrupt (with pull-ups); steer.begin() sets
  // 50 Hz / 14-bit PWM for the MG995.
  drive.begin();
  // replace the encoder ISR of the Motor class by the filtered one (pins keep their pull-ups)
  detachInterrupt(digitalPinToInterrupt(ENC_A));
  attachInterrupt(digitalPinToInterrupt(ENC_A), encFilteredISR, RISING);
  motorOff();
  steer.begin();
  steerTo(STEER_CENTER);
  ledcAttach(TOWER_PIN, SERVO_PWM_FREQ, SERVO_PWM_BITS);
  analogSetPinAttenuation(FEEDBACK_PIN, ADC_11db);
  towerWriteDeg(TOWER_FWD_DEG);

  pinMode(START_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ);
  if (chaosI2CCheck(false) > 0) halt("provjera I2C nije prosla - NE VOZITI");   // kamera se moze javiti kasnije
  mpuInit();
  if (!initTof(tofRF, VL53L1X::Short, 33000)) halt("desni prednji ToF (kanal 0)");
  if (!initTof(tofRR, VL53L1X::Short, 33000)) halt("desni zadnji ToF (kanal 1)");
  if (!initTof(tofLF, VL53L1X::Short, 33000)) halt("lijevi prednji ToF (kanal 2)");
  if (!initTof(tofF,  VL53L1X::Long,  50000)) halt("prednji ToF (kanal 3)");
  if (!initTof(tofLR, VL53L1X::Short, 33000)) halt("lijevi zadnji ToF (kanal 4)");

  if (BEZ_MOTORA) Serial.println("*** BEZ_MOTORA = true: pogon nece voziti ***");
  Serial.printf("DEBUG %d (1 STEP, 2 LOOP, 4 TOF, 8 LOG) | STEP_MODE %d | BEZ_MOTORA %d\n", DEBUG, STEP_MODE, BEZ_MOTORA);
  Serial.println("Debug naredbe: l zapis voznje | d <n> zastavice | p korak-po-korak | b bez motora");
  Serial.println("Spreman. START ili 's' | k sken | m <mapa> | r voznja s rucnom mapom | x izlaz | q zaokret");
}

void loop() {
  if (startPressed()) { runObstacle(true, true); return; }
  if (!Serial.available()) { delay(10); return; }
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = tolower(cmd[0]);
  if (c == 'k') runObstacle(true, false);
  else if (c == 'r') runObstacle(false, true);
  else if (c == 'm') {
    String m = cmd.substring(1);
    m.replace(" ", "");
    m.toUpperCase();
    if (m.length() == route::LINES) { strcpy(manualMap, m.c_str()); Serial.printf("Rucna mapa: %s\n", manualMap); }
    else Serial.println("Mapa mora imati 12 znakova R/G/-/? (razmaci dopusteni)");
  } else if (c == 'x') {
    gyroCalibrate(); yawDeg = 0; lastYawUs = micros(); course = 0;
    dir = decideDirection();
    odoX = START_X_MM[dir > 0 ? 0 : 1]; odoW = START_W_MM; lastEncOdo = encReadMm();
    exitParking();
  } else if (c == 'q') turnTest((cmd.length() > 1 && tolower(cmd[1]) == 'd') ? -1 : 1);
  else if (c == 'v') motorCheck();
  else if (c == 'e') encoderHandTest();
  else if (c == 'l') dbgPrintLog();
  else if (c == 'd') { DEBUG = (uint8_t)atoi(cmd.c_str() + 1); Serial.printf("DEBUG = %d (1 STEP, 2 LOOP, 4 TOF, 8 LOG)\n", DEBUG); }
  else if (c == 'p') { STEP_MODE = !STEP_MODE; Serial.printf("STEP_MODE = %s\n", STEP_MODE ? "UKLJUCEN" : "iskljucen"); }
  else if (c == 'b') { BEZ_MOTORA = !BEZ_MOTORA; Serial.printf("BEZ_MOTORA = %s\n", BEZ_MOTORA ? "UKLJUCEN (guraj robota rukom)" : "iskljucen"); }
  else Serial.println("? START/s | k | m <mapa> | r | x | q/qd | v | l | d <n> | p | b");
  while (Serial.available()) Serial.read();
}
