// =====================================================================
//  pin_check.ino  -  Controlled C.H.A.O.S. v2
//  Bench check of the four TB6612 control wires (connection guide, step 5.3).
//  Sets AIN1, AIN2, PWMA and STBY permanently HIGH (3.3 V) so each wire can
//  be measured with a multimeter, on the board pin and on the driver pin.
//
//  Pins come from includes.ino, so this sketch always matches the wiring.
//  The printout shows the pin numbers: if it still says AIN2 = IO5 or
//  STBY = IO10, includes.ino was not updated (2 Dec 2026: AIN2 IO10, STBY IO47).
//
//  Motor DISCONNECTED: AIN1 and AIN2 both HIGH is "brake" on the TB6612.
// =====================================================================
#include "../../includes/includes.ino"

void setup() {
  Serial.begin(115200);
  delay(500);
  const int pins[] = {PIN_AIN1, PIN_AIN2, PIN_PWMA, PIN_STBY};
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
  Serial.printf("HIGH (3.3 V): AIN1 = IO%d, AIN2 = IO%d, PWMA = IO%d, STBY = IO%d\n",
                PIN_AIN1, PIN_AIN2, PIN_PWMA, PIN_STBY);
  Serial.println("Measure each pin on the board and on the driver: about 3.3 V.");
}

void loop() {}
