/*
  STEP 5 - FINAL sensor test (ESP32-S3). Motors, relay and camera are not used here.
  Power from the laptop USB. Serial Monitor at 115200.

  FINAL PIN MAP (the same one used by spray_rover_v2.ino)
    Ultrasonic LEFT : VCC -> 5V   GND -> GND   TRIG -> GPIO 14   ECHO -> divider -> GPIO 38
    Ultrasonic RIGHT: VCC -> 5V   GND -> GND   TRIG -> GPIO 14   ECHO -> divider -> GPIO 39
      ECHO divider (one per sensor): ECHO -> 1 kOhm -> GPIO pin, and GPIO pin -> 2 kOhm -> GND
    IR PLANT sensor (side-facing, at leaf height):  VCC -> 3V3  GND -> GND  OUT -> GPIO 40
    IR EDGE sensor  (front, tilted down at the floor): VCC -> 3V3  GND -> GND  OUT -> GPIO 47

  Expected:
    - hand in front of an ultrasonic sensor -> its distance drops
    - leaf / paper about 10 cm in front of the PLANT sensor -> "PLANT"
    - EDGE sensor over the table -> "surface"; lift it over the table edge -> "EDGE"
  Adjust the small blue potentiometer on each IR module until it behaves like this.
  Remove any SD card from the board (GPIO 38, 39, 40 are its pins).
*/

#define TRIG      14
#define ECHO_L    38
#define ECHO_R    39
#define IR_PLANT  40
#define IR_EDGE   47
#define IR_ACTIVE_LOW 1      // most IR modules output LOW when they see a surface

void readDistances(float &dl, float &dr) {
  digitalWrite(TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t0 = micros(), riseL = 0, fallL = 0, riseR = 0, fallR = 0;
  while (micros() - t0 < 26000UL) {
    unsigned long now = micros();
    bool l = digitalRead(ECHO_L), r = digitalRead(ECHO_R);
    if (l && !riseL) riseL = now;
    if (!l && riseL && !fallL) fallL = now;
    if (r && !riseR) riseR = now;
    if (!r && riseR && !fallR) fallR = now;
    if (fallL && fallR) break;
  }
  dl = (riseL && fallL) ? (fallL - riseL) / 58.0f : 999.0f;
  dr = (riseR && fallR) ? (fallR - riseR) / 58.0f : 999.0f;
}

bool irSeesSurface(int pin) {
  bool v = digitalRead(pin);
  return IR_ACTIVE_LOW ? !v : v;
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO_L, INPUT);
  pinMode(ECHO_R, INPUT);
  pinMode(IR_PLANT, INPUT);
  pinMode(IR_EDGE, INPUT);
  delay(2000);
  Serial.println("Final sensor test starting");
}

void loop() {
  float dl, dr;
  readDistances(dl, dr);
  Serial.printf("Dist L %5.0f cm  R %5.0f cm | Plant sensor: %-5s | Edge sensor: %s\n",
                dl, dr,
                irSeesSurface(IR_PLANT) ? "PLANT" : "none",
                irSeesSurface(IR_EDGE)  ? "surface" : "EDGE");
  delay(250);
}
