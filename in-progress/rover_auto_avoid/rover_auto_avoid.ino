/*
  ROVER AUTO - drives by itself and avoids obstacles (ESP32-S3 + L298N + 2 ultrasonic + 2 IR)
  No relay, no pump, no camera needed.

  WIRING
    Motors (as already tested): GPIO 1 -> IN1, GPIO 2 -> IN2, GPIO 41 -> IN3, GPIO 42 -> IN4, GND -> L298N GND
    ENA and ENB stay bridged (always enabled). Speed comes from PWM on the IN pins.
    Sensors: same wiring as step4_sensor_test.ino (TRIG 14, ECHO_L 38, ECHO_R 39, IR_L 40, IR_R 21)

  POWER: for ground driving, unplug the laptop cable and power the ESP32 from a USB power bank.
  Keep the ESP32 GND joined to the L298N GND.

  FIRST RUN: keep DRIVE_ENABLED 0 (prints decisions, wheels stay still) and check the behaviour
  by moving your hand in front of the sensors. Then set it to 1, wheels in the air, then floor.

  EMERGENCY STOP: press the BOOT button (pauses the rover), or disconnect the battery.

  Behaviour: clear -> cruise; getting close -> slow down; blocked -> stop, reverse, turn toward the side
  with more space; blocked 3 times in a row -> reverse more and turn around.
*/

// ---------- settings you can tune ----------
#define DRIVE_ENABLED 0       // 0 = only print, 1 = really drive
#define CRUISE_PWM   150      // 0-255 normal speed (TT motors usually need above ~100 to move)
#define SLOW_PWM     115      // speed when an obstacle is getting close
#define BACK_PWM     140      // reverse speed
#define TURN_PWM     170      // turning speed (spin on the spot)
#define SLOW_CM       45      // start slowing down below this distance
#define STOP_CM       25      // stop and avoid below this distance
#define BACK_MS      500      // reverse time
#define TURN_MS      450      // spin time (about 90 degrees on a smooth floor, tune it)
#define IR_ACTIVE_LOW  1

// ---------- pins ----------
#define IN1 1
#define IN2 2
#define IN3 41
#define IN4 42
#define TRIG    14
#define ECHO_L  38
#define ECHO_R  39
#define IR_L    40
#define IR_R    21
#define BOOT_BTN 0

// ---------- PWM helpers (work on ESP32 core 2.x and 3.x) ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch)       ledcAttach(pin, 5000, 8)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch)       do { ledcSetup(ch, 5000, 8); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(ch, duty)
#endif

void side(int pinA, int chA, int pinB, int chB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) { PWM_WRITE(pinA, chA, speed); PWM_WRITE(pinB, chB, 0); }
  else            { PWM_WRITE(pinA, chA, 0);     PWM_WRITE(pinB, chB, -speed); }
}

// left and right speed from -255 (full back) to +255 (full forward)
void drive(int left, int right) {
#if DRIVE_ENABLED
  side(IN1, 0, IN2, 1, left);
  side(IN3, 2, IN4, 3, right);
#endif
}

void stopMotors() {
  side(IN1, 0, IN2, 1, 0);
  side(IN3, 2, IN4, 3, 0);
}

// ---------- sensors ----------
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

bool irHit(int pin) {
  bool v = digitalRead(pin);
  return IR_ACTIVE_LOW ? !v : v;
}

// ---------- behaviour ----------
int blockedCount = 0;     // how many avoidances in a row
int clearLoops = 0;       // how long the path has been clear

void spin(bool toLeft, int ms) {
  Serial.println(toLeft ? "  turning LEFT" : "  turning RIGHT");
  if (toLeft) drive(-TURN_PWM, TURN_PWM);
  else        drive(TURN_PWM, -TURN_PWM);
  delay(ms);
  stopMotors();
  delay(150);
}

void avoid(float dl, float dr, bool irL, bool irR) {
  blockedCount++;
  clearLoops = 0;
  Serial.printf("OBSTACLE (L %.0f cm, R %.0f cm, IR L %d, IR R %d) - avoid #%d\n", dl, dr, irL, irR, blockedCount);

  stopMotors();
  delay(150);

  drive(-BACK_PWM, -BACK_PWM);                      // reverse a bit
  delay(blockedCount >= 3 ? BACK_MS * 2 : BACK_MS);
  stopMotors();
  delay(200);

  readDistances(dl, dr);                            // look again after reversing
  bool goLeft = (dl >= dr);                         // more space on the left?
  if (irL && !irR) goLeft = false;                  // IR sees something on the left -> go right
  if (irR && !irL) goLeft = true;                   // IR sees something on the right -> go left

  if (blockedCount >= 3) {                          // stuck: turn around
    Serial.println("  stuck - turning around");
    spin(goLeft, TURN_MS * 2);
    blockedCount = 0;
  } else {
    spin(goLeft, TURN_MS);
  }
}

void setup() {
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO_L, INPUT);
  pinMode(ECHO_R, INPUT);
  pinMode(IR_L, INPUT);
  pinMode(IR_R, INPUT);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  PWM_ATTACH(IN1, 0); PWM_ATTACH(IN2, 1);
  PWM_ATTACH(IN3, 2); PWM_ATTACH(IN4, 3);
  stopMotors();
  Serial.begin(115200);
  Serial.println(DRIVE_ENABLED ? "AUTO mode - DRIVING ENABLED" : "AUTO mode - DRY RUN (wheels will not move)");
  Serial.println("Starting in 5 seconds...");
  delay(5000);
}

void loop() {
  if (digitalRead(BOOT_BTN) == LOW) {               // BOOT button = pause
    stopMotors();
    Serial.println("PAUSED (BOOT pressed)");
    delay(300);
    return;
  }

  float dl, dr;
  readDistances(dl, dr);
  bool irL = irHit(IR_L), irR = irHit(IR_R);
  float nearest = min(dl, dr);

  if (nearest < STOP_CM || irL || irR) {
    avoid(dl, dr, irL, irR);
  } else if (nearest < SLOW_CM) {
    Serial.printf("slowing  L %.0f R %.0f\n", dl, dr);
    drive(SLOW_PWM, SLOW_PWM);
  } else {
    Serial.printf("cruising L %.0f R %.0f\n", dl, dr);
    drive(CRUISE_PWM, CRUISE_PWM);
    if (++clearLoops > 25) { blockedCount = 0; clearLoops = 0; }   // path clear for a while
  }
  delay(40);
}
