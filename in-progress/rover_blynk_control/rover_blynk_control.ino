/*
  ROVER BLYNK - drive the rover from the Blynk app (ESP32-S3 + L298N + 2 ultrasonic sensors)
  No relay, no pump, no camera needed.

  BLYNK SETUP (Blynk IoT, blynk.cloud):
    1. Console -> Templates -> New Template. Hardware: ESP32, Connection: WiFi.
    2. Datastreams (type Virtual Pin, Integer):
         V0 Forward  (0 to 1)      V1 Backward (0 to 1)
         V2 Left     (0 to 1)      V3 Right    (0 to 1)
         V4 Speed    (80 to 255, default 150)
         V5 ObstacleStop (0 to 1, default 1)
         V6 Distance (0 to 400)
    3. Web dashboard of the template: Buttons on V0-V3 with mode PUSH (value 1 while pressed, 0 on release),
       Slider on V4, Switch on V5, Label or Gauge on V6.
    4. Devices -> New Device from the template. Copy the Template ID, Template Name and Auth Token below.
    5. Install the library "Blynk" (by Volodymyr Shymanskyy) in the Library Manager.
    6. Turn on your phone hotspot (2.4 GHz). Put its name and password below.
    The Blynk phone app then shows the same dashboard.

  WIRING: same as rover_auto_avoid.ino (motors on GPIO 1, 2, 41, 42; ultrasonic TRIG 14, ECHO_L 38, ECHO_R 39).
  POWER: power the ESP32 from a USB power bank while driving. Keep the ESP32 GND joined to the L298N GND.

  Safety: the rover stops if the Wi-Fi/Blynk connection is lost. Forward is blocked when something is closer
  than STOP_CM (turn this off with the V5 switch).
*/

// ---- fill these in ----
#define BLYNK_TEMPLATE_ID   "PASTE_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "PASTE_TEMPLATE_NAME"
#define BLYNK_AUTH_TOKEN    "PASTE_AUTH_TOKEN"
const char* WIFI_SSID = "YOUR_HOTSPOT_NAME";
const char* WIFI_PASS = "YOUR_HOTSPOT_PASSWORD";
// -----------------------

#define BLYNK_PRINT Serial
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

#define STOP_CM 25

#define IN1 1
#define IN2 2
#define IN3 41
#define IN4 42
#define TRIG    14
#define ECHO_L  38
#define ECHO_R  39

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

void drive(int left, int right) {
  side(IN1, 0, IN2, 1, left);
  side(IN3, 2, IN4, 3, right);
}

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

// ---- state set by the app ----
bool fwd = false, back = false, left = false, right = false;
int  spd = 150;
bool obstacleStop = true;

BLYNK_WRITE(V0) { fwd   = param.asInt(); }
BLYNK_WRITE(V1) { back  = param.asInt(); }
BLYNK_WRITE(V2) { left  = param.asInt(); }
BLYNK_WRITE(V3) { right = param.asInt(); }
BLYNK_WRITE(V4) { spd   = constrain(param.asInt(), 80, 255); }
BLYNK_WRITE(V5) { obstacleStop = param.asInt(); }
BLYNK_CONNECTED() { Blynk.syncVirtual(V4, V5); }

unsigned long lastSend = 0;

void setup() {
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO_L, INPUT);
  pinMode(ECHO_R, INPUT);
  PWM_ATTACH(IN1, 0); PWM_ATTACH(IN2, 1);
  PWM_ATTACH(IN3, 2); PWM_ATTACH(IN4, 3);
  drive(0, 0);
  Serial.begin(115200);
  delay(1000);
  Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);
}

void loop() {
  Blynk.run();

  if (!Blynk.connected()) {          // failsafe: no connection = no movement
    drive(0, 0);
    return;
  }

  float dl, dr;
  readDistances(dl, dr);
  float nearest = min(dl, dr);

  int base = fwd ? spd : (back ? -spd : 0);
  if (base > 0 && obstacleStop && nearest < STOP_CM) base = 0;    // do not drive into things
  int steer = left ? -1 : (right ? 1 : 0);

  int l, r;
  if (base == 0) {                   // no forward/backward pressed: spin on the spot
    l =  steer * spd;
    r = -steer * spd;
  } else {                           // steer while moving
    l = base + steer * (spd / 3);
    r = base - steer * (spd / 3);
  }
  drive(l, r);

  if (millis() - lastSend > 500) {   // show the distance in the app
    lastSend = millis();
    Blynk.virtualWrite(V6, (int)min(nearest, 400.0f));
  }
}
