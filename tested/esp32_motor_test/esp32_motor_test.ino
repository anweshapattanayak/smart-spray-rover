/*
  Smart Spray Rover - simplest ESP32-S3 motor test (L298N + 4 motors only)

  WIRING:
    ESP32 GPIO 1  -> L298N IN1
    ESP32 GPIO 2  -> L298N IN2
    ESP32 GPIO 41 -> L298N IN3
    ESP32 GPIO 42 -> L298N IN4
    ESP32 GND     -> L298N GND   (required)
    Leave the jumper caps ON the ENA and ENB pins. No wires on ENA/ENB.
    Battery + -> L298N 12V, battery - -> L298N GND.
    Power the ESP32 from the laptop USB cable.

  Wheels OFF the ground. Open the Serial Monitor at 115200.
  Left motors = OUT1/OUT2, right motors = OUT3/OUT4.
  The sequence repeats forever. Pull the battery wire to stop.
*/

#define IN1 1
#define IN2 2
#define IN3 41
#define IN4 42

const int RUN_MS   = 1000;   // how long each move lasts
const int PAUSE_MS = 1500;   // pause between moves

void stopAll() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// a,b = left motors (IN1,IN2)   c,d = right motors (IN3,IN4)
void move(const char* name, int a, int b, int c, int d) {
  Serial.println(name);
  digitalWrite(IN1, a); digitalWrite(IN2, b);
  digitalWrite(IN3, c); digitalWrite(IN4, d);
  delay(RUN_MS);
  stopAll();
  delay(PAUSE_MS);
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAll();
  Serial.begin(115200);
  delay(5000);                       // 5 seconds to get your hands away
  Serial.println("Motor test starting");
}

void loop() {
  move("1. LEFT side only, forward",  HIGH, LOW,  LOW,  LOW);
  move("2. RIGHT side only, forward", LOW,  LOW,  HIGH, LOW);
  move("3. BOTH sides forward",       HIGH, LOW,  HIGH, LOW);
  move("4. BOTH sides backward",      LOW,  HIGH, LOW,  HIGH);
  move("5. Spin left",                LOW,  HIGH, HIGH, LOW);
  move("6. Spin right",               HIGH, LOW,  LOW,  HIGH);
  Serial.println("--- repeat ---");
}
