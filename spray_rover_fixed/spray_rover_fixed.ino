/*
  SMART SPRAY ROVER v2 - Fixed for Team AgroMechanix Hardware (ESP32-S3-N16R8, OV3660)
  Verified Pin Map:
    Relay (Pump) : IN  -> GPIO 14 (Active-LOW)
    IR-1 (Plant) : OUT -> GPIO 21
    IR-2 (Edge)  : OUT -> GPIO 47
    Motors L298N : GPIO 1 -> IN1, 2 -> IN2, 41 -> IN3, 42 -> IN4
*/

#include <spray_rover_inferencing.h>              // CHANGE to your Edge Impulse library header name if different
#include <edge-impulse-sdk/dsp/image/image.hpp>
#include <esp_camera.h>
#include <img_converters.h>

// ======================= SETTINGS =======================
#define DRIVE_ENABLED   1      // 1 = motors enabled (keep rover lifted for first boot test!)
#define DRY_RUN         0      // 0 = pump sprays for real when disease detected (1 = dry run)
#define USE_ULTRASONIC  0      // 0 = disabled (GPIO 14 is used by your Relay!)
#define USE_EDGE_IR     1      // 1 = stop at a table edge / end of row
#define USE_PLANT_IR    1      // 1 = IR-1 sensor triggers the scan

#define CRUISE_PWM    140      // 0-255 driving speed
#define STOP_CM        20      // unused while USE_ULTRASONIC is 0
#define SETTLE_MS     400      // wait after stopping so the picture is sharp
#define FRAME_GAP_MS  300      // time between the confirmation frames
#define CONFIRM_FRAMES  2      // frames that must agree
#define CONF_DISEASE  0.80f    // confidence needed to spray
#define CONF_HEALTHY  0.75f    // confidence needed to call a plant healthy
#define SPRAY_MS      500      // pump on-time (ms)
#define COOLDOWN_MS  1500      // pause after a spray
#define PASS_MS      1200      // drive on after a scan, ignoring the plant sensor
#define STEP_MS       900      // only used when USE_PLANT_IR is 0
#define IR_ACTIVE_LOW   1      // IR modules output LOW when they see a surface

// Class names must match your Edge Impulse labels exactly.
static const char* DISEASE_LABELS[] = { "early_blight", "leaf_spot" };
static const int   N_DISEASE = sizeof(DISEASE_LABELS) / sizeof(DISEASE_LABELS[0]);
static const char* HEALTHY_LABEL = "healthy";

// ======================= VERIFIED PINS =======================
#define IN1 1
#define IN2 2
#define IN3 41
#define IN4 42
#define IR_PLANT  21           // Fixed: matches your IR-1 side plant sensor
#define IR_EDGE   47           // Fixed: matches your IR-2 downward edge sensor
#define RELAY_PIN 14           // Fixed: matches your Relay IN wire
#define RELAY_ON  LOW          // Fixed: your relay module is active-LOW
#define BUZZER    48           // Optional buzzer/LED
#define BOOT_BTN   0

// Camera pins (ESP32-S3-EYE layout)
#define CAM_XCLK  15
#define CAM_SIOD  4
#define CAM_SIOC  5
#define CAM_Y9    16
#define CAM_Y8    17
#define CAM_Y7    18
#define CAM_Y6    12
#define CAM_Y5    10
#define CAM_Y4    8
#define CAM_Y3    9
#define CAM_Y2    11
#define CAM_VSYNC 6
#define CAM_HREF  7
#define CAM_PCLK  13

// ======================= PWM / MOTORS =======================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch)       ledcAttach(pin, 5000, 8)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch)       do { ledcSetup(ch, 5000, 8); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty)  ledcWrite(ch, duty)
#endif

static void side(int pinA, int chA, int pinB, int chB, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) { PWM_WRITE(pinA, chA, speed); PWM_WRITE(pinB, chB, 0); }
  else            { PWM_WRITE(pinA, chA, 0);     PWM_WRITE(pinB, chB, -speed); }
}

static void stopMotors() {
  side(IN1, 0, IN2, 1, 0);
  side(IN3, 2, IN4, 3, 0);
}

static void driveForward(int pwm) {
#if DRIVE_ENABLED
  side(IN1, 0, IN2, 1, pwm);
  side(IN3, 2, IN4, 3, pwm);
#endif
}

// ======================= SENSORS =======================
static bool irSeesSurface(int pin) {
  bool v = digitalRead(pin);
  return IR_ACTIVE_LOW ? !v : v;
}

static void beep(int ms, int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BUZZER, HIGH); delay(ms);
    digitalWrite(BUZZER, LOW);  delay(120);
  }
}

// ======================= CAMERA + MODEL =======================
#define RAW_W 320
#define RAW_H 240
static uint8_t* frameBuf = nullptr;

static bool cameraInit() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = CAM_Y2;  c.pin_d1 = CAM_Y3;  c.pin_d2 = CAM_Y4;  c.pin_d3 = CAM_Y5;
  c.pin_d4 = CAM_Y6;  c.pin_d5 = CAM_Y7;  c.pin_d6 = CAM_Y8;  c.pin_d7 = CAM_Y9;
  c.pin_xclk = CAM_XCLK;   c.pin_pclk = CAM_PCLK;
  c.pin_vsync = CAM_VSYNC; c.pin_href = CAM_HREF;
  c.pin_sccb_sda = CAM_SIOD; c.pin_sccb_scl = CAM_SIOC;
  c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = FRAMESIZE_QVGA;
  c.jpeg_quality = 12;
  c.fb_count     = 1;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    if (s->id.PID == OV3660_PID) s->set_vflip(s, 1);
    else                         s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
  }
  return true;
}

static bool captureFrame() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  bool ok = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, frameBuf);
  esp_camera_fb_return(fb);
  if (!ok) return false;
  ei::image::processing::crop_and_interpolate_rgb888(
      frameBuf, RAW_W, RAW_H, frameBuf, EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);
  return true;
}

static int getData(size_t offset, size_t length, float* out) {
  size_t px = offset * 3;
  for (size_t i = 0; i < length; i++) {
    out[i] = (frameBuf[px + 2] << 16) + (frameBuf[px + 1] << 8) + frameBuf[px];
    px += 3;
  }
  return 0;
}

static bool classify(const char** bestLabel, float* bestConf, uint32_t* ms) {
  if (!captureFrame()) return false;
  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &getData;
  ei_impulse_result_t result = { 0 };
  uint32_t t0 = millis();
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  *ms = millis() - t0;
  if (err != EI_IMPULSE_OK) return false;
  float best = 0;
  const char* lab = "none";
  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (result.classification[i].value > best) {
      best = result.classification[i].value;
      lab = result.classification[i].label;
    }
  }
  *bestLabel = lab;
  *bestConf = best;
  return true;
}

static bool isDisease(const char* label) {
  for (int i = 0; i < N_DISEASE; i++) if (strcmp(label, DISEASE_LABELS[i]) == 0) return true;
  return false;
}

// ======================= PUMP =======================
static void spray(uint32_t ms) {
#if DRY_RUN
  Serial.println("  (dry run: pump not fired)");
#else
  digitalWrite(RELAY_PIN, RELAY_ON);
  delay(ms);
  digitalWrite(RELAY_PIN, !RELAY_ON);
#endif
}

// ======================= MAIN LOGIC =======================
static int plantNo = 0, nHealthy = 0, nSprayed = 0, nUncertain = 0;
static bool rowEnd = false;
static unsigned long ignorePlantUntil = 0, lastStepMs = 0;

static void scanPlant() {
  plantNo++;
  int diseaseVotes = 0, healthyVotes = 0;
  const char* label = "none";
  float conf = 0;
  const char* lastDisease = "";
  for (int i = 0; i < CONFIRM_FRAMES; i++) {
    uint32_t ms = 0;
    if (!classify(&label, &conf, &ms)) {
      Serial.println("  capture or inference failed");
    } else {
      Serial.printf("PLANT %d | frame %d: %s %.0f%% (%lu ms)\n", plantNo, i + 1, label, conf * 100.0f, (unsigned long)ms);
      if (isDisease(label) && conf >= CONF_DISEASE) { diseaseVotes++; lastDisease = label; }
      else if (strcmp(label, HEALTHY_LABEL) == 0 && conf >= CONF_HEALTHY) healthyVotes++;
    }
    if (i < CONFIRM_FRAMES - 1) delay(FRAME_GAP_MS);
  }

  if (diseaseVotes >= CONFIRM_FRAMES) {
    Serial.printf("PLANT %d -> %s CONFIRMED -> SPRAY\n", plantNo, lastDisease);
    spray(SPRAY_MS);
    nSprayed++;
    beep(80, 3);
    delay(COOLDOWN_MS);
  } else if (healthyVotes >= CONFIRM_FRAMES) {
    Serial.printf("PLANT %d -> healthy, no spray\n", plantNo);
    nHealthy++;
    beep(80, 1);
  } else {
    Serial.printf("PLANT %d -> uncertain, NO spray\n", plantNo);
    nUncertain++;
    beep(500, 1);
  }
}

static void endRow(const char* why) {
  stopMotors();
  Serial.printf("ROW END (%s). Plants: %d | healthy %d | sprayed %d | uncertain %d\n",
                why, plantNo, nHealthy, nSprayed, nUncertain);
  beep(80, 5);
  rowEnd = true;
}

void setup() {
  digitalWrite(RELAY_PIN, !RELAY_ON);          // Fixed: set HIGH before pinMode to prevent boot spray glitch
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(IR_PLANT, INPUT);
  pinMode(IR_EDGE, INPUT);
  pinMode(BOOT_BTN, INPUT_PULLUP);
  PWM_ATTACH(IN1, 0); PWM_ATTACH(IN2, 1);
  PWM_ATTACH(IN3, 2); PWM_ATTACH(IN4, 3);
  stopMotors();

  Serial.begin(115200);
  delay(1500);
  Serial.printf("Smart Spray Rover v2 | DRIVE %s | PUMP %s\n",
                DRIVE_ENABLED ? "ON" : "OFF (bench)", DRY_RUN ? "DRY RUN" : "LIVE");

  frameBuf = (uint8_t*)ps_malloc(RAW_W * RAW_H * 3);
  if (!frameBuf) { Serial.println("Out of memory: set PSRAM = OPI PSRAM"); while (true) delay(1000); }
  if (!cameraInit()) { Serial.println("Camera init failed: check ribbon and PSRAM setting"); while (true) delay(1000); }

  Serial.println("Ready. Starting in 5 seconds...");
  delay(5000);
  lastStepMs = millis();
}

void loop() {
  if (digitalRead(BOOT_BTN) == LOW) {          // BOOT button = pause
    stopMotors();
    Serial.println("PAUSED (BOOT pressed)");
    delay(300);
    return;
  }
  if (rowEnd) { stopMotors(); delay(500); return; }

#if USE_EDGE_IR
  if (!irSeesSurface(IR_EDGE)) { endRow("edge or end of row"); return; }
#endif

#if USE_PLANT_IR
  bool plantHere = irSeesSurface(IR_PLANT) && millis() > ignorePlantUntil;
#else
  bool plantHere = (millis() - lastStepMs) > STEP_MS;
#endif

  if (plantHere) {
    stopMotors();
    delay(SETTLE_MS);
    scanPlant();
    ignorePlantUntil = millis() + PASS_MS;
    lastStepMs = millis();
  }

  driveForward(CRUISE_PWM);
  delay(30);
}