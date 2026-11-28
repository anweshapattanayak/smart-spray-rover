/*
  PLAN B - colour-based lesion detector (NO trained model, NO Edge Impulse)
  This is simple image processing, NOT machine learning. Use it only as a fallback and describe it honestly.

  It looks at the centre of the camera picture, counts green leaf pixels and brown/yellow lesion pixels,
  and prints the lesion fraction.   Verdict: NO LEAF / HEALTHY / DISEASED.

  No wiring change. Power from the laptop USB. Serial Monitor at 115200.
  Tools menu: ESP32S3 Dev Module, PSRAM = OPI PSRAM, Flash 16MB, Partition = Huge APP.

  CALIBRATE: hold a healthy printed leaf at the working distance and note the lesion value;
  then a diseased printed leaf and note the value. Put LESION_THRESHOLD between the two.
*/

#include <esp_camera.h>
#include <img_converters.h>

#define LESION_THRESHOLD 0.05f   // lesion fraction above this = DISEASED (tune it)
#define MIN_LEAF_FRACTION 0.15f  // less leaf than this in the centre = NO LEAF

// Camera pins for this board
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

#define W 320
#define H 240
static uint8_t* rgb = nullptr;      // fmt2rgb888 gives B,G,R byte order

bool cameraInit() {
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
  if (s && s->id.PID == OV3660_PID) s->set_vflip(s, 1);
  return true;
}

bool grab() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  bool ok = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgb);
  esp_camera_fb_return(fb);
  return ok;
}

// Looks at the centre 160 x 120 pixels. leaf = green or lesion pixels.
void analyse(float &leafFraction, float &lesionFraction) {
  long total = 0, green = 0, lesion = 0;
  for (int y = 60; y < 180; y += 2) {
    for (int x = 80; x < 240; x += 2) {
      int i = (y * W + x) * 3;
      float b = rgb[i], g = rgb[i + 1], r = rgb[i + 2];
      float mx = max(r, max(g, b)), mn = min(r, min(g, b)), d = mx - mn;
      float v = mx / 255.0f, s = (mx > 0) ? d / mx : 0;
      float h = 0;
      if (d > 0) {
        if (mx == r)      h = 60.0f * fmodf((g - b) / d, 6.0f);
        else if (mx == g) h = 60.0f * (((b - r) / d) + 2.0f);
        else              h = 60.0f * (((r - g) / d) + 4.0f);
        if (h < 0) h += 360.0f;
      }
      total++;
      if (s > 0.20f && v > 0.15f && h >= 65 && h <= 170) green++;                 // green leaf
      else if (s > 0.30f && v > 0.20f && h >= 10 && h <= 55) lesion++;            // brown / yellow / orange
    }
  }
  long leaf = green + lesion;
  leafFraction   = total ? (float)leaf / total : 0;
  lesionFraction = leaf ? (float)lesion / leaf : 0;
}

void setup() {
  Serial.begin(115200);
  delay(3000);
  rgb = (uint8_t*)ps_malloc(W * H * 3);
  if (!rgb || !cameraInit()) {
    Serial.println("Camera or memory init FAILED (check ribbon and PSRAM = OPI PSRAM)");
    while (true) delay(1000);
  }
  Serial.println("Colour detector ready");
}

void loop() {
  if (!grab()) { Serial.println("Capture failed"); delay(1000); return; }
  float leaf, lesion;
  analyse(leaf, lesion);
  const char* verdict = (leaf < MIN_LEAF_FRACTION) ? "NO LEAF" : (lesion > LESION_THRESHOLD ? "DISEASED" : "HEALTHY");
  Serial.printf("leaf %.0f%% | lesion %.1f%% of leaf | %s\n", leaf * 100, lesion * 100, verdict);
  delay(500);
}
