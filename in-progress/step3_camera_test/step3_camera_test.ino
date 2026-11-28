/*
  STEP 3 - camera test (ESP32-S3-N16R8 with OV3660), no Wi-Fi needed

  No wiring change. Power from the laptop USB cable. Serial Monitor at 115200.
  Tools menu: Board = ESP32S3 Dev Module, PSRAM = OPI PSRAM, Flash Size = 16MB,
              Partition Scheme = Huge APP.

  Expected output:
    Camera OK. Sensor PID 0x3660
    Frame 320x240, about 3000-20000 bytes      (every 2 seconds)

  If you see "Camera init FAILED": re-seat the ribbon (lift the latch, push the ribbon in straight,
  close the latch), check PSRAM = OPI PSRAM, then upload again.
*/

#include <esp_camera.h>

// Camera pins for this board (same as the ESP32-S3-EYE layout)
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

void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("Camera test starting");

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
  c.frame_size   = FRAMESIZE_QVGA;          // 320 x 240
  c.jpeg_quality = 12;
  c.fb_count     = 1;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED, error 0x%x\n", err);
    Serial.println("Check the ribbon, the PSRAM setting (OPI PSRAM) and the camera pins.");
    while (true) delay(1000);
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("Camera OK. Sensor PID 0x%x\n", s->id.PID);
  if (s->id.PID == OV3660_PID) s->set_vflip(s, 1);
}

void loop() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Capture failed");
    delay(2000);
    return;
  }
  Serial.printf("Frame %dx%d, %u bytes\n", fb->width, fb->height, (unsigned)fb->len);
  esp_camera_fb_return(fb);
  delay(2000);
}
