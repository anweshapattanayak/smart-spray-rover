# Smart Spray Rover

A 4-wheel rover that scans plant leaves with an ESP32-S3 camera, classifies them with a small on-device
model (Edge Impulse), and sprays a short burst of water or pesticide only on leaves it is confident are diseased.
Built for a hackathon by Team AGROMECHANIX.

**Status: work in progress.** Hardware is partly assembled. Most code is written but not yet run on the rover.

## Hardware

- ESP32-S3-N16R8 board with OV3660 camera
- 4WD chassis with 4 TT motors and an L298N motor driver
- 3 x 18650 cells, 5 V relay module, 12 V diaphragm pump
- 2 x HC-SR04 ultrasonic sensors, 2 x IR obstacle sensors

## Pin map (ESP32-S3)

| Function | GPIO |
|---|---|
| Motor direction (L298N IN1-IN4) | 1, 2, 41, 42 |
| Ultrasonic TRIG (shared) / ECHO left / ECHO right | 14 / 38 / 39 |
| IR plant sensor / IR edge sensor | 40 / 47 |
| Pump relay | 21 |
| Buzzer (optional) | 48 |

## Code status

| Folder | What it does | Status |
|---|---|---|
| `tested/esp32_motor_test` | Runs the six wheel moves through the L298N | **Verified on the rover** |
| `in-progress/step1_2_relay_pump_test` | Pulses the relay, then the pump | Written, not run yet |
| `in-progress/step3_camera_test` | Starts the camera and prints frame sizes | Written, not run yet |
| `in-progress/step5_final_sensor_test` | Prints ultrasonic and IR readings | Written, not run yet |
| `in-progress/rover_auto_avoid` | Drives and avoids obstacles | Written, not run yet |
| `in-progress/rover_blynk_control` | Drive from the Blynk app | Written, not run yet |
| `in-progress/color_detector_test` | Fallback colour-based lesion detector (not machine learning) | Written, not run yet |
| `in-progress/spray_rover_v2` | Main firmware: scan plants, classify, spray | Written, not compiled. Needs the trained Edge Impulse library |
| `tools/collect_esp32_photos.py` | Saves training photos from the camera | Written, not run yet |
| `tools/prep_dataset.py` | Prepares images for Edge Impulse | Written, not run yet |

Sketches move from `in-progress/` to `tested/` when they have been run on the rover.

## How to run a sketch

1. Install Arduino IDE 2.x and the "esp32 by Espressif Systems" board package.
2. Board: ESP32S3 Dev Module. PSRAM: OPI PSRAM. Flash size: 16MB. Partition scheme: Huge APP.
3. Open the sketch folder, choose the COM port, upload, and open the Serial Monitor at 115200.
4. Read the wiring notes at the top of each sketch before powering the motors.

## Notes

- `spray_rover_v2` includes a header named after the Edge Impulse project. Change the first `#include`
  to match your exported library before compiling.
- `rover_blynk_control` contains placeholders for the Blynk token and Wi-Fi. Do not commit real values.
- Water with food colour only. No real pesticide in the demo.
