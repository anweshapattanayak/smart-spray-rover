/*
  STEP 1 and STEP 2 - relay and pump test (ESP32-S3)

  STEP 1 (relay only, pump NOT connected):
    ESP32 GPIO 21 -> relay IN
    ESP32 5V      -> relay VCC
    ESP32 GND     -> relay GND
    Expected: a click and the relay LED every 5 seconds.

  STEP 2 (add the pump):
    battery +  -> relay COM
    relay NO   -> pump +
    pump -     -> battery -
    diode across the pump terminals (stripe end on pump +)
    Pump outlet in a cup of water. Expected: pump runs for half a second every 5 seconds.

  Power the ESP32 from the laptop USB cable. Serial Monitor at 115200.
  If the pump runs when it should be OFF, change RELAY_ON to LOW.
*/

#define RELAY_PIN 21
#define RELAY_ON  HIGH
#define PULSE_MS  500      // how long the relay stays on
#define WAIT_MS   4500     // pause between pulses

void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, !RELAY_ON);     // relay OFF from the first moment
  Serial.begin(115200);
  delay(3000);
  Serial.println("Relay/pump test starting");
}

void loop() {
  Serial.println("Relay ON");
  digitalWrite(RELAY_PIN, RELAY_ON);
  delay(PULSE_MS);
  digitalWrite(RELAY_PIN, !RELAY_ON);
  Serial.println("Relay OFF");
  delay(WAIT_MS);
}
