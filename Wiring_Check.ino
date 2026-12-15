// Photometer wiring check: Nano 33 BLE Sense Rev2, D9 -> 2N3904 -> LDD DIM.
// Uses only the built-in Wire library. Serial Monitor: 115200 baud.
// 1 = request LED ON, 0 = request OFF, b = blink, s = I2C scan, ? = help.
#include <Wire.h>

constexpr uint8_t DIM_PIN = 9;
constexpr uint8_t SENSOR_ADDRESS = 0x39;

void setLed(bool on) {
  // The NPN collector pulls DIM low when D9 is HIGH, switching the LDD OFF.
  digitalWrite(DIM_PIN, on ? LOW : HIGH);
  Serial.println(on ? "LED command: ON (D9 LOW)" : "LED command: OFF (D9 HIGH)");
}

void scanBus() {
  bool foundSensor = false;
  uint8_t devices = 0;
  Serial.println("Scanning external I2C bus: A4/SDA and A5/SCL...");
  for (uint8_t address = 8; address < 120; ++address) {
    Wire.beginTransmission(address);
    uint8_t result = Wire.endTransmission();
    if (result == 0) {
      ++devices;
      Serial.print("ACK at 0x");
      if (address < 16) Serial.print('0');
      Serial.println(address, HEX);
      if (address == SENSOR_ADDRESS) foundSensor = true;
    } else if (result == 4) {
      Serial.print("Bus error at address 0x");
      Serial.println(address, HEX);
    }
  }
  Serial.print("Devices responding: ");
  Serial.println(devices);
  Serial.println(foundSensor ? "PASS: device responds at AS7343 address 0x39."
                             : "FAIL: no reply at 0x39. Check sensor power, GND, SDA and SCL.");
  Serial.println("An ACK checks communication only; the Sensor_Check sketch checks readings.");
}

void help() {
  Serial.println("Commands: 1=LED ON, 0=LED OFF, b=blink 3 times, s=scan, ?=help.");
}

void setup() {
  pinMode(DIM_PIN, OUTPUT);
  digitalWrite(DIM_PIN, HIGH);  // Request OFF as soon as the sketch starts.
  Serial.begin(115200);
  unsigned long started = millis();
  while (!Serial && millis() - started < 10000) delay(10);
  Wire.begin();
  Wire.setClock(100000);
  Serial.println("\nPHOTOMETER WIRING CHECK / 2N3904 NPN circuit");
  setLed(false);
  scanBus();
  help();
}

void loop() {
  if (!Serial.available()) return;
  char command = Serial.read();
  switch (command) {
    case '1': setLed(true); break;
    case '0': setLed(false); break;
    case 's': case 'S': scanBus(); break;
    case 'b': case 'B':
      Serial.println("Three 1-second ON/OFF cycles; finishes OFF.");
      for (uint8_t i = 0; i < 3; ++i) {
        setLed(true); delay(1000);
        setLed(false); delay(1000);
      }
      break;
    case '?': help(); break;
    default: break;  // Ignore Serial Monitor line endings.
  }
}
