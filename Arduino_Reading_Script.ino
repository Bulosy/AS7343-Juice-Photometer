#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AS7343.h>

// Existing inverting NPN DIM circuit:
// D9 -> base resistor -> NPN base
// NPN emitter -> common GND
// NPN collector -> LDD-350LW DIM
// D9 HIGH = LED OFF.
// Not for a PNP or direct D9-to-DIM connection.

const uint8_t DIM_PIN = 9;
const uint8_t CHANNEL_COUNT = 13;

const uint8_t ATIME_VALUE = 29;
const uint16_t ASTEP_VALUE = 599;

// Switching delays, not a verified thermal warm-up time.
const unsigned long ON_SETTLE_MS = 1000;
const unsigned long OFF_SETTLE_MS = 300;

const uint8_t CHANNEL_MAP[CHANNEL_COUNT] = {
  AS7343_CHANNEL_F1, AS7343_CHANNEL_F2, AS7343_CHANNEL_FZ,
  AS7343_CHANNEL_F3, AS7343_CHANNEL_F4, AS7343_CHANNEL_F5,
  AS7343_CHANNEL_FY, AS7343_CHANNEL_FXL, AS7343_CHANNEL_F6,
  AS7343_CHANNEL_F7, AS7343_CHANNEL_F8, AS7343_CHANNEL_NIR,
  AS7343_CHANNEL_VIS_TL_0
};

const char *const LABELS[CHANNEL_COUNT] = {
  "F1", "F2", "FZ", "F3", "F4", "F5", "FY", "FXL",
  "F6", "F7", "F8", "NIR", "CLEAR"
};

Adafruit_AS7343 sensor;

uint8_t brightness = 50;
uint8_t repeats = 3;

String experimentName = "Unnamed";
String configuration = "Default";
String commandBuffer;

bool commandOverflow = false;
bool measuring = false;
bool stopped = false;
bool ready = false;

unsigned long runId = 0;

void pollCommands();
void processCommand(String text);

uint8_t ledDuty() {
  return (uint16_t(brightness) * 255 + 50) / 100;
}

void setLED(bool on) {
  analogWrite(DIM_PIN, on ? 255 - ledDuty() : 255);
}

void showHelp() {
  Serial.println("Commands, followed by Enter:");
  Serial.println("Name Apple juice 50% = experiment name");
  Serial.println("Brightness 50        = brightness 1..100%");
  Serial.println("Repeats 3            = ON/OFF pairs, 1..30");
  Serial.println("Blank or Baseline    = B_on and B_off");
  Serial.println("Sample or Measure    = S_on and S_off");
  Serial.println("Config C30_D5        = setup label; clears baselines");
  Serial.println("Clear                = clear baselines");
  Serial.println("Stop                 = abort and LED OFF");
  Serial.println("Help                 = show commands");
}

bool waitWithCommands(unsigned long duration) {
  unsigned long start = millis();

  while (millis() - start < duration) {
    pollCommands();

    if (stopped) return false;

    delay(5);
  }

  return true;
}

bool reportReading(const char *title) {
  uint16_t values[18] = {};

  if (!sensor.readAllChannels(values)) {
    Serial.println("ERROR: sensor read failed");
    return false;
  }

  bool analogSat = sensor.isAnalogSaturated();
  bool digitalSat = sensor.isDigitalSaturated();

  uint32_t limit =
      (uint32_t(ATIME_VALUE) + 1) *
      (uint32_t(ASTEP_VALUE) + 1);

  if (limit > 65535UL) limit = 65535UL;

  bool clipped = false;

  // Check all registers, including additional clear registers.
  for (uint8_t i = 0; i < 18; ++i) {
    if (values[i] >= limit) clipped = true;
  }

  Serial.print(title);
  Serial.print(": ");

  for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
    if (i) Serial.print(", ");

    Serial.print(LABELS[i]);
    Serial.print(": ");
    Serial.print(values[CHANNEL_MAP[i]]);
  }

  Serial.print(", Analog_sat: ");
  Serial.print(analogSat ? 1 : 0);

  Serial.print(", Digital_sat: ");
  Serial.print(digitalSat ? 1 : 0);

  Serial.print(", Counter_clip: ");
  Serial.print(clipped ? 1 : 0);

  Serial.print(", Time_ms: ");
  Serial.println(millis());

  return true;
}

void takeMeasurement(bool blank) {
  if (!ready) {
    Serial.println("ERROR: sensor unavailable; check wiring and reset");
    return;
  }

  measuring = true;
  stopped = false;
  ++runId;

  Serial.print("BEGIN: ");
  Serial.println(runId);

  Serial.print("Settings: Brightness_pct: ");
  Serial.print(brightness);

  Serial.print(", Effective_duty_pct: ");
  Serial.print(100.0f * ledDuty() / 255.0f, 4);

  Serial.print(", Repeats: ");
  Serial.print(repeats);

  Serial.print(", Gain_x: 1, Integration_ms: ");
  Serial.print(sensor.getIntegrationTime(), 4);

  Serial.print(", ATIME: ");
  Serial.print(ATIME_VALUE);

  Serial.print(", ASTEP: ");
  Serial.print(ASTEP_VALUE);

  Serial.print(", ON_settle_ms: ");
  Serial.print(ON_SETTLE_MS);

  Serial.print(", OFF_settle_ms: ");
  Serial.println(OFF_SETTLE_MS);

  Serial.print("Configuration: ");
  Serial.println(configuration);

  Serial.print(blank ? "Blank: " : "Sample: ");
  Serial.println(experimentName);

  bool complete = true;

  for (uint8_t r = 1; r <= repeats; ++r) {
    Serial.print("Repeat: ");
    Serial.print(r);
    Serial.print("/");
    Serial.println(repeats);

    setLED(true);

    if (!waitWithCommands(ON_SETTLE_MS) ||
        !reportReading(blank ? "B_on" : "S_on")) {
      complete = false;
      break;
    }

    setLED(false);

    if (!waitWithCommands(OFF_SETTLE_MS) ||
        !reportReading(blank ? "B_off" : "S_off")) {
      complete = false;
      break;
    }
  }

  setLED(false);
  measuring = false;

  Serial.print(complete ? "END: " : "ABORT: ");
  Serial.println(runId);
}

bool parseInteger(
    String text, long &value, long low, long high) {

  if (text.length() == 0) return false;

  for (unsigned int i = 0; i < text.length(); ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
  }

  value = text.toInt();

  return value >= low && value <= high;
}

void processCommand(String text) {
  text.trim();
  if (!text.length()) return;

  int split = text.indexOf(' ');

  String cmd =
      split < 0 ? text : text.substring(0, split);

  String value =
      split < 0 ? "" : text.substring(split + 1);

  cmd.toLowerCase();
  value.trim();

  if (cmd == "stop") {
    stopped = true;
    setLED(false);
    Serial.println("LED OFF");
    return;
  }

  if (cmd == "help") {
    showHelp();
    return;
  }

  if (measuring) {
    Serial.println(
        "BUSY: settings locked until END/ABORT; Stop is available");
    return;
  }

  long number;

  if (cmd == "brightness" &&
      parseInteger(value, number, 1, 100)) {

    brightness = uint8_t(number);
    Serial.print("Selected brightness: ");
    Serial.println(brightness);

  } else if (cmd == "repeats" &&
             parseInteger(value, number, 1, 30)) {

    repeats = uint8_t(number);
    Serial.print("Selected repeats: ");
    Serial.println(repeats);

  } else if (cmd == "name" && value.length()) {

    experimentName = value;
    Serial.print("Experiment name: ");
    Serial.println(experimentName);

  } else if (cmd == "config" && value.length()) {

    configuration = value;
    Serial.println("CLEAR_BASELINES");
    Serial.print("Configuration selected: ");
    Serial.println(configuration);

  } else if (cmd == "clear") {

    Serial.println("CLEAR_BASELINES");

  } else if (cmd == "blank" || cmd == "baseline") {

    takeMeasurement(true);

  } else if (cmd == "sample" || cmd == "measure") {

    takeMeasurement(false);

  } else {

    Serial.println("ERROR: invalid command/value; enter Help");
  }
}

void pollCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r' || c == '\n') {
      // Clear before dispatch because measurements also poll commands.
      String text = commandBuffer;
      bool tooLong = commandOverflow;

      commandBuffer = "";
      commandOverflow = false;

      if (tooLong) {
        Serial.println("ERROR: command too long");
      } else {
        processCommand(text);
      }

    } else if (!commandOverflow &&
               commandBuffer.length() < 120) {

      commandBuffer += c;

    } else {

      commandOverflow = true;
    }
  }
}

void setup() {
  digitalWrite(DIM_PIN, HIGH);
  pinMode(DIM_PIN, OUTPUT);

  analogWriteResolution(8);
  setLED(false);

  Serial.begin(115200);

  unsigned long start = millis();

  while (!Serial && millis() - start < 10000) {
    delay(10);
  }

  Wire.begin();
  Wire.setClock(100000);

  Serial.println("BOOT");

  if (sensor.begin(0x39, &Wire)) {
    bool ok = sensor.enableLED(false);

    ok = sensor.enableFlickerDetection(false) && ok;
    ok = sensor.enableWait(false) && ok;
    ok = sensor.setSMUXMode(AS7343_SMUX_18CH) && ok;
    ok = sensor.setGain(AS7343_GAIN_1X) && ok;
    ok = sensor.setATIME(ATIME_VALUE) && ok;
    ok = sensor.setASTEP(ASTEP_VALUE) && ok;

    ready = ok;
  }

  Serial.println(
      ready ? "READY: AS7343; LED OFF"
            : "ERROR: AS7343 initialization failed; LED OFF");

  showHelp();
}

void loop() {
  pollCommands();
}