// Photometer sensor check and LED brightness experiment.
// Board: Arduino Nano 33 BLE Sense Rev2. Library: Adafruit AS7343 + Adafruit BusIO.
// Sensor: Pimoroni AS7343, I2C 0x39. External LED: MEAN WELL LDD-350LW.
// KEEP THE EXISTING INVERTING NPN DIM CIRCUIT: D9 -> base resistor -> NPN base,
// emitter -> common Arduino GND / LDD -Vin, collector -> LDD DIM.
// D9 HIGH pulls DIM low (LED OFF); D9 LOW releases DIM (LED ON).
// This code is NOT for a PNP circuit or a direct D9-to-DIM connection.
// The Arduino Mbed core's analogWrite is 500 Hz; LDD-350LW accepts 100-1000 Hz.
// PWM changes time-averaged light, not the LED's selected wavelength.
// Use the LED heatsink for operation, including the 100% sweep step.
//
// Serial Monitor: 115200 baud, Newline (Both NL & CR also works).
// b25/b50/b75/b100 = requested brightness percent; b0 or 0 = OFF; 1 = 100%.
// s = sweep 0,10,25,50,75,100%; p = OFF/current selected brightness comparison.
// x or 0 = abort experiment and switch OFF (between sensor acquisitions).
// l = lower exposure; n = normal exposure; ? = help. All commands end in Enter.
// A command also executes after 700 ms idle for Serial Monitor's No line ending.
// Every DATA/RESULT row uses field=value labels, including all channel counts.
// Every sweep step has a fresh OFF baseline and 5 OFF + 5 ON acquisitions.
// Keep the cuvette, alignment, enclosure and exposure unchanged during a sweep.
// NET = ON mean - OFF mean, in sensor counts. This is NOT absorbance.
// At fixed optics, NET should generally increase with duty until nonlinearity
// or saturation. Weak channels can remain near baseline. Do not clip negative NET.
// SD measures short-term repeatability, not full instrument uncertainty.
// A rising sweep can also include LED heating/drift; repeat after equilibration.
// For absorbance later, measure sample AND blank at the same brightness/exposure.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AS7343.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

constexpr uint8_t DIM_PIN = 9;
constexpr uint8_t SENSOR_ADDRESS = 0x39;
constexpr uint8_t N_CHANNELS = 13;
constexpr uint8_t N_AVERAGE = 5;
constexpr unsigned long SETTLE_MS = 300;
constexpr unsigned long COMMAND_IDLE_MS = 700;
const uint8_t LEVELS[] = {0, 10, 25, 50, 75, 100};
const uint8_t CHANNELS[N_CHANNELS] = {
  AS7343_CHANNEL_F1, AS7343_CHANNEL_F2, AS7343_CHANNEL_FZ,
  AS7343_CHANNEL_F3, AS7343_CHANNEL_F4, AS7343_CHANNEL_F5,
  AS7343_CHANNEL_FY, AS7343_CHANNEL_FXL, AS7343_CHANNEL_F6,
  AS7343_CHANNEL_F7, AS7343_CHANNEL_F8, AS7343_CHANNEL_NIR,
  AS7343_CHANNEL_VIS_TL_0
};
const char *const LABELS[N_CHANNELS] = {
  "F1", "F2", "FZ", "F3", "F4", "F5", "FY", "FXL",
  "F6", "F7", "F8", "NIR", "CLEAR"
};

struct Statistics {
  float mean[N_CHANNELS];
  float m2[N_CHANNELS];
  uint8_t count;
  bool saturated;
  void reset() {
    memset(mean, 0, sizeof(mean));
    memset(m2, 0, sizeof(m2));
    count = 0;
    saturated = false;
  }
  void add(const uint16_t *values, bool sat) {
    ++count;
    saturated = saturated || sat;
    for (uint8_t i = 0; i < N_CHANNELS; ++i) {
      float delta = values[i] - mean[i];
      mean[i] += delta / count;
      m2[i] += delta * (values[i] - mean[i]);
    }
  }
  float sd(uint8_t i) const {
    return count > 1 ? sqrtf(fmaxf(0.0f, m2[i] / (count - 1))) : 0;
  }
};

Adafruit_AS7343 sensor;
Statistics offStats, onStats;
bool sensorReady = false;
bool lowerExposure = false;
bool experimentActive = false;
bool sweepMode = false;
uint8_t ledPercent = 0;
uint8_t selectedPercent = 100;
uint8_t ledDuty = 0;
uint8_t levelIndex = 0;
uint8_t targetPercent = 0;
// Phase 0: settle OFF; 1: acquire OFF; 2: settle ON; 3: acquire ON.
uint8_t phase = 0;
unsigned long phaseStarted = 0;
unsigned long experimentStarted = 0;
unsigned long runId = 0;
unsigned long lastSample = 0;
unsigned long ledChangedAt = 0;
char commandBuffer[20];
uint8_t commandLength = 0;
bool commandOverflow = false;
unsigned long lastCommandByte = 0;

void setBrightness(uint8_t percent) {
  ledPercent = percent;
  ledDuty = (uint16_t(percent) * 255 + 50) / 100;
  // Use analogWrite for endpoints too: do not mix digitalWrite with active PWM.
  analogWrite(DIM_PIN, 255 - ledDuty);
  ledChangedAt = millis();
}

void reportBrightness() {
  Serial.print("LED requested %: "); Serial.print(ledPercent);
  Serial.print("; effective LED duty %: "); Serial.println(100.0f * ledDuty / 255, 2);
}

void help() {
  Serial.println("Commands (Enter): b0..b100=brightness %, 1=100%, 0=OFF.");
  Serial.println("s=sweep 0/10/25/50/75/100%, p=OFF/selected brightness pair.");
  Serial.println("x or 0=abort/OFF, l=lower exposure, n=normal exposure, ?=help.");
  Serial.println("During an experiment only x, 0, b0 and ? are accepted.");
  Serial.println("5 acquisitions per state; SD=sample standard deviation.");
  Serial.println("Saturation flags apply to the whole acquisition, not individual channels.");
  Serial.println("DATA: labeled field=value pairs; F1..CLEAR are raw sensor counts.");
  Serial.println("time_ms=time since startup; requested_pct=LED setting; effective_duty_pct=PWM duty after rounding.");
  Serial.println("analog_sat/digital_sat: 0=no saturation reported, 1=saturation reported; gain is a multiplier; integration_ms is per group.");
  Serial.println("NET is LED-ON minus LED-OFF counts, not absorbance or water-blank correction.");
}

void finishExperiment(const char *message) {
  setBrightness(0);
  experimentActive = false;
  lastSample = millis();
  Serial.println(message);
}

bool setExposure(bool lower) {
  bool ok = sensor.setGain(lower ? AS7343_GAIN_0_5X : AS7343_GAIN_1X);
  // 50.04 ms normal; 20.016 ms lower. About 25 or 10 PWM periods per group.
  // Shorter original 8.34 ms exposure was less suitable for averaging 500 Hz PWM.
  ok = sensor.setATIME(lower ? 11 : 29) && ok;
  ok = sensor.setASTEP(599) && ok;
  if (!ok) {
    setBrightness(0);
    Serial.println("FAIL: exposure configuration; LED OFF.");
    return false;
  }
  lowerExposure = lower;
  Serial.print(lower ? "Exposure: gain 0.5x, " : "Exposure: gain 1x, ");
  Serial.print(sensor.getIntegrationTime(), 3);
  Serial.println(" ms per channel group; groups are sequential. Exposure fixed during experiments.");
  return true;
}

bool readChannels(uint16_t *values, bool &analogSat, bool &digitalSat) {
  uint16_t raw[18] = {0};
  if (!sensor.readAllChannels(raw)) {
    finishExperiment("FAIL: AS7343 read failed; experiment stopped, LED OFF. Check wiring.");
    return false;
  }
  for (uint8_t i = 0; i < N_CHANNELS; ++i) values[i] = raw[CHANNELS[i]];
  analogSat = sensor.isAnalogSaturated();
  digitalSat = sensor.isDigitalSaturated();
  return true;
}

void streamSample() {
  uint16_t values[N_CHANNELS];
  bool a = false, d = false;
  if (!readChannels(values, a, d)) return;
  Serial.print("DATA,time_ms="); Serial.print(millis());
  Serial.print(",LED_command="); Serial.print(ledPercent ? "ON" : "OFF");
  Serial.print(",requested_pct="); Serial.print(ledPercent);
  Serial.print(",effective_duty_pct="); Serial.print(100.0f * ledDuty / 255, 2);
  for (uint8_t i = 0; i < N_CHANNELS; ++i) {
    Serial.print(','); Serial.print(LABELS[i]);
    Serial.print('='); Serial.print(values[i]);
  }
  Serial.print(",analog_sat="); Serial.print(a ? 1 : 0);
  Serial.print(",digital_sat="); Serial.print(d ? 1 : 0);
  Serial.print(",gain_x="); Serial.print(lowerExposure ? 0.5f : 1.0f, 1);
  Serial.print(",integration_ms="); Serial.println(sensor.getIntegrationTime(), 3);
  if (a || d) Serial.println("WARNING: saturation reported; reduce brightness or use l and repeat.");
}

void startLevel() {
  offStats.reset();
  onStats.reset();
  setBrightness(0);
  phase = 0;
  phaseStarted = millis();
  Serial.print("Measuring requested brightness %: "); Serial.println(targetPercent);
}

void startExperiment(bool sweep) {
  sweepMode = sweep;
  levelIndex = 0;
  targetPercent = sweep ? LEVELS[0] : selectedPercent;
  experimentActive = true;
  experimentStarted = millis();
  ++runId;
  Serial.println("RESULT: labeled field=value pairs per channel; OFF_mean/SD, ON_mean/SD and NET are sensor counts.");
  Serial.println("run_id=experiment number; elapsed_ms=time since experiment start; n_per_state=readings per OFF/ON state.");
  Serial.println("OFF_sat/ON_sat: 1=any acquisition in that state reported saturation; 0=none reported.");
  startLevel();
}

void printResults() {
  const unsigned long elapsed = millis() - experimentStarted;
  const uint8_t duty = (uint16_t(targetPercent) * 255 + 50) / 100;
  for (uint8_t i = 0; i < N_CHANNELS; ++i) {
    Serial.print("RESULT,run_id="); Serial.print(runId);
    Serial.print(",elapsed_ms="); Serial.print(elapsed);
    Serial.print(",requested_pct="); Serial.print(targetPercent);
    Serial.print(",effective_duty_pct="); Serial.print(100.0f * duty / 255, 2);
    Serial.print(",channel="); Serial.print(LABELS[i]);
    Serial.print(",OFF_mean="); Serial.print(offStats.mean[i], 2);
    Serial.print(",OFF_SD="); Serial.print(offStats.sd(i), 2);
    Serial.print(",ON_mean="); Serial.print(onStats.mean[i], 2);
    Serial.print(",ON_SD="); Serial.print(onStats.sd(i), 2);
    Serial.print(",NET="); Serial.print(onStats.mean[i] - offStats.mean[i], 2);
    Serial.print(",OFF_sat="); Serial.print(offStats.saturated ? 1 : 0);
    Serial.print(",ON_sat="); Serial.print(onStats.saturated ? 1 : 0);
    Serial.print(",n_per_state="); Serial.print(N_AVERAGE);
    Serial.print(",gain_x="); Serial.print(lowerExposure ? 0.5f : 1.0f, 1);
    Serial.print(",integration_ms="); Serial.println(sensor.getIntegrationTime(), 3);
  }
  if (offStats.saturated || onStats.saturated)
    Serial.println("WARNING: this step has reported saturation; exclude it from quantitative comparison.");
}

void tickExperiment() {
  if (phase == 0 || phase == 2) {
    if (millis() - phaseStarted < SETTLE_MS) return;
    ++phase;
  }
  uint16_t values[N_CHANNELS];
  bool a = false, d = false;
  if (!readChannels(values, a, d)) return;
  if (phase == 1) {
    offStats.add(values, a || d);
    if (offStats.count == N_AVERAGE) {
      setBrightness(targetPercent);
      phase = 2;
      phaseStarted = millis();
    }
  } else {
    onStats.add(values, a || d);
    if (onStats.count == N_AVERAGE) {
      setBrightness(0);  // Do not keep full brightness while printing results.
      printResults();
      if (sweepMode && ++levelIndex < sizeof(LEVELS) / sizeof(LEVELS[0])) {
        targetPercent = LEVELS[levelIndex];
        startLevel();
      } else finishExperiment("Complete; LED OFF. Plot NET against effective_duty_pct for each channel.");
    }
  }
}

void processCommand(char *command) {
  // Trim whitespace; reject incomplete/out-of-range brightness commands.
  while (*command == ' ' || *command == '\t') ++command;
  size_t length = strlen(command);
  while (length && (command[length - 1] == ' ' || command[length - 1] == '\t'))
    command[--length] = '\0';
  if (!length) return;
  for (size_t i = 0; i < length; ++i)
    if (command[i] >= 'A' && command[i] <= 'Z') command[i] += 'a' - 'A';
  if (!strcmp(command, "?")) { help(); return; }
  if (!strcmp(command, "0") || !strcmp(command, "x") || !strcmp(command, "b0")) {
    finishExperiment("LED OFF; any experiment cancelled.");
    return;
  }
  if (experimentActive) {
    Serial.println("Experiment running: use x or 0 to stop before changing settings.");
    return;
  }
  if (command[0] == 'b') {
    char *end;
    const char *number = command + 1;
    while (*number == ' ' || *number == '\t') ++number;
    if (*number < '0' || *number > '9') {
      Serial.println("Use b0..b100, for example b50."); return;
    }
    long percent = strtol(number, &end, 10);
    if (*end != '\0' || percent < 0 || percent > 100) {
      Serial.println("Invalid brightness: enter b0..b100."); return;
    }
    if (percent > 0) selectedPercent = uint8_t(percent);
    setBrightness(uint8_t(percent));
    reportBrightness();
  } else if (!strcmp(command, "1")) {
    selectedPercent = 100;
    setBrightness(100);
    reportBrightness();
  } else if (!strcmp(command, "s") || !strcmp(command, "p")) {
    if (sensorReady) startExperiment(command[0] == 's');
    else Serial.println("Sensor unavailable; check connection and reset the board.");
  } else if (!strcmp(command, "l") || !strcmp(command, "n")) {
    if (sensorReady) sensorReady = setExposure(command[0] == 'l');
    else Serial.println("Sensor unavailable; check connection and reset the board.");
  } else Serial.println("Unknown command; enter ? for help.");
}

void flushCommand() {
  if (commandOverflow) Serial.println("Command too long; ignored. Enter ? for help.");
  else {
    commandBuffer[commandLength] = '\0';
    processCommand(commandBuffer);
  }
  commandLength = 0;
  commandOverflow = false;
}

void pollCommands() {
  while (Serial.available()) {
    const char c = Serial.read();
    lastCommandByte = millis();
    if (c == '\r' || c == '\n') flushCommand();
    else if (commandLength < sizeof(commandBuffer) - 1 && !commandOverflow)
      commandBuffer[commandLength++] = c;
    else commandOverflow = true;
  }
  if ((commandLength || commandOverflow) && millis() - lastCommandByte >= COMMAND_IDLE_MS)
    flushCommand();
}

void setup() {
  // Preload OFF before enabling the output. Reset-time behaviour still depends
  // on the physical DIM circuit; firmware only controls the pin after startup.
  digitalWrite(DIM_PIN, HIGH);
  pinMode(DIM_PIN, OUTPUT);
  analogWriteResolution(8);
  setBrightness(0);
  Serial.begin(115200);
  const unsigned long started = millis();
  while (!Serial && millis() - started < 10000) delay(10);
  Wire.begin();
  Wire.setClock(100000);
  Serial.println("\nPHOTOMETER SENSOR + LED BRIGHTNESS CHECK; starts OFF");
  if (!sensor.begin(SENSOR_ADDRESS, &Wire)) {
    Serial.println("FAIL: AS7343 initialization; confirm I2C address 0x39. LED commands still work.");
  } else {
    bool ok = sensor.enableLED(false);
    ok = sensor.setSMUXMode(AS7343_SMUX_18CH) && ok;
    sensorReady = ok && setExposure(false);
    Serial.println(sensorReady ? "PASS: AS7343 configured; onboard illumination disabled." : "FAIL: sensor configuration.");
  }
  help();
  lastSample = millis();
}

void loop() {
  pollCommands();
  if (experimentActive) tickExperiment();
  else if (sensorReady && millis() - lastSample >= 1000 && millis() - ledChangedAt >= SETTLE_MS) {
    streamSample();
    lastSample = millis();
  }
}
