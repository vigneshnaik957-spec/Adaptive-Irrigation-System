
#include <DHT.h>
#include <math.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>

// ================= PIN CONNECTIONS =================

#define SOIL_PIN A0
#define FLOW_PIN 2
#define RELAY_PIN 4
#define DHT_PIN 5

#define DHTTYPE DHT11

DHT dht(DHT_PIN, DHTTYPE);

// ================= CALIBRATION =================

const float DRY_ADC = 1022.67;
const float WET_ADC = 455.38;
const float TARGET_ADC = 588.86;
const float WET_CUTOFF = 455.38;

const float FLOW_K = 2487.5;

// Temperature change threshold
const float TEMP_CHANGE_THRESHOLD = 1.0;

// ================= RELAY =================

const byte RELAY_ON = LOW;
const byte RELAY_OFF = HIGH;

// ================= TIMING =================

const unsigned long NO_FLOW_TIMEOUT = 5000UL;
const unsigned long SOIL_SAMPLE_INTERVAL = 1000UL;
const unsigned long DHT_WATERING_INTERVAL = 2000UL;

// ================= FLOW SENSOR =================

volatile unsigned long flowPulseCount = 0;

unsigned long pumpStartPulses = 0;
unsigned long lastSeenFlowPulses = 0;
unsigned long lastFlowPulseTime = 0;

// ================= SENSOR VALUES =================

float latestSoilADC = 0;
float latestTemperature = 0;
float latestHumidity = 0;
float latestVPD = 0;

// Last displayed DHT values used for comparison
float lastDisplayedTemperature = 0;
float lastDisplayedVPD = 0;

// ================= SYSTEM STATE =================

bool faultLocked = false;
bool pumpRunning = false;
bool wateringMessagePrinted = false;

String serialCommand = "";

void runWatering(bool announceRequired = true);

// ==================================================
// INTERRUPTS
// ==================================================

ISR(WDT_vect) {
}

void flowISR() {
  flowPulseCount++;
}

unsigned long getFlowPulses() {

  noInterrupts();
  unsigned long count = flowPulseCount;
  interrupts();

  return count;
}

// ==================================================
// SENSOR FUNCTIONS
// ==================================================

float readSoilADC() {

  float total = 0;

  for (int i = 0; i < 10; i++) {
    total += analogRead(SOIL_PIN);
    delay(10);
  }

  return total / 10.0;
}

bool readDHT() {

  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (isnan(t) || isnan(h)) {
    return false;
  }

  latestTemperature = t;
  latestHumidity = h;

  float saturationVapourPressure =
    0.6108 * exp((17.27 * t) / (t + 237.3));

  latestVPD =
    saturationVapourPressure * (1.0 - h / 100.0);

  return true;
}

float calculateMoisture(float adc) {

  float moisture =
    ((DRY_ADC - adc) / (DRY_ADC - WET_ADC)) * 100.0;

  return constrain(moisture, 0.0, 100.0);
}

// ==================================================
// DISPLAY FUNCTIONS
// ==================================================

void printSensorReadings() {

  Serial.print("Soil ADC: ");
  Serial.println(latestSoilADC, 1);

  Serial.print("Moisture: ");
  Serial.print(calculateMoisture(latestSoilADC), 2);
  Serial.println("%");

  Serial.print("Temperature: ");
  Serial.print(latestTemperature, 2);
  Serial.println(" °C");

  Serial.print("Humidity: ");
  Serial.print(latestHumidity, 2);
  Serial.println("%");

  Serial.print("VPD: ");
  Serial.print(latestVPD, 3);
  Serial.println(" kPa");
}

void printCSVHeader() {

  Serial.println(
    "Elapsed_sec,Soil_ADC,Moisture_percent,"
    "Temperature_C,Humidity_percent,VPD_kPa,"
    "Flow_pulses,Flow_rate_L_min,Water_L,Status"
  );
}

void printCSVRow(
  unsigned long elapsed,
  float soil,
  unsigned long pulses,
  float flowRate,
  float waterL,
  const char *status
) {

  Serial.print(elapsed);
  Serial.print(",");

  Serial.print(soil, 1);
  Serial.print(",");

  Serial.print(calculateMoisture(soil), 2);
  Serial.print(",");

  Serial.print(latestTemperature, 2);
  Serial.print(",");

  Serial.print(latestHumidity, 2);
  Serial.print(",");

  Serial.print(latestVPD, 3);
  Serial.print(",");

  Serial.print(pulses);
  Serial.print(",");

  Serial.print(flowRate, 4);
  Serial.print(",");

  Serial.print(waterL, 4);
  Serial.print(",");

  Serial.println(status);
}

String formatDuration(unsigned long seconds) {

  unsigned long value;

  if (seconds >= 3600UL) {

    value = (seconds + 3599UL) / 3600UL;

    return String(value) + " hour" +
      (value == 1 ? "" : "s");
  }

  value = (seconds + 59UL) / 60UL;

  return String(value) + " minute" +
    (value == 1 ? "" : "s");
}

// ==================================================
// ADAPTIVE SLEEP SCHEDULE
// ==================================================

unsigned long getSoilSleepDuration(float adc) {

  if (adc < 400) return 6UL * 3600UL;
  if (adc < 450) return 4UL * 3600UL;
  if (adc < 500) return 2UL * 3600UL;
  if (adc < 530) return 1UL * 3600UL;
  if (adc < 550) return 30UL * 60UL;
  if (adc < 570) return 15UL * 60UL;
  if (adc < TARGET_ADC) return 10UL * 60UL;

  return 0;
}

unsigned long getDHTInterval(unsigned long soilSleep) {

  if (soilSleep == 6UL * 3600UL) return 3600UL;
  if (soilSleep == 4UL * 3600UL) return 3600UL;
  if (soilSleep == 2UL * 3600UL) return 3600UL;
  if (soilSleep == 1UL * 3600UL) return 1800UL;
  if (soilSleep == 30UL * 60UL) return 900UL;
  if (soilSleep == 15UL * 60UL) return 300UL;
  if (soilSleep == 10UL * 60UL) return 120UL;

  return 120UL;
}

// ==================================================
// WATCHDOG SLEEP
// ==================================================

void sleepOneSecond() {

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();

  noInterrupts();

  wdt_reset();

  MCUSR &= ~(1 << WDRF);

  WDTCSR |= (1 << WDCE) | (1 << WDE);

  // Approximately 1-second watchdog interrupt
  WDTCSR =
    (1 << WDIE) |
    (1 << WDP2) |
    (1 << WDP1);

  interrupts();

  sleep_cpu();

  sleep_disable();
}

// ==================================================
// WATER VOLUME
// ==================================================

float getWaterLitres() {

  unsigned long pulses =
    getFlowPulses() - pumpStartPulses;

  return pulses / FLOW_K;
}

void printWaterVolume() {

  float litres = getWaterLitres();
  float millilitres = litres * 1000.0;

  Serial.print("Total water supplied: ");
  Serial.print(millilitres, 2);
  Serial.println(" mL");

  Serial.print("Total water supplied: ");
  Serial.print(litres, 4);
  Serial.println(" L");
}

// ==================================================
// PUMP CONTROL
// ==================================================

void stopPump() {

  digitalWrite(RELAY_PIN, RELAY_OFF);
  pumpRunning = false;
}

void startPump() {

  // New water-volume baseline for every attempt
  pumpStartPulses = getFlowPulses();

  lastSeenFlowPulses = pumpStartPulses;
  lastFlowPulseTime = millis();

  digitalWrite(RELAY_PIN, RELAY_ON);
  pumpRunning = true;
}

// ==================================================
// FLOW MONITORING
// ==================================================

void updateFlowActivity() {

  unsigned long currentPulses = getFlowPulses();

  if (currentPulses != lastSeenFlowPulses) {

    lastSeenFlowPulses = currentPulses;
    lastFlowPulseTime = millis();
  }
}

// ==================================================
// FAULT HANDLING
// ==================================================

void showNoFlowFault() {

  stopPump();

  Serial.println();
  Serial.println("********************************");
  Serial.println("FAULT: NO FLOW / PIPE BLOCKAGE");
  Serial.println("PUMP OFF");

  printWaterVolume();

  Serial.println("SYSTEM LOCKED");
  Serial.println("Correct the problem and type RECHECK.");
  Serial.println("********************************");
  Serial.println();

  Serial.flush();

  faultLocked = true;
}

void waitForRecheckCommand() {

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      serialCommand.trim();
      serialCommand.toUpperCase();

      if (serialCommand == "RECHECK") {

        serialCommand = "";

        Serial.println();
        Serial.println("RECHECK COMMAND RECEIVED");
        Serial.println("Checking soil condition...");

        latestSoilADC = readSoilADC();
        readDHT();

        Serial.println();
        printSensorReadings();
        Serial.println();

        if (latestSoilADC >= TARGET_ADC) {

          Serial.println("WATERING REQUIRED");

          wateringMessagePrinted = true;
          faultLocked = false;

          runWatering(false);

        } else {

          Serial.println("WATERING NOT REQUIRED");
          Serial.println("PUMP OFF");
          Serial.println("Pump remains OFF.");

          faultLocked = false;
        }
      }

      serialCommand = "";
    }

    else if (c >= 32 && c <= 126) {
      serialCommand += c;
    }
  }
}

// ==================================================
// WATERING PROCESS
// ==================================================

void runWatering(bool announceRequired) {

  if (announceRequired && !wateringMessagePrinted) {
    Serial.println();
    Serial.println("WATERING REQUIRED");
  }

  wateringMessagePrinted = false;

  Serial.println();
  Serial.println("PUMP ON");
  Serial.println("Waiting for water flow (maximum 5 seconds)...");

  startPump();

  unsigned long pumpStartMillis = millis();

  // Wait for initial flow, maximum 5 seconds
  while (millis() - pumpStartMillis < NO_FLOW_TIMEOUT) {

    updateFlowActivity();

    if (getFlowPulses() > pumpStartPulses) {
      break;
    }

    delay(10);
  }

  if (getFlowPulses() == pumpStartPulses) {

    showNoFlowFault();
    return;
  }

  Serial.println();
  Serial.println("Water flow detected.");
  Serial.println();

  printCSVHeader();

  unsigned long previousSampleMillis = millis();
  unsigned long previousSamplePulses = getFlowPulses();

  unsigned long previousDHTMillis = millis();

  printCSVRow(
    0,
    latestSoilADC,
    getFlowPulses() - pumpStartPulses,
    0,
    getWaterLitres(),
    "WATERING"
  );

  while (pumpRunning) {

    updateFlowActivity();

    // Stop pump if flow stops for 5 seconds
    if (millis() - lastFlowPulseTime >= NO_FLOW_TIMEOUT) {

      showNoFlowFault();
      return;
    }

    // Update DHT during watering
    if (millis() - previousDHTMillis >= DHT_WATERING_INTERVAL) {

      readDHT();
      previousDHTMillis = millis();
    }

    // Soil and flow table update
    if (millis() - previousSampleMillis >= SOIL_SAMPLE_INTERVAL) {

      latestSoilADC = readSoilADC();

      unsigned long now = millis();
      unsigned long currentPulses = getFlowPulses();

      unsigned long elapsed =
        (now - pumpStartMillis) / 1000UL;

      unsigned long pulseDifference =
        currentPulses - previousSamplePulses;

      float intervalMinutes =
        (now - previousSampleMillis) / 60000.0;

      float flowRate = 0;

      if (intervalMinutes > 0) {

        flowRate =
          (pulseDifference / FLOW_K) / intervalMinutes;
      }

      float waterL = getWaterLitres();

      printCSVRow(
        elapsed,
        latestSoilADC,
        currentPulses - pumpStartPulses,
        flowRate,
        waterL,
        "WATERING"
      );

      previousSampleMillis = now;
      previousSamplePulses = currentPulses;

      // Wet cutoff reached
      if (latestSoilADC <= WET_CUTOFF) {

        stopPump();

        Serial.println();
        Serial.println("********************************");
        Serial.println("WATERING COMPLETED");
        Serial.println("Wet cutoff reached.");
        Serial.println("PUMP OFF");

        printWaterVolume();

        Serial.println("********************************");
        Serial.flush();

        return;
      }
    }

    delay(10);
  }
}

// ==================================================
// DHT TEMPERATURE COMPARISON
// ==================================================

void checkDHTTemperatureChange() {

  float previousTemperature =
    lastDisplayedTemperature;

  float previousVPD =
    lastDisplayedVPD;

  bool valid = readDHT();

  Serial.println();
  Serial.println("DHT11 WAKE-UP");
  Serial.println();

  if (!valid) {

    Serial.println("DHT11 reading error.");

  } else {

    float temperatureChange =
      latestTemperature - previousTemperature;

    float absoluteChange =
      fabs(temperatureChange);

    Serial.print("Previous temperature: ");
    Serial.print(previousTemperature, 1);
    Serial.println(" °C");

    Serial.print("Current temperature: ");
    Serial.print(latestTemperature, 1);
    Serial.println(" °C");

    Serial.print("Temperature change: ");

    if (temperatureChange > 0) {
      Serial.print("+");
    }

    Serial.print(temperatureChange, 1);
    Serial.println(" °C");

    if (absoluteChange >= TEMP_CHANGE_THRESHOLD) {

      Serial.println();
      Serial.println("SIGNIFICANT TEMPERATURE CHANGE");
      Serial.println();

      Serial.print("Previous VPD: ");
      Serial.print(previousVPD, 3);
      Serial.println(" kPa");

      Serial.print("Current VPD: ");
      Serial.print(latestVPD, 3);
      Serial.println(" kPa");

      Serial.println();

      Serial.print("Temperature: ");
      Serial.print(latestTemperature, 2);
      Serial.println(" °C");

      Serial.print("Humidity: ");
      Serial.print(latestHumidity, 2);
      Serial.println("%");

      Serial.print("VPD: ");
      Serial.print(latestVPD, 3);
      Serial.println(" kPa");

      // Update comparison reference only after
      // significant change has been displayed
      lastDisplayedTemperature = latestTemperature;
      lastDisplayedVPD = latestVPD;

    } else {

      Serial.println();
      Serial.println("No significant temperature change.");
    }
  }
}

// ==================================================
// ADAPTIVE SLEEP AND DHT WAKE-UPS
// ==================================================

void enterAdaptiveSleep() {

  if (latestSoilADC >= TARGET_ADC) {
    return;
  }

  unsigned long soilSleep =
    getSoilSleepDuration(latestSoilADC);

  unsigned long dhtInterval =
    getDHTInterval(soilSleep);

  if (soilSleep == 0 || dhtInterval == 0) {
    return;
  }

  Serial.println();
  Serial.println("================================");
  Serial.println("ADAPTIVE SLEEP");
  Serial.println("================================");

  Serial.print("NEXT SOIL CHECK: ");
  Serial.println(formatDuration(soilSleep));

  Serial.print("NEXT DHT11 WAKE-UP: ");
  Serial.println(formatDuration(dhtInterval));

  Serial.println("PUMP REMAINS OFF");
  Serial.println("Entering sleep...");

  Serial.flush();

  unsigned long elapsed = 0;
  unsigned long nextDHTWake = dhtInterval;

  while (elapsed < soilSleep) {

    sleepOneSecond();
    elapsed++;

    // Intermediate DHT11 wake-up
    if (elapsed == nextDHTWake && elapsed < soilSleep) {

      checkDHTTemperatureChange();

      unsigned long soilRemaining =
        soilSleep - elapsed;

      Serial.println();

      Serial.print("NEXT SOIL CHECK: ");
      Serial.println(formatDuration(soilRemaining));

      Serial.print("NEXT DHT11 WAKE-UP: ");
      Serial.println(formatDuration(dhtInterval));

      Serial.println("Returning to sleep...");

      Serial.flush();

      nextDHTWake += dhtInterval;
    }
  }

  // Final scheduled soil-check wake-up
  Serial.println();
  Serial.println("================================");
  Serial.println("SOIL CHECK WAKE-UP");
  Serial.println("================================");

  bool dhtValid = readDHT();

  latestSoilADC = readSoilADC();

  printSensorReadings();

  if (dhtValid) {
    lastDisplayedTemperature = latestTemperature;
    lastDisplayedVPD = latestVPD;
  }

  Serial.println();

  printCSVHeader();

  printCSVRow(
    soilSleep,
    latestSoilADC,
    0,
    0,
    0,
    "SOIL CHECK"
  );

  Serial.println();

  if (latestSoilADC >= TARGET_ADC) {

    // Main loop starts watering and announces once
    wateringMessagePrinted = false;

  } else {

    Serial.println("WATERING NOT REQUIRED");
  }

  Serial.flush();
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  Serial.begin(9600);

  pinMode(SOIL_PIN, INPUT);
  pinMode(FLOW_PIN, INPUT_PULLUP);
  pinMode(RELAY_PIN, OUTPUT);

  digitalWrite(RELAY_PIN, RELAY_OFF);

  attachInterrupt(
    digitalPinToInterrupt(FLOW_PIN),
    flowISR,
    FALLING
  );

  dht.begin();

  delay(2000);

  latestSoilADC = readSoilADC();
  readDHT();

  lastDisplayedTemperature = latestTemperature;
  lastDisplayedVPD = latestVPD;

  Serial.println();
  Serial.println("================================");
  Serial.println("       IRRIGATION SYSTEM TEST");
  Serial.println("================================");
  Serial.println();

  Serial.println("STARTUP SENSOR READINGS");

  printSensorReadings();

  Serial.println();

  if (latestSoilADC >= TARGET_ADC) {

    Serial.println("WATERING REQUIRED");
    wateringMessagePrinted = true;

  } else {

    Serial.println("WATERING NOT REQUIRED");
    Serial.println("PUMP OFF");
  }

  Serial.println();
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {

  if (faultLocked) {

    waitForRecheckCommand();

    if (faultLocked) {
      delay(50);
    }

    return;
  }

  if (latestSoilADC >= TARGET_ADC) {

    runWatering(true);
    return;
  }

  enterAdaptiveSleep();
}
