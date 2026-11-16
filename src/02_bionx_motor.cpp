#include "02_bionx_motor.h"
#include "05_can_functions.h"
#include "10_bionxregg.h"
#include "08_uartdisplay.h"
#include "09_project_config.h"
#include "freertos/timers.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

#define BUTTON_PIN_8 6
#define BUTTON_PIN_20 10

ButtonState button;

struct BionxMotorState motorState = {
  .assistLevel = 100,
  .motorSpeed = 0,
  .motorPower = 0,
  .motorTemperature = 0,
  .motorStatus = 0,
  .motorVoltage = 0,
  .gauge = 0,
  .rekupLevel = 0,
  .level = 0,
  .motorlevel = 0,
  .light = false,
  .rawTorque = 0,
  .maxMotorCurrent = 0,
  .currentMotorPower = 0
};

const TickType_t REKUP_RAMP_TIME_MS = 500;
TickType_t rekupStartTime = 0;
bool rekupActive = false;
TickType_t lastActivityTime = 0;

bool batteryConnected = false;

extern bool configMode;

// ---------------------------------------------------------
// Config-Mode Testzustand (nur vom Web-UI gesetzt)
// ---------------------------------------------------------
volatile int16_t configAssistLevel = 0;
volatile bool configAssistEnabled = false;
volatile uint8_t configRegenLimit = 30;
volatile int16_t configTargetLevel = 0;
volatile bool configBrakePressed = false;

// Zentrale Schreibberechtigung:
// 0 = niemand (sicher), 1 = torqueTask, 2 = configActuatorTask (Slider)
volatile uint8_t controlSource = 0;

void setupBionx() {
  uint16_t softwareVersion = 0;
  canMotorOnline = false;
  canWasOnline = false;
  canBatteryOnline = false;

  pinMode(BUTTON_PIN_8, INPUT_PULLUP);
  pinMode(BUTTON_PIN_20, INPUT_PULLUP);

  // Nur wenige Testversuche: 3 statt 11
  for (int i = 0; i < 3; i++) {
    if (readBionxRegister(BXID_MOTOR, BXR_MOTOR_SWVERS, &softwareVersion)) {
      canMotorOnline = true;
      canWasOnline = true;
      break;
    }
    delay(100);
  }

  if (canMotorOnline) {
    DBG_PRINTF("[CAN] Motor online, SW-Version: %u\n", softwareVersion);
  } else {
    DBG_PRINTLN("[CAN] Motor offline - Dashboard laeuft im Diagnosemodus");
  }

  // Battery-Check: 3 Versuche
  batteryConnected = false;
  for (int i = 0; i < 3; i++) {
    if (writeBionxRegister(ID_BATTERY, REG_BATTERY_CONFIG_ACCESSORY_ENABLED, 0x01)) {
      batteryConnected = true;
      canBatteryOnline = true;
      break;
    }
    delay(100);
  }

  if (!batteryConnected) {
    DBG_PRINTLN("[CAN] Keine Verbindung zu ID_Battery. KeepAlive deaktiviert.");
  } else {
    DBG_PRINTLN("[CAN] Verbindung zu ID_Battery hergestellt.");
  }

  // Maximalstrom nur bei erfolgreichem Motor-Read
  uint16_t currentHi = 0;
  uint16_t currentLo = 0;

  if (canMotorOnline &&
      readBionxRegister(BXID_MOTOR, REG_MOTOR_CONFIG_MAX_DISCHARGE_HI, &currentHi) &&
      readBionxRegister(BXID_MOTOR, REG_MOTOR_CONFIG_MAX_DISCHARGE_LO, &currentLo)) {
    motorState.maxMotorCurrent = (currentHi << 8) | currentLo;
  } else {
    motorState.maxMotorCurrent = 0;
  }

  DBG_PRINTF("[CAN] Maximaler Motor Strom: %u\n", motorState.maxMotorCurrent);
  motorState.wheelCircMm = 2100;  // Fallback, bis der Motor geantwortet hat
  if (!(canMotorOnline && readWheelCirc())) {
    wheelCircReload = true;       // statusTask holt es nach, sobald der Motor da ist
  }
  DBG_PRINTF("[CAN] Radumfang: %u mm\n", motorState.wheelCircMm);
}

// Radumfang (Reg 0x44/0x45, mm) aus dem Motor lesen.
// Nur plausible Werte (1000..3000 mm) werden uebernommen.
volatile bool wheelCircReload = false;

bool readWheelCirc() {
  uint16_t circHi = 0, circLo = 0;
  if (!readBionxRegister(BXID_MOTOR, REG_MOTOR_GEOMETRY_CIRC_HI, &circHi) ||
      !readBionxRegister(BXID_MOTOR, REG_MOTOR_GEOMETRY_CIRC_LO, &circLo)) {
    return false;
  }
  uint16_t circ = (circHi << 8) | circLo;
  if (circ < 1000 || circ > 3000) return false;
  motorState.wheelCircMm = circ;
  return true;
}

// Temperatur-Drosselung: bis 70 °C volle Leistung, dann linear bis 0 % bei 90 °C.
// Werte ueber 150 °C gelten als Lesefehler und drosseln nicht.
volatile uint8_t tempDeratePercent = 100;

uint8_t calcTempDeratePercent(uint16_t tempC) {
  constexpr uint16_t TEMP_DERATE_START = 70;
  constexpr uint16_t TEMP_DERATE_END = 90;
  constexpr uint16_t TEMP_PLAUSIBLE_MAX = 150;

  if (tempC > TEMP_PLAUSIBLE_MAX) return 100;
  if (tempC <= TEMP_DERATE_START) return 100;
  if (tempC >= TEMP_DERATE_END) return 0;
  return (uint8_t)((TEMP_DERATE_END - tempC) * 100 / (TEMP_DERATE_END - TEMP_DERATE_START));
}

static uint32_t filteredVoltage = 54000UL;  // mV
static bool filteredVoltageValid = false;   // erst mit echtem Messwert starten

// Akkustand 0..100 % aus Spannung in mV (Ganzzahl, Q8-Rundung)
// Kennlinie: 38,0..44,0 V -> 0..15 %, 44,0..51,5 V -> 15..90 %, 51,5..53,6 V -> 90..100 %
// Tiefpass: neu = (290 * alt + 10 * Messung) / 300  (Aufruf alle ~350 ms)
uint8_t calculateBatteryLevel(uint32_t Voltage) {
  constexpr int FILTER_SCALE = 300;
  constexpr int ALPHA = 10;
  constexpr uint32_t BATTERY_VOLTAGE_MIN = 38000UL;
  constexpr uint32_t BATTERY_VOLTAGE_MAX = 53600UL;
  constexpr uint32_t UPPER_LINEAR_START = 51500UL;
  constexpr uint32_t LOWER_LINEAR_END = 44000UL;

  // Erster plausibler Messwert setzt den Filter direkt (keine 30 s Einschwingen ab 54 V)
  if (!filteredVoltageValid && Voltage >= 30000UL && Voltage <= 60000UL) {
    filteredVoltage = Voltage;
    filteredVoltageValid = true;
  }
  filteredVoltage = ((FILTER_SCALE - ALPHA) * filteredVoltage + ALPHA * Voltage) / FILTER_SCALE;

  if (filteredVoltage >= BATTERY_VOLTAGE_MAX) return 100;
  if (filteredVoltage <= BATTERY_VOLTAGE_MIN) return 0;

  if (filteredVoltage >= UPPER_LINEAR_START) {
    uint32_t diff = filteredVoltage - UPPER_LINEAR_START;
    uint32_t resultQ8 = (diff * 10 << 8) / (BATTERY_VOLTAGE_MAX - UPPER_LINEAR_START);
    return 90 + (uint8_t)((resultQ8 + 128) >> 8);
  } else if (filteredVoltage >= LOWER_LINEAR_END) {
    uint32_t diff = filteredVoltage - LOWER_LINEAR_END;
    uint32_t resultQ8 = (diff * 75 << 8) / (UPPER_LINEAR_START - LOWER_LINEAR_END);
    return 15 + (uint8_t)((resultQ8 + 128) >> 8);
  } else {
    uint32_t diff = filteredVoltage - BATTERY_VOLTAGE_MIN;
    uint32_t resultQ8 = (diff * 15 << 8) / (LOWER_LINEAR_END - BATTERY_VOLTAGE_MIN);
    return (uint8_t)((resultQ8 + 128) >> 8);
  }
}

void torqueTask(void *parameter) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(4);
  static TickType_t lastWriteTime = 0;
  static int16_t lastwrittenLevel = 0;

  static int errorCounter = 0;
  static TickType_t errorBlockStart = 0;
  const int ERROR_THRESHOLD = 20;
  const TickType_t ERROR_BLOCK_TIME = pdMS_TO_TICKS(10000);

  while (1) {
    TickType_t currentTime = xTaskGetTickCount();

    // ---- Gate: Nur aktiv wenn controlSource == torqueTask und Motor online ----
    if (controlSource != 1 || !canMotorOnline) {
      // Einmalig 0 schreiben beim Deaktivieren (sicherer Uebergang)
      if (lastwrittenLevel != 0 && canMotorOnline) {
        writeBionxRegister(BXID_MOTOR, REG_MOTOR_ASSIST_LEVEL, 0);
      }
      lastwrittenLevel = 0;
      rekupActive = false;
      motorState.rekupLevel = 0;
      vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));
      continue;
    }

    bool brakeLeftPressed = digitalRead(BUTTON_PIN_8) == LOW;
    bool brakeRightPressed = digitalRead(BUTTON_PIN_20) == LOW;
    bool brakePressed = brakeLeftPressed || brakeRightPressed;

    if (brakePressed) {
      if (!rekupActive) {
        rekupStartTime = currentTime;
        rekupActive = true;
        DBG_PRINTLN("[TORQUE] Rekup Modus gestartet");
      }
      TickType_t elapsed = (currentTime - rekupStartTime) * portTICK_PERIOD_MS;
      if (elapsed > REKUP_RAMP_TIME_MS) elapsed = REKUP_RAMP_TIME_MS;

      if (motorState.rekupLevel <= 0) {
        motorState.rekupLevel = (int16_t)((-(int32_t)elapsed * 100) / (int32_t)REKUP_RAMP_TIME_MS);
      }
    } else {
      rekupActive = false;
      motorState.rekupLevel = 0;
    }

    if (motorState.rawTorque > TORQUE_THRESHOLD_LOW) {
      lastActivityTime = currentTime;
    }

    if (errorCounter >= ERROR_THRESHOLD) {
      if ((currentTime - errorBlockStart) >= ERROR_BLOCK_TIME) {
        errorCounter = 0;
      } else {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        continue;
      }
    }

    uint16_t rawTorque = 0;
    readBionxRegister(BXID_MOTOR, REG_MOTOR_TORQUE_GAUGE_VALUE, &rawTorque);
    motorState.rawTorque = rawTorque;
    motorState.motorlevel = processTorque(rawTorque);
    errorCounter = 0;

    if ((currentTime - lastWriteTime) >= pdMS_TO_TICKS(25)) {
      int16_t targetLevel = 0;

      if (motorState.rekupLevel < 0) {
        targetLevel = motorState.rekupLevel * 64 / 150;
      } else if (motorState.motorlevel > 0) {
        targetLevel = motorState.motorlevel;
      }

      if (targetLevel != 0 || lastwrittenLevel != 0) {
        writeBionxRegister(BXID_MOTOR, REG_MOTOR_ASSIST_LEVEL, targetLevel);
        lastWriteTime = currentTime;
        lastwrittenLevel = targetLevel;
      }
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void buttonTask(void *parameter) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(30);
  while (1) {
    int16_t newLevel = handleButton(motorState.assistLevel, motorState.light, motorState.rekupLevel);
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void keepAliveTask(void *parameter) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(500);

  while (1) {
    if (!batteryConnected) {
      vTaskDelayUntil(&xLastWakeTime, xFrequency);
      continue;
    }
    TickType_t currentTime = xTaskGetTickCount();
    static TickType_t lastAliveTime = 0;
    if ((currentTime - lastAliveTime) >= pdMS_TO_TICKS(400)) {
      writeBionxRegister(ID_BATTERY, REG_BATTERY_CONFIG_POWER_VOLTAGE_ENABLE, 0x01);
      lastAliveTime = currentTime;
    }
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Telemetrie + Display - laeuft in NORMAL und CONFIG Mode
// Round-Robin: 1 CAN-Read pro 50 ms, 7 Cases
void statusTask(void *parameter) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50);

  static int caseCounter = 0;
  uint16_t voltageHigh = 0, voltageLow = 0;

  while (1) {
    switch (caseCounter) {
      case 0:
        readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_POWER_METER, &motorState.motorPower);
        break;
      case 1:
        readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_MAIN, &motorState.motorStatus);
        break;
      case 2:
        readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_POWER_VOLTAGE_HI, &voltageHigh);
        break;
      case 3:
        readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_POWER_VOLTAGE_LO, &voltageLow);
        motorState.motorVoltage = (voltageHigh << 8) | voltageLow;
        motorState.currentMotorPower = (motorState.motorVoltage / 1000 * motorState.maxMotorCurrent / 1000 * motorState.motorPower) / 100;
        break;
      case 4:
        readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_SPEED, &motorState.motorSpeed);
        if (motorState.motorSpeed > 0) {
          lastActivityTime = xTaskGetTickCount();
        }
        break;
      case 5:
        if (readBionxRegister(BXID_MOTOR, REG_MOTOR_STATUS_TEMPERATURE, &motorState.motorTemperature)) {
          tempDeratePercent = calcTempDeratePercent(motorState.motorTemperature);
        }
        {
          int16_t batterylevel = calculateBatteryLevel(motorState.motorVoltage);
          updateDisplay(motorState.assistLevel, motorState.rekupLevel, motorState.motorSpeed,
                        motorState.motorStatus, batterylevel, motorState.motorlevel, motorState.light);
        }
        break;
      case 6:
        if (wheelCircReload && canMotorOnline) {
          // Radumfang nachladen (Motor war beim Start offline oder Wert im Dashboard geaendert)
          if (readWheelCirc()) {
            wheelCircReload = false;
            DBG_PRINTF("[CAN] Radumfang nachgeladen: %u mm\n", motorState.wheelCircMm);
          }
        } else {
          // Torque-Rohwert fuer Dashboard (Regelung liest selbst schneller)
          readBionxRegister(BXID_MOTOR, REG_MOTOR_TORQUE_GAUGE_VALUE, &motorState.rawTorque);
        }
        break;
    }

    caseCounter = (caseCounter + 1) % 7;
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Torque-Rohwert -> Motorlevel (0..64 bei Assist 150), komplett Festkomma Q16.16.
// Alle Gleitkomma-Literale unten werden vom Compiler zu Ganzzahlen ausgerechnet,
// zur Laufzeit gibt es keine Float-Operation.
//
//   raw > 15      : schneller IIR, alpha = 983/65536  (~1,5 %)
//   raw > 2       : langsamer IIR, alpha =   6/65536  (~0,01 %)
//   sonst         : Abklingen alle 5 ms mit Faktor DECAY_SLOW (0,99)
//
// Hinweis Abklingen: der Term (DECAY_RANGE * filtered) >> 40 ist bei realen
// Torque-Werten (filtered < 2^26) immer 0. Wirksam ist daher konstant 0,99 pro 5 ms
// (Halbwertszeit ~345 ms). So faehrt sich das Rad aktuell, bewusst so gelassen.
uint16_t processTorque(uint16_t rawTorque) {
  constexpr int Q16_SHIFT = 16;
  constexpr int Q16_SCALE = 65536;
  constexpr uint32_t ALPHA_SLOW = (uint32_t)(0.0001 * 65536);  // = 6
  constexpr uint32_t ALPHA_FAST = (uint32_t)(0.015 * 65536);   // = 983
  constexpr uint32_t DECAY_SLOW = (uint32_t)(0.99 * 65536);    // = 64880, langsames Abklingen
  constexpr uint32_t DECAY_FAST = (uint32_t)(0.8 * 65536);     // = 52428, schnelles Abklingen
  constexpr uint32_t DECAY_RANGE = DECAY_SLOW - DECAY_FAST;
  const TickType_t DECAY_INTERVAL = pdMS_TO_TICKS(5);

  static int32_t filtered = 0;
  static TickType_t lastDecay = 0;

  int32_t torque = (int32_t)rawTorque << Q16_SHIFT;

  if (torque >= (TORQUE_THRESHOLD_HIGH << Q16_SHIFT)) {
    int64_t temp = (int64_t)torque * ALPHA_FAST +
                   (int64_t)filtered * (Q16_SCALE - ALPHA_FAST);
    filtered = (int32_t)((temp + (1 << 15)) >> Q16_SHIFT);
  } else if (torque >= (TORQUE_THRESHOLD_LOW << Q16_SHIFT)) {
    int64_t temp = (int64_t)torque * ALPHA_SLOW +
                   (int64_t)filtered * (Q16_SCALE - ALPHA_SLOW);
    filtered = (int32_t)((temp + (1 << 15)) >> Q16_SHIFT);
  } else {
    if ((xTaskGetTickCount() - lastDecay) >= DECAY_INTERVAL) {
      int64_t decay = DECAY_SLOW - ((DECAY_RANGE * (int64_t)filtered) >> 40);
      decay = (decay > DECAY_SLOW) ? DECAY_SLOW :
              (decay < DECAY_FAST) ? DECAY_FAST : decay;

      int64_t temp = (int64_t)filtered * decay;
      filtered = (int32_t)((temp + (1 << 15)) >> Q16_SHIFT);
      lastDecay = xTaskGetTickCount();
    }
  }

  // Skalierung mit Unterstuetzungsstufe (Eco 50 / Drive 100 / Sport 150), Q16 -> Ganzzahl
  int32_t gauge = (int32_t)((filtered * motorState.assistLevel / 150) >> 16);

  // Unterspannungs-Drosselung: unter 43 V linear runter bis 50 % bei 39 V
  if (motorState.motorVoltage < 43000 && motorState.motorVoltage > 0) {
    if (motorState.motorVoltage <= 39000) {
      gauge = gauge * 50 / 100;
    } else {
      int32_t factor = 50 + (motorState.motorVoltage - 39000) * 50 / 4000;
      gauge = gauge * factor / 100;
    }
  }

  // Temperatur-Drosselung (Faktor wird im statusTask aus der Motortemperatur berechnet)
  const uint8_t tempPct = tempDeratePercent;
  if (tempPct < 100) {
    gauge = gauge * tempPct / 100;
  }

  return (uint16_t)(gauge);
}

// ---------------------------------------------------------
// Config-Mode: Slider-Assistenz + Bremse mit Rampen-Reku
// Schreibt nur wenn controlSource == 2 UND CAN online
// ---------------------------------------------------------
void configActuatorTask(void *parameter) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10);

  TickType_t brakeStart = 0;
  TickType_t lastCanWrite = 0;
  bool brakeWasPressed = false;
  int16_t lastSent = 32767;

  while (true) {
    const TickType_t now = xTaskGetTickCount();

    // ---- Gate: Nur aktiv wenn controlSource == Slider und Motor online ----
    if (controlSource != 2 || !canMotorOnline) {
      configTargetLevel = 0;
      configBrakePressed = false;
      brakeWasPressed = false;
      lastSent = 32767;
      vTaskDelayUntil(&lastWake, period);
      continue;
    }

    const bool brakeLeft = digitalRead(BUTTON_PIN_8) == LOW;
    const bool brakeRight = digitalRead(BUTTON_PIN_20) == LOW;
    const bool brakePressed = brakeLeft || brakeRight;

    int16_t targetLevel = 0;

    if (brakePressed) {
      if (!brakeWasPressed) {
        brakeStart = now;
        brakeWasPressed = true;
      }

      uint32_t elapsedMs = (now - brakeStart) * portTICK_PERIOD_MS;
      if (elapsedMs > REKUP_RAMP_TIME_MS) elapsedMs = REKUP_RAMP_TIME_MS;

      const int16_t rekupPercent =
          (int16_t)(-((int32_t)elapsedMs * configRegenLimit / REKUP_RAMP_TIME_MS));

      targetLevel = rekupPercent * 64 / 150;
    } else {
      brakeWasPressed = false;
      targetLevel = configAssistEnabled ? configAssistLevel : 0;
    }

    configTargetLevel = targetLevel;
    configBrakePressed = brakePressed;

    if (targetLevel != lastSent ||
        (now - lastCanWrite) >= pdMS_TO_TICKS(100)) {
      writeBionxRegister(BXID_MOTOR, REG_MOTOR_ASSIST_LEVEL,
                         static_cast<uint16_t>(targetLevel));
      lastSent = targetLevel;
      lastCanWrite = now;
    }

    vTaskDelayUntil(&lastWake, period);
  }
}
