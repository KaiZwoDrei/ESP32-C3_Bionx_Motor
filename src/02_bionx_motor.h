#pragma once
#include <Arduino.h>

// Struktur zur Bündelung aller motorspezifischen CAN-Bus-Daten
struct BionxMotorState {
  int16_t assistLevel;
  uint16_t motorSpeed;
  uint16_t motorPower;
  uint16_t motorTemperature;
  uint16_t motorStatus;
  uint32_t motorVoltage;
  int32_t gauge;
  int16_t rekupLevel;
  int32_t level;
  int16_t motorlevel;
  bool light;
  uint16_t rawTorque;
  uint16_t maxMotorCurrent;
  uint16_t currentMotorPower;
  uint16_t wheelCircMm;   // Radumfang in mm
};
extern struct BionxMotorState motorState;

// Konstanten für Berechnungen und Regler
const int32_t TORQUE_FACTOR = (int32_t)(1.5625 * 65536);
const int32_t PEAK_WEIGHT = (int32_t)(0.8 * 65536);
const int32_t CURVE_WEIGHT = (int32_t)(0.2 * 65536);

#define DECAY_PER_TICK (int32_t)(0.95 * 65536)
#define FIXED_SCALE_16 65536UL

const int32_t TORQUE_THRESHOLD_HIGH = 15;
const int32_t TORQUE_THRESHOLD_LOW = 2;

#define FIXED_SCALE 16777216UL

#define INV_10 ((uint32_t)(FIXED_SCALE / 10))
#define INV_100 ((uint32_t)(FIXED_SCALE / 100))
#define INV_1000 ((uint32_t)(FIXED_SCALE / 1000))
#define INV_51 ((uint32_t)(FIXED_SCALE / 51))

#define MINSPEED 0

#define BATTERY_INV_UPPER_RANGE 165191UL
#define BATTERY_INV_LOWER_RANGE 934734UL

#define IIR_ALPHA (int32_t)(0.05 * 65536)
#define IIR_1MALPHA (int32_t)(0.95 * 65536)

const unsigned long STATUS_INTERVAL = 1000;
const unsigned long PEAK_INTERVAL = 400;

// Task-Deklarationen
void torqueTask(void *parameter);
void statusTask(void *parameter);
void buttonTask(void *parameter);
void keepAliveTask(void *parameter);

// Config-Mode Test-Task
void configActuatorTask(void *parameter);

// Config-Mode Testzustand
extern volatile int16_t configAssistLevel;
extern volatile bool configAssistEnabled;
extern volatile uint8_t configRegenLimit;
extern volatile int16_t configTargetLevel;
extern volatile bool configBrakePressed;

// Zentrale Schreibberechtigung auf REG_MOTOR_ASSIST_LEVEL:
// 0 = niemand (sicher), 1 = torqueTask, 2 = configActuatorTask (Slider)
extern volatile uint8_t controlSource;

// CAN-Online-Status
extern volatile bool canMotorOnline;
extern volatile bool canWasOnline;
extern volatile bool canBatteryOnline;
extern bool batteryConnected;

// Mutex für CAN-Bus Zugriff
extern SemaphoreHandle_t canMutex;

// Geschützte Zugriffe auf Bionx Register mit Mutex
uint8_t safeReadBionxRegister(uint8_t device, uint8_t reg, uint16_t *value);
uint8_t safeWriteBionxRegister(uint8_t device, uint8_t reg, uint16_t value);

// Funktionsdeklarationen
void setupBionx();
uint8_t calculateBatteryLevel(uint32_t Voltage);
uint16_t processTorque(uint16_t rawTorque);

void printTaskStats();
