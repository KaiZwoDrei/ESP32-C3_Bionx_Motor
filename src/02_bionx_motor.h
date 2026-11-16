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

// Torque-Schwellen (Rohwert Reg 0x21, 1 LSB = 1.5625 %)
// > HIGH: schneller Filter, > LOW: langsamer Filter, darunter: Abklingen
const int32_t TORQUE_THRESHOLD_HIGH = 15;
const int32_t TORQUE_THRESHOLD_LOW = 2;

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

// Radumfang: true = statusTask liest Reg 0x44/0x45 neu (z.B. nach Aenderung im Dashboard)
extern volatile bool wheelCircReload;

// Temperatur-Drosselung in % (100 = keine Drosselung)
extern volatile uint8_t tempDeratePercent;

// Funktionsdeklarationen
void setupBionx();
bool readWheelCirc();
uint8_t calcTempDeratePercent(uint16_t tempC);
uint8_t calculateBatteryLevel(uint32_t Voltage);
uint16_t processTorque(uint16_t rawTorque);
