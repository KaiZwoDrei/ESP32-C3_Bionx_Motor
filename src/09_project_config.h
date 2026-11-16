#pragma once

// Serielle Diagnose global schalten:
// 0 = Fahrbetrieb, keine Debug-Ausgaben
// 1 = Boot-/Zustandsmeldungen
// 2 = zusätzlich gedrosselte Live-Diagnose
#define DEBUG_SERIAL 1

#if DEBUG_SERIAL > 0
  #define DBG_PRINTLN(...)  Serial.println(__VA_ARGS__)
  #define DBG_PRINT(...)    Serial.print(__VA_ARGS__)
  #define DBG_PRINTF(...)   Serial.printf(__VA_ARGS__)
#else
  #define DBG_PRINTLN(...)
  #define DBG_PRINT(...)
  #define DBG_PRINTF(...)
#endif

#if DEBUG_SERIAL > 1
  #define DBG_VERBOSE_PRINTF(...)  Serial.printf(__VA_ARGS__)
  #define DBG_VERBOSE_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
  #define DBG_VERBOSE_PRINTF(...)
  #define DBG_VERBOSE_PRINTLN(...)
#endif

// FreeRTOS Core
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// Task Prioritäten
#define TASK_PRIO_TORQUE    1
#define TASK_PRIO_BUTTON    1
#define TASK_PRIO_CAN       1
#define TASK_PRIO_STATUS    1
#define TASK_PRIO_BLE       1
#define TASK_PRIO_DISPLAY   1

// Stack Größen in Bytes (ESP-IDF/Arduino ESP32)
#define TASK_STACK_SIZE      2048
#define STACK_SIZE_TORQUE    2048
#define STACK_SIZE_BUTTON    2048
#define STACK_SIZE_DISPLAY   2048
