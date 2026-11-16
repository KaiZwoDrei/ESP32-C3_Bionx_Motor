// ============================================================
// 05_can_functions.cpp
// CAN-Bus Kommunikation mit Mutex-geschütztem Zugriff
// ============================================================
#include "05_can_functions.h"
#include "09_project_config.h"
#include "02_bionx_motor.h"
#include <esp32_can.h>
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include <esp32-hal-timer.h>

#include "10_bionxregg.h"

// --- Mutex für exklusiven Bus-Zugriff ---
SemaphoreHandle_t canMutex = NULL;
static uint32_t mutexBlockCount = 0;

// --- Fehlerzähler für aufeinanderfolgende Lesefehler ---
static volatile int consecutiveReadErrors = 0;
#define CAN_RESET_THRESHOLD 5
#define CAN_OFFLINE_THRESHOLD 3   // erst nach 3 Fehlern "offline"

// --- CAN-Online-Status ---
volatile bool canMotorOnline = false;
volatile bool canWasOnline = false;
volatile bool canBatteryOnline = false;

// --- Fehleranzeige-Variablen (von 08_uartdisplay.cpp gelesen) ---
volatile uint8_t can_display_error_code = 0;
volatile uint32_t can_error_display_until_ms = 0;

// --- Diagnose-Zaehler (nur Statistik, beeinflussen die Kommunikation nicht) ---
volatile uint32_t canStatReadOk = 0;
volatile uint32_t canStatReadFail = 0;
volatile uint32_t canStatMutexTimeout = 0;
volatile uint32_t canStatResets = 0;
volatile uint8_t  canStatLastError = 0;

// --- Interner Fehlercode-Setter ---
static void set_can_error_display(uint8_t code) {
  can_display_error_code = code;
  canStatLastError = code;
  can_error_display_until_ms = (uint32_t)millis() + 5000UL;
  DBG_PRINTF("[CAN] Fehlercode %d wird 5s angezeigt\n", code);
}

// ============================================================
// setupCAN
// ============================================================
void setupCAN() {
  CAN0.setCANPins(GPIO_NUM_0, GPIO_NUM_1);
  CAN0.begin(125000);
  CAN0.watchFor(0x08, 0x7FF);
  canMutex = xSemaphoreCreateMutex();
  DBG_PRINTLN("[CAN] Initialisiert");
}

// ============================================================
// canbus_reset
// ============================================================
void canbus_reset() {
  DBG_PRINTLN("[CAN] === RESET wird durchgeführt ===");
  canStatResets++;

  if (xSemaphoreTake(canMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    CAN0.disable();
    vTaskDelay(pdMS_TO_TICKS(80));
    CAN0.setCANPins(GPIO_NUM_0, GPIO_NUM_1);
    CAN0.begin(125000);
    vTaskDelay(pdMS_TO_TICKS(50));
    CAN0.watchFor(0x08, 0x7FF);

    consecutiveReadErrors = 0;
    xSemaphoreGive(canMutex);
    DBG_PRINTLN("[CAN] Reset abgeschlossen, Bus wieder aktiv");
  } else {
    DBG_PRINTLN("[CAN] Reset: Mutex-Timeout");
    CAN0.disable();
    vTaskDelay(pdMS_TO_TICKS(100));
    CAN0.setCANPins(GPIO_NUM_0, GPIO_NUM_1);
    CAN0.begin(125000);
    vTaskDelay(pdMS_TO_TICKS(50));
    CAN0.watchFor(0x08, 0x7FF);
    consecutiveReadErrors = 0;
    DBG_PRINTLN("[CAN] Erzwungener Reset abgeschlossen");
  }
}

// ============================================================
// canWatchdogTask (nur Normalmode, mit Reset-Cooldown)
// ============================================================
void canWatchdogTask(void *pvParameters) {
  static uint32_t resetCount = 0;
  static TickType_t lastResetTime = 0;
  const TickType_t RESET_COOLDOWN = pdMS_TO_TICKS(10000);

  while (true) {
    vTaskDelay(pdMS_TO_TICKS(500));

    twai_status_info_t status;
    if (twai_get_status_info(&status) == ESP_OK) {
      bool busOff = (status.state == TWAI_STATE_BUS_OFF);
      bool stopped = (status.state == TWAI_STATE_STOPPED);

      if (busOff || stopped) {
        resetCount++;
        DBG_PRINTF("[CAN-WDT] BUS_OFF/STOPPED erkannt! Reset #%lu\n", resetCount);
        set_can_error_display(busOff ? 10 : 2);
        canbus_reset();
        lastResetTime = xTaskGetTickCount();
        continue;
      }

      if (status.tx_error_counter > 96 || status.rx_error_counter > 96) {
        DBG_PRINTF("[CAN-WDT] Warnung: TX-Err=%d RX-Err=%d\n",
                   status.tx_error_counter, status.rx_error_counter);
      }
    }

    bool resetAllowed =
        (xTaskGetTickCount() - lastResetTime) >= RESET_COOLDOWN;

    if (consecutiveReadErrors >= CAN_RESET_THRESHOLD && resetAllowed) {
      resetCount++;
      DBG_PRINTF("[CAN-WDT] %d Lesefehler in Folge -> Reset #%lu\n",
                 consecutiveReadErrors, resetCount);
      set_can_error_display(3);
      canbus_reset();
      lastResetTime = xTaskGetTickCount();
    }

    if (can_display_error_code != 0 &&
        (uint32_t)millis() >= can_error_display_until_ms) {
      can_display_error_code = 0;
    }
  }
}

// ============================================================
// readBionxRegister
// ============================================================
bool readBionxRegister(int canId, uint16_t address, uint16_t *result) {
  if (canMutex == NULL) return false;

  bool readSuccess = false;
  static uint32_t lastErrorLogMs = 0;

  if (xSemaphoreTake(canMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    CAN_FRAME txFrame;
    txFrame.rtr = 0;
    txFrame.id = canId;
    txFrame.extended = false;
    txFrame.length = 2;
    txFrame.data.uint8[0] = 0;
    txFrame.data.uint8[1] = address;

    CAN0.sendFrame(txFrame);

    // Veraltete Frames verwerfen
    CAN_FRAME dummyFrame;
    while (CAN0.read(dummyFrame)) {}

    TickType_t startTime = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(4);

    while ((xTaskGetTickCount() - startTime) < timeout) {
      if (CAN0.read(txFrame) &&
          txFrame.data.uint8[0] == 0 &&
          txFrame.data.uint8[1] == address) {
        *result = (txFrame.data.uint8[2] << 8) | txFrame.data.uint8[3];
        readSuccess = true;
        break;
      }
      taskYIELD();
    }

    xSemaphoreGive(canMutex);
  } else {
    canStatMutexTimeout++;
    mutexBlockCount++;
    if (mutexBlockCount >= 1000) {
      DBG_PRINTLN("[CAN] Mutex 1000x blockiert!");
      mutexBlockCount = 0;
    }
  }

  // Fehler zählen + Online-Status mit Hysterese
  if (readSuccess) {
    canStatReadOk++;
    consecutiveReadErrors = 0;
    canMotorOnline = true;
    canWasOnline = true;
  } else {
    canStatReadFail++;
    consecutiveReadErrors++;

    // Erst nach CAN_OFFLINE_THRESHOLD Fehlern als offline werten
    if (consecutiveReadErrors >= CAN_OFFLINE_THRESHOLD) {
      canMotorOnline = false;
    }

    // Gedrosseltes Loggen (max 1x pro Sekunde)
    if (millis() - lastErrorLogMs >= 1000) {
      lastErrorLogMs = millis();
      DBG_PRINTF("[CAN] Offline / letzter Read: 0x%02X (%s), Fehler: %d\n",
                 address, getMotorText(address), consecutiveReadErrors);
    }
  }

  return readSuccess;
}

// ============================================================
// writeBionxRegister (mutex-geschützt)
// ============================================================
bool writeBionxRegister(int canId, uint16_t address, uint16_t value) {
  if (canMutex == NULL) return false;

  if (xSemaphoreTake(canMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
    return false;
  }

  CAN_FRAME txFrame;
  txFrame.rtr = 0;
  txFrame.id = canId;
  txFrame.extended = false;
  txFrame.length = 4;
  txFrame.data.uint8[0] = 0;
  txFrame.data.uint8[1] = address;
  txFrame.data.uint8[2] = (value >> 8) & 0xFF;
  txFrame.data.uint8[3] = value & 0xFF;

  bool result1 = CAN0.sendFrame(txFrame);
  bool result2 = CAN0.sendFrame(txFrame);

  xSemaphoreGive(canMutex);

  return result1 || result2;
}
