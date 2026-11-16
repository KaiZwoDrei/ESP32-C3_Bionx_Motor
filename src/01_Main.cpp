// Includes
#include "02_bionx_motor.h"
#include "05_can_functions.h"
#include "08_uartdisplay.h"
#include "09_project_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include <WiFi.h>
#include <DNSServer.h>
#include "07_web_dashboard.h"

// Globale Task Handles und Synchronisationsobjekte
TaskHandle_t torqueTaskHandle = NULL;
TaskHandle_t buttonTaskHandle = NULL;
SemaphoreHandle_t uartSemaphore;
EventGroupHandle_t taskEventGroup;

// Betriebsmodi
bool configMode = false; // Config/WiFi-Modus (Button 5s beim Boot)
bool wifiActive = false; // WiFi läuft

// DNS-Server für Captive Portal (nur im AP-Modus aktiv)
DNSServer dnsServer;

// Mongoose Webserver Task (nur im Config-Mode)
void mongooseTask(void *pvParameters) {
  while (true) {
    dnsServer.processNextRequest();  // Captive-Portal-DNS abarbeiten
    web_dashboard_poll();
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// Setup-Funktion zur Initialisierung aller Komponenten
void setup() {
  Serial.begin(115200);

  // Boot-Abfrage: Button (GPIO4) 5s halten fuer CONFIG MODE
  pinMode(4, INPUT_PULLUP);

  const uint32_t WAIT_MS = 5000;
  uint32_t start = millis();
  bool stillPressed = true;

  DBG_PRINTLN("Boot-Check: Halte Button (GPIO4) 5 Sekunden fuer CONFIG MODE...");

  while (millis() - start < WAIT_MS) {
    if (digitalRead(4) != LOW) {
      stillPressed = false;
      break;
    }
    delay(50);
  }

  if (stillPressed) {
    configMode = true;
    DBG_PRINTLN("*** CONFIG MODE: WiFi AP aktiviert ***");
  } else {
    configMode = false;
    DBG_PRINTLN("*** NORMAL MODE: ohne WiFi ***");
  }

  // WLAN nur im CONFIG MODE - immer eigener Access Point
  if (configMode) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("BionX_Setup", "bionx1234");

    // Captive Portal: ALLE DNS-Anfragen auf unsere IP leiten
    dnsServer.start(53, "*", WiFi.softAPIP());

    wifiActive = true;
    DBG_PRINT("[WiFi] AP gestartet: SSID=BionX_Setup, IP=");
    DBG_PRINTLN(WiFi.softAPIP());

    web_dashboard_init();
    mg_log_set(MG_LL_ERROR);
    DBG_PRINTLN("Mongoose dashboard started on port 80");
  } else {
    DBG_PRINTLN("WiFi not enabled, running without WiFi");
  }

  // Peripherie Setup (IMMER)
  setupCAN();
  setupBionx();
  uartSemaphore = xSemaphoreCreateMutex();
  taskEventGroup = xEventGroupCreate();
  setupDisplay();

  // NORMAL MODE: Fahrregelung; CONFIG MODE: Dashboard + kontrollierter Test
  if (!configMode) {
    DBG_PRINTLN("Starte Motor-Control Tasks (NORMAL MODE)...");
    controlSource = 1;  // torqueTask ist Schreibquelle

    xTaskCreatePinnedToCore(torqueTask, "Torque", TASK_STACK_SIZE, NULL, TASK_PRIO_TORQUE, NULL, 0);
    xTaskCreatePinnedToCore(keepAliveTask, "KeepAlive", TASK_STACK_SIZE, NULL, TASK_PRIO_TORQUE, NULL, 0);
    xTaskCreatePinnedToCore(statusTask, "Status", 3072, NULL, TASK_PRIO_STATUS, NULL, 0);
    xTaskCreatePinnedToCore(buttonTask, "Button", TASK_STACK_SIZE, NULL, TASK_PRIO_BUTTON, NULL, 0);
    xTaskCreatePinnedToCore(canWatchdogTask, "CANWatch", TASK_STACK_SIZE * 2, NULL, configMAX_PRIORITIES - 1, NULL, 0);
  } else {
    DBG_PRINTLN("Config Mode: Starte Dashboard/Diagnose-Tasks");
    controlSource = 2;  // Slider ist Default-Schreibquelle (sicher)

    // statusTask: Telemetrie + Display (Round-Robin, 1 Read/50ms)
    xTaskCreatePinnedToCore(statusTask, "Status", 3072, NULL, TASK_PRIO_STATUS, NULL, 0);

    // configActuatorTask: Slider + Bremse/Reku (10ms)
    xTaskCreatePinnedToCore(configActuatorTask, "CfgActuator", 4096, NULL, 1, NULL, 0);

    // torqueTask: im Config-Mode auch gestartet, aber per Gate inaktiv
    // (wird aktiv wenn controlSource per Web auf 1 umgeschaltet wird)
    xTaskCreatePinnedToCore(torqueTask, "Torque", TASK_STACK_SIZE, NULL, TASK_PRIO_TORQUE, NULL, 0);

    // keepAliveTask nur wenn Batterie erkannt wurde
    if (batteryConnected) {
      xTaskCreatePinnedToCore(keepAliveTask, "KeepAlive", TASK_STACK_SIZE, NULL, 1, NULL, 0);
    }

    // canWatchdogTask: NICHT im Config-Mode (Reset-Crash bei Offline-Debugging)
  }

  // Mongoose nur im CONFIG MODE (ESP32-C3: Core 0)
  if (configMode) {
    xTaskCreatePinnedToCore(
      mongooseTask,
      "Mongoose",
      TASK_STACK_SIZE * 4,
      NULL,
      2,
      NULL,
      0
    );
  }
}

// Minimaler Loop
void loop() {
  vTaskDelay(pdMS_TO_TICKS(100));
}
