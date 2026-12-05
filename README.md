This is a programm to connect an esp32 via canbus tranceiver to a BIONX Motor.
To show the Speed and Battery and add Brake functionality a Xiaomi M365 Dashboard can be used.

You need 
1x ESP32-C3

1x Chinese Dashboard clone
![IMG_4050-2839271217](https://github.com/user-attachments/assets/e5ca60f4-7d8f-4e69-aef7-24112fe453c1)

1x Canbus Transceiver SN65HVD230 

> **Note:** The cheap Chinese SN65HVD230 modules did not work at 3.3 V on my bike. Powered from 5 V they run reliably.

1x Buck converter to 12V for the Motor

1x Buck converter to 5V for the Dashboard and ESP32

I added mongoose.ws dashboard to be able to change the settings for debugging and riding setting style.
It updates every second and i want to add most CAN settings to the dashboard so it's possible to change them over the webserver.

![grafik](https://github.com/user-attachments/assets/a93e0927-fc27-4fb2-8f0e-bc443eef5c8a)

## Hardware notes

- **CAN transceiver:** power the SN65HVD230 module from 5 V, not 3.3 V (the China modules did not work at 3.3 V).
- **Battery current shunt:** make sure the shunt does not interrupt the common GND between battery, motor and ESP32. A broken GND path through the shunt stopped the battery from working.

## Config mode

Hold the config button (GPIO4) for 5 s while powering on. The ESP32 then opens the open WiFi `BionX_Setup` (no password) with a captive portal for the dashboard. In normal riding mode WiFi stays off.
