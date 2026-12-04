\# Multi-Node Bare-Metal Telemetry \& Edge Security Gateway



A dual-MCU edge telemetry and tamper-monitoring system pairing a bare-metal \*\*STM32F103C8T6 (Blue Pill)\*\* sensor node with an \*\*ESP32S v1.1\*\* Wi-Fi, WebSocket, and MQTT gateway. The STM32 handles deterministic sensor acquisition (MPU-6050 IMU via I2C and dual analog potentiometers via ADC-DMA) and streams CRC-16/MODBUS-protected binary frames at up to 100 Hz over UART. The ESP32 parses incoming frames via a FreeRTOS finite state machine (FSM), dispatches bidirectional command/ACK packets back to the STM32, serves an embedded real-time HTML5 Canvas web dashboard over WebSockets, and publishes telemetry and tamper alerts to the cloud via MQTT.



!\[System Architecture and Stacks](./Architecture%20and%20Stacks.png)



\---



\## Table of Contents

1\. \[System Architecture](#system-architecture)

2\. \[Hardware Bill of Materials (BOM)](#hardware-bill-of-materials-bom)

3\. \[Pinout \& Hardware Wiring](#pinout--hardware-wiring)

4\. \[Software \& Toolchain Requirements](#software--toolchain-requirements)

5\. \[Communication Protocol \& Control Features](#communication-protocol--control-features)

6\. \[Repository Structure](#repository-structure)

7\. \[Build, Flash \& Standalone Operation](#build-flash--standalone-operation)

8\. \[Engineering Troubleshooting \& Resolved Issues Log](#engineering-troubleshooting--resolved-issues-log)



\---



\## System Architecture



\* \*\*Sensor Node (`stm32\_secure\_sensor\_node` — STM32F103C8T6):\*\*

&#x20; \* Polls an \*\*MPU-6050\*\* 6-axis IMU over `I2C1` for accelerometer and gyroscope data.

&#x20; \* Continuously samples two analog potentiometers (`PA0`, `PA1`) via `ADC1` in circular \*\*DMA\*\* mode.

&#x20; \* Evaluates real-time physical tamper thresholds against MPU-6050 motion deltas when armed, triggering onboard `PC13` LED visual alerts and priority alarm flags.

&#x20; \* Encapsulates sensor readings and system states into fixed binary frames appended with a \*\*CRC-16/MODBUS\*\* checksum over `USART1` (`115200` baud).

&#x20; \* Processes incoming command frames (Arm/Disarm, Sample Rate adjustment, IMU Zero-Calibration) and replies with explicit ACK frames.



\* \*\*Cloud \& Dashboard Gateway (`esp32\_telemetry\_gateway` — ESP32S v1.1):\*\*

&#x20; \* Runs an \*\*ESP-IDF / FreeRTOS\*\* multi-task pipeline separating UART byte ingestion, FSM packet framing/CRC validation, WebSocket broadcasting, and MQTT publishing.

&#x20; \* Hosts an embedded HTTP/WebSocket server streaming live JSON telemetry to a standalone browser dashboard featuring real-time attitude fusion visualization and scrolling HTML5 Canvas waveform plots.

&#x20; \* Forwards user commands from the web dashboard or MQTT broker down to the STM32 over `UART2` and tracks ACK confirmations.



\---



\## Hardware Bill of Materials (BOM)



| Component | Specification / Model | Qty | Role in System |

| :--- | :--- | :---: | :--- |

| \*\*Sensor MCU\*\* | STM32F103C8T6 ("Blue Pill", ARM Cortex-M3, 72 MHz) | 1 | Bare-metal sensor acquisition, tamper detection \& CRC framing |

| \*\*Gateway MCU\*\* | ESP32S v1.1 (38-pin development board) | 1 | UART FSM parser, Wi-Fi/MQTT client \& HTTP/WebSocket server |

| \*\*Inertial Sensor\*\* | MPU-6050 (GY-521 6-axis Accelerometer + Gyroscope) | 1 | Attitude telemetry \& motion-based physical tamper detection |

| \*\*Analog Inputs\*\* | Rotary Potentiometers (10 k$\\Omega$ linear) | 2 | Simulated analog telemetry channels (`ADC1` CH0 \& CH1) |

| \*\*Programmer\*\* | ST-Link V2 USB Debugger/Programmer | 1 | SWD flashing \& hardware debugging for STM32F103C8T6 |

| \*\*Cables \& Power\*\* | Micro-USB cables, breadboard, DuPont jumper wires | — | Programming, UART/I2C interconnect \& 5V/3.3V power distribution |



\---



\## Pinout \& Hardware Wiring



> \*\*Critical Note on UART Pins:\*\* Do \*\*not\*\* use the ESP32S silkscreen `RX0`/`TX0` pins (`GPIO3`/`GPIO1`) for inter-MCU communication, as they are tied to the onboard USB-to-UART bridge and will conflict with flashing and serial console logs. Use `UART2` on `GPIO16` and `GPIO17`.



\### Inter-MCU \& Peripheral Connections



| STM32F103C8T6 Pin | Connected To | Peripheral / Function | Electrical / Protocol Notes |

| :--- | :--- | :--- | :--- |

| \*\*`PA9`\*\* (`USART1\_TX`) | \*\*ESP32S `GPIO16`\*\* (`UART2\_RX`) | UART Telemetry TX $\\rightarrow$ RX | `115200` baud, 8N1, 3.3V TTL |

| \*\*`PA10`\*\* (`USART1\_RX`) | \*\*ESP32S `GPIO17`\*\* (`UART2\_TX`) | UART Command RX $\\leftarrow$ TX | `115200` baud, 8N1, 3.3V TTL |

| \*\*`PB6`\*\* (`I2C1\_SCL`) | \*\*MPU-6050 `SCL`\*\* | I2C Clock | 100/400 kHz, 3.3V logic |

| \*\*`PB7`\*\* (`I2C1\_SDA`) | \*\*MPU-6050 `SDA`\*\* | I2C Data | 7-bit address `0x68` (`AD0` pulled low) |

| \*\*`PA0`\*\* (`ADC1\_IN0`) | \*\*Potentiometer 1 Wiper\*\* | Analog Channel 1 | 0V – 3.3V (`3.3V` and `GND` across outer pins) |

| \*\*`PA1`\*\* (`ADC1\_IN1`) | \*\*Potentiometer 2 Wiper\*\* | Analog Channel 2 | 0V – 3.3V (`3.3V` and `GND` across outer pins) |

| \*\*`PC13`\*\* (`GPIO\_Output`) | \*\*Onboard Blue Pill LED\*\* | Tamper / Status Indicator | Active-low onboard LED |

| \*\*`SWDIO` / `SWCLK`\*\* | \*\*ST-Link V2\*\* | SWD Programming Header | Used during firmware flashing/debugging |

| \*\*`5V` / `3.3V` / `GND`\*\* | \*\*ESP32S `5V`/`VIN` \& `GND`\*\* | Power \& Common Reference | \*\*Mandatory shared `GND`\*\* across STM32, ESP32S, and MPU-6050 |



\### Standalone Power Topology

\* \*\*Development Mode:\*\* Power both boards via separate USB ports (or ST-Link 3.3V + ESP32 USB) while maintaining a direct wire between STM32 `GND` and ESP32S `GND`.

\* \*\*Standalone Deployment:\*\* Supply 5V via the ESP32S Micro-USB port and jumper ESP32S `5V` (`VIN`) $\\rightarrow$ STM32 `5V` and `GND` $\\rightarrow$ `GND` so a single USB power supply drives both nodes and the MPU-6050 (`3.3V` regulated from the MCU rail).



\---



\## Software \& Toolchain Requirements



\### Sensor Node (`stm32\_secure\_sensor\_node`)

\* \*\*IDE \& Build System:\*\* STM32CubeIDE (GCC ARM Embedded toolchain)

\* \*\*Configurator \& Firmware Library:\*\* STM32CubeMX + STM32CubeF1 HAL Driver Package (`STM32F1xx\_HAL\_Driver`, CMSIS)

\* \*\*Debugger Driver:\*\* ST-Link GDB Server / OpenOCD



\### Cloud Gateway (`esp32\_telemetry\_gateway`)

\* \*\*Framework:\*\* Espressif IoT Development Framework (\*\*ESP-IDF v5.x\*\*)

\* \*\*RTOS \& Components:\*\* FreeRTOS, `driver/uart`, `esp\_wifi`, `esp\_http\_server` (with `CONFIG\_HTTPD\_WS\_SUPPORT=y` enabled in `sdkconfig`), `mqtt` (`esp-mqtt`), `cJSON`

\* \*\*Build Tools:\*\* CMake, Ninja, Python 3, `idf.py`



\---



\## Communication Protocol \& Control Features



\### 1. Binary Framing \& Integrity

\* \*\*Transport:\*\* `115200` baud, 8 data bits, No parity, 1 stop bit (`8N1`).

\* \*\*Checksum:\*\* \*\*CRC-16/MODBUS\*\* computed across the frame header and payload bytes; frames failing CRC validation on the ESP32 FSM parser are immediately dropped and logged.

\* \*\*Streaming Rate:\*\* Configurable up to \*\*100 Hz\*\* real-time telemetry bursts.



\### 2. Bidirectional Command \& ACK Control

The ESP32 gateway dispatches control frames to the STM32 sensor node and awaits explicit acknowledgment packets:

\* \*\*System Arm / Disarm:\*\* Enables or disables motion-triggered tamper detection on the STM32.

\* \*\*Telemetry Rate Adjustment:\*\* Dynamically updates the STM32 transmission interval.

\* \*\*IMU Zero-Point Calibration:\*\* Triggers baseline offset recalibration on the MPU-6050 while stationary.



\### 3. Live Web Dashboard \& Cloud Telemetry

\* \*\*WebSocket Stream:\*\* Pushes JSON telemetry packets to connected browser clients in real time.

\* \*\*Dashboard UI:\*\* Displays live attitude orientation (pitch/roll fusion from MPU-6050), dual scrolling HTML5 Canvas charts for potentiometer voltages, tamper alarm banners, and interactive command buttons with ACK status feedback.

\* \*\*MQTT Integration:\*\* Publishes structured sensor payloads and immediate tamper alert events to the configured broker.



\---



\## Repository Structure



```text

.

├── .gitignore                        # Excludes secrets.h, build/, Debug/, and IDE metadata

├── Architecture and Stacks.png       # High-level hardware \& firmware stack diagram

├── README.md                         # Complete system documentation \& troubleshooting log

├── esp32\_telemetry\_gateway/          # ESP-IDF project (ESP32S v1.1)

│   ├── main/

│   │   ├── main.c                    # FreeRTOS tasks, UART2 FSM parser, WebSocket \& MQTT

│   │   ├── secrets.h.example         # Template for Wi-Fi SSID, password \& MQTT credentials

│   │   └── CMakeLists.txt

│   ├── CMakeLists.txt

│   └── sdkconfig                     # Preconfigured with HTTP WebSocket support enabled

└── stm32\_secure\_sensor\_node/         # STM32CubeIDE project (STM32F103C8T6)

&#x20;   ├── Core/

&#x20;   │   ├── Inc/                      # Peripheral headers, CRC-16 \& protocol definitions

&#x20;   │   └── Src/                      # main.c, I2C MPU-6050, ADC-DMA, USART1 \& tamper logic

&#x20;   ├── Drivers/                      # CMSIS \& STM32F1xx HAL libraries

&#x20;   └── stm32\_secure\_sensor\_node.ioc  # STM32CubeMX pinout, clock tree \& DMA configuration


## Build, Flash & Standalone Operation

### Step 1: Flash the STM32 Sensor Node
1. Open **STM32CubeIDE** and import `stm32_secure_sensor_node/` (`File -> Open Projects from File System`).
2. Confirm `stm32_secure_sensor_node.ioc` settings if modifying hardware pins (`ADC1` sampling time set to `239.5` cycles).
3. Build the binary (`Project -> Build All`) and flash via **ST-Link V2** (`Run -> Debug` or `Run`).

### Step 2: Configure & Flash the ESP32S Gateway
1. Create your local credentials file from the provided template:
   ```bash
   cd esp32_telemetry_gateway/main
   cp secrets.h.example secrets.h
2. Edit secrets.h with your Wi-Fi credentials and MQTT broker URI.
3. Build, flash, and open the serial monitor via ESP-IDF:
   ```bash
   cd ..
   idf.py set-target esp32
   idf.py build
   idf.py -p /dev/ttyUSB0 flash monitor
4. Note the local IP address printed in the ESP-IDF monitor log and open http://<ESP32_IP>/ in a browser to access the live telemetry dashboard.


## Engineering Troubleshooting & Resolved Issues Log
Every major hardware, RTOS, and protocol bug encountered during development and its verified root-cause fix:

### 1. STM32 ADC-DMA Interrupt Storm & CPU Starvation
* **Symptom:** When running `ADC1` in continuous circular DMA mode on `PA0` and `PA1`, the `HAL_ADC_ConvCpltCallback` fired so rapidly that it starved the main loop, blocking I2C MPU-6050 reads and UART frame transmissions.
* **Root Cause:** Default minimum ADC channel sampling time (`1.5` cycles) at the 72 MHz system clock generated DMA transfer-complete interrupts at an unsustainable rate for foreground polling.
* **Resolution:** Increased `ADC1` Channel 0 and Channel 1 sampling times in STM32CubeMX (`stm32_secure_sensor_node.ioc`) to the maximum **`239.5` cycles**, slowing DMA conversion interrupts to a deterministic rate without sacrificing dual-channel responsiveness.

### 2. Inter-MCU UART Communication Failure on ESP32S v1.1
* **Symptom:** Zero bytes received by the ESP32 when wired to the board's labeled `RX`/`TX` pins, alongside garbled serial logs and flashing interference.
* **Root Cause:** On the ESP32S v1.1 38-pin dev board, the pins labeled `RX0`/`TX0` (`GPIO3`/`GPIO1`) are hardwired to the onboard USB-UART converter (`UART0`).
* **Resolution:** Reassigned the inter-MCU link in ESP-IDF to **`UART2`** mapped to **`GPIO16` (`RX2`)** and **`GPIO17` (`TX2`)**, connecting `STM32 PA9 -> ESP32 GPIO16` and `STM32 PA10 -> ESP32 GPIO17` with a shared ground.

### 3. MPU-6050 I2C Detection & Initialization Failure
* **Symptom:** `HAL_I2C_IsDeviceReady()` and `WHO_AM_I` register reads returned `HAL_ERROR` / `HAL_TIMEOUT` during startup.
* **Root Cause:** 7-bit vs. 8-bit shifted I2C slave address mismatch (`0x68` vs. `0x68 << 1`) and floating/unstable `AD0` pin state, combined with the MPU-6050 booting in sleep mode (`PWR_MGMT_1` = `0x40`).
* **Resolution:** Tied `AD0` firmly to `GND` for deterministic 7-bit address `0x68` (passing `0x68 << 1` to STM32 HAL I2C functions) and explicitly wrote `0x00` to `PWR_MGMT_1` (`0x6B`) during initialization to wake the sensor.

### 4. ESP-IDF WebSocket Server Disabled & Thread-Unsafe Frame Transmission
* **Symptom:** WebSocket handshake requests (`ws://`) failed with HTTP 404/400 errors initially, and later caused `httpd` socket corruption / crashes when broadcasting telemetry from a separate FreeRTOS task.
* **Root Cause:** WebSocket support is disabled by default in ESP-IDF `esp_http_server`, and `httpd_ws_send_frame()` is not thread-safe when invoked directly outside the HTTP server's context.
* **Resolution:**
  1. Enabled `CONFIG_HTTPD_WS_SUPPORT=y` in `sdkconfig`.
  2. Used **`httpd_queue_work()`** from the FreeRTOS telemetry broadcast task to safely schedule WebSocket frame transmissions onto the `httpd` server task context for the active client file descriptor (`fd`).

### 5. Embedded HTML/JS Dashboard C-String Quote Escaping & Syntax Errors
* **Symptom:** Browser JavaScript console threw `Uncaught SyntaxError` when loading the embedded HTML5 Canvas dashboard, preventing WebSocket connection and chart rendering.
* **Root Cause:** Unescaped double quotes (`"`) and newline characters inside the C raw/multiline string literal serving the HTML/JS payload from `main.c`.
* **Resolution:** Properly escaped nested quotes (`\"`) and line continuations across the embedded HTML/JavaScript string literal and verified clean JSON parsing (`JSON.parse()`) on incoming WebSocket frames.