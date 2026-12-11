# ESP32 4WD Robot Controller (Bluetooth / Wi-Fi MQTT)

Firmware and web control interface for an ESP32-based 4WD differential-drive robot. The firmware cleanly separates Bluetooth gamepad control (Bluepad32) and Wi-Fi MQTT control into two mutually exclusive modes so the shared 2.4 GHz radio and main loop never interfere with each other.

## Features

- Mutually exclusive Bluetooth-only and Wi-Fi MQTT-only operating modes to eliminate 2.4 GHz RF contention and network blocking during gamepad driving.
- Manual mode switching via the onboard ESP32 `BOOT` button (`GPIO 0`, configurable to any free GPIO), with the active mode persisted in NVS flash (`Preferences`) across reboots.
- Mode indicator via the onboard status LED (`GPIO 2`): ON in Bluetooth mode, OFF in Wi-Fi mode.
- Automatic motor stop when switching modes or when Wi-Fi, MQTT, or an active Bluetooth gamepad disconnects.
- 4-channel 8-bit LEDC PWM control at 1 kHz with deadzone filtering and minimum PWM scaling (`MIN_PWM = 70`) to overcome motor stall friction.
- Dedicated 50 Hz 16-bit LEDC PWM channel (`GPIO 4`, channel `4`) for a 3-phase brushless suction-fan ESC (`1000–2000 µs`), with soft-start ramping, automatic arming, NVS flash level persistence, and DualShock 4 Lightbar + rumble feedback.
- Arcade-to-tank drive mixing with configurable turn sharpness (`TURN_SHARPNESS = 1.25`) and per-motor direction inversion flags.
- Single-file browser control panel (`web/index.html`) using Paho MQTT over WebSocket, featuring an interactive touch/mouse joystick, keyboard support (`WASD` and Arrow keys), adjustable max speed, suction turbine ESC control (`50%–100%`), emergency stop, and a live TX/RX log.
- Early brownout detector disable to prevent spurious resets during high motor or radio current draw.

## Project Structure

```text
.
├── platformio.ini
├── src/
│   └── main.cpp
└── web/
    └── index.html
```

- `platformio.ini`: PlatformIO build configuration (`esp32dev`, `espressif32@6.12.0`, Bluepad32 Arduino framework package, `huge_app.csv` partition table, `PubSubClient`).
- `src/main.cpp`: ESP32 firmware for motor control, mode switching, Bluepad32 gamepad handling, Wi-Fi management, and MQTT messaging.
- `web/index.html`: Standalone HTML/CSS/JS web dashboard communicating with the MQTT broker over WebSockets.

## Hardware and Pinout

Target board: ESP32 DevKit (`esp32dev`) connected to four DC motors via H-bridge motor drivers (EN + dual direction pins per motor).

### Motor Pins

| Motor | Enable (PWM) | LEDC Channel | Direction Pin A | Direction Pin B | Reversed by Default |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Front Left | GPIO 13 | 0 | GPIO 27 (`IN1`) | GPIO 14 (`IN2`) | `true` |
| Front Right | GPIO 33 | 1 | GPIO 25 (`IN3`) | GPIO 26 (`IN4`) | `false` |
| Rear Left | GPIO 32 | 2 | GPIO 18 (`IN1`) | GPIO 19 (`IN2`) | `true` |
| Rear Right | GPIO 23 | 3 | GPIO 21 (`IN3`) | GPIO 22 (`IN4`) | `false` |

### Suction Turbine ESC Pin

| Function | Constant | Pin | LEDC Channel | Signal | Wiring Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Brushless ESC Signal | `ESC_PIN` | GPIO 4 | 4 (Timer 2) | 50 Hz, 16-bit (`1000–2000 µs`) | Connect ESC **Signal (White)** to `GPIO 4` and **GND (Black)** to ESP32 `GND`. Leave **+5V BEC (Red)** disconnected if ESP32 has its own power supply (never connect to `3V3`). |

### Mode Control and Indicator Pins

| Function | Constant | Default Pin | Details |
| :--- | :--- | :--- | :--- |
| Mode Toggle Button | `MODE_BTN_PIN` | GPIO 0 | Onboard `BOOT` button (`INPUT_PULLUP`, active LOW); can be remapped to an external button |
| Status LED | `STATUS_LED_PIN` | GPIO 2 | Onboard ESP32 DevKit LED |

### Motor Tuning Constants (`src/main.cpp`)

| Constant | Default | Description |
| :--- | :--- | :--- |
| `PWM_FREQ` | `1000` | LEDC PWM frequency in Hz |
| `PWM_RES` | `8` | LEDC PWM resolution in bits (0 to 255) |
| `MIN_PWM` | `70` | Minimum PWM duty applied for any non-zero drive input (inputs with `abs(v) < 15` stop the motor) |
| `TURN_SHARPNESS` | `1.25f` | Controls inner-wheel speed reduction during curved turns |
| `REVERSE_*` | See table | Flips motor rotation direction in software without rewiring |
| `ESC_FREQ` / `ESC_RES` | `50` / `16` | 50 Hz, 16-bit PWM signal for standard RC brushless ESCs |
| `ESC_MIN_US` / `ESC_MAX_US` | `1000` / `2000` | ESC off/arming pulse width and 100% full-throttle pulse width in µs |
| `ESC_DEFAULT_PCT` | `60` | Default suction ESC level (%) before a custom level is saved in NVS flash |
| `ESC_STEP_PCT` | `10` | Step size (%) when pressing `L1` / `R1` on DualShock 4 (`60%–100%`) |
| `ESC_RAMP_STEP_US` / `ESC_RAMP_INTERVAL_MS` | `20` / `20` | Soft-start ramp rate when increasing ESC throttle |

## Prerequisites

- [PlatformIO](https://platformio.org/) (PlatformIO Core CLI or the VS Code PlatformIO IDE extension).
- An MQTT broker (such as Eclipse Mosquitto) with both:
  - Standard TCP listener on port `1883` (for the ESP32).
  - WebSocket listener on port `9001` (for `web/index.html`).
- Optional: A Bluetooth gamepad supported by [Bluepad32](https://github.com/ricardoquesada/bluepad32) (Xbox, PlayStation, Nintendo Switch, and similar controllers).

## Configuration

### 1. Firmware Network Settings

Edit the network and MQTT constants in `src/main.cpp` before building:

```cpp
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
const char* MQTT_BROKER   = "192.168.1.100";
const int   MQTT_PORT     = 1883;
const char* MQTT_CLIENT   = "esp32_robot";
const char* TOPIC_CMD     = "robot/cmd";
const char* TOPIC_STATUS  = "robot/status";
```

### 2. Setting Up the MQTT Server (Eclipse Mosquitto)

The robot requires a local MQTT broker with **two listeners**:
- **Port `1883` (`mqtt`)**: TCP connection for the ESP32.
- **Port `9001` (`websockets`)**: WebSocket connection for `web/index.html` in the browser.

Your computer (running the broker), the ESP32, and any phone/browser opening `web/index.html` must be connected to the **same Wi-Fi network or mobile hotspot**.

#### Step 1: Create `mosquitto.conf`

Create a config file named `mosquitto.conf` with the following contents:

```conf
listener 1883 0.0.0.0
protocol mqtt

listener 9001 0.0.0.0
protocol websockets

allow_anonymous true
```

#### Step 2: Install and Run the Broker

##### Option A: Windows (Recommended)

1. Install Eclipse Mosquitto using `winget` (or download the installer from [mosquitto.org/download](https://mosquitto.org/download/)):

```powershell
winget install EclipseFoundation.Mosquitto
```

2. Open **PowerShell as Administrator** and allow ports `1883` and `9001` through Windows Firewall:

```powershell
New-NetFirewallRule -DisplayName "MQTT TCP 1883" -Direction Inbound -Protocol TCP -LocalPort 1883 -Action Allow
New-NetFirewallRule -DisplayName "MQTT WebSocket 9001" -Direction Inbound -Protocol TCP -LocalPort 9001 -Action Allow
```

3. Stop the default background service (if running) so it does not occupy port `1883`, then launch Mosquitto with your `mosquitto.conf` in verbose mode to view live connections:

```powershell
Stop-Service mosquitto -ErrorAction SilentlyContinue
& "C:\Program Files\mosquitto\mosquitto.exe" -c .\mosquitto.conf -v
```

*(Alternatively, copy your settings into `C:\Program Files\mosquitto\mosquitto.conf` and run `Restart-Service mosquitto` in an elevated PowerShell to run it permanently in the background.)*

##### Option B: Docker (Windows / macOS / Linux)

From the folder containing `mosquitto.conf`:

```bash
docker run -it --rm -p 1883:1883 -p 9001:9001 -v "$(pwd)/mosquitto.conf:/mosquitto/config/mosquitto.conf" eclipse-mosquitto:2
```

*(In Windows PowerShell, replace `$(pwd)` with `${PWD}`.)*

##### Option C: Linux (Ubuntu / Debian)

```bash
sudo apt update
sudo apt install -y mosquitto mosquitto-clients
sudo cp mosquitto.conf /etc/mosquitto/conf.d/robot.conf
sudo systemctl enable --now mosquitto
sudo systemctl restart mosquitto
```

#### Step 3: Find Your Broker IP Address

- **Windows**: Run `ipconfig` and look for the `IPv4 Address` under your active Wi-Fi adapter (for example `192.168.1.100`, or `172.20.10.2` when tethered to an iPhone hotspot).
- **Linux / macOS**: Run `hostname -I` or `ifconfig`.

Update `MQTT_BROKER` in `src/main.cpp` with this IP address before flashing, and enter the same IP into the **Broker Host** field in `web/index.html` (port `9001`).

#### Step 4: Verify the MQTT Server

Open two terminals on the broker PC to confirm messages flow through port `1883`:

Terminal 1 (subscribe):

```powershell
& "C:\Program Files\mosquitto\mosquitto_sub.exe" -h 127.0.0.1 -t "robot/#" -v
```

Terminal 2 (publish):

```powershell
& "C:\Program Files\mosquitto\mosquitto_pub.exe" -h 127.0.0.1 -t "robot/cmd" -m "ESC:STATUS"
```

If Terminal 1 prints `robot/cmd ESC:STATUS`, your MQTT server is running properly.

## Build and Flash

Using PlatformIO CLI from the project root:

```bash
pio run
pio run --target upload
pio device monitor
```

Serial monitor baud rate is `115200` and upload speed is `921600`.

## Operating Modes and Switching

Press the onboard `BOOT` button (`GPIO 0`) after startup to toggle between **Bluetooth** mode and **Wi-Fi (MQTT)** mode. The selected mode is saved to flash and restored automatically on the next boot (defaults to Bluetooth mode on first flash).

- **Bluetooth Mode (`MODE_BLUETOOTH`)**: Disables and de-initializes Wi-Fi (`WiFi.mode(WIFI_OFF)`), sets RF coexistence preference to Bluetooth, enables Bluepad32 connections, and skips all Wi-Fi/MQTT code in `loop()`.
- **Wi-Fi Mode (`MODE_WIFI`)**: Disconnects any connected gamepads, disables new Bluetooth connections, sets RF coexistence preference to Wi-Fi, connects asynchronously to Wi-Fi and MQTT (with short socket timeouts), and rejects incoming Bluetooth pairings.

### Status LED (`GPIO 2`)

| Mode | LED State |
| :--- | :--- |
| Bluetooth (`MODE_BLUETOOTH`) | ON |
| Wi-Fi (`MODE_WIFI`) | OFF |

## Control Protocols

### Bluetooth Gamepad (Bluepad32)

Switch to Bluetooth mode and put a supported Bluetooth controller into pairing mode. Once connected:

| Input | Action |
| :--- | :--- |
| Left Stick Y | Forward / backward throttle (deadzone 40, scaled from 512 to 255) |
| Left Stick X or Right Stick X | Steering (uses whichever axis has greater deflection) |
| D-Pad | Full-speed directional and diagonal override (`-255` / `255`) |
| Button A (Cross `X`) | Immediate stop for the 4 drive wheels (keeps suction ESC state unchanged) |
| Button B (Circle `O`) | Toggle suction ESC ON / OFF (soft-start on ON, immediate cut on OFF) |
| `R1` / `L1` | Increase / decrease suction ESC level by 10% (`60%` to `100%`), auto-saved to flash |

On **DualShock 4**, the Lightbar color reflects the active suction ESC state and the controller rumbles on toggle/step/limit:

| ESC State / Level | Pulse Width | DS4 Lightbar Color |
| :--- | :--- | :--- |
| OFF | `1000 µs` | Blue |
| 60% | `1600 µs` | Green |
| 70% | `1700 µs` | Yellow |
| 80% | `1800 µs` | Orange |
| 90% | `1900 µs` | Magenta |
| 100% | `2000 µs` | Red |

If the active gamepad disconnects while driving, all drive motors and the suction ESC stop automatically.

### MQTT Protocol (Wi-Fi Mode)

The ESP32 subscribes to `robot/cmd` and publishes acknowledgments and connection state (`READY`, or `MODE_BT` when switching away) to `robot/status`. All incoming command strings are converted to uppercase.

#### Continuous Arcade Drive

```text
DRIVE:<y>,<x>
```

- `y`: Forward/backward throttle in the range `-255` to `255` (positive is forward).
- `x`: Steering in the range `-255` to `255` (positive turns right, negative turns left; defaults to `0` if omitted).
- When `y == 0`, the robot pivots in place (`left = x`, `right = -x`).
- When both `y` and `x` are non-zero, outer wheels receive `min(round(hypot(x, y)), 255)` and inner wheels are scaled by `max(0, 1 - (|x| / hypot(x, y)) * TURN_SHARPNESS)`.

#### Discrete Commands

Discrete commands accept an optional `:<speed>` suffix (`0` to `255`, defaulting to `255`):

| Command | Behavior |
| :--- | :--- |
| `FORWARD[:speed]` | Move straight forward |
| `BACKWARD[:speed]` | Move straight backward |
| `LEFT[:speed]` | Spin left in place |
| `RIGHT[:speed]` | Spin right in place |
| `FORWARD_LEFT[:speed]` | Curve forward-left via `arcade(speed, -speed)` |
| `FORWARD_RIGHT[:speed]` | Curve forward-right via `arcade(speed, speed)` |
| `BACKWARD_LEFT[:speed]` | Curve backward-left via `arcade(-speed, -speed)` |
| `BACKWARD_RIGHT[:speed]` | Curve backward-right via `arcade(-speed, speed)` |
| `STOP` (or any other payload) | Stop all 4 drive motors (leaves suction ESC state unchanged) |

#### Suction ESC Commands

| Command | Behavior |
| :--- | :--- |
| `ESC:ON` | Turn suction ESC ON at the saved throttle percentage |
| `ESC:OFF` | Turn suction ESC OFF immediately (`1000 µs`) |
| `ESC:TOGGLE` | Toggle suction ESC ON / OFF |
| `ESC:SET:<50-100>` | Update and save suction throttle percentage without forcing power ON |
| `ESC:<50-100>` | Set, save, and turn suction ESC ON at `<pct>%` (`ESC:0` turns OFF) |
| `ESC:STATUS` | Request current status (`ESC:<ON\|OFF>:<pct>:<us>` on `robot/status`) |

### Web Control Interface

1. Switch the ESP32 to Wi-Fi mode (the `GPIO 2` LED turns OFF) and wait for `MQTT connecting...OK` on Serial Monitor.
2. Open `web/index.html` in a web browser (desktop or mobile).
3. Enter the MQTT broker IP address, WebSocket port (`9001` by default), and command topic (`robot/cmd`).
4. Click **Connect**. The page automatically subscribes to the matching status topic (replacing `cmd` with `status`).
5. Control the robot using:
   - **Virtual Joystick**: Drag with mouse or touch. Updates are throttled to 70 ms intervals, and releasing immediately sends `STOP`.
   - **Keyboard**: `W`, `A`, `S`, `D` or Arrow keys (supports diagonal combinations). Press `Space` to stop immediately.
   - **Max Speed Slider**: Limits peak output between `50` and `255`.
   - **Suction ESC Control**: Toggle turbine ON/OFF (`F` key), drag slider (`50%–100%`, keys `-` / `+`), or pick color-coded presets (`60%–100%`) synced with the ESP32 flash level.
   - **STOP Button**: Immediately halts the 4 drive wheels. Switching away from the browser window also triggers an automatic wheel stop.

Note: `web/index.html` loads Paho MQTT (`1.1.0`) from Cloudflare CDN (`cdnjs.cloudflare.com`), so the client device needs internet access on first load unless the script is hosted locally.

## Troubleshooting

- **BOOT button does not switch modes while flashing**: Only press `GPIO 0` after the ESP32 has finished booting. Holding `GPIO 0` during power-on or reset enters the ESP32 serial bootloader.
- **Gamepad will not connect**: Verify that the robot is in Bluetooth mode (`GPIO 2` LED is ON). In Wi-Fi mode, new Bluetooth connections are disabled and paired controllers are automatically disconnected.
- **Web page cannot connect to MQTT**: Confirm that the robot is in Wi-Fi mode, the broker has a WebSocket listener enabled on port `9001`, and your firewall allows incoming connections on ports `1883` and `9001`.
- **Motors spin in the wrong direction**: Toggle the corresponding `REVERSE_*` constant in `src/main.cpp` and re-upload.
- **ESP32 resets when motors start**: Although the brownout detector is disabled in firmware, ensure the motors have a dedicated power supply sharing a common ground with the ESP32.
