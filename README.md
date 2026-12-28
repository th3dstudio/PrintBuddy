<div align="center">

# 🤖 TH3D PrintBuddy

### *A tiny ESP32 desk companion that builds its own 3D printer, prints & plays with 8 toys, unlocks printer mods, visits nearby buddies over Bluetooth LE, obeys gravity on all 4 sides, and gets **weirdly** into being held down too long.*

[![Platform](https://img.shields.io/badge/Platform-ESP32%20%7C%20S3%20%7C%20C3-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Display](https://img.shields.io/badge/OLED-SH1106%20%7C%20SSD1306%20128x64-00D4FF?style=for-the-badge)](https://github.com/adafruit/Adafruit_SH110X)
[![Bluetooth](https://img.shields.io/badge/Buddy%20Link-BLE%20Dual--Role-0082FC?style=for-the-badge&logo=bluetooth&logoColor=white)](#cross-board-ble-buddy-visiting)
[![License](https://img.shields.io/badge/License-GPL--3.0-blue?style=for-the-badge)](LICENSE)

</div>

---

> [!WARNING]
> **Rated R Easter Egg Inside (Built for Adults):** Hold the button down to squish PrintBuddy under a giant pixel finger and he'll panic and flail... **unless you keep pressing him down past 15 seconds.** At the 15-second mark, his panic abruptly turns into heart-eyes, floating hearts, smooth purring, and rotating R-rated lines (*"OH YEAH DADDY / PRESS ME HARDER"*, *"MY SAFE WORD / IS BANANA"*, etc.)—followed by a deadpan **`CALL ME ;)`** wink when you finally let go. *(Tweak `PIN_EASTER_EGG_MS` at the top of the sketch if you're building one for a kid or a coworker who can't handle it.)*

---

## 🔥 What's New in `v2.4.2` (BLE-Only)

- **Cross-Board Auto-Detection:** One sketch (`PrintBuddy/PrintBuddy.ino`) compiles cleanly for **ESP32-S3**, **ESP32-C3 SuperMini**, and **ESP32-WROOM-32** with automatic pinout detection.
- **1.3" SH1106 & 0.96" SSD1306 Support:** Defaults to `OLED_DRIVER_SH1106 = 1` (1.3" SH1106 / `1.30" IIC Ver: 3.1`) and `IMU_SWAP_XY = true` (vertical enclosure mount). Set `OLED_DRIVER_SH1106 = 0` for a 0.96" SSD1306 OLED or `IMU_SWAP_XY = false` for a flat breadboard IMU.
- **Responsive 1-Button Input (`esp_timer`):** 500 Hz background asymmetric debouncer (`6 ms` press capture / `38 ms` release settle), full edge-queue drain per loop, rising-pitch tap ticks (`1380 / 1620 / 1860 Hz`), `650 ms` multi-tap window, `600 ms` pin hold (`350 ms` select inside menu), `320 ms` Stats dismiss guard, and live **OLED tap-dot pill & hold progress bars**.
- **24/7 Desk Pacing:** Prints take ~4.5–5.5 minutes with 5–10 minute cooldowns so his 6 idle activities have room to shine (**Nap**, **Vibe Coding / `AI SLOP!!`**, **Dance**, **Workout**, **Snack**, and **Butterfly chasing**).
- **8 Printable Toys + Floating Wall Shelf:** **Benchy**, **Rocket**, **Duck**, **Cube**, **Crown**, **Board**, **Guitar**, and **MiniBot** — each with a 3-stage play routine and saved onto his floating wall shelf in NVS.
- **6 Random Printer Mods (max 3 per pet):** `TRB` (Turbo Hotend, -25% print time), `DLZ` (Dual-Z, ½ spaghetti chance), `AMS` (AMS Rack, +10 bonus XP), `LED` (LED Bar, extra calm grudge), `BLT` (BL-Touch, -5% fail chance), and `CHM` (Enclosure Chamber, ½ shake/pin break chance).
- **5 Unlockable Character Skins:** **BMO Game Console Bot**, **Antenna TV-Head Mech**, **Cozmo Tread Bot** (3 prints), **Little Cat / Critter** (7 prints), and **Round Dome Bot** (*secret*: 3 meltdowns or 15 s Easter egg).
- **Multi-Event BLE Buddy Visiting:** Nearby PrintBuddies pair automatically over Bluetooth LE (`+9 dBm`, UUID-only, 500 ms sequence dedup) and visit every **5–10 minutes** with random **Fun**, **Prank**, and **Fight** events (including 3rd-character duplicate & host-reacting shake fixes).
- **20 s Stats, 8-Toy Trophy & Active Mods Card (`2×` tap):** Displays Level, XP, Prints, Mood/Grudge bar, Skin, all 8 toy trophy icons (`B R D C W S G M`), and active printer mods in both landscape (`128×64`) and portrait (`64×128`) orientations.
- **Streamlined 6-Item Action Menu (`3×` tap):** `Send Visit / BLE Scan`, `Skin`, `Sound On/Off`, `Sleep Screen`, `Reboot`, and `Exit` (`1×` tap = next item instantly, hold `≥ 350 ms` = select).
- **Reliability & Hardening:** `safeElapsed()` rollover/underflow protection, MPU-6050 zero-read auto-reinit, and `400 kHz` I2C bus scan on boot.

---

## 🎮 Controls Cheat Sheet (`v2.4.2`)

| Input | Behavior |
| :--- | :--- |
| **1× Button Tap** | Knocks him flat onto the floor; winces & flails, then scrambles back up (or wakes from Sleep / recalls visiting pet / closes Stats Card) |
| **2× Button Tap** | Open/dismiss 20 s **Stats, 8-Toy Trophy & Active Printer Mods** card |
| **3× Button Tap** | Open 6-item **Action Menu** (`Visit/Scan`, `Skin`, `Sound`, `Sleep`, `Reboot`, `Exit`) |
| **Inside Action Menu** | **1× Tap** = Next item instantly · **Hold (`≥ 350 ms`)** = Select / Toggle |
| **Hold (`0.6s – 15s`)** | Giant pixel finger pins him flat in panic; pops back up relieved on release |
| **Hold (`15s+`)** | Rated-R Easter egg — heart-eyes, smooth purr, rotating cheeky banner, **`CALL ME ;)`** wink on release |
| **Hold Button at Boot (3 s)** | Factory-reset `printbuddy` NVS save data (`HOLD TO RESET` → `SAVE WIPED!`) |
| **Desk Tap / Shake / Flip** | Shocked stumble (`!`) / dizzy wall-slam / 4-way gravity drop |

---

## 🔌 Wiring & Pinout

### ESP32-S3 (actual board silkscreen)

| Component | Module Pin | ESP32-S3 Pin | Code Constant | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **1.3" SH1106 OLED (`1.30" IIC Ver: 3.1`)** | `SDA` / `SCL` | **GPIO 6 / GPIO 5** | `I2C_SDA_PIN = 6`, `I2C_SCL_PIN = 5` | Shared I2C (`0x3C`, `400 kHz`; auto-probes `{6,5},{5,6},{5,4},{4,5}`) |
| **1.3" SH1106 OLED** | `VCC` / `GND` | **`5V`** / `GND` | — | Feed `5V` for onboard LDO (`R3`/`R4` keep I2C at 3.3V) |
| **MPU-6050 (GY-521 IMU)** | `SDA` / `SCL` | **GPIO 6 / GPIO 5** | `I2C_SDA_PIN = 6`, `I2C_SCL_PIN = 5` | Shared I2C (`0x68`) |
| **Passive Buzzer** | `+` / `-` | **GPIO 8** / `GND` | `BUZZER_PIN = 8` | Top-left silkscreen pin `8` |
| **Push Button** | Leg 1 / Leg 2 | **GPIO 9** / `GND` | `BUTTON_PIN = 9` | `INPUT_PULLUP` (Active `LOW`), 500 Hz `esp_timer` debounce |

### ESP32-C3 SuperMini

| Component | Module Pin | ESP32-C3 Pin | Code Constant | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **1.3" SH1106 OLED (`1.30" IIC Ver: 3.1`)** | `SDA` / `SCL` | **GPIO 0 / GPIO 1** | `I2C_SDA_PIN = 0`, `I2C_SCL_PIN = 1` | Shared I2C (`0x3C`, `400 kHz`) |
| **1.3" SH1106 OLED** | `VCC` / `GND` | **`5V`** / `GND` | — | Feed `5V` for onboard LDO (`R3`/`R4` keep I2C at 3.3V) |
| **MPU-6050 (GY-521 IMU)** | `SDA` / `SCL` | **GPIO 0 / GPIO 1** | `I2C_SDA_PIN = 0`, `I2C_SCL_PIN = 1` | Shared I2C (`0x68`) |
| **Passive Buzzer** | `+` / `-` | **GPIO 7** / `GND` | `BUZZER_PIN = 7` | Clean non-strapping GPIO |
| **Push Button** | Leg 1 / Leg 2 | **GPIO 10** / `GND` | `BUTTON_PIN = 10` | `INPUT_PULLUP` (Active `LOW`), 500 Hz `esp_timer` debounce |

### ESP32-WROOM-32 (Original 30-Pin Dev Board)

| Component | Module Pin | ESP32 Pin | Code Constant | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **OLED & MPU-6050** | `SDA` / `SCL` | **GPIO 26 / GPIO 27** | `I2C_SDA_PIN = 26`, `I2C_SCL_PIN = 27` | Shared I2C (`0x3C` / `0x68`, `400 kHz`) |
| **Passive Buzzer** | `+` / `-` | **GPIO 25** / `GND` | `BUZZER_PIN = 25` | Passive piezo buzzer |
| **Push Button** | Leg 1 / Leg 2 | **GPIO 32** / `GND` | `BUTTON_PIN = 32` | `INPUT_PULLUP` (Active `LOW`) |

---

## 🤝 Cross-Board BLE Buddy Visiting

- **Service UUID:** `7a3d0001-5072-696e-7442-756464790001`
- **Characteristic UUID:** `7a3d0002-5072-696e-7442-756464790002`
- **TX Power:** `+9 dBm`, `BLE_MIN_RSSI = -98`, deterministic lower-MAC client tie-breaker.
- **Screen-Size Independent:** Normalized 8-byte packets work across landscape (`128×64`) and portrait (`64×128`) on ESP32-S3, C3, and WROOM-32.
- **Status Icon:** Blinking dot in top-right = scanning; solid Bluetooth rune = connected.
- **Serial Test Commands (`115200` baud):** `s` = force immediate BLE scan, `v` = trigger visit/recall.

---

## 🚀 Build & Flash

### Required Arduino Libraries
1. `Adafruit GFX Library`
2. `Adafruit SH110X` *(default: `OLED_DRIVER_SH1106 = 1` for 1.3" SH1106)*
3. `Adafruit SSD1306` *(only if setting `OLED_DRIVER_SH1106 = 0` for 0.96" SSD1306)*

### Compile & Upload (`arduino-cli`, ESP32 Core 3.x / 4.x+)

```powershell
# ESP32-S3 (USB CDC On Boot: Enabled)
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc PrintBuddy
arduino-cli upload -p <COM_PORT> --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc PrintBuddy

# ESP32-C3 SuperMini (USB CDC On Boot: Enabled)
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc PrintBuddy
arduino-cli upload -p <COM_PORT> --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc PrintBuddy

# ESP32-WROOM-32
arduino-cli compile --fqbn esp32:esp32:esp32 PrintBuddy
arduino-cli upload -p <COM_PORT> --fqbn esp32:esp32:esp32 PrintBuddy
```

> **Quick hardware toggle:** If you are using a **0.96" SSD1306** OLED and a **flat breadboard** MPU-6050 mount, set `#define OLED_DRIVER_SH1106 0` (line 34) and `constexpr bool IMU_SWAP_XY = false;` in `PrintBuddy/PrintBuddy.ino`.

---

## 🛠️ Easy Customization (Top of `PrintBuddy/PrintBuddy.ino`)

- **Display / IMU Orientation:** `OLED_DRIVER_SH1106`, `OLED_ROTATION`, `IMU_SWAP_XY`, `IMU_INVERT_X`, `IMU_INVERT_Y`, `ORIENT_TILT_THRESHOLD_G`
- **Button Timing:** `DEBOUNCE_PRESS_MS`, `DEBOUNCE_RELEASE_MS`, `MULTI_TAP_WINDOW_MS`, `PIN_HOLD_MS`, `MENU_SELECT_HOLD_MS`, `STATS_DISMISS_GUARD_MS`
- **24/7 Pacing:** `PRINT_MIN_MS`, `PRINT_MAX_MS`, `PRINT_COOLDOWN_MIN_MS`, `PRINT_COOLDOWN_MAX_MS`, `IDLE_ACT_MIN_MS`, `IDLE_ACT_MAX_MS`, `VISIT_AUTO_MIN_MS`, `VISIT_AUTO_MAX_MS`
- **Chaos & Failure Odds:** `PRINT_FAIL_CHANCE_PCT` (`15%`), `PIN_BREAK_PRINT_CHANCE_PCT` (`35%`), `SHAKE_BREAK_PRINT_CHANCE_PCT` (`55%`)
- **15-Second Pin Easter Egg:** `PIN_EASTER_EGG_MS`, `CALL_ME_DURATION_MS`, and `CHEEKY_PHRASES[]`

Licensed under **GNU GPL v3.0** — see [LICENSE](LICENSE).
