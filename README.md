# TH3D PrintBuddy

An interactive ESP32 full-body desktop companion with a 3D-printing hobby, 4-way gravity physics, cartoonish meltdowns, and swappable retro robot characters on a 0.96" OLED.

## Features
- **Swappable Full-Body Characters (4x Button Tap):**
  - **Default:** BMO-style Game Console Bot (retro handheld body, D-pad/buttons, expressive noodle limbs).
  - **Alternate (4x Tap):** Antenna TV-Head Mech (CRT display head, bobbing antennas, bipedal mech legs).
- **4-Way Gravity Rotation & Drop:** Rotate or flip the board onto any of its 4 sides (`0° / 90° / 180° / 270°`)—the OLED rotates to match gravity, drops PrintBuddy onto the new floor with a splat, and he stands right back up on that side.
- **Idle 3D Printer Hobby:**
  - After ~10 seconds idle, PrintBuddy builds a Cartesian 3D printer on screen (`BUILD 3DP`).
  - Prints 5 pixel-art creations layer-by-layer (**Benchy**, **Rocket**, **Duck**, **Calibration Cube**, **Crown**), taking **2–3.5 minutes** per print with a moving gantry, spinning filament spool, and live `%` progress bar.
  - Once finished, plays with the printed object for **2–3 minutes** before printing something new.
  - Active print progress and toy playtime are preserved across interruptions and resume right where they left off.
- **15% Print Failure Rate & Cartoonish Meltdowns:**
  - **15%** chance of a natural mid-print spaghetti failure, plus a **35%** chance to break an active print/toy when pinned down or **55%** when violently shaken.
  - Triggers one of two cartoonish meltdowns:
    1. **Smash the 3D Printer:** Rages at the spaghetti mess, smashes the printer into scattered parts across the floor, realizes what he did (`OOPS... PARTS`), picks up all the parts one-by-one, and rebuilds the printer.
    2. **Break the OLED Glass:** Headbutts the front glass (`CRACK!!`), spiderweb-cracks the entire screen with falling triangular shards, freezes (`UH OH...`), picks up all the shards off the floor, and patches the glass back together.

## Controls

| Action | Behavior |
| :--- | :--- |
| **1x Button Tap** | Knocks him over onto the floor; winces & flails, then scrambles back up |
| **2x Button Tap** | Toggle Mute (speaker-X icon in top-right) |
| **4x Button Tap** | Switch body between **BMO Bot** and **Antenna TV-Head Mech** |
| **Hold Button (`≥ 400 ms`)** | Giant pixel finger pins him flat to the floor in panic; pops back up on release |
| **Hold Button (`≥ 15 s`)** | Adult-humor Easter egg twist (rotates 5 cheeky lines + heart-eyes + `"CALL ME ;)"` release wink) |
| **Desk Tap / Bump** | Shocked face (`!`) + stumbles sideways before catching balance |
| **Shake / Pick Up** | Dizzy spiral eyes + orbiting stars; flung into the screen edge, slides down & falls over, then scrambles up |
| **Rotate / Flip Board** | Gravity rotates to the new bottom edge; drops and stands up on the new side |

## Hardware & Pinout

Designed for a standard 30-pin **ESP32 Dev Module (ESP-WROOM-32)**:

| Component | Module Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **0.96" OLED (SSD1306, 128×64)** | `SDA` | **GPIO 26** | Shared I2C bus (`0x3C`) |
| **0.96" OLED (SSD1306, 128×64)** | `SCL` | **GPIO 27** | Shared I2C bus |
| **MPU-6050 (6-Axis IMU)** | `SDA` | **GPIO 26** | Shared I2C bus (`0x68`) |
| **MPU-6050 (6-Axis IMU)** | `SCL` | **GPIO 27** | Shared I2C bus |
| **Passive Buzzer** | `+` | **GPIO 25** | ESP32 Core 3.x+ `tone()` / `noTone()` |
| **Push Button** | Leg 1 | **GPIO 32** | `INPUT_PULLUP` (Active `LOW`), Leg 2 → `GND` |

All peripherals are powered at `3.3V` with a common `GND`.

## Required Libraries & Flashing
- **Board Package:** `esp32` by Espressif Systems (Core 3.x+) — select **ESP32 Dev Module**
- **USB Driver (Windows):** Silicon Labs **CP210x Universal Windows Driver** (`VID_10C4&PID_EA60`)
- **Arduino Libraries:**
  1. `Adafruit GFX Library`
  2. `Adafruit SSD1306`
  *(MPU-6050 is read directly over built-in `Wire`; no extra IMU library required.)*

### `arduino-cli`
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 PrintBuddy
arduino-cli upload -p <COM_PORT> --fqbn esp32:esp32:esp32 PrintBuddy
```

## Key Tunable Constants (top of `PrintBuddy.ino`)
- `IMU_SWAP_XY`, `IMU_INVERT_X`, `IMU_INVERT_Y`, `ORIENT_TILT_THRESHOLD_G`
- `TAP_ACCEL_THRESHOLD_G`, `SHAKE_ACCEL_THRESHOLD_G`, `PICKUP_GYRO_THRESHOLD_DPS`
- `PRINT_MIN_MS`, `PRINT_MAX_MS`, `PLAY_TOY_MIN_MS`, `PLAY_TOY_MAX_MS`
- `PRINT_FAIL_CHANCE_PCT`, `PIN_BREAK_PRINT_CHANCE_PCT`, `SHAKE_BREAK_PRINT_CHANCE_PCT`
- `PIN_EASTER_EGG_MS`
