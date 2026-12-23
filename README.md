<div align="center">

# 🤖 TH3D PrintBuddy

### *A tiny ESP32 desk companion that builds its own 3D printer, rages when prints fail, obeys gravity on all 4 sides, and gets **weirdly** into being held down too long.*

[![Platform](https://img.shields.io/badge/Platform-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Display](https://img.shields.io/badge/OLED-SSD1306%20128x64-00D4FF?style=for-the-badge)](https://github.com/adafruit/Adafruit_SSD1306)
[![Sensor](https://img.shields.io/badge/IMU-MPU--6050%206--Axis-6C63FF?style=for-the-badge)](#wiring--pinout)
[![Build Cost](https://img.shields.io/badge/DIY%20Build-~%2415%20Breadboard-2EA043?style=for-the-badge)](#bill-of-materials)
[![License](https://img.shields.io/badge/License-GPL--3.0-blue?style=for-the-badge)](LICENSE)

</div>

---

> [!WARNING]
> **Rated R Easter Egg Inside (Built for Adults):** Hold the button down to squish PrintBuddy under a giant pixel finger and he'll panic and flail... **unless you keep pressing him down past 15 seconds.** At the 15-second mark, his panic abruptly turns into heart-eyes, floating hearts, smooth purring, and rotating R-rated lines (*"OH YEAH DADDY / PRESS ME HARDER"*, *"MY SAFE WORD / IS BANANA"*, etc.)—followed by a deadpan **`CALL ME ;)`** wink when you finally let go. *(Yes, really. You can tweak the timer at the top of the sketch if you're building one for a kid or a coworker who can't handle it.)*

---

## 🔥 Why You Want One on Your Desk

Most desk pets just blink at you. **PrintBuddy** is an unhinged little maker who lives inside a 0.96" OLED on a ~$15 breadboard build:

### 🖨️ He Actually Builds & Runs a 3D Printer When Bored
Leave him alone for 10 seconds and he won't just sit there—he pulls out tools, **assembles a Cartesian 3D printer piece by piece** (`BUILD 3DP`), and starts printing real-time, layer-by-layer pixel creations (**2–3.5 minutes per print**) with a rising X-gantry, zipping hotend nozzle, spinning filament spool, and live `%` progress bar:
- 🚤 **3DBenchy** — bounces it happily across the floor
- 🚀 **Mini Rocket** — launches it into the air with pixel exhaust
- 🦆 **Rubber Ducky** — bounces it around like a proud maker
- 🎲 **Calibration Cube** — nudges and plays with his `X`-cube
- 👑 **Tiny Crown** — wears it straight on top of his head while strutting

Once finished, he plays with his new print for **2–3 minutes** before walking back to print something new. Interrupt him mid-print (by tapping, knocking him over, flipping him, or pinning him down) and **he remembers his exact object and `%` progress**—jumping right back to his printer as soon as he recovers!

### 🍝 Authentic 15% Spaghetti Failure Rate & Cartoonish Meltdowns
Because it wouldn't be real 3D printing without tragedy:
- Every print has a **15% natural chance** to fail mid-print and erupt into a tangled pixel **spaghetti monster**.
- Pinning him down (**35% chance**) or violently shaking him (**55% chance**) while he's printing or playing can also ruin his print.

When a print fails or breaks, he loses his mind with one of **two full cartoon meltdown sequences**:
1. **🔨 Smash the 3D Printer (`STATE_TANTRUM_PRINTER`):** Furrowed rage brows (`SPAGHETTI!!` → `#@!% SMASH!`), charges straight into his own 3D printer and explodes the spool, rails, crossbar, and hotend across the floor—then immediately regrets it (`OOPS... PARTS`), scurries around picking up all 4 scattered parts one by one, and hammers the printer back together (`FIX 3DP`).
2. **💥 Headbutt & "Break" Your OLED Glass (`STATE_TANTRUM_SCREEN`):** Shakes with pure fury (`#@!% RAGE!!`), slams headfirst into the front glass (`CRACK!!`), spiderweb-cracks the **entire OLED display** with triangular glass shards tumbling to the floor—freezes in horror (`UH OH...`), scurries around collecting every broken glass shard off the floor, and patches the glass back together (`FIX GLASS`).

### 🧲 Full 4-Way Gravity Physics
Pick up the board and rotate it **90°, 180°, 270°, or 360°** in any direction. The MPU-6050 tracks true gravity, rotates the OLED to match whichever edge is facing down, **drops PrintBuddy onto the new floor with a splat**, and lets him scramble right back onto his feet—works seamlessly in both landscape (`128×64`) and portrait (`64×128`)!

### 🕹️ Two Swappable Retro Robot Bodies (4x Tap)
Tap the button **4 times in a row** anytime to transform with a sci-fi chime and sparkle burst:
- **BMO Game Console Bot (Default):** Vertical retro handheld body with inset face screen, D-pad, A/B buttons, cartridge slot, and wild flailing noodle limbs.
- **Antenna TV-Head Mech:** Wide CRT display head with bobbing rabbit-ear antennas, side tuning dials, and sturdy bipedal mech legs.

### 👆 Giant Finger Pin-Down & The 15-Second Plot Twist
- **Hold the button (`≥ 400 ms`):** A giant pixel finger drops down from the top of the screen and squishes him flat against the floor while he vibrates, sweats, flails his limbs, and screams frantic panic beeps.
- **Keep holding past 15 seconds:** Suddenly he realizes he's *way* too into this. Panic beeps cut to a smooth purr, his eyes turn into **heart-eyes**, hearts float up beside the finger, and one of 5 rotating R-rated banners takes over the screen (`OH YEAH DADDY / PRESS ME HARDER`, `HARDER!! / DON'T STOP`, `MMMH YES / SQUISH ME`, `MY SAFE WORD / IS BANANA`, `OH GOD YES / RIGHT THERE`).
- **Release the button:** He pops back up with a cheeky wink, chime, and **`CALL ME ;)`** banner for 2.2 seconds—then casually walks right back to his 3D printer like nothing happened.

---

## 🎮 Controls Cheat Sheet

| Input | What Happens |
| :--- | :--- |
| **1x Button Tap** | Knocks him flat onto the floor; he winces & flails, then scrambles back up |
| **2x Button Tap** | Toggle Mute (speaker-X icon in the top-right corner) |
| **4x Button Tap** | Transform between **BMO Bot** and **Antenna TV-Head Mech** |
| **Hold Button (`0.4s – 15s`)** | Giant pixel finger pins him flat in total panic; pops back up relieved on release |
| **Hold Button (`15s+`)** | 🔥 **R-Rated Plot Twist** — heart-eyes, smooth purr, rotating cheeky banner, and **`CALL ME ;)`** wink on release |
| **Desk Tap / Bump** | Shocked face (`!`) + stumbles/skids sideways before catching his balance |
| **Violent Shake** | Dizzy spiral eyes + orbiting stars; flung into the wall, slides down & falls over, then scrambles up (55% chance to ruin an active print!) |
| **Rotate / Flip Board** | Rotates display to all 4 edges, drops him to the new floor, and stands him back up |

---

## 🛒 Bill of Materials

You can build this in 10 minutes on a standard breadboard with off-the-shelf parts (~$15 total):

| Qty | Part | Notes |
| :---: | :--- | :--- |
| 1 | **ESP32 Dev Module (30-pin ESP-WROOM-32)** | Micro-USB or USB-C (CP2102 / CH340) |
| 1 | **0.96" I2C OLED Display (SSD1306, 128×64)** | Single-color or dual-color yellow/cyan (`0x3C`) |
| 1 | **MPU-6050 6-Axis IMU Breakout (GY-521)** | I2C (`0x68`) |
| 1 | **Passive Piezo Buzzer** | Standard 2-pin passive buzzer (not active) |
| 1 | **Tactile Push Button** | Any momentary switch (big red arcade-style button recommended for maximum squishing satisfaction) |
| 1 | **Breadboard + Jumper Wires** | Powered via USB or 3.3V breadboard rail |

---

## 🔌 Wiring & Pinout

All peripherals share `3.3V` and common `GND`. The OLED and MPU-6050 share the same custom I2C bus (`GPIO 26 / 27`).

| Component | Module Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **SSD1306 OLED (128×64)** | `SDA` | **GPIO 26** | Shared I2C (`0x3C`) |
| **SSD1306 OLED (128×64)** | `SCL` | **GPIO 27** | Shared I2C |
| **MPU-6050 IMU (GY-521)** | `SDA` | **GPIO 26** | Shared I2C (`0x68`) |
| **MPU-6050 IMU (GY-521)** | `SCL` | **GPIO 27** | Shared I2C |
| **Passive Buzzer** | `+` | **GPIO 25** | Uses ESP32 Core 3.x+ `tone()` / `noTone()` |
| **Push Button** | Leg 1 | **GPIO 32** | `INPUT_PULLUP` (Active `LOW`), Leg 2 → `GND` |

---

## ⚡ Quick-Start: Build & Flash in 2 Minutes

### 1. Prerequisites
- **Board Package:** `esp32` by Espressif Systems (**Core 3.x or 4.x**) — select **ESP32 Dev Module**
- **USB Driver (Windows):** Silicon Labs **CP210x Universal Windows Driver** (`VID_10C4&PID_EA60`)
- **Arduino Libraries** (Library Manager):
  1. `Adafruit GFX Library`
  2. `Adafruit SSD1306`
  *(MPU-6050 is read directly over built-in `Wire`—no extra IMU library needed!)*

### 2. Flash with `arduino-cli`
```bash
git clone https://github.com/th3dstudio/PrintBuddy.git
cd PrintBuddy

arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install "Adafruit GFX Library" "Adafruit SSD1306"

arduino-cli compile --fqbn esp32:esp32:esp32 PrintBuddy
arduino-cli upload -p <COM_PORT> --fqbn esp32:esp32:esp32 PrintBuddy
```

### 3. Or Flash with Arduino IDE
1. Clone or download this repo and open `PrintBuddy/PrintBuddy.ino`.
2. Install `Adafruit GFX Library` and `Adafruit SSD1306` from **Library Manager**.
3. Select **Tools → Board → esp32 → ESP32 Dev Module** and your ESP32 serial port.
4. Click **Upload** and open Serial Monitor at **115200 baud** to watch live state transitions (`OLED OK`, `MPU6050 OK`, `[3DP] Printing Benchy...`, `[TANTRUM]`, `[PIN] 15s Easter Egg`).

---

## 🛠️ Easy Customization (Top of `PrintBuddy/PrintBuddy.ino`)

Everything is cleanly exposed as `constexpr` constants at the top of the sketch—plus your ESP32 still has **~72% flash (~915 KB) and 93% RAM free** for your own animations, prints, and pranks!

- **Gravity / IMU Orientation:** `IMU_SWAP_XY`, `IMU_INVERT_X`, `IMU_INVERT_Y`, `ORIENT_TILT_THRESHOLD_G` (adjust if you seat your MPU-6050 rotated relative to the OLED)
- **Motion Sensitivity:** `TAP_ACCEL_THRESHOLD_G`, `SHAKE_ACCEL_THRESHOLD_G`, `PICKUP_GYRO_THRESHOLD_DPS`
- **3D Printer Timings:** `PRINTER_IDLE_DELAY_MS`, `PRINTER_BUILD_MS`, `PRINT_MIN_MS`, `PRINT_MAX_MS`, `PLAY_TOY_MIN_MS`, `PLAY_TOY_MAX_MS`
- **Chaos & Failure Odds:** `PRINT_FAIL_CHANCE_PCT` (default `15%`), `PIN_BREAK_PRINT_CHANCE_PCT` (default `35%`), `SHAKE_BREAK_PRINT_CHANCE_PCT` (default `55%`)
- **15-Second Pin Easter Egg:** `PIN_EASTER_EGG_MS` (default `15000UL`), `CALL_ME_DURATION_MS`, and the `CHEEKY_PHRASES[]` array (add your own unhinged lines!)

---

## 🤝 Contributing & Ideas

Built by **TH3D Studio** for makers who love 3D printing and dumb, hilarious desk gadgets. PRs are welcome—ideas for what to add next:
- 3D-printable mini desktop enclosure (STL/STEP) with a big satisfying top squish button
- More printable pixel models (Voron cube, Flexi Rex, nozzle clog blob, filament roll)
- More swappable character skins & custom buzzer chiptunes

*If you build a PrintBuddy, star the repo and show off your desk setup!* ⭐
