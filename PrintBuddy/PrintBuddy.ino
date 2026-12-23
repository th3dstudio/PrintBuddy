/*
 * ESP32 Breadboard Desk Pet V2 (v2-body branch — Full-Body + Gravity + 3D Printer)
 * --------------------------------------------------------------------------------
 * Libraries to install (Arduino IDE Library Manager):
 *   1. Adafruit GFX Library
 *   2. Adafruit SSD1306
 *   (Uses built-in Wire library for raw MPU-6050 I2C reads; no IMU library needed.)
 *
 * Board: ESP32 Dev Module (30-pin ESP-WROOM-32), ESP32 Arduino Core 3.x+
 * Serial Monitor: 115200 baud
 *
 * Pinout:
 *   OLED SSD1306 (0x3C) : SDA -> GPIO 26, SCL -> GPIO 27, VCC -> 3.3V, GND -> GND
 *   MPU-6050 IMU (0x68) : SDA -> GPIO 26, SCL -> GPIO 27, VCC -> 3.3V, GND -> GND
 *   Passive Buzzer      : (+) -> GPIO 25, (-) -> GND
 *   Push Button         : Leg 1 -> GPIO 32 (INPUT_PULLUP, Active LOW), Leg 2 -> GND
 *
 * Character Models (Quad-Tap button to toggle):
 *   Default (Option 5)  : BMO Game Console Bot (vertical retro handheld + noodle limbs)
 *   Alternate (Option 8): Antenna TV-Head Mech (CRT head, yellow antennas + bipedal legs)
 *
 * Controls & Physics:
 *   Rotate / Flip Board : Gravity rotates to all 4 screen edges — he drops to the new floor and stands back up!
 *   Idle                : Roams briefly, then builds a 3D printer, prints objects layer-by-layer (takes 2–3.5 min),
 *                         plays with the finished print for 2–3 min, then prints something new!
 *   Desk Tap / Bump     : Shocked face ('!' + wide eyes) + stumbles/skids sideways
 *   Shake / Pick Up     : Dizzy spiral eyes + stars; thrown against screen edge, slides down & falls over, then stands up
 *   Button 1x Tap       : Knocks him over on the floor; flails briefly then scrambles back up
 *   Button Hold (>=400ms): Giant pixel finger pins him flat to the floor while he panics; pops up on release
 *   Button 2x Tap       : Toggle Mute (speaker-X icon in top-right)
 *   Button 4x Tap       : Switch body between Option 5 (BMO) and Option 8 (TV-Head Mech)
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// =============================================================================
// HARDWARE PINOUT & PERIPHERAL CONFIG
// =============================================================================
constexpr uint8_t  I2C_SDA_PIN     = 26;
constexpr uint8_t  I2C_SCL_PIN     = 27;
constexpr uint8_t  BUZZER_PIN      = 25;
constexpr uint8_t  BUTTON_PIN      = 32;

constexpr uint8_t  OLED_WIDTH      = 128;
constexpr uint8_t  OLED_HEIGHT     = 64;
constexpr int8_t   OLED_RESET_PIN  = -1;
constexpr uint8_t  OLED_I2C_ADDR   = 0x3C;

constexpr uint8_t  MPU_I2C_ADDR    = 0x68;
constexpr uint32_t I2C_CLOCK_HZ    = 400000UL;
constexpr uint32_t SERIAL_BAUD     = 115200UL;

// =============================================================================
// TUNABLE MOTION, GRAVITY ROTATION & 3D PRINTER CONSTANTS
// =============================================================================
// IMU-to-Screen axis mapping (tweak if your MPU-6050 is rotated on the breadboard)
constexpr bool     IMU_SWAP_XY               = false;  // Swap X/Y gravity axes if rotated 90 deg
constexpr bool     IMU_INVERT_X              = false;  // Flip left/right gravity direction
constexpr bool     IMU_INVERT_Y              = false;  // Flip up/down gravity direction
constexpr float    ORIENT_TILT_THRESHOLD_G   = 0.56f;  // Gravity component needed to switch screen side
constexpr uint32_t ORIENT_HOLD_MS            = 260UL;  // Must hold new orientation for N ms to drop

// Motion thresholds (MPU-6050 +/-4g accel, +/-500 deg/s gyro)
constexpr float    TAP_ACCEL_THRESHOLD_G     = 0.30f;  // Linear delta above gravity for desk tap/bump
constexpr float    SHAKE_ACCEL_THRESHOLD_G   = 0.90f;  // Strong linear delta for shake detection
constexpr float    PICKUP_GYRO_THRESHOLD_DPS = 260.0f; // Fast angular rate for shake (allows smooth flips)
constexpr uint8_t  SHAKE_HIT_COUNT           = 3;      // High-accel hits within window => thrown dizzy
constexpr uint32_t SHAKE_WINDOW_MS           = 450UL;
constexpr uint8_t  PICKUP_GYRO_HITS          = 4;      // Consecutive fast gyro hits => thrown dizzy
constexpr uint32_t MOTION_COOLDOWN_MS        = 900UL;  // Min gap between motion triggers
constexpr uint32_t BUTTON_IMU_BLANK_MS       = 350UL;  // Ignore IMU right after button press/release

// Button gesture timings
constexpr uint32_t DEBOUNCE_MS               = 35UL;
constexpr uint32_t PIN_HOLD_MS               = 400UL;   // Hold >= 400ms => pin down & panic
constexpr uint32_t PIN_EASTER_EGG_MS         = 15000UL; // Hold >= 15s => cheeky R-rated plot twist!
constexpr uint32_t CALL_ME_DURATION_MS       = 2200UL;  // Cheeky "CALL ME ;)" wink after releasing 15s hold
constexpr uint32_t MULTI_TAP_WINDOW_MS       = 320UL;   // Gap allowed between consecutive taps

// Reaction timings
constexpr uint32_t STUMBLE_DURATION_MS       = 1700UL;
constexpr uint32_t KNOCKED_DURATION_MS       = 2200UL;
constexpr uint32_t THROWN_DURATION_MS        = 3200UL;
constexpr uint32_t GRAVITY_RECOVER_MS        = 650UL;  // Brief tumble on new floor before standing up

// 3D Printer Idle Hobby timings (multi-minute printing & playing!)
constexpr uint32_t PRINTER_IDLE_DELAY_MS       = 10000UL;  // Idle time before starting/resuming 3D printer
constexpr uint32_t PRINTER_BUILD_MS            = 12000UL;  // Time to build the 3D printer frame
constexpr uint32_t PRINT_MIN_MS                = 120000UL; // Min print time (2 minutes)
constexpr uint32_t PRINT_MAX_MS                = 210000UL; // Max print time (3.5 minutes)
constexpr uint32_t PLAY_TOY_MIN_MS             = 120000UL; // Min play time with finished print (2 minutes)
constexpr uint32_t PLAY_TOY_MAX_MS             = 180000UL; // Max play time with finished print (3 minutes)
constexpr uint8_t  PRINT_FAIL_CHANCE_PCT       = 15;       // 15% natural spaghetti failure chance
constexpr uint8_t  PIN_BREAK_PRINT_CHANCE_PCT  = 35;       // 35% chance pinning him breaks active print/toy
constexpr uint8_t  SHAKE_BREAK_PRINT_CHANCE_PCT= 55;       // 55% chance violent shake breaks active print/toy
constexpr uint32_t TANTRUM_PRINTER_MS          = 12500UL;  // Smash printer -> pick up parts -> rebuild
constexpr uint32_t TANTRUM_SCREEN_MS           = 12500UL;  // Break glass screen -> pick up shards -> fix glass

// Loop polling rates
constexpr uint32_t FRAME_INTERVAL_MS         = 28UL;    // ~35 FPS animation loop
constexpr uint32_t IMU_POLL_INTERVAL_MS      = 20UL;    // 50 Hz IMU polling

// Debug output
constexpr bool     DEBUG_IMU_VERBOSE         = false;

// MPU-6050 register addresses & scale factors
constexpr uint8_t  MPU_REG_SMPLRT_DIV        = 0x19;
constexpr uint8_t  MPU_REG_CONFIG            = 0x1A;
constexpr uint8_t  MPU_REG_GYRO_CONFIG       = 0x1B;
constexpr uint8_t  MPU_REG_ACCEL_CONFIG      = 0x1C;
constexpr uint8_t  MPU_REG_ACCEL_XOUT_H      = 0x3B;
constexpr uint8_t  MPU_REG_PWR_MGMT_1        = 0x6B;
constexpr uint8_t  MPU_REG_WHO_AM_I          = 0x75;
constexpr float    ACCEL_LSB_PER_G           = 8192.0f;
constexpr float    GYRO_LSB_PER_DPS          = 65.5f;
constexpr float    GRAVITY_EMA_ALPHA         = 0.08f;

// =============================================================================
// TYPES
// =============================================================================
enum BodyModel : uint8_t {
  BODY_BMO = 0,     // Option 5: BMO Game Console Bot (default)
  BODY_TV_MECH = 1  // Option 8: Antenna TV-Head Mech (4x button tap)
};

enum PetState : uint8_t {
  STATE_IDLE = 0,
  STATE_BUILD_PRINTER,
  STATE_PRINTING,
  STATE_PLAY_TOY,
  STATE_TANTRUM_PRINTER,
  STATE_TANTRUM_SCREEN,
  STATE_STUMBLE,
  STATE_KNOCKED_OVER,
  STATE_THROWN_DIZZY,
  STATE_GRAVITY_FALL,
  STATE_PINNED
};

enum PrintItem : uint8_t {
  PRINT_BENCHY = 0,
  PRINT_ROCKET,
  PRINT_DUCK,
  PRINT_CUBE,
  PRINT_CROWN,
  PRINT_ITEM_COUNT
};

enum ButtonEvent : uint8_t {
  BTN_NONE = 0,
  BTN_SINGLE_TAP,
  BTN_DOUBLE_TAP,
  BTN_QUAD_TAP,
  BTN_HOLD_START,
  BTN_HOLD_END
};

enum MotionEvent : uint8_t {
  MOTION_NONE = 0,
  MOTION_TAP,
  MOTION_SHAKE
};

struct ToneStep {
  uint16_t freq;
  uint16_t durationMs;
  uint32_t gapMs;
};

// =============================================================================
// SOUND EFFECT SEQUENCES
// =============================================================================
const ToneStep SFX_BOOT[] = {
  { 523,  70, 25 },
  { 659,  70, 25 },
  { 784, 110,  0 }
};

const ToneStep SFX_SURPRISED[] = {
  {  620,  45, 15 },
  { 1380,  80, 20 },
  { 1620,  90,  0 }
};

const ToneStep SFX_KNOCK_OVER[] = {
  { 520,  45, 10 },
  { 310,  60, 15 },
  { 170, 110, 25 },
  { 220,  70,  0 }
};

const ToneStep SFX_DROP_FALL[] = {
  { 820, 45, 10 },
  { 620, 45, 10 },
  { 440, 50, 10 },
  { 210, 85,  0 }
};

const ToneStep SFX_WALL_SLAM_DIZZY[] = {
  {  160,  75, 15 },
  { 1180,  55, 10 },
  {  860,  55, 10 },
  { 1260,  55, 10 },
  {  780,  60, 10 },
  { 1090,  55, 10 },
  {  720,  70, 15 },
  {  960,  60, 15 },
  {  640,  90,  0 }
};

const ToneStep SFX_PANIC_LOOP[] = {
  { 1040, 45, 25 },
  { 1390, 45, 25 },
  {  920, 45, 25 },
  { 1560, 50, 55 }
};

const ToneStep SFX_RELIEF_POP[] = {
  { 440, 50, 15 },
  { 660, 75,  0 }
};

const ToneStep SFX_UNMUTE[] = {
  { 988,  60,  0 }
};

const ToneStep SFX_TRANSFORM[] = {
  {  523, 45, 15 },
  {  659, 45, 15 },
  {  784, 45, 15 },
  { 1047, 55, 15 },
  { 1319, 95,  0 }
};

const ToneStep SFX_PRINTER_READY[] = {
  { 587, 55, 20 },
  { 784, 55, 20 },
  { 988, 90,  0 }
};

const ToneStep SFX_PRINT_DONE[] = {
  {  523, 55, 18 },
  {  659, 55, 18 },
  {  784, 55, 18 },
  { 1047, 90, 20 },
  { 1319, 120, 0 }
};

const ToneStep SFX_PLAY_CHIRP[] = {
  { 880, 45, 15 },
  { 1175, 60, 0 }
};

const ToneStep SFX_CHEEKY_PURR[] = {
  { 220,  90, 25 },
  { 277,  90, 25 },
  { 330, 120, 35 },
  { 277,  95, 30 },
  { 220, 130, 220 }
};

const ToneStep SFX_WINK_CHIME[] = {
  { 659,  65, 20 },
  { 988, 120,  0 }
};

const ToneStep SFX_RAGE_SMASH[] = {
  { 420,  45, 10 },
  { 260,  55, 10 },
  { 150,  90, 15 },
  { 110, 140,  0 }
};

const ToneStep SFX_GLASS_SHATTER[] = {
  { 2200, 35, 10 },
  { 1750, 35, 10 },
  { 2450, 30, 10 },
  { 1400, 45, 15 },
  {  980, 65, 15 },
  {  620, 85,  0 }
};

const ToneStep SFX_PICKUP_BEEP[] = {
  { 740, 35, 10 },
  { 988, 45,  0 }
};

// 5 rotating adult-humor lines triggered after holding the finger down for 15+ seconds
struct CheekyPhrase {
  const char* land1;
  const char* land2;
  const char* port1;
  const char* port2;
  const char* port3;
  const char* port4;
};

const CheekyPhrase CHEEKY_PHRASES[] = {
  { "OH YEAH DADDY",  "PRESS ME HARDER", "OH YEAH",   "DADDY!!",  "PRESS ME", "HARDER" },
  { "HARDER!!",       "DON'T STOP",      "HARDER!!",  "DON'T",    "STOP!!",   ""       },
  { "MMMH YES",       "SQUISH ME",       "MMMH YES",  "SQUISH",   "ME!!",     ""       },
  { "MY SAFE WORD",   "IS BANANA",       "SAFE WORD", "IS",       "BANANA!",  ""       },
  { "OH GOD YES",     "RIGHT THERE",     "OH GOD",    "YES!!",    "RIGHT",    "THERE"  }
};
constexpr uint8_t CHEEKY_PHRASE_COUNT = sizeof(CHEEKY_PHRASES) / sizeof(CheekyPhrase);

// =============================================================================
// GLOBAL OBJECTS & STATE
// =============================================================================
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN);

bool      oledReady   = false;
bool      mpuReady    = false;
bool      isMuted     = false;
BodyModel activeBody  = BODY_BMO; // Option 5 default; 4x tap -> Option 8 (TV-Head Mech)

// Screen orientation (0, 1, 2, 3) driven by gravity!
// Default 3 = upright when breadboard is held with USB cable at top & button below OLED
uint8_t  screenRot          = 3;
uint8_t  pendingRot         = 3;
uint32_t pendingRotSinceMs  = 0;

// State machine
PetState currentState       = STATE_IDLE;
uint32_t stateEnterMs       = 0;
uint32_t lastActivityMs     = 0;
bool     pinHeldActive      = false;
bool     pinEasterEggActive = false;
uint8_t  pinPhraseIndex     = 0;
uint32_t callMeUntilMs      = 0;
uint32_t transformFxUntilMs = 0;
uint32_t reliefPopUntilMs   = 0;

// 3D Printer & Toy state (persists across pin-downs, taps, shakes, and flips!)
bool      printerBuilt      = false;
bool      printActive       = false;
uint32_t  printElapsedMs    = 0;
bool      printWillFail     = false;
uint32_t  printFailAtMs     = 0;
bool      pendingMeltdown   = false;
bool      tantrumSfxFired   = false;
uint8_t   tantrumCollected  = 0;
bool      playActive        = false;
uint32_t  playElapsedMs     = 0;
uint32_t  lastProgressMs    = 0;
PrintItem currentPrintItem  = PRINT_BENCHY;
uint32_t  printDurationMs   = 150000UL;
uint32_t  playDurationMs    = 150000UL;
uint32_t  nextPlayChirpMs   = 0;
float     toyX              = 64.0f;

// Character position & physics
float    petX               = 64.0f;
float    petTargetX         = 64.0f;
int8_t   facingDir          = 1;
bool     isWalking          = false;
uint32_t nextRoamMs         = 0;
float    walkPhase          = 0.0f;

// Gravity fall state
float    fallY              = 20.0f;
float    fallVelY           = 0.0f;
bool     fallLanded         = false;
uint32_t fallLandMs         = 0;

// Reaction physics parameters
int8_t   throwDir           = 1;
float    throwStartX        = 64.0f;
float    stumbleStartX      = 64.0f;
int8_t   stumbleDir         = 1;
float    lastImuDeltaX      = 0.0f;

// Idle eye animation timers
uint32_t nextBlinkMs        = 0;
uint32_t blinkStartMs       = 0;
bool     isBlinking         = false;
bool     pendingDoubleBlink = false;
uint32_t blinkDurationMs    = 140UL;

uint32_t nextLookMs         = 0;
float    lookTargetX        = 0.0f;
float    lookTargetY        = 0.0f;
float    curLookX           = 0.0f;
float    curLookY           = 0.0f;

// Rendering cadence
uint32_t lastFrameMs        = 0;

// Audio sequencer state
const ToneStep* sfxSeq      = nullptr;
uint8_t  sfxLen             = 0;
uint8_t  sfxIndex           = 0;
bool     sfxLoop            = false;
bool     sfxInGap           = false;
uint32_t sfxStepEndMs       = 0;

// Button debounce & multi-tap state
bool     btnRawLast           = HIGH;
bool     btnStablePressed     = false;
uint32_t btnLastEdgeMs        = 0;
uint32_t btnPressStartMs      = 0;
uint32_t btnLastReleaseMs     = 0;
bool     btnHoldFired         = false;
uint8_t  btnTapCount          = 0;
uint32_t lastButtonActivityMs = 0;

// MPU-6050 baseline & motion detection state
uint32_t lastImuPollMs      = 0;
uint32_t lastVerboseImuMs   = 0;
uint32_t lastMotionTrigMs   = 0;
uint32_t shakeWindowStartMs = 0;
uint8_t  shakeHitCount      = 0;
uint8_t  pickupGyroHits     = 0;
float    baseAx             = 0.0f;
float    baseAy             = 0.0f;
float    baseAz             = -1.0f;
float    baseAccelMag       = 1.0f;

// =============================================================================
// UTILITIES & SCREEN GEOMETRY HELPERS
// =============================================================================
float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int16_t scrW() { return display.width(); }
int16_t scrH() { return display.height(); }
int16_t floorY() { return display.height() - 2; }

float roamMinX() { return (scrW() >= 100) ? 24.0f : 18.0f; }
float roamMaxX() { return (float)scrW() - ((scrW() >= 100) ? 24.0f : 18.0f); }

int16_t printerCenterX() {
  return (scrW() >= 100) ? 98 : 48;
}

const char* stateName(PetState s) {
  switch (s) {
    case STATE_IDLE:            return "IDLE";
    case STATE_BUILD_PRINTER:   return "BUILD_PRINTER";
    case STATE_PRINTING:        return "PRINTING";
    case STATE_PLAY_TOY:        return "PLAY_TOY";
    case STATE_TANTRUM_PRINTER: return "TANTRUM_PRINTER";
    case STATE_TANTRUM_SCREEN:  return "TANTRUM_SCREEN";
    case STATE_STUMBLE:         return "STUMBLE";
    case STATE_KNOCKED_OVER:  return "KNOCKED_OVER";
    case STATE_THROWN_DIZZY:  return "THROWN_DIZZY";
    case STATE_GRAVITY_FALL:  return "GRAVITY_FALL";
    case STATE_PINNED:        return "PINNED";
    default:                  return "UNKNOWN";
  }
}

const char* bodyName(BodyModel b) {
  return (b == BODY_BMO) ? "BMO (Option 5)" : "TV-Head Mech (Option 8)";
}

const char* printItemName(PrintItem item) {
  switch (item) {
    case PRINT_BENCHY: return "Benchy";
    case PRINT_ROCKET: return "Rocket";
    case PRINT_DUCK:   return "Duck";
    case PRINT_CUBE:   return "Cube";
    case PRINT_CROWN:  return "Crown";
    default:           return "Toy";
  }
}

// =============================================================================
// NON-BLOCKING BUZZER SFX ENGINE (GPIO 25)
// =============================================================================
void stopSfx() {
  sfxSeq   = nullptr;
  sfxLen   = 0;
  sfxIndex = 0;
  sfxLoop  = false;
  sfxInGap = false;
  noTone(BUZZER_PIN);
}

void startSfxStep(uint32_t now) {
  if (sfxSeq == nullptr || sfxIndex >= sfxLen) {
    stopSfx();
    return;
  }
  const ToneStep& step = sfxSeq[sfxIndex];
  sfxInGap = false;
  if (step.freq > 0 && !isMuted) {
    tone(BUZZER_PIN, step.freq);
  } else {
    noTone(BUZZER_PIN);
  }
  sfxStepEndMs = now + step.durationMs;
}

void playSfx(const ToneStep* seq, uint8_t len, bool loopSeq, uint32_t now) {
  if (isMuted || seq == nullptr || len == 0) {
    stopSfx();
    return;
  }
  sfxSeq   = seq;
  sfxLen   = len;
  sfxIndex = 0;
  sfxLoop  = loopSeq;
  startSfxStep(now);
}

void updateSfx(uint32_t now) {
  if (sfxSeq == nullptr) return;
  if (isMuted) {
    stopSfx();
    return;
  }
  if ((int32_t)(now - sfxStepEndMs) < 0) return;

  const ToneStep& step = sfxSeq[sfxIndex];
  if (!sfxInGap && step.gapMs > 0) {
    noTone(BUZZER_PIN);
    sfxInGap = true;
    sfxStepEndMs = now + step.gapMs;
    return;
  }

  sfxIndex++;
  if (sfxIndex >= sfxLen) {
    if (sfxLoop) {
      sfxIndex = 0;
    } else {
      stopSfx();
      return;
    }
  }
  startSfxStep(now);
}

// =============================================================================
// RAW WIRE MPU-6050 DRIVER + 4-WAY GRAVITY ORIENTATION DETECTOR
// =============================================================================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool mpuReadBytes(uint8_t startReg, uint8_t count, uint8_t* buf) {
  Wire.beginTransmission(MPU_I2C_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t got = Wire.requestFrom(MPU_I2C_ADDR, count, (uint8_t)true);
  if (got != count) {
    return false;
  }
  for (uint8_t i = 0; i < count; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

bool readMpuSample(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  uint8_t raw[14];
  if (!mpuReadBytes(MPU_REG_ACCEL_XOUT_H, 14, raw)) {
    return false;
  }
  int16_t rawAx = (int16_t)((raw[0]  << 8) | raw[1]);
  int16_t rawAy = (int16_t)((raw[2]  << 8) | raw[3]);
  int16_t rawAz = (int16_t)((raw[4]  << 8) | raw[5]);
  int16_t rawGx = (int16_t)((raw[8]  << 8) | raw[9]);
  int16_t rawGy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t rawGz = (int16_t)((raw[12] << 8) | raw[13]);

  ax = rawAx / ACCEL_LSB_PER_G;
  ay = rawAy / ACCEL_LSB_PER_G;
  az = rawAz / ACCEL_LSB_PER_G;
  gx = rawGx / GYRO_LSB_PER_DPS;
  gy = rawGy / GYRO_LSB_PER_DPS;
  gz = rawGz / GYRO_LSB_PER_DPS;
  return true;
}

bool initMPU6050() {
  uint8_t whoAmI = 0xFF;
  if (!mpuReadBytes(MPU_REG_WHO_AM_I, 1, &whoAmI)) {
    Serial.println("MPU6050 FAIL (no I2C response at 0x68)");
    return false;
  }
  if (whoAmI == 0x00 || whoAmI == 0xFF) {
    Serial.print("MPU6050 FAIL (invalid WHO_AM_I=0x");
    Serial.print(whoAmI, HEX);
    Serial.println(")");
    return false;
  }

  bool ok = true;
  ok &= mpuWriteReg(MPU_REG_PWR_MGMT_1,   0x00);
  delay(10);
  ok &= mpuWriteReg(MPU_REG_CONFIG,       0x03);
  ok &= mpuWriteReg(MPU_REG_SMPLRT_DIV,   0x04);
  ok &= mpuWriteReg(MPU_REG_GYRO_CONFIG,  0x08);
  ok &= mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x08);

  if (!ok) {
    Serial.println("MPU6050 FAIL (config write error)");
    return false;
  }
  Serial.println("MPU6050 OK");
  return true;
}

void calibrateImuBaseline() {
  if (!mpuReady) return;
  const uint8_t samples = 15;
  float sumAx = 0.0f, sumAy = 0.0f, sumAz = 0.0f;
  uint8_t good = 0;

  for (uint8_t i = 0; i < samples; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readMpuSample(ax, ay, az, gx, gy, gz)) {
      sumAx += ax;
      sumAy += ay;
      sumAz += az;
      good++;
    }
    delay(5);
  }

  if (good > 0) {
    baseAx = sumAx / good;
    baseAy = sumAy / good;
    baseAz = sumAz / good;
    baseAccelMag = sqrtf(baseAx * baseAx + baseAy * baseAy + baseAz * baseAz);
    Serial.print("IMU baseline: ax=");
    Serial.print(baseAx, 2);
    Serial.print(" ay=");
    Serial.print(baseAy, 2);
    Serial.print(" az=");
    Serial.print(baseAz, 2);
    Serial.print(" mag=");
    Serial.println(baseAccelMag, 2);
  }
}

uint8_t detectGravityRotation(float ax, float ay, float az, uint8_t currentRot) {
  float gx = IMU_SWAP_XY ? ay : ax;
  float gy = IMU_SWAP_XY ? ax : ay;
  if (IMU_INVERT_X) gx = -gx;
  if (IMU_INVERT_Y) gy = -gy;

  // Flat on desk: keep current orientation instead of snapping sideways
  if (fabsf(az) > 0.80f && fabsf(gx) < 0.42f && fabsf(gy) < 0.42f) {
    return currentRot;
  }

  // Tilted onto one of the 4 sides (180-deg corrected for all 4 edges):
  float absX = fabsf(gx);
  float absY = fabsf(gy);
  if (absX > absY && absX >= ORIENT_TILT_THRESHOLD_G) {
    return (gx > 0.0f) ? 2 : 0;
  }
  if (absY >= absX && absY >= ORIENT_TILT_THRESHOLD_G) {
    return (gy > 0.0f) ? 3 : 1;
  }
  return currentRot;
}

void applyGravityRotation(uint8_t newRot, uint32_t now); // Forward decl

MotionEvent updateIMU(uint32_t now) {
  if (!mpuReady) return MOTION_NONE;
  if ((uint32_t)(now - lastImuPollMs) < IMU_POLL_INTERVAL_MS) return MOTION_NONE;
  lastImuPollMs = now;

  float ax, ay, az, gx, gy, gz;
  if (!readMpuSample(ax, ay, az, gx, gy, gz)) {
    return MOTION_NONE;
  }

  // Check 4-way gravity orientation (when not actively pinned down)
  if (currentState != STATE_PINNED) {
    uint8_t wantRot = detectGravityRotation(ax, ay, az, screenRot);
    if (wantRot != screenRot) {
      if (wantRot != pendingRot) {
        pendingRot        = wantRot;
        pendingRotSinceMs = now;
      } else if ((uint32_t)(now - pendingRotSinceMs) >= ORIENT_HOLD_MS) {
        applyGravityRotation(wantRot, now);
        baseAx = ax; baseAy = ay; baseAz = az;
        shakeHitCount    = 0;
        pickupGyroHits   = 0;
        lastMotionTrigMs = now;
        return MOTION_NONE;
      }
    } else {
      pendingRot = screenRot;
    }
  }

  // Rotation-invariant dynamic acceleration: magnitude delta from 1g gravity!
  // Never falsely triggers when holding the board at any tilt or orientation.
  float accelMag     = sqrtf(ax * ax + ay * ay + az * az);
  float linearDeltaG = fabsf(accelMag - baseAccelMag);
  float gyroMag      = sqrtf(gx * gx + gy * gy + gz * gz);

  float dAx = ax - baseAx;
  float dAy = ay - baseAy;
  if (fabsf(dAx) > 0.20f) {
    lastImuDeltaX = dAx;
  } else if (fabsf(dAy) > 0.20f) {
    lastImuDeltaX = dAy;
  }

  // Always smoothly track gravity direction & resting magnitude when not shaking
  if (linearDeltaG < TAP_ACCEL_THRESHOLD_G && gyroMag < 100.0f) {
    baseAx       += (ax - baseAx) * GRAVITY_EMA_ALPHA;
    baseAy       += (ay - baseAy) * GRAVITY_EMA_ALPHA;
    baseAz       += (az - baseAz) * GRAVITY_EMA_ALPHA;
    baseAccelMag += (accelMag - baseAccelMag) * 0.02f;
  }

  if (DEBUG_IMU_VERBOSE && (uint32_t)(now - lastVerboseImuMs) >= 200UL) {
    lastVerboseImuMs = now;
    Serial.print("IMU ax="); Serial.print(ax, 2);
    Serial.print(" ay=");    Serial.print(ay, 2);
    Serial.print(" az=");    Serial.print(az, 2);
    Serial.print(" dynG=");  Serial.print(linearDeltaG, 2);
    Serial.print(" gyro=");  Serial.println(gyroMag, 0);
  }

  bool buttonBlanked = btnStablePressed ||
                       ((uint32_t)(now - lastButtonActivityMs) < BUTTON_IMU_BLANK_MS);
  if (buttonBlanked || currentState == STATE_PINNED ||
      currentState == STATE_GRAVITY_FALL || currentState == STATE_THROWN_DIZZY) {
    shakeHitCount  = 0;
    pickupGyroHits = 0;
    return MOTION_NONE;
  }

  if (shakeHitCount > 0 && (uint32_t)(now - shakeWindowStartMs) > SHAKE_WINDOW_MS) {
    shakeHitCount = 0;
  }

  if (linearDeltaG >= SHAKE_ACCEL_THRESHOLD_G) {
    if (shakeHitCount == 0) {
      shakeWindowStartMs = now;
    }
    shakeHitCount++;
  }

  if (gyroMag >= PICKUP_GYRO_THRESHOLD_DPS) {
    if (pickupGyroHits < 255) pickupGyroHits++;
  } else if (pickupGyroHits > 0) {
    pickupGyroHits--;
  }

  bool inCooldown = ((uint32_t)(now - lastMotionTrigMs) < MOTION_COOLDOWN_MS);
  bool canEscalateToThrown = (currentState == STATE_STUMBLE) &&
                             (shakeHitCount >= SHAKE_HIT_COUNT || pickupGyroHits >= PICKUP_GYRO_HITS);

  if (shakeHitCount >= SHAKE_HIT_COUNT || pickupGyroHits >= PICKUP_GYRO_HITS) {
    if (!inCooldown || canEscalateToThrown) {
      shakeHitCount    = 0;
      pickupGyroHits   = 0;
      lastMotionTrigMs = now;
      return MOTION_SHAKE;
    }
  }

  if (!inCooldown && linearDeltaG >= TAP_ACCEL_THRESHOLD_G) {
    lastMotionTrigMs = now;
    return MOTION_TAP;
  }

  return MOTION_NONE;
}

// =============================================================================
// DEBOUNCED MULTI-TAP + HOLD BUTTON HANDLER (GPIO 32, INPUT_PULLUP)
// =============================================================================
ButtonEvent updateButton(uint32_t now) {
  ButtonEvent ev = BTN_NONE;
  bool raw = digitalRead(BUTTON_PIN);

  if (raw != btnRawLast) {
    btnRawLast    = raw;
    btnLastEdgeMs = now;
  }

  if ((uint32_t)(now - btnLastEdgeMs) >= DEBOUNCE_MS) {
    bool pressed = (raw == LOW);

    if (pressed != btnStablePressed) {
      btnStablePressed     = pressed;
      lastButtonActivityMs = now;

      if (pressed) {
        btnPressStartMs = now;
        btnHoldFired    = false;
      } else {
        btnLastReleaseMs = now;
        if (btnHoldFired) {
          if (pinHeldActive) {
            ev = BTN_HOLD_END;
          }
          btnHoldFired = false;
          btnTapCount  = 0;
        } else {
          btnTapCount++;
          if (btnTapCount >= 4) {
            btnTapCount = 0;
            ev = BTN_QUAD_TAP;
          }
        }
      }
    }
  }

  if (btnStablePressed && !btnHoldFired &&
      (uint32_t)(now - btnPressStartMs) >= PIN_HOLD_MS) {
    btnHoldFired = true;
    btnTapCount  = 0;
    ev = BTN_HOLD_START;
  }

  if (btnTapCount > 0 && !btnStablePressed &&
      (uint32_t)(now - btnLastReleaseMs) > MULTI_TAP_WINDOW_MS) {
    uint8_t count = btnTapCount;
    btnTapCount = 0;
    ev = (count == 2) ? BTN_DOUBLE_TAP : BTN_SINGLE_TAP;
  }

  return ev;
}

// =============================================================================
// STATE MACHINE
// =============================================================================
void scheduleNextBlink(uint32_t now) {
  nextBlinkMs = now + (uint32_t)random(2200, 5200);
}

void scheduleNextLook(uint32_t now) {
  nextLookMs = now + (uint32_t)random(1400, 3400);
}

void scheduleNextRoam(uint32_t now) {
  nextRoamMs = now + (uint32_t)random(1200, 3200);
}

PrintItem pickNextPrintItem(PrintItem prev) {
  uint8_t next = (uint8_t)random(0, PRINT_ITEM_COUNT);
  if (next == (uint8_t)prev) {
    next = (next + 1) % PRINT_ITEM_COUNT;
  }
  return (PrintItem)next;
}

void setState(PetState newState, const char* reason, uint32_t now) {
  PetState oldState = currentState;
  currentState = newState;
  stateEnterMs = now;

  Serial.print("[STATE] ");
  Serial.print(stateName(oldState));
  Serial.print(" -> ");
  Serial.print(stateName(newState));
  Serial.print(" (");
  Serial.print(reason);
  Serial.println(")");

  if (newState != STATE_IDLE && newState != STATE_PRINTING && newState != STATE_PLAY_TOY) {
    isBlinking         = false;
    pendingDoubleBlink = false;
    isWalking          = false;
  }

  switch (newState) {
    case STATE_IDLE:
      pinHeldActive = false;
      scheduleNextBlink(now);
      scheduleNextLook(now);
      scheduleNextRoam(now);
      if (oldState == STATE_PINNED) {
        stopSfx();
      }
      break;

    case STATE_BUILD_PRINTER:
      pinHeldActive = false;
      isWalking     = false;
      petX = (scrW() >= 100) ? 46.0f : 22.0f;
      Serial.println("[3DP] Building 3D printer...");
      break;

    case STATE_PRINTING:
      pinHeldActive = false;
      printerBuilt  = true;
      playActive    = false;
      scheduleNextBlink(now);
      scheduleNextRoam(now);
      if (!printActive) {
        printActive      = true;
        printElapsedMs   = 0;
        currentPrintItem = pickNextPrintItem(currentPrintItem);
        printDurationMs  = (uint32_t)random(PRINT_MIN_MS, PRINT_MAX_MS + 1UL);
        printWillFail    = (random(0, 100) < PRINT_FAIL_CHANCE_PCT);
        if (printWillFail) {
          uint32_t failPct = (uint32_t)random(35, 88);
          printFailAtMs    = (printDurationMs * failPct) / 100UL;
        } else {
          printFailAtMs = 0;
        }
        Serial.print("[3DP] Printing ");
        Serial.print(printItemName(currentPrintItem));
        Serial.print(" for ");
        Serial.print(printDurationMs / 1000UL);
        Serial.println(printWillFail ? "s (doomed to spaghetti!)" : "s");
      } else {
        Serial.print("[3DP] Resuming ");
        Serial.print(printItemName(currentPrintItem));
        Serial.print(" at ");
        Serial.print((int)(clampf((float)printElapsedMs / (float)printDurationMs, 0.0f, 1.0f) * 100.0f));
        Serial.println("%");
      }
      break;

    case STATE_PLAY_TOY:
      pinHeldActive   = false;
      printActive     = false;
      nextPlayChirpMs = now + 2500UL;
      toyX            = clampf(petX + 18.0f, 18.0f, (float)scrW() - 18.0f);
      scheduleNextBlink(now);
      if (!playActive) {
        playActive     = true;
        playElapsedMs  = 0;
        playDurationMs = (uint32_t)random(PLAY_TOY_MIN_MS, PLAY_TOY_MAX_MS + 1UL);
        playSfx(SFX_PRINT_DONE, sizeof(SFX_PRINT_DONE) / sizeof(ToneStep), false, now);
        Serial.print("[3DP] Playing with ");
        Serial.print(printItemName(currentPrintItem));
        Serial.print(" for ");
        Serial.print(playDurationMs / 1000UL);
        Serial.println("s");
      } else {
        Serial.print("[3DP] Resuming play with ");
        Serial.println(printItemName(currentPrintItem));
      }
      break;

    case STATE_TANTRUM_PRINTER:
      pinHeldActive    = false;
      printActive      = false;
      playActive       = false;
      printWillFail    = false;
      pendingMeltdown  = false;
      tantrumSfxFired  = false;
      tantrumCollected = 0;
      petX             = (scrW() >= 100) ? 46.0f : 22.0f;
      Serial.println("[TANTRUM] Smashing the 3D printer -> picking up parts -> rebuilding!");
      break;

    case STATE_TANTRUM_SCREEN:
      pinHeldActive    = false;
      printActive      = false;
      playActive       = false;
      printWillFail    = false;
      pendingMeltdown  = false;
      tantrumSfxFired  = false;
      tantrumCollected = 0;
      petX             = (float)scrW() * 0.5f;
      Serial.println("[TANTRUM] Breaking the OLED glass -> picking up shards -> fixing glass!");
      break;

    case STATE_STUMBLE:
      lastActivityMs = now;
      stumbleStartX  = petX;
      if (petX < roamMinX() + 14.0f) {
        stumbleDir = 1;
      } else if (petX > roamMaxX() - 14.0f) {
        stumbleDir = -1;
      } else {
        stumbleDir = (lastImuDeltaX >= 0.0f) ? 1 : -1;
      }
      facingDir = stumbleDir;
      playSfx(SFX_SURPRISED, sizeof(SFX_SURPRISED) / sizeof(ToneStep), false, now);
      break;

    case STATE_KNOCKED_OVER:
      lastActivityMs = now;
      playSfx(SFX_KNOCK_OVER, sizeof(SFX_KNOCK_OVER) / sizeof(ToneStep), false, now);
      break;

    case STATE_THROWN_DIZZY:
      lastActivityMs = now;
      throwStartX    = petX;
      if ((printActive || playActive) && !pendingMeltdown) {
        if (random(0, 100) < SHAKE_BREAK_PRINT_CHANCE_PCT) {
          pendingMeltdown = true;
          Serial.println("[3DP] Violent shake BROKE the print!");
        }
      }
      if (fabsf(lastImuDeltaX) > 0.20f) {
        throwDir = (lastImuDeltaX > 0.0f) ? 1 : -1;
      } else {
        throwDir = -throwDir;
      }
      playSfx(SFX_WALL_SLAM_DIZZY, sizeof(SFX_WALL_SLAM_DIZZY) / sizeof(ToneStep), false, now);
      break;

    case STATE_GRAVITY_FALL:
      lastActivityMs = now;
      fallY          = 22.0f;
      fallVelY       = 0.8f;
      fallLanded     = false;
      fallLandMs     = 0;
      petX           = clampf((float)scrW() * 0.5f, roamMinX(), roamMaxX());
      playSfx(SFX_DROP_FALL, sizeof(SFX_DROP_FALL) / sizeof(ToneStep), false, now);
      break;

    case STATE_PINNED:
      lastActivityMs     = now;
      pinHeldActive      = true;
      pinEasterEggActive = false;
      if ((printActive || playActive) && !pendingMeltdown) {
        if (random(0, 100) < PIN_BREAK_PRINT_CHANCE_PCT) {
          pendingMeltdown = true;
          Serial.println("[3DP] Pressing on him BROKE the print!");
        }
      }
      petX               = clampf(petX, (scrW() >= 100) ? 34.0f : 28.0f, (scrW() >= 100) ? 94.0f : (float)scrW() - 28.0f);
      playSfx(SFX_PANIC_LOOP, sizeof(SFX_PANIC_LOOP) / sizeof(ToneStep), true, now);
      break;
  }
}

void applyGravityRotation(uint8_t newRot, uint32_t now) {
  screenRot = newRot;
  display.setRotation(screenRot);
  Serial.print("[ORIENT] Rotated screen to ");
  Serial.print(screenRot * 90);
  Serial.print(" deg (");
  Serial.print(scrW());
  Serial.print("x");
  Serial.print(scrH());
  Serial.println(") — dropping pet!");
  setState(STATE_GRAVITY_FALL, "gravity rotation", now);
}

void handleButtonEvent(ButtonEvent ev, uint32_t now) {
  if (ev == BTN_NONE) return;

  if (ev == BTN_QUAD_TAP) {
    activeBody         = (activeBody == BODY_BMO) ? BODY_TV_MECH : BODY_BMO;
    transformFxUntilMs = now + 900UL;
    lastActivityMs     = now;
    Serial.print("[BODY] Switched to ");
    Serial.println(bodyName(activeBody));
    playSfx(SFX_TRANSFORM, sizeof(SFX_TRANSFORM) / sizeof(ToneStep), false, now);
    return;
  }

  if (ev == BTN_DOUBLE_TAP) {
    isMuted        = !isMuted;
    lastActivityMs = now;
    Serial.print("[AUDIO] Mute ");
    Serial.println(isMuted ? "ON" : "OFF");
    if (isMuted) {
      stopSfx();
    } else {
      playSfx(SFX_UNMUTE, sizeof(SFX_UNMUTE) / sizeof(ToneStep), false, now);
    }
    return;
  }

  if (ev == BTN_HOLD_START) {
    setState(STATE_PINNED, "pinned down", now);
    return;
  }

  if (ev == BTN_HOLD_END) {
    bool hadEasterEgg  = pinEasterEggActive;
    pinHeldActive      = false;
    pinEasterEggActive = false;
    lastActivityMs     = now;
    reliefPopUntilMs   = now + 420UL;
    setState(STATE_IDLE, hadEasterEgg ? "pin released (after 15s easter egg)" : "pin released", now);
    if (hadEasterEgg) {
      pinPhraseIndex = (pinPhraseIndex + 1) % CHEEKY_PHRASE_COUNT;
      callMeUntilMs  = now + CALL_ME_DURATION_MS;
      playSfx(SFX_WINK_CHIME, sizeof(SFX_WINK_CHIME) / sizeof(ToneStep), false, now);
    } else {
      playSfx(SFX_RELIEF_POP, sizeof(SFX_RELIEF_POP) / sizeof(ToneStep), false, now);
    }
    return;
  }

  if (ev == BTN_SINGLE_TAP) {
    setState(STATE_KNOCKED_OVER, "button tap knock-over", now);
    return;
  }
}

void handleMotionEvent(MotionEvent ev, uint32_t now) {
  if (ev == MOTION_NONE) return;

  if (ev == MOTION_SHAKE) {
    setState(STATE_THROWN_DIZZY, "shake wall-slam", now);
  } else if (ev == MOTION_TAP) {
    if (currentState != STATE_THROWN_DIZZY && currentState != STATE_PINNED && currentState != STATE_GRAVITY_FALL) {
      setState(STATE_STUMBLE, "desk tap stumble", now);
    }
  }
}

void updateBlinkAndGaze(uint32_t now) {
  if (!isBlinking && (int32_t)(now - nextBlinkMs) >= 0) {
    isBlinking      = true;
    blinkStartMs    = now;
    blinkDurationMs = (uint32_t)random(115, 165);
    if (!pendingDoubleBlink && random(0, 5) == 0) {
      pendingDoubleBlink = true;
    }
  }
  if (isBlinking && (uint32_t)(now - blinkStartMs) >= blinkDurationMs) {
    isBlinking = false;
    if (pendingDoubleBlink) {
      pendingDoubleBlink = false;
      nextBlinkMs        = now + 110UL;
    } else {
      scheduleNextBlink(now);
    }
  }
  curLookX += (lookTargetX - curLookX) * 0.25f;
  curLookY += (lookTargetY - curLookY) * 0.25f;
}

void updateStateMachine(uint32_t now) {
  uint32_t elapsed = now - stateEnterMs;
  uint32_t dt      = now - lastProgressMs;
  if (dt > 200UL) dt = 200UL;
  lastProgressMs = now;

  switch (currentState) {
    case STATE_IDLE: {
      updateBlinkAndGaze(now);

      // Resume any interrupted 3D print or toy play right after pop-up / "CALL ME ;)" finishes!
      bool recoveryFxDone = ((int32_t)(reliefPopUntilMs - now) <= 0) &&
                            ((int32_t)(callMeUntilMs - now) <= 0);
      if (recoveryFxDone) {
        if (pendingMeltdown) {
          PetState tantrum = (random(0, 2) == 0) ? STATE_TANTRUM_PRINTER : STATE_TANTRUM_SCREEN;
          setState(tantrum, "print broken -> cartoon meltdown!", now);
          return;
        }
        if (printActive) {
          setState(STATE_PRINTING, "resume interrupted 3D print", now);
          return;
        }
        if (playActive) {
          setState(STATE_PLAY_TOY, "resume playing with toy", now);
          return;
        }
      }

      // Start building / using the 3D printer once idle for PRINTER_IDLE_DELAY_MS!
      if ((uint32_t)(now - lastActivityMs) >= PRINTER_IDLE_DELAY_MS) {
        if (!printerBuilt) {
          setState(STATE_BUILD_PRINTER, "idle -> build 3D printer", now);
        } else {
          setState(STATE_PRINTING, "idle -> start new 3D print", now);
        }
        return;
      }

      // Roam left & right along current floor
      if (!isWalking && (int32_t)(now - nextRoamMs) >= 0) {
        petTargetX = (float)random((long)roamMinX(), (long)roamMaxX() + 1L);
        facingDir  = (petTargetX >= petX) ? 1 : -1;
        isWalking  = true;
      }
      if (isWalking) {
        float diff  = petTargetX - petX;
        float speed = 0.95f;
        if (fabsf(diff) <= speed) {
          petX      = petTargetX;
          isWalking = false;
          scheduleNextRoam(now);
        } else {
          petX += (diff > 0.0f) ? speed : -speed;
          walkPhase += 0.34f;
        }
        lookTargetX = (float)facingDir * 2.5f;
        lookTargetY = 0.0f;
      } else if ((int32_t)(now - nextLookMs) >= 0) {
        lookTargetX = (float)random(-3, 4);
        lookTargetY = (float)random(-2, 2);
        scheduleNextLook(now);
      }
      break;
    }

    case STATE_BUILD_PRINTER: {
      updateBlinkAndGaze(now);
      lookTargetX = 2.5f; // Look toward the 3D printer being built!
      lookTargetY = 0.0f;
      if (elapsed >= PRINTER_BUILD_MS) {
        printerBuilt = true;
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_PRINTING, "printer built -> start first print", now);
      }
      break;
    }

    case STATE_PRINTING: {
      updateBlinkAndGaze(now);
      // Pet paces excitedly on the left side while watching the 3D printer work!
      float maxWatchX = (scrW() >= 100) ? 58.0f : 22.0f;
      float minWatchX = (scrW() >= 100) ? 24.0f : 16.0f;
      if (!isWalking && (int32_t)(now - nextRoamMs) >= 0) {
        petTargetX = (float)random((long)minWatchX, (long)maxWatchX + 1L);
        facingDir  = (petTargetX >= petX) ? 1 : -1;
        isWalking  = true;
      }
      if (isWalking) {
        float diff = petTargetX - petX;
        if (fabsf(diff) <= 0.7f) {
          petX      = petTargetX;
          isWalking = false;
          scheduleNextRoam(now);
        } else {
          petX += (diff > 0.0f) ? 0.7f : -0.7f;
          walkPhase += 0.28f;
        }
      }
      lookTargetX = 2.5f; // Keeps watching the printer!
      lookTargetY = -0.5f;

      printElapsedMs += dt;
      if (printWillFail && printElapsedMs >= printFailAtMs) {
        printActive    = false;
        printWillFail  = false;
        printElapsedMs = 0;
        PetState tantrum = (random(0, 2) == 0) ? STATE_TANTRUM_PRINTER : STATE_TANTRUM_SCREEN;
        setState(tantrum, "15% spaghetti print failure -> meltdown!", now);
        break;
      }
      if (printElapsedMs >= printDurationMs) {
        printActive    = false;
        printElapsedMs = 0;
        setState(STATE_PLAY_TOY, "print finished -> play with toy", now);
      }
      break;
    }

    case STATE_TANTRUM_PRINTER: {
      // 0..1400ms: Rage at spaghetti | 1400..3600ms: SMASH printer | 3600..8200ms: Pick up parts | 8200..12500ms: Rebuild
      int16_t px = printerCenterX();
      if (elapsed >= 1400UL && !tantrumSfxFired) {
        tantrumSfxFired = true;
        playSfx(SFX_RAGE_SMASH, sizeof(SFX_RAGE_SMASH) / sizeof(ToneStep), false, now);
      }
      if (elapsed < 1400UL) {
        petX = (scrW() >= 100) ? 54.0f : 24.0f;
      } else if (elapsed < 2200UL) {
        // Charge & slam into printer!
        float t = (float)(elapsed - 1400UL) / 800.0f;
        petX = ((scrW() >= 100) ? 54.0f : 24.0f) + sinf(t * 3.14159f) * 20.0f;
      } else if (elapsed < 3600UL) {
        petX = (scrW() >= 100) ? 50.0f : 24.0f;
      } else if (elapsed < 8200UL) {
        // Scurry along floor picking up the 4 scattered parts (one every ~1.15s)
        uint32_t pe = elapsed - 3600UL;
        uint8_t stepIdx = (uint8_t)(pe / 1150UL);
        if (stepIdx > 3) stepIdx = 3;
        if (stepIdx > tantrumCollected) {
          tantrumCollected = stepIdx;
          playSfx(SFX_PICKUP_BEEP, sizeof(SFX_PICKUP_BEEP) / sizeof(ToneStep), false, now);
        }
        float partXs[4] = { 18.0f, 34.0f, (scrW() >= 100) ? 62.0f : 44.0f, (scrW() >= 100) ? 80.0f : 52.0f };
        float phase = (float)(pe % 1150UL) / 1150.0f;
        float target = (phase < 0.5f) ? partXs[stepIdx] : ((float)px - 22.0f);
        petX += (target - petX) * 0.22f;
        walkPhase += 0.38f;
      } else {
        // Stand beside printer and hammer it back together!
        float target = (scrW() >= 100) ? 50.0f : 22.0f;
        petX += (target - petX) * 0.2f;
      }

      if (elapsed >= TANTRUM_PRINTER_MS) {
        printerBuilt   = true;
        lastActivityMs = now - (PRINTER_IDLE_DELAY_MS - 2500UL);
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_IDLE, "rebuilt smashed 3D printer!", now);
      }
      break;
    }

    case STATE_TANTRUM_SCREEN: {
      // 0..1300ms: Rage wind-up | 1300..3500ms: HEADBUTT & SHATTER GLASS | 3500..8200ms: Pick up shards | 8200..12500ms: Fix glass
      float midX = (float)scrW() * 0.5f;
      if (elapsed >= 1300UL && !tantrumSfxFired) {
        tantrumSfxFired = true;
        playSfx(SFX_GLASS_SHATTER, sizeof(SFX_GLASS_SHATTER) / sizeof(ToneStep), false, now);
      }
      if (elapsed < 3500UL) {
        petX = midX;
      } else if (elapsed < 8200UL) {
        uint32_t pe = elapsed - 3500UL;
        uint8_t stepIdx = (uint8_t)(pe / 1175UL);
        if (stepIdx > 3) stepIdx = 3;
        if (stepIdx > tantrumCollected) {
          tantrumCollected = stepIdx;
          playSfx(SFX_PICKUP_BEEP, sizeof(SFX_PICKUP_BEEP) / sizeof(ToneStep), false, now);
        }
        float shardXs[4] = { 16.0f, (scrW() >= 100) ? 108.0f : 50.0f, (scrW() >= 100) ? 38.0f : 24.0f, (scrW() >= 100) ? 88.0f : 42.0f };
        float phase = (float)(pe % 1175UL) / 1175.0f;
        float target = (phase < 0.5f) ? shardXs[stepIdx] : midX;
        petX += (target - petX) * 0.22f;
        walkPhase += 0.38f;
      } else {
        petX += (midX - petX) * 0.2f;
      }

      if (elapsed >= TANTRUM_SCREEN_MS) {
        lastActivityMs = now - (PRINTER_IDLE_DELAY_MS - 2500UL);
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_IDLE, "rebuilt broken screen glass!", now);
      }
      break;
    }

    case STATE_PLAY_TOY: {
      updateBlinkAndGaze(now);
      // Play with the finished 3D-printed toy for 2-3 minutes!
      float center = (scrW() >= 100) ? 46.0f : 26.0f;
      float span   = (scrW() >= 100) ? 20.0f : 8.0f;
      petX = center + sinf((float)playElapsedMs * 0.0014f) * span;
      walkPhase += 0.25f;
      lookTargetX = (cosf((float)playElapsedMs * 0.0014f) >= 0.0f) ? 2.0f : -2.0f;
      lookTargetY = -1.0f;

      // Occasional cute happy chirp while playing (every ~25s)
      if ((int32_t)(now - nextPlayChirpMs) >= 0) {
        nextPlayChirpMs = now + (uint32_t)random(22000UL, 35000UL);
        playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
      }

      playElapsedMs += dt;
      if (playElapsedMs >= playDurationMs) {
        playActive    = false;
        playElapsedMs = 0;
        setState(STATE_PRINTING, "done playing -> print something new", now);
      }
      break;
    }

    case STATE_STUMBLE: {
      float t = clampf((float)elapsed / 550.0f, 0.0f, 1.0f);
      float easeOut = 1.0f - (1.0f - t) * (1.0f - t);
      petX = clampf(stumbleStartX + (float)stumbleDir * 14.0f * easeOut, roamMinX(), roamMaxX());
      if (elapsed >= STUMBLE_DURATION_MS) {
        setState(STATE_IDLE, "stumble recovered", now);
      }
      break;
    }

    case STATE_KNOCKED_OVER:
      if (elapsed >= KNOCKED_DURATION_MS) {
        setState(STATE_IDLE, "scrambled back up", now);
      }
      break;

    case STATE_THROWN_DIZZY: {
      float wallX = (throwDir > 0) ? ((float)scrW() - 22.0f) : 22.0f;
      if (elapsed < 360UL) {
        float t = (float)elapsed / 360.0f;
        petX = throwStartX + (wallX - throwStartX) * t;
      } else if (elapsed < 820UL) {
        float t = (float)(elapsed - 360UL) / 460.0f;
        petX = clampf(wallX - (float)throwDir * (8.0f * t), 22.0f, (float)scrW() - 22.0f);
      } else {
        petX = clampf(wallX - (float)throwDir * 8.0f, 22.0f, (float)scrW() - 22.0f);
      }
      if (elapsed >= THROWN_DURATION_MS) {
        setState(STATE_IDLE, "recovered from wall slam", now);
      }
      break;
    }

    case STATE_GRAVITY_FALL: {
      if (!fallLanded) {
        fallVelY += 1.35f;
        fallY    += fallVelY;
        if (fallY >= (float)floorY()) {
          fallY      = (float)floorY();
          fallLanded = true;
          fallLandMs = now;
        }
      } else if ((uint32_t)(now - fallLandMs) >= GRAVITY_RECOVER_MS) {
        setState(STATE_IDLE, "stood up on new side", now);
      }
      break;
    }

    case STATE_PINNED:
      if (!pinEasterEggActive && elapsed >= PIN_EASTER_EGG_MS) {
        pinEasterEggActive = true;
        Serial.print("[PIN] 15s Easter Egg -> ");
        Serial.print(CHEEKY_PHRASES[pinPhraseIndex].land1);
        Serial.print(" / ");
        Serial.println(CHEEKY_PHRASES[pinPhraseIndex].land2);
        playSfx(SFX_CHEEKY_PURR, sizeof(SFX_CHEEKY_PURR) / sizeof(ToneStep), true, now);
      }
      break;
  }
}

// =============================================================================
// FACE & EXPRESSION RENDERING PRIMITIVES
// =============================================================================
void drawMiniSpiralEye(int16_t cx, int16_t cy, float baseAngle, float maxR) {
  const uint8_t steps = 20;
  int16_t prevX = cx;
  int16_t prevY = cy;
  for (uint8_t i = 1; i <= steps; i++) {
    float t     = (float)i / (float)steps;
    float angle = baseAngle + t * 2.4f * 6.283185f;
    float rad   = t * maxR;
    int16_t x   = cx + (int16_t)(cosf(angle) * rad);
    int16_t y   = cy + (int16_t)(sinf(angle) * rad);
    display.drawLine(prevX, prevY, x, y, SSD1306_WHITE);
    prevX = x;
    prevY = y;
  }
}

void drawFaceEyes(int16_t fcx, int16_t fcy, int16_t sep, uint8_t mode, uint32_t now) {
  // mode: 0=idle, 1=shocked, 2=dizzy(spiral), 3=wince, 4=panic(pinned), 6=happy(playing!)
  if (mode == 2) {
    float spin = (float)now * 0.014f;
    drawMiniSpiralEye(fcx - sep, fcy,  spin, 4.0f);
    drawMiniSpiralEye(fcx + sep, fcy, -spin, 4.0f);
    return;
  }

  if (mode == 4) {
    int16_t jx = ((now / 35UL) % 2 == 0) ? -1 : 1;
    int16_t jy = ((now / 50UL) % 2 == 0) ? -1 : 0;
    display.fillCircle(fcx - sep, fcy, 4, SSD1306_WHITE);
    display.fillCircle(fcx + sep, fcy, 4, SSD1306_WHITE);
    display.fillRect(fcx - sep - 1 + jx, fcy - 1 + jy, 2, 2, SSD1306_BLACK);
    display.fillRect(fcx + sep - 1 + jx, fcy - 1 + jy, 2, 2, SSD1306_BLACK);
    return;
  }

  if (mode == 1) {
    int16_t px = (int16_t)(sinf((float)now * 0.045f) * 1.4f);
    int16_t py = (int16_t)(cosf((float)now * 0.055f) * 1.0f);
    display.fillCircle(fcx - sep, fcy - 1, 3, SSD1306_WHITE);
    display.fillCircle(fcx + sep, fcy - 1, 3, SSD1306_WHITE);
    display.fillRect(fcx - sep + px, fcy - 1 + py, 2, 2, SSD1306_BLACK);
    display.fillRect(fcx + sep + px, fcy - 1 + py, 2, 2, SSD1306_BLACK);
    display.drawCircle(fcx, fcy + 4, 2, SSD1306_WHITE);
    return;
  }

  if (mode == 3) {
    display.drawLine(fcx - sep - 2, fcy - 2, fcx - sep + 2, fcy,     SSD1306_WHITE);
    display.drawLine(fcx - sep - 2, fcy + 2, fcx - sep + 2, fcy,     SSD1306_WHITE);
    display.drawLine(fcx + sep + 2, fcy - 2, fcx + sep - 2, fcy,     SSD1306_WHITE);
    display.drawLine(fcx + sep + 2, fcy + 2, fcx + sep - 2, fcy,     SSD1306_WHITE);
    display.drawLine(fcx - 2, fcy + 4, fcx + 2, fcy + 4, SSD1306_WHITE);
    return;
  }

  if (mode == 6) {
    // Happy '^ ^' squinting eyes while playing with 3D printed toy!
    display.drawLine(fcx - sep - 2, fcy + 1, fcx - sep,     fcy - 2, SSD1306_WHITE);
    display.drawLine(fcx - sep,     fcy - 2, fcx - sep + 2, fcy + 1, SSD1306_WHITE);
    display.drawLine(fcx + sep - 2, fcy + 1, fcx + sep,     fcy - 2, SSD1306_WHITE);
    display.drawLine(fcx + sep,     fcy - 2, fcx + sep + 2, fcy + 1, SSD1306_WHITE);
    display.drawLine(fcx - 2, fcy + 4, fcx + 2, fcy + 4, SSD1306_WHITE);
    return;
  }

  if (mode == 7) {
    // Loving heart-eyes for 15s pin-down Easter egg!
    auto miniHeart = [&](int16_t hx, int16_t hy) {
      display.fillCircle(hx - 1, hy - 1, 1, SSD1306_WHITE);
      display.fillCircle(hx + 2, hy - 1, 1, SSD1306_WHITE);
      display.fillTriangle(hx - 2, hy, hx + 3, hy, hx, hy + 3, SSD1306_WHITE);
    };
    miniHeart(fcx - sep, fcy);
    miniHeart(fcx + sep, fcy);
    // Cheeky happy open mouth
    display.drawLine(fcx - 2, fcy + 4, fcx + 2, fcy + 4, SSD1306_WHITE);
    display.drawPixel(fcx, fcy + 5, SSD1306_WHITE);
    return;
  }

  if (mode == 8) {
    // Cheeky wink for "CALL ME ;)" aftermath!
    int16_t eh = (activeBody == BODY_BMO) ? 5 : 6;
    int16_t ew = (activeBody == BODY_BMO) ? 4 : 5;
    display.fillRoundRect(fcx - sep - ew / 2, fcy - eh / 2, ew, eh, 1, SSD1306_WHITE);
    display.drawLine(fcx + sep - 2, fcy - 2, fcx + sep + 2, fcy,     SSD1306_WHITE);
    display.drawLine(fcx + sep - 2, fcy + 2, fcx + sep + 2, fcy,     SSD1306_WHITE);
    // Smirk
    display.drawLine(fcx - 2, fcy + 4, fcx + 2, fcy + 4, SSD1306_WHITE);
    display.drawPixel(fcx + 3, fcy + 3, SSD1306_WHITE);
    return;
  }

  if (mode == 9) {
    // Furious rage face! Furrowed slanted brows + gritted mouth
    display.drawLine(fcx - sep - 3, fcy - 3, fcx - sep + 2, fcy - 1, SSD1306_WHITE);
    display.drawLine(fcx + sep + 3, fcy - 3, fcx + sep - 2, fcy - 1, SSD1306_WHITE);
    display.fillRect(fcx - sep - 2, fcy, 4, 3, SSD1306_WHITE);
    display.fillRect(fcx + sep - 2, fcy, 4, 3, SSD1306_WHITE);
    display.drawRect(fcx - 3, fcy + 4, 7, 2, SSD1306_WHITE);
    return;
  }

  // mode == 0: Cute idle / roaming / watching eyes
  int16_t lx = fcx - sep + (int16_t)roundf(curLookX);
  int16_t rx = fcx + sep + (int16_t)roundf(curLookX);
  int16_t ey = fcy + (int16_t)roundf(curLookY);

  if (isBlinking) {
    display.fillRect(lx - 2, ey, 5, 1, SSD1306_WHITE);
    display.fillRect(rx - 2, ey, 5, 1, SSD1306_WHITE);
  } else {
    int16_t eh = (activeBody == BODY_BMO) ? 5 : 7;
    int16_t ew = (activeBody == BODY_BMO) ? 4 : 5;
    display.fillRoundRect(lx - ew / 2, ey - eh / 2, ew, eh, 1, SSD1306_WHITE);
    display.fillRoundRect(rx - ew / 2, ey - eh / 2, ew, eh, 1, SSD1306_WHITE);
  }
  if (activeBody == BODY_BMO) {
    display.drawLine(fcx - 2, fcy + 4, fcx + 2, fcy + 4, SSD1306_WHITE);
  }
}

// =============================================================================
// 3D PRINTER & PRINTED TOY RENDERERS
// =============================================================================
void drawPrintObject(PrintItem item, int16_t cx, int16_t baseY, float progress) {
  // Draws pixel-art 3D-printed item from bottom up based on progress (0.0..1.0)
  // Item bounding box: ~16px wide x 14px tall above baseY
  int16_t maxH = 14;
  int16_t visibleH = (int16_t)roundf(clampf(progress, 0.0f, 1.0f) * (float)maxH);
  if (visibleH <= 0) return;
  int16_t minY = baseY - visibleH;

  auto px = [&](int16_t x, int16_t y) {
    if (y >= minY && y <= baseY) display.drawPixel(x, y, SSD1306_WHITE);
  };
  auto hline = [&](int16_t x0, int16_t x1, int16_t y) {
    if (y >= minY && y <= baseY) display.drawLine(x0, y, x1, y, SSD1306_WHITE);
  };

  switch (item) {
    case PRINT_BENCHY:
      // Classic 3D Benchy tugboat!
      hline(cx - 5, cx + 5, baseY);
      hline(cx - 6, cx + 6, baseY - 1);
      hline(cx - 7, cx + 6, baseY - 2);
      hline(cx - 7, cx + 5, baseY - 3);
      hline(cx - 6, cx + 4, baseY - 4);
      // Cabin walls + window gap
      hline(cx - 4, cx + 2, baseY - 5);
      px(cx - 4, baseY - 6); px(cx - 3, baseY - 6); px(cx + 1, baseY - 6); px(cx + 2, baseY - 6);
      px(cx - 4, baseY - 7); px(cx - 3, baseY - 7); px(cx + 1, baseY - 7); px(cx + 2, baseY - 7);
      // Roof
      hline(cx - 5, cx + 3, baseY - 8);
      hline(cx - 4, cx + 2, baseY - 9);
      // Smokestack
      hline(cx - 2, cx,     baseY - 10);
      hline(cx - 2, cx,     baseY - 11);
      hline(cx - 2, cx,     baseY - 12);
      break;

    case PRINT_ROCKET:
      // Mini Rocket with side fins!
      px(cx - 5, baseY); px(cx - 4, baseY); px(cx + 4, baseY); px(cx + 5, baseY);
      hline(cx - 5, cx - 3, baseY - 1); hline(cx + 3, cx + 5, baseY - 1);
      hline(cx - 4, cx + 4, baseY - 2);
      hline(cx - 3, cx + 3, baseY - 3);
      hline(cx - 3, cx + 3, baseY - 4);
      hline(cx - 3, cx + 3, baseY - 5);
      px(cx - 3, baseY - 6); px(cx - 2, baseY - 6); px(cx + 2, baseY - 6); px(cx + 3, baseY - 6); // porthole
      hline(cx - 3, cx + 3, baseY - 7);
      hline(cx - 2, cx + 2, baseY - 8);
      hline(cx - 2, cx + 2, baseY - 9);
      hline(cx - 1, cx + 1, baseY - 10);
      hline(cx - 1, cx + 1, baseY - 11);
      px(cx, baseY - 12);
      px(cx, baseY - 13);
      break;

    case PRINT_DUCK:
      // Cute 3D-printed rubber ducky!
      hline(cx - 5, cx + 4, baseY);
      hline(cx - 6, cx + 5, baseY - 1);
      hline(cx - 6, cx + 5, baseY - 2);
      hline(cx - 6, cx + 4, baseY - 3);
      hline(cx - 5, cx + 3, baseY - 4);
      hline(cx - 2, cx + 3, baseY - 5);
      hline(cx - 1, cx + 4, baseY - 6);
      hline(cx - 1, cx + 6, baseY - 7); // beak!
      hline(cx - 1, cx + 5, baseY - 8);
      px(cx - 1, baseY - 9); px(cx, baseY - 9); px(cx + 2, baseY - 9); px(cx + 3, baseY - 9); // eye
      hline(cx, cx + 3, baseY - 10);
      break;

    case PRINT_CUBE:
      // Calibration cube with X face
      for (int16_t row = 0; row <= 10; row++) {
        int16_t y = baseY - row;
        if (row == 0 || row == 10) {
          hline(cx - 5, cx + 5, y);
        } else {
          px(cx - 5, y); px(cx + 5, y);
          if (row >= 2 && row <= 8) {
            int16_t d = row - 5;
            px(cx + d, y);
            px(cx - d, y);
          }
        }
      }
      break;

    case PRINT_CROWN:
      // Tiny royal crown!
      hline(cx - 6, cx + 6, baseY);
      hline(cx - 6, cx + 6, baseY - 1);
      hline(cx - 6, cx + 6, baseY - 2);
      hline(cx - 6, cx + 6, baseY - 3);
      hline(cx - 6, cx - 4, baseY - 4); hline(cx - 1, cx + 1, baseY - 4); hline(cx + 4, cx + 6, baseY - 4);
      hline(cx - 6, cx - 5, baseY - 5); hline(cx - 1, cx + 1, baseY - 5); hline(cx + 5, cx + 6, baseY - 5);
      px(cx - 6, baseY - 6); px(cx, baseY - 6); px(cx + 6, baseY - 6);
      px(cx - 6, baseY - 7); px(cx, baseY - 7); px(cx + 6, baseY - 7);
      break;

    default:
      break;
  }
}

void draw3DPrinter(int16_t px, int16_t fy, float buildProg, bool isPrinting, float printProg, PrintItem item, uint32_t now) {
  // Compact Cartesian 3D printer: 36px wide in landscape, 26px wide in portrait
  int16_t halfW = (scrW() >= 100) ? 18 : 13;
  int16_t left  = px - halfW;
  int16_t right = px + halfW;
  int16_t fullW = halfW * 2;
  int16_t top   = fy - 38;
  int16_t bedY  = fy - 6;

  // Stage 1 (0..25%): Base & heated print bed
  if (buildProg >= 0.05f) {
    display.drawRoundRect(left, fy - 5, fullW, 5, 1, SSD1306_WHITE);
    display.drawLine(left + 4, bedY, right - 4, bedY, SSD1306_WHITE);
  }
  // Stage 2 (25..55%): Vertical Z-gantry rails
  if (buildProg >= 0.25f) {
    float railT = clampf((buildProg - 0.25f) / 0.30f, 0.0f, 1.0f);
    int16_t railH = (int16_t)roundf(railT * 33.0f);
    display.fillRect(left + 2,  fy - 5 - railH, 2, railH, SSD1306_WHITE);
    display.fillRect(right - 4, fy - 5 - railH, 2, railH, SSD1306_WHITE);
  }
  // Stage 3 (55..80%): Top frame crossbar + filament spool on top!
  if (buildProg >= 0.55f) {
    display.fillRect(left + 1, top, fullW - 2, 2, SSD1306_WHITE);
    // Spool holder + spinning spool
    int16_t spoolX = px + (halfW / 2);
    display.drawCircle(spoolX, top - 5, 4, SSD1306_WHITE);
    if (isPrinting) {
      int16_t sp = ((now / 180UL) % 2 == 0) ? 2 : -2;
      display.drawLine(spoolX - sp, top - 5, spoolX + sp, top - 5, SSD1306_WHITE);
    }
  }
  // Stage 4 (80..100%): X-gantry + moving hotend nozzle!
  if (buildProg >= 0.80f) {
    int16_t layerH = isPrinting ? (int16_t)roundf(printProg * 14.0f) : 14;
    int16_t nozzleY = bedY - 1 - layerH;
    int16_t gantryY = nozzleY - 6;
    if (gantryY < top + 4) gantryY = top + 4;
    display.drawLine(left + 4, gantryY, right - 4, gantryY, SSD1306_WHITE);

    int16_t nozzleX = px;
    if (isPrinting) {
      float sweep = (scrW() >= 100) ? 6.0f : 4.0f;
      nozzleX = px + (int16_t)roundf(sinf((float)now * 0.012f) * sweep);
    }
    // Hotend carriage + nozzle tip
    display.fillRect(nozzleX - 2, gantryY - 2, 5, 5, SSD1306_WHITE);
    display.drawLine(nozzleX, gantryY + 3, nozzleX, nozzleY, SSD1306_WHITE);

    // Draw the object growing layer-by-layer on the print bed!
    if (isPrinting) {
      drawPrintObject(item, px, bedY - 1, printProg);
    }
  }
}

// =============================================================================
// TOP BAND EFFECTS & GIANT FINGER
// =============================================================================
void drawGiantFinger(int16_t cx, int16_t fingerTopY, int16_t fingerBottomY) {
  int16_t fw = 16;
  int16_t fx = cx - 8;
  int16_t h  = fingerBottomY - fingerTopY;
  if (h < 12) h = 12;
  display.fillRoundRect(fx, fingerTopY, fw, h, 5, SSD1306_WHITE);
  display.drawRoundRect(fx + 3, fingerBottomY - 10, fw - 6, 7, 2, SSD1306_BLACK);
}

void drawCenteredTextLine(const char* txt, int16_t y, uint16_t color) {
  if (txt == nullptr || txt[0] == '\0') return;
  int16_t len = (int16_t)strlen(txt);
  int16_t x   = (scrW() - len * 6) / 2;
  if (x < 1) x = 1;
  display.setTextSize(1);
  display.setTextColor(color);
  display.setCursor(x, y);
  display.print(txt);
}

void drawFloatingHeart(int16_t hx, int16_t hy) {
  display.fillCircle(hx - 2, hy, 2, SSD1306_WHITE);
  display.fillCircle(hx + 2, hy, 2, SSD1306_WHITE);
  display.fillTriangle(hx - 4, hy + 1, hx + 4, hy + 1, hx, hy + 5, SSD1306_WHITE);
}

void drawTopBandEffects(uint32_t now) {
  int16_t w = scrW();
  // Mute indicator in top-right
  if (isMuted) {
    int16_t mx = w - 11;
    display.fillRect(mx, 4, 2, 4, SSD1306_WHITE);
    display.drawLine(mx + 2, 4, mx + 4, 2, SSD1306_WHITE);
    display.drawLine(mx + 2, 7, mx + 4, 9, SSD1306_WHITE);
    display.drawLine(mx + 4, 2, mx + 4, 9, SSD1306_WHITE);
    display.drawLine(mx + 6, 3, mx + 9, 8, SSD1306_WHITE);
    display.drawLine(mx + 9, 3, mx + 6, 8, SSD1306_WHITE);
  }

  // Body-switch sparkle burst
  if ((int32_t)(transformFxUntilMs - now) > 0) {
    int16_t cx = (int16_t)roundf(petX);
    int16_t sp = (int16_t)((900UL - (transformFxUntilMs - now)) / 25UL);
    display.drawLine(cx - 12 - sp / 2, 7, cx - 8 - sp / 2, 7, SSD1306_WHITE);
    display.drawLine(cx - 10 - sp / 2, 5, cx - 10 - sp / 2, 9, SSD1306_WHITE);
    display.drawLine(cx + 8 + sp / 2, 7, cx + 12 + sp / 2, 7, SSD1306_WHITE);
    display.drawLine(cx + 10 + sp / 2, 5, cx + 10 + sp / 2, 9, SSD1306_WHITE);
  }

  int16_t cx = (int16_t)roundf(petX);
  uint32_t elapsed = now - stateEnterMs;

  switch (currentState) {
    case STATE_BUILD_PRINTER: {
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(4, 3);
      display.print("BUILD 3DP");
      int16_t barW = (w >= 100) ? 46 : 24;
      int16_t barX = (w >= 100) ? 64 : 4;
      int16_t barY = (w >= 100) ? 4 : 13;
      float p = clampf((float)elapsed / (float)PRINTER_BUILD_MS, 0.0f, 1.0f);
      display.drawRect(barX, barY, barW, 6, SSD1306_WHITE);
      display.fillRect(barX + 1, barY + 1, (int16_t)((barW - 2) * p), 4, SSD1306_WHITE);
      break;
    }

    case STATE_PRINTING: {
      float p = clampf((float)printElapsedMs / (float)printDurationMs, 0.0f, 1.0f);
      int pct = (int)(p * 100.0f);
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(3, 3);
      if (w >= 100) {
        display.print(printItemName(currentPrintItem));
        display.print(" ");
        display.print(pct);
        display.print("%");
        display.drawRect(74, 4, 38, 6, SSD1306_WHITE);
        display.fillRect(75, 5, (int16_t)(36.0f * p), 4, SSD1306_WHITE);
      } else {
        display.print(pct);
        display.print("%");
        display.drawRect(30, 4, 22, 6, SSD1306_WHITE);
        display.fillRect(31, 5, (int16_t)(20.0f * p), 4, SSD1306_WHITE);
      }
      break;
    }

    case STATE_PLAY_TOY: {
      // Cute floating sparkles / mini heart in top band!
      int16_t hx = (int16_t)clampf(cx, 14, w - 16);
      int16_t hy = 5 + (int16_t)(sinf((float)now * 0.008f) * 2.0f);
      display.fillCircle(hx - 2, hy, 2, SSD1306_WHITE);
      display.fillCircle(hx + 2, hy, 2, SSD1306_WHITE);
      display.fillTriangle(hx - 4, hy + 1, hx + 4, hy + 1, hx, hy + 5, SSD1306_WHITE);
      break;
    }

    case STATE_STUMBLE: {
      int16_t x = (int16_t)clampf(cx, 12, w - 16);
      display.fillRect(x - 1, 2, 3, 7, SSD1306_WHITE);
      display.fillRect(x - 1, 11, 3, 2, SSD1306_WHITE);
      display.drawLine(x - 9, 5, x - 5, 8, SSD1306_WHITE);
      display.drawLine(x + 9, 5, x + 5, 8, SSD1306_WHITE);
      break;
    }

    case STATE_THROWN_DIZZY: {
      float ang = (float)now * 0.0085f;
      int16_t ox = (int16_t)clampf(cx, 20, w - 20);
      int16_t rx = (w >= 100) ? 18 : 12;
      for (uint8_t i = 0; i < 3; i++) {
        float a = ang + i * 2.0944f;
        int16_t sx = ox + (int16_t)(cosf(a) * rx);
        int16_t sy = 8  + (int16_t)(sinf(a) * 4.0f);
        display.drawLine(sx - 2, sy, sx + 2, sy, SSD1306_WHITE);
        display.drawLine(sx, sy - 2, sx, sy + 2, SSD1306_WHITE);
      }
      break;
    }

    case STATE_KNOCKED_OVER:
    case STATE_GRAVITY_FALL: {
      int16_t bx = (int16_t)clampf(cx, 14, w - 16);
      int16_t wob = ((now / 90UL) % 2 == 0) ? 0 : 1;
      display.drawLine(bx - 10, 6 + wob, bx - 6, 9 + wob, SSD1306_WHITE);
      display.drawLine(bx + 10, 6 + wob, bx + 6, 9 + wob, SSD1306_WHITE);
      display.drawLine(bx, 3 + wob, bx, 8 + wob, SSD1306_WHITE);
      break;
    }

    case STATE_PINNED: {
      if (pinEasterEggActive) {
        const CheekyPhrase& ph = CHEEKY_PHRASES[pinPhraseIndex];
        if (w >= 100) {
          // Landscape bold banner at top (y = 0..20)
          display.fillRoundRect(1, 0, w - 2, 20, 2, SSD1306_WHITE);
          drawCenteredTextLine(ph.land1, 2,  SSD1306_BLACK);
          drawCenteredTextLine(ph.land2, 11, SSD1306_BLACK);
        } else {
          // Portrait bold banner at top (y = 2..40)
          uint8_t lines = (ph.port4[0] != '\0') ? 4 : 3;
          int16_t bh = lines * 9 + 4;
          display.fillRoundRect(1, 2, w - 2, bh, 2, SSD1306_WHITE);
          drawCenteredTextLine(ph.port1, 4,  SSD1306_BLACK);
          drawCenteredTextLine(ph.port2, 13, SSD1306_BLACK);
          drawCenteredTextLine(ph.port3, 22, SSD1306_BLACK);
          if (lines == 4) {
            drawCenteredTextLine(ph.port4, 31, SSD1306_BLACK);
          }
        }
        // Floating hearts rising on both sides of the finger!
        int16_t hBase = (w >= 100) ? 28 : 56;
        int16_t lift1 = (int16_t)((now / 90UL) % 10UL);
        int16_t lift2 = (int16_t)(((now / 90UL) + 5UL) % 10UL);
        int16_t sideX = (w >= 100) ? 26 : 20;
        drawFloatingHeart(cx - sideX, hBase + 6 - lift1);
        drawFloatingHeart(cx + sideX, hBase + 6 - lift2);
      } else {
        int16_t wob = ((now / 55UL) % 2 == 0) ? 0 : 1;
        int16_t spread = (w >= 100) ? 24 : 18;
        display.fillRect(cx - spread - 2, 2 + wob, 2, 6, SSD1306_WHITE);
        display.fillRect(cx - spread - 2, 10 + wob, 2, 2, SSD1306_WHITE);
        display.fillRect(cx + spread,     2 + wob, 2, 6, SSD1306_WHITE);
        display.fillRect(cx + spread,     10 + wob, 2, 2, SSD1306_WHITE);
        display.drawLine(cx - 15, 4 + wob, cx - 13, 8 + wob, SSD1306_WHITE);
        display.fillCircle(cx - 13, 9 + wob, 2, SSD1306_WHITE);
        display.drawLine(cx + 15, 4 + wob, cx + 13, 8 + wob, SSD1306_WHITE);
        display.fillCircle(cx + 13, 9 + wob, 2, SSD1306_WHITE);
      }
      break;
    }

    case STATE_IDLE: {
      if ((int32_t)(callMeUntilMs - now) > 0) {
        display.fillRoundRect(2, 1, w - 4, 13, 2, SSD1306_WHITE);
        drawCenteredTextLine("CALL ME ;)", 4, SSD1306_BLACK);
      }
      break;
    }

    case STATE_TANTRUM_PRINTER: {
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      if (elapsed < 3600UL) {
        drawCenteredTextLine(elapsed < 1400UL ? "SPAGHETTI!!" : "#@!% SMASH!", 3, SSD1306_WHITE);
      } else if (elapsed < 8200UL) {
        drawCenteredTextLine("OOPS... PARTS", 3, SSD1306_WHITE);
      } else {
        float fp = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        display.setCursor(3, 3);
        display.print("FIX 3DP");
        int16_t bw = (w >= 100) ? 50 : 18;
        int16_t bx = (w >= 100) ? 54 : 44;
        display.drawRect(bx, 4, bw, 6, SSD1306_WHITE);
        display.fillRect(bx + 1, 5, (int16_t)((bw - 2) * fp), 4, SSD1306_WHITE);
      }
      break;
    }

    case STATE_TANTRUM_SCREEN: {
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      if (elapsed < 1300UL) {
        drawCenteredTextLine("#@!% RAGE!!", 3, SSD1306_WHITE);
      } else if (elapsed < 3500UL) {
        drawCenteredTextLine("CRACK!!", 3, SSD1306_WHITE);
      } else if (elapsed < 8200UL) {
        drawCenteredTextLine("UH OH...", 3, SSD1306_WHITE);
      } else {
        float fp = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        display.setCursor(3, 3);
        display.print("FIX GLASS");
        if (w >= 100) {
          display.drawRect(64, 4, 46, 6, SSD1306_WHITE);
          display.fillRect(65, 5, (int16_t)(44.0f * fp), 4, SSD1306_WHITE);
        }
      }
      break;
    }

    default:
      break;
  }
}

// =============================================================================
// FULL-BODY RENDERERS: OPTION 5 (BMO) & OPTION 8 (TV-HEAD MECH)
// =============================================================================
void drawBMOStanding(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  int16_t bob = (int16_t)roundf(fabsf(walkSin) * -2.0f);
  int16_t bx  = cx + (int16_t)roundf(tiltX);
  int16_t top = baseY - 44 + bob;

  display.drawRoundRect(bx - 14, top, 28, 34, 3, SSD1306_WHITE);
  display.drawRoundRect(bx - 11, top + 3, 22, 14, 2, SSD1306_WHITE);
  drawFaceEyes(bx, top + 9, 5, faceMode, now);

  display.fillRect(bx - 9, top + 22, 6, 2, SSD1306_WHITE);
  display.fillRect(bx - 7, top + 20, 2, 6, SSD1306_WHITE);
  display.fillCircle(bx + 4, top + 24, 1, SSD1306_WHITE);
  display.fillCircle(bx + 8, top + 21, 2, SSD1306_WHITE);
  display.drawLine(bx - 9, top + 29, bx + 1, top + 29, SSD1306_WHITE);

  int16_t armL = (int16_t)roundf(armWave * 6.0f);
  int16_t armR = (int16_t)roundf(-armWave * 6.0f);
  display.drawLine(bx - 14, top + 18, bx - 21, top + 23 + armL, SSD1306_WHITE);
  display.drawLine(bx + 14, top + 18, bx + 21, top + 23 + armR, SSD1306_WHITE);

  int16_t legL = (int16_t)roundf(walkSin * 3.0f);
  int16_t legR = (int16_t)roundf(-walkSin * 3.0f);
  display.drawLine(cx - 6, top + 34, cx - 6 + legL, baseY - 1, SSD1306_WHITE);
  display.drawLine(cx + 6, top + 34, cx + 6 + legR, baseY - 1, SSD1306_WHITE);
  display.fillRect(cx - 9 + legL, baseY - 2, 4, 2, SSD1306_WHITE);
  display.fillRect(cx + 6 + legR, baseY - 2, 4, 2, SSD1306_WHITE);
}

void drawTVMechStanding(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  int16_t bob = (int16_t)roundf(fabsf(walkSin) * -2.0f);
  int16_t bx  = cx + (int16_t)roundf(tiltX);
  int16_t top = baseY - 40 + bob;

  int16_t antWob = (int16_t)roundf(walkSin * 2.0f + tiltX * 0.5f);
  display.drawLine(bx - 4, top, bx - 14 + antWob, top - 12, SSD1306_WHITE);
  display.drawLine(bx + 4, top, bx + 14 + antWob, top - 12, SSD1306_WHITE);
  display.fillCircle(bx - 14 + antWob, top - 12, 2, SSD1306_WHITE);
  display.fillCircle(bx + 14 + antWob, top - 12, 2, SSD1306_WHITE);

  display.drawRoundRect(bx - 20, top, 40, 22, 4, SSD1306_WHITE);
  display.drawRoundRect(bx - 16, top + 3, 26, 16, 2, SSD1306_WHITE);
  drawFaceEyes(bx - 3, top + 11, 6, faceMode, now);
  display.fillCircle(bx + 15, top + 7, 1, SSD1306_WHITE);
  display.fillCircle(bx + 15, top + 12, 1, SSD1306_WHITE);

  display.drawRect(bx - 10, top + 22, 20, 7, SSD1306_WHITE);
  int16_t armL = (int16_t)roundf(armWave * 5.0f);
  int16_t armR = (int16_t)roundf(-armWave * 5.0f);
  display.drawLine(bx - 11, top + 24, bx - 18, top + 29 + armL, SSD1306_WHITE);
  display.drawLine(bx - 11, top + 25, bx - 18, top + 30 + armL, SSD1306_WHITE);
  display.drawLine(bx + 11, top + 24, bx + 18, top + 29 + armR, SSD1306_WHITE);
  display.drawLine(bx + 11, top + 25, bx + 18, top + 30 + armR, SSD1306_WHITE);

  int16_t legL = (int16_t)roundf(walkSin * 2.5f);
  int16_t legR = (int16_t)roundf(-walkSin * 2.5f);
  display.fillRect(cx - 8 + legL, top + 29, 5, 10 - bob, SSD1306_WHITE);
  display.fillRect(cx + 3 + legR, top + 29, 5, 10 - bob, SSD1306_WHITE);
  display.fillRect(cx - 11 + legL, baseY - 3, 8, 3, SSD1306_WHITE);
  display.fillRect(cx + 3 + legR, baseY - 3, 8, 3, SSD1306_WHITE);
}

void drawStandingBody(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  if (activeBody == BODY_BMO) {
    drawBMOStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now);
  } else {
    drawTVMechStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now);
  }
}

void drawBodyHorizontal(int16_t cx, int16_t fy, uint8_t faceMode, bool flailLimbs, bool isPinned, uint32_t now) {
  int16_t jx = isPinned ? (((now / 35UL) % 2 == 0) ? -1 : 1) : 0;
  int16_t flail = flailLimbs ? (((now / 65UL) % 2 == 0) ? -4 : 4) : 0;
  int16_t x = cx + jx;

  if (activeBody == BODY_BMO) {
    int16_t y = fy - 18;
    display.drawRoundRect(x - 21, y, 42, 16, 3, SSD1306_WHITE);
    display.drawRoundRect(x - 17, y + 2, 24, 12, 2, SSD1306_WHITE);
    drawFaceEyes(x - 5, y + 8, 6, faceMode, now);
    display.fillCircle(x + 13, y + 5, 1, SSD1306_WHITE);
    display.fillCircle(x + 16, y + 9, 2, SSD1306_WHITE);
    if (flailLimbs || isPinned) {
      display.drawLine(x - 21, y + 6, x - 30, y - 2 + flail, SSD1306_WHITE);
      display.drawLine(x + 21, y + 6, x + 30, y - 1 - flail, SSD1306_WHITE);
      display.drawLine(x - 12, y + 16, x - 19, fy - 1 + (flail / 2), SSD1306_WHITE);
      display.drawLine(x + 12, y + 16, x + 19, fy - 1 - (flail / 2), SSD1306_WHITE);
    }
  } else {
    int16_t y = fy - 18;
    display.drawRoundRect(x - 24, y, 48, 16, 3, SSD1306_WHITE);
    drawFaceEyes(x, y + 8, 9, faceMode, now);
    int16_t aw = flailLimbs ? (flail / 2) : 0;
    display.drawLine(x - 18, y, x - 29, y - 5 + aw, SSD1306_WHITE);
    display.fillCircle(x - 29, y - 5 + aw, 2, SSD1306_WHITE);
    display.drawLine(x + 18, y, x + 29, y - 5 - aw, SSD1306_WHITE);
    display.fillCircle(x + 29, y - 5 - aw, 2, SSD1306_WHITE);
    if (flailLimbs || isPinned) {
      display.fillRect(x - 18, fy - 3 - abs(flail / 2), 8, 3, SSD1306_WHITE);
      display.fillRect(x + 10, fy - 3 - abs(flail / 2), 8, 3, SSD1306_WHITE);
    } else {
      display.fillRect(x - 18, fy - 3, 8, 3, SSD1306_WHITE);
      display.fillRect(x + 10, fy - 3, 8, 3, SSD1306_WHITE);
    }
  }
}

void drawWallSlam(int16_t wallDir, int16_t yOffset, uint32_t now) {
  int16_t w  = scrW();
  int16_t bx = (wallDir > 0) ? (w - 24) : 4;
  int16_t by = 22 + yOffset;
  display.drawRoundRect(bx, by, 20, 34, 3, SSD1306_WHITE);
  drawFaceEyes(bx + 10, by + 13, 5, 2, now);

  int16_t wx = (wallDir > 0) ? (w - 3) : 2;
  int16_t inward = -wallDir;
  display.drawLine(wx, by + 4,  wx + inward * 5, by,      SSD1306_WHITE);
  display.drawLine(wx, by + 17, wx + inward * 6, by + 17, SSD1306_WHITE);
  display.drawLine(wx, by + 30, wx + inward * 5, by + 34, SSD1306_WHITE);

  if (activeBody == BODY_BMO) {
    display.drawLine(bx + (wallDir > 0 ? 0 : 20), by + 16, bx + (wallDir > 0 ? -8 : 28), by + 10, SSD1306_WHITE);
    display.drawLine(bx + (wallDir > 0 ? 0 : 20), by + 26, bx + (wallDir > 0 ? -8 : 28), by + 32, SSD1306_WHITE);
  } else {
    display.drawLine(bx + 10, by, bx + 10 + inward * 8, by - 7, SSD1306_WHITE);
    display.fillCircle(bx + 10 + inward * 8, by - 7, 2, SSD1306_WHITE);
    display.fillRect(bx + (wallDir > 0 ? -6 : 20), by + 27, 6, 4, SSD1306_WHITE);
  }
}

void drawSpaghettiMess(int16_t px, int16_t bedY) {
  // Chaotic tangled 3D-print spaghetti monster on the print bed!
  display.drawCircle(px - 4, bedY - 4, 4, SSD1306_WHITE);
  display.drawCircle(px + 3, bedY - 6, 5, SSD1306_WHITE);
  display.drawCircle(px - 1, bedY - 9, 4, SSD1306_WHITE);
  display.drawLine(px - 9, bedY - 2, px + 9, bedY - 10, SSD1306_WHITE);
  display.drawLine(px - 8, bedY - 9, px + 8, bedY - 2, SSD1306_WHITE);
  display.drawLine(px - 5, bedY - 13, px + 6, bedY - 5, SSD1306_WHITE);
}

void drawScreenSpiderwebCrack(int16_t icx, int16_t icy, float scale) {
  // Cartoonish shattered glass spiderweb radiating across the OLED!
  if (scale <= 0.02f) return;
  float maxR = (float)((scrW() > scrH()) ? scrW() : scrH()) * 0.65f * scale;
  const float angles[8] = { 0.15f, 0.85f, 1.65f, 2.35f, 3.05f, 3.85f, 4.60f, 5.45f };
  for (uint8_t i = 0; i < 8; i++) {
    float a = angles[i];
    int16_t mx = icx + (int16_t)(cosf(a + 0.12f) * maxR * 0.45f);
    int16_t my = icy + (int16_t)(sinf(a + 0.12f) * maxR * 0.45f);
    int16_t ex = icx + (int16_t)(cosf(a) * maxR);
    int16_t ey = icy + (int16_t)(sinf(a) * maxR);
    display.drawLine(icx, icy, mx, my, SSD1306_WHITE);
    display.drawLine(mx, my, ex, ey, SSD1306_WHITE);
    float a2 = angles[(i + 1) % 8];
    int16_t r1x = icx + (int16_t)(cosf(a) * maxR * 0.30f);
    int16_t r1y = icy + (int16_t)(sinf(a) * maxR * 0.30f);
    int16_t r2x = icx + (int16_t)(cosf(a2) * maxR * 0.30f);
    int16_t r2y = icy + (int16_t)(sinf(a2) * maxR * 0.30f);
    display.drawLine(r1x, r1y, r2x, r2y, SSD1306_WHITE);
  }
  display.fillCircle(icx, icy, (scale > 0.35f) ? 3 : 2, SSD1306_WHITE);
}

// =============================================================================
// MAIN FRAME RENDERER (~35 FPS)
// =============================================================================
void renderFrame(uint32_t now) {
  if (!oledReady) return;

  int16_t w  = scrW();
  int16_t fy = floorY();

  display.clearDisplay();
  display.drawLine(2, fy, w - 3, fy, SSD1306_WHITE);
  drawTopBandEffects(now);

  uint32_t elapsed = now - stateEnterMs;
  int16_t cx = (int16_t)roundf(petX);

  switch (currentState) {
    case STATE_IDLE: {
      bool inCallMe = ((int32_t)(callMeUntilMs - now) > 0);
      float wSin = (!inCallMe && isWalking) ? sinf(walkPhase) : 0.0f;
      float aWav = (!inCallMe && isWalking) ? sinf(walkPhase) * 0.7f : sinf((float)now * 0.0025f) * 0.25f;
      int16_t popOffset = 0;
      if ((int32_t)(reliefPopUntilMs - now) > 0) {
        float pt = (float)(reliefPopUntilMs - now) / 420.0f;
        popOffset = -(int16_t)(sinf(pt * 3.14159f) * 5.0f);
      }
      drawStandingBody(cx, fy + popOffset, inCallMe ? 8 : 0, wSin, aWav, 0.0f, now);
      break;
    }

    case STATE_BUILD_PRINTER: {
      float bProg = clampf((float)elapsed / (float)PRINTER_BUILD_MS, 0.0f, 1.0f);
      float hammerArm = sinf((float)now * 0.025f) * 1.3f;
      drawStandingBody(cx, fy, 0, 0.0f, hammerArm, 0.0f, now);
      draw3DPrinter(printerCenterX(), fy, bProg, false, 0.0f, currentPrintItem, now);
      // Little build sparks near printer
      if (((now / 120UL) % 2) == 0) {
        int16_t sx = printerCenterX() - 18;
        int16_t sy = fy - 18 - (int16_t)(bProg * 16.0f);
        display.drawLine(sx - 3, sy, sx + 1, sy, SSD1306_WHITE);
        display.drawLine(sx - 1, sy - 2, sx - 1, sy + 2, SSD1306_WHITE);
      }
      break;
    }

    case STATE_PRINTING: {
      float pProg = clampf((float)printElapsedMs / (float)printDurationMs, 0.0f, 1.0f);
      float wSin  = isWalking ? sinf(walkPhase) : 0.0f;
      float aWav  = isWalking ? sinf(walkPhase) * 0.6f : sinf((float)now * 0.004f) * 0.4f;
      drawStandingBody(cx, fy, 0, wSin, aWav, 0.0f, now);
      draw3DPrinter(printerCenterX(), fy, 1.0f, true, pProg, currentPrintItem, now);
      break;
    }

    case STATE_PLAY_TOY: {
      // Printer sits proudly on the right (finished/idle) while pet plays with his new print!
      if (w >= 100) {
        draw3DPrinter(printerCenterX(), fy, 1.0f, false, 0.0f, currentPrintItem, now);
      }
      float aWav = sinf((float)now * 0.012f) * 1.1f;
      float wSin = sinf(walkPhase);
      int16_t toyDrawX = cx + 22;
      int16_t toyDrawY = fy - 1;

      if (currentPrintItem == PRINT_CROWN) {
        // Wears the 3D-printed crown on his head!
        toyDrawX = cx;
        toyDrawY = (activeBody == BODY_BMO) ? (fy - 45) : (fy - 41);
      } else if (currentPrintItem == PRINT_ROCKET) {
        // Zooms the rocket up and down in the air!
        int16_t lift = (int16_t)((sinf((float)now * 0.005f) * 0.5f + 0.5f) * 20.0f);
        toyDrawX = clampf(cx + 22, 14, (w >= 100) ? 74 : w - 12);
        toyDrawY = fy - 6 - lift;
        if (lift > 6) {
          display.drawPixel(toyDrawX, toyDrawY + 3, SSD1306_WHITE);
          display.drawPixel(toyDrawX + (((now / 60UL) % 2) ? 1 : -1), toyDrawY + 5, SSD1306_WHITE);
        }
      } else {
        // Bounces Benchy / Duck / Cube happily beside him!
        int16_t bounce = (int16_t)(fabsf(sinf((float)now * 0.008f)) * 10.0f);
        toyDrawX = clampf(cx + 22, 14, (w >= 100) ? 74 : w - 12);
        toyDrawY = fy - 1 - bounce;
      }

      drawStandingBody(cx, fy, 6, wSin, aWav, 0.0f, now);
      drawPrintObject(currentPrintItem, toyDrawX, toyDrawY, 1.0f);
      break;
    }

    case STATE_STUMBLE: {
      float decay  = clampf(1.0f - (float)elapsed / (float)STUMBLE_DURATION_MS, 0.0f, 1.0f);
      float wobble = sinf((float)elapsed * 0.032f) * 4.5f * decay;
      float arms   = sinf((float)elapsed * 0.045f) * 1.4f;
      float legs   = (elapsed < 600UL) ? sinf((float)elapsed * 0.05f) * 1.5f : 0.0f;
      int16_t hop  = (elapsed < 350UL) ? -(int16_t)(sinf((float)elapsed / 350.0f * 3.14159f) * 4.0f) : 0;
      drawStandingBody(cx, fy + hop, 1, legs, arms, wobble, now);
      break;
    }

    case STATE_KNOCKED_OVER: {
      if (elapsed < 1750UL) {
        drawBodyHorizontal(cx, fy, 3, (elapsed < 1300UL), false, now);
      } else {
        float rt = (float)(elapsed - 1750UL) / 450.0f;
        int16_t hop = -(int16_t)(sinf(rt * 3.14159f) * 4.0f);
        drawStandingBody(cx, fy + hop, 3, 0.0f, 0.8f, 0.0f, now);
      }
      break;
    }

    case STATE_THROWN_DIZZY: {
      if (elapsed < 320UL) {
        int16_t arcY = -(int16_t)(sinf((float)elapsed / 320.0f * 3.14159f) * 9.0f);
        drawStandingBody(cx, fy + arcY, 2, 1.3f, 1.5f, (float)throwDir * 4.0f, now);
      } else if (elapsed < 760UL) {
        int16_t slide = (int16_t)((elapsed - 320UL) / 45UL);
        drawWallSlam(throwDir, slide, now);
      } else if (elapsed < 2680UL) {
        drawBodyHorizontal(cx, fy, 2, (elapsed < 2000UL), false, now);
      } else {
        float rt = (float)(elapsed - 2680UL) / 520.0f;
        int16_t hop = -(int16_t)(sinf(rt * 3.14159f) * 4.0f);
        drawStandingBody(cx, fy + hop, 2, 0.0f, 0.7f, 0.0f, now);
      }
      break;
    }

    case STATE_GRAVITY_FALL: {
      if (!fallLanded) {
        // Falling down toward the new screen edge with flailing limbs!
        drawStandingBody(cx, (int16_t)roundf(fallY), 1, 1.4f, 1.6f, sinf((float)now * 0.04f) * 2.0f, now);
      } else {
        uint32_t landElapsed = now - fallLandMs;
        if (landElapsed < 360UL) {
          // Brief splat on the new floor!
          drawBodyHorizontal(cx, fy, 3, true, false, now);
        } else {
          // Standing back up on the new side!
          float rt = clampf((float)(landElapsed - 360UL) / (float)(GRAVITY_RECOVER_MS - 360UL), 0.0f, 1.0f);
          int16_t hop = -(int16_t)(sinf(rt * 3.14159f) * 4.0f);
          drawStandingBody(cx, fy + hop, 0, 0.0f, 0.6f, 0.0f, now);
        }
      }
      break;
    }

    case STATE_TANTRUM_PRINTER: {
      int16_t px = printerCenterX();
      int16_t shakeX = (elapsed >= 1400UL && elapsed < 1900UL) ? (((now / 35UL) % 2 == 0) ? -2 : 2) : 0;
      if (elapsed < 1400UL) {
        drawStandingBody(cx, fy, 9, sinf((float)now * 0.03f) * 1.2f, sinf((float)now * 0.04f) * 1.5f, 0.0f, now);
        draw3DPrinter(px, fy, 1.0f, false, 0.0f, currentPrintItem, now);
        drawSpaghettiMess(px, fy - 7);
      } else if (elapsed < 3600UL) {
        float exT = clampf((float)(elapsed - 1400UL) / 700.0f, 0.0f, 1.0f);
        drawStandingBody(cx + shakeX, fy, 9, 1.4f, 1.6f, 3.0f, now);
        int16_t partXs[4] = { 18, 34, (w >= 100) ? 62 : 44, (w >= 100) ? 80 : 52 };
        int16_t arc = (int16_t)(sinf(exT * 3.14159f) * 18.0f);
        display.drawCircle(px + (int16_t)((partXs[0] - px) * exT), fy - 5 - arc, 4, SSD1306_WHITE);
        display.fillRect(px + (int16_t)((partXs[1] - px) * exT), fy - 4 - arc / 2, 10, 2, SSD1306_WHITE);
        display.fillRect(px + (int16_t)((partXs[2] - px) * exT), fy - 3 - arc, 12, 2, SSD1306_WHITE);
        display.fillRect(px + (int16_t)((partXs[3] - px) * exT), fy - 5 - arc / 2, 6, 5, SSD1306_WHITE);
        display.drawLine(px - 10, fy - 2, px + 10, fy - 5, SSD1306_WHITE);
      } else if (elapsed < 8200UL) {
        uint8_t stepIdx = (uint8_t)((elapsed - 3600UL) / 1150UL);
        if (stepIdx > 3) stepIdx = 3;
        bool carrying = (((elapsed - 3600UL) % 1150UL) >= 575UL);
        drawStandingBody(cx, fy, 1, sinf(walkPhase), carrying ? -0.9f : 0.7f, 0.0f, now);
        if (carrying) {
          display.fillRect(cx + 12, fy - 24, 5, 4, SSD1306_WHITE);
        }
        int16_t partXs[4] = { 18, 34, (w >= 100) ? 62 : 44, (w >= 100) ? 80 : 52 };
        if (stepIdx == 0 && !carrying) display.drawCircle(partXs[0], fy - 5, 4, SSD1306_WHITE);
        if (stepIdx < 1 || (stepIdx == 1 && !carrying)) display.fillRect(partXs[1], fy - 4, 10, 2, SSD1306_WHITE);
        if (stepIdx < 2 || (stepIdx == 2 && !carrying)) display.fillRect(partXs[2], fy - 3, 12, 2, SSD1306_WHITE);
        if (stepIdx < 3 || (stepIdx == 3 && !carrying)) display.fillRect(partXs[3], fy - 5, 6, 5, SSD1306_WHITE);
        draw3DPrinter(px, fy, 0.15f + (float)stepIdx * 0.12f, false, 0.0f, currentPrintItem, now);
      } else {
        float fixP = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        drawStandingBody(cx, fy, 0, 0.0f, sinf((float)now * 0.025f) * 1.3f, 0.0f, now);
        draw3DPrinter(px, fy, 0.35f + fixP * 0.65f, false, 0.0f, currentPrintItem, now);
        if (((now / 110UL) % 2) == 0) {
          int16_t sx = px - 16;
          int16_t sy = fy - 16 - (int16_t)(fixP * 16.0f);
          display.drawLine(sx - 2, sy, sx + 2, sy, SSD1306_WHITE);
          display.drawLine(sx, sy - 2, sx, sy + 2, SSD1306_WHITE);
        }
      }
      break;
    }

    case STATE_TANTRUM_SCREEN: {
      int16_t icx = w / 2;
      int16_t icy = (scrH() / 2) + 2;
      int16_t shakeX = (elapsed >= 1300UL && elapsed < 1800UL) ? (((now / 30UL) % 2 == 0) ? -3 : 3) : 0;
      if (elapsed < 1300UL) {
        int16_t vib = ((now / 45UL) % 2 == 0) ? -2 : 2;
        drawStandingBody(cx + vib, fy, 9, sinf((float)now * 0.04f), 1.5f, 0.0f, now);
      } else if (elapsed < 3500UL) {
        float fallT = clampf((float)(elapsed - 1300UL) / 800.0f, 0.0f, 1.0f);
        drawStandingBody(cx + shakeX, fy, (elapsed < 2200UL) ? 9 : 1, 0.0f, 1.2f, 0.0f, now);
        drawScreenSpiderwebCrack(icx + shakeX, icy, 1.0f);
        int16_t shardXs[4] = { 16, (w >= 100) ? 108 : 50, (w >= 100) ? 38 : 24, (w >= 100) ? 88 : 42 };
        for (uint8_t i = 0; i < 4; i++) {
          int16_t sx = icx + (int16_t)((shardXs[i] - icx) * fallT);
          int16_t sy = icy + (int16_t)((fy - 3 - icy) * (fallT * fallT));
          display.drawTriangle(sx, sy - 4, sx - 3, sy + 2, sx + 3, sy + 2, SSD1306_WHITE);
        }
      } else if (elapsed < 8200UL) {
        uint8_t stepIdx = (uint8_t)((elapsed - 3500UL) / 1175UL);
        if (stepIdx > 3) stepIdx = 3;
        bool carrying = (((elapsed - 3500UL) % 1175UL) >= 585UL);
        drawStandingBody(cx, fy, 1, sinf(walkPhase), carrying ? -0.9f : 0.7f, 0.0f, now);
        if (carrying) {
          display.drawTriangle(cx + 12, fy - 27, cx + 9, fy - 21, cx + 15, fy - 21, SSD1306_WHITE);
        }
        int16_t shardXs[4] = { 16, (w >= 100) ? 108 : 50, (w >= 100) ? 38 : 24, (w >= 100) ? 88 : 42 };
        for (uint8_t i = stepIdx; i < 4; i++) {
          if (i == stepIdx && carrying) continue;
          display.drawTriangle(shardXs[i], fy - 6, shardXs[i] - 3, fy - 1, shardXs[i] + 3, fy - 1, SSD1306_WHITE);
        }
        drawScreenSpiderwebCrack(icx, icy, 1.0f - (float)stepIdx * 0.12f);
      } else {
        float fixP = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        drawStandingBody(cx, fy, 0, 0.0f, sinf((float)now * 0.025f) * 1.4f, 0.0f, now);
        drawScreenSpiderwebCrack(icx, icy, (1.0f - fixP) * 0.65f);
        if (((now / 100UL) % 2) == 0) {
          display.drawLine(icx - 4, icy, icx + 4, icy, SSD1306_WHITE);
          display.drawLine(icx, icy - 4, icx, icy + 4, SSD1306_WHITE);
        }
      }
      break;
    }

    case STATE_PINNED: {
      uint8_t faceMode = pinEasterEggActive ? 7 : 4;
      drawBodyHorizontal(cx, fy, faceMode, !pinEasterEggActive, !pinEasterEggActive, now);
      int16_t fingerTarget = fy - 19;
      int16_t fingerTop    = pinEasterEggActive ? ((w >= 100) ? 21 : 42) : -4;
      int16_t fingerPress  = (elapsed < 120UL)
                             ? (int16_t)(16 + (elapsed * (uint32_t)(fingerTarget - 16)) / 120UL)
                             : fingerTarget;
      drawGiantFinger(cx, fingerTop, fingerPress);
      break;
    }
  }

  display.display();
}

// =============================================================================
// SETUP & LOOP
// =============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(100);
  Serial.println();
  Serial.println("=== ESP32 Desk Pet V2 (Gravity + 3D Printer Edition) Booting ===");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oledReady) {
    display.setRotation(screenRot);
    display.clearDisplay();
    display.display();
    Serial.println("OLED OK");
  } else {
    Serial.println("OLED FAIL (SSD1306 not found at 0x3C)");
  }

  mpuReady = initMPU6050();
  if (mpuReady) {
    calibrateImuBaseline();
  }

  randomSeed(micros() ^ (uint32_t)analogRead(34));

  uint32_t now       = millis();
  stateEnterMs       = now;
  lastActivityMs     = now;
  lastProgressMs     = now;
  scheduleNextBlink(now);
  scheduleNextLook(now);
  scheduleNextRoam(now);

  playSfx(SFX_BOOT, sizeof(SFX_BOOT) / sizeof(ToneStep), false, now);
  Serial.print("Desk Pet V2 Ready! Body=");
  Serial.println(bodyName(activeBody));
}

void loop() {
  uint32_t now = millis();

  ButtonEvent btnEv = updateButton(now);
  handleButtonEvent(btnEv, now);

  MotionEvent motEv = updateIMU(now);
  handleMotionEvent(motEv, now);

  updateStateMachine(now);

  if ((uint32_t)(now - lastFrameMs) >= FRAME_INTERVAL_MS) {
    lastFrameMs = now;
    renderFrame(now);
  }

  updateSfx(now);
}
