/*
 * ESP32 Breadboard Desk Pet V2 — PrintBuddy (Bluetooth-Only Edition, v2.4.2)
 * --------------------------------------------------------------------------------
 * Libraries to install (Arduino IDE Library Manager):
 *   1. Adafruit GFX Library
 *   2. Adafruit SH110X (for 1.3" SH1106 / 1.30 IIC v3.1) — or Adafruit SSD1306 if OLED_DRIVER_SH1106=0
 *   (Uses built-in Wire library for raw MPU-6050 I2C reads; no IMU library needed.)
 *
 * Board: ESP32-C3 SuperMini (ESP32C3 Dev Module, USB CDC On Boot: Enabled) or ESP32-S3
 * Serial Monitor: 115200 baud
 *
 * Pinout (ESP32-C3 SuperMini / ESP32-S3 auto-detected):
 *   ESP32-C3 : SDA=GPIO 0, SCL=GPIO 1, Buzzer=GPIO 7, Button=GPIO 10
 *   ESP32-S3 : SDA=GPIO 6, SCL=GPIO 5, Buzzer=GPIO 8, Button=GPIO 9
 *
 * Character Models (Action Menu -> Skin):
 *   Default (Option 5)  : BMO Game Console Bot (vertical retro handheld + noodle limbs)
 *   Alternate (Option 8): Antenna TV-Head Mech (CRT head, antennas + bipedal legs)
 *   Unlockables         : Cozmo (3 prints), Cat (7 prints), Dome Bot (3 meltdowns / 15s Easter egg)
 *
 * Controls & Physics:
 *   Rotate / Flip Board : Gravity rotates to all 4 screen edges — he drops to the new floor and stands back up!
 *   Idle                : 24/7 pacing — 6 idle activities, builds a 3D printer, prints 8 toys & 3 printer mods, shelf
 *   Desk Tap / Bump     : Shocked face ('!' + wide eyes) + stumbles/skids sideways
 *   Shake / Pick Up     : Dizzy spiral eyes + stars; thrown against screen edge, slides down & falls over, then stands up
 *   Button 1x Tap       : Knocks him over on the floor; flails briefly then scrambles back up
 *   Button Hold (>=600ms): Giant pixel finger pins him flat to the floor while he panics; pops up on release
 *   Button 2x Tap       : Open/dismiss 20s Stats, 8-Toy Trophy & Active Printer Mods card
 *   Button 3x Tap       : Open 6-item Action Menu (Visit/Scan, Skin, Sound, Sleep, Reboot, Exit)
 *   Boot Hold (3s)      : Wipe 'printbuddy' game save NVS
 */

// Set to 1 for 1.3" SH1106 OLED (1.30 IIC v3.1), 0 for 0.96" SSD1306 OLED
#define OLED_DRIVER_SH1106 1

#include <Wire.h>
#include <Adafruit_GFX.h>
#if OLED_DRIVER_SH1106
  #include <Adafruit_SH110X.h>
  #define SSD1306_WHITE SH110X_WHITE
  #define SSD1306_BLACK SH110X_BLACK
#else
  #include <Adafruit_SSD1306.h>
#endif
#include <BLE.h>
#include <Preferences.h>
#include <math.h>
#include <esp_timer.h>

// =============================================================================
// HARDWARE PINOUT & PERIPHERAL CONFIG (Cross-Board Auto-Detection)
// =============================================================================
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  constexpr uint8_t  I2C_SDA_PIN     = 0;
  constexpr uint8_t  I2C_SCL_PIN     = 1;
  constexpr uint8_t  BUZZER_PIN      = 7;
  constexpr uint8_t  BUTTON_PIN      = 10;
  constexpr const char* BOARD_LABEL  = "ESP32-C3 SuperMini";
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
  constexpr uint8_t  I2C_SDA_PIN     = 6;
  constexpr uint8_t  I2C_SCL_PIN     = 5;
  constexpr uint8_t  BUZZER_PIN      = 8;
  constexpr uint8_t  BUTTON_PIN      = 9;
  constexpr const char* BOARD_LABEL  = "ESP32-S3";
#else
  constexpr uint8_t  I2C_SDA_PIN     = 26;
  constexpr uint8_t  I2C_SCL_PIN     = 27;
  constexpr uint8_t  BUZZER_PIN      = 25;
  constexpr uint8_t  BUTTON_PIN      = 32;
  constexpr const char* BOARD_LABEL  = "ESP32-WROOM-32";
#endif

constexpr uint8_t  OLED_WIDTH      = 128;
constexpr uint8_t  OLED_HEIGHT     = 64;
constexpr int8_t   OLED_RESET_PIN  = -1;
constexpr uint8_t  OLED_I2C_ADDR   = 0x3C;
constexpr uint8_t  OLED_ROTATION   = 0;        // Initial rotation: 0 or 2 for landscape (180-deg flip), 1 or 3 for portrait

constexpr uint8_t  MPU_I2C_ADDR    = 0x68;
constexpr uint32_t I2C_CLOCK_HZ    = 400000UL;
constexpr uint32_t SERIAL_BAUD     = 115200UL;

// =============================================================================
// TUNABLE MOTION, GRAVITY ROTATION & 3D PRINTER CONSTANTS
// =============================================================================
// IMU-to-Screen axis mapping (tweak if your MPU-6050 is rotated on the breadboard)
constexpr bool     IMU_SWAP_XY               = true;   // Swap X/Y gravity axes (GY-521 mounted vertically)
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

// Button gesture timings (asymmetric settle debounce tuned for tactile/plunger switches)
constexpr uint64_t BTN_SAMPLE_INTERVAL_US    = 2000ULL; // 500 Hz background GPIO sampler (immune to OLED/BLE stalls)
constexpr uint32_t DEBOUNCE_PRESS_MS         = 6UL;     // Fast 6ms press capture (3 consecutive LOW ticks)
constexpr uint32_t DEBOUNCE_RELEASE_MS       = 38UL;    // 38ms continuous HIGH release settle (absorbs plunger chatter)
constexpr uint32_t PIN_HOLD_MS               = 600UL;   // Hold >= 600ms => pin down & panic
constexpr uint32_t PIN_EASTER_EGG_MS         = 15000UL; // Hold >= 15s => cheeky R-rated plot twist!
constexpr uint32_t CALL_ME_DURATION_MS       = 2200UL;  // Cheeky "CALL ME ;)" wink after releasing 15s hold
constexpr uint32_t MULTI_TAP_WINDOW_MS       = 650UL;   // Comfortable gap allowed between consecutive taps (max 3 taps)
constexpr uint32_t STATS_DISMISS_GUARD_MS    = 320UL;   // Ignore accidental trailing bounce right after Stats opens

// Reaction timings
constexpr uint32_t STUMBLE_DURATION_MS       = 1700UL;
constexpr uint32_t KNOCKED_DURATION_MS       = 2200UL;
constexpr uint32_t THROWN_DURATION_MS        = 3200UL;
constexpr uint32_t GRAVITY_RECOVER_MS        = 650UL;  // Brief tumble on new floor before standing up

// 3D Printer 24/7 Idle Hobby timings (~5 min prints, 5-10 min cooldown between prints)
constexpr uint32_t PRINTER_IDLE_DELAY_MS       = 10000UL;  // Min idle time before printer actions
constexpr uint32_t PRINTER_BUILD_MS            = 12000UL;  // Time to build the 3D printer frame
constexpr uint32_t PRINT_MIN_MS                = 270000UL; // Min print time (~4.5 min)
constexpr uint32_t PRINT_MAX_MS                = 330000UL; // Max print time (~5.5 min)
constexpr uint32_t PRINT_COOLDOWN_MIN_MS       = 300000UL; // Min cooldown between prints (5 min)
constexpr uint32_t PRINT_COOLDOWN_MAX_MS       = 600000UL; // Max cooldown between prints (10 min)
constexpr uint32_t PLAY_TOY_MIN_MS             = 150000UL; // Min play time with finished print (2.5 min)
constexpr uint32_t PLAY_TOY_MAX_MS             = 240000UL; // Max play time with finished print (4 min)
constexpr uint32_t DESIGN_MOD_MS               = 14000UL;  // CAD vibe-coding time before printing a printer mod
constexpr uint32_t IDLE_ACT_MIN_MS             = 22000UL;  // Min idle activity duration
constexpr uint32_t IDLE_ACT_MAX_MS             = 38000UL;  // Max idle activity duration
constexpr uint32_t IDLE_ACT_GAP_MIN_MS         = 10000UL;  // Min roaming gap between idle activities
constexpr uint32_t IDLE_ACT_GAP_MAX_MS         = 22000UL;  // Max roaming gap between idle activities
constexpr uint8_t  PRINT_FAIL_CHANCE_PCT       = 15;       // Base 15% natural spaghetti failure chance
constexpr uint8_t  PIN_BREAK_PRINT_CHANCE_PCT  = 35;       // Base 35% chance pinning him breaks active print/toy
constexpr uint8_t  SHAKE_BREAK_PRINT_CHANCE_PCT= 55;       // Base 55% chance violent shake breaks active print/toy
constexpr uint32_t TANTRUM_PRINTER_MS          = 12500UL;  // Smash printer -> pick up parts -> rebuild
constexpr uint32_t TANTRUM_SCREEN_MS           = 12500UL;  // Break glass screen -> pick up shards -> fix glass
constexpr uint8_t  MAX_PRINTER_MODS            = 3;        // Max random printer upgrades per pet

// Loop polling rates
constexpr uint32_t FRAME_INTERVAL_MS         = 28UL;    // ~35 FPS animation loop
constexpr uint32_t IMU_POLL_INTERVAL_MS      = 20UL;    // 50 Hz IMU polling

// BLE Buddy Beacon & Screen-Visiting timings (cross-board & cross-screen-size)
static const BLEUUID PB_BLE_SVC_UUID("7a3d0001-5072-696e-7442-756464790001");
static const BLEUUID PB_BLE_CHR_UUID("7a3d0002-5072-696e-7442-756464790002");
constexpr uint32_t BLE_SCAN_INTERVAL_MS      = 6000UL;  // Scan every 6s when unconnected
constexpr uint32_t BLE_SCAN_DURATION_MS      = 2200UL;  // Async scan window (non-blocking)
constexpr int8_t   BLE_MIN_RSSI              = -98;     // Allow reliable link across desk/enclosures
constexpr uint32_t VISIT_DURATION_MS         = 16000UL; // Total time spent visiting friend's screen
constexpr uint32_t VISIT_WALK_MS             = 900UL;   // Walk off/on screen edge animation duration
constexpr uint32_t VISIT_AUTO_MIN_MS         = 300000UL; // Min cooldown before next auto-visit (5 min)
constexpr uint32_t VISIT_AUTO_MAX_MS         = 600000UL; // Max cooldown before next auto-visit (10 min)
constexpr uint32_t VISIT_FIRST_DELAY_MS      = 8000UL;  // First visit delay after connecting
constexpr uint32_t VISITOR_TIMEOUT_MS        = 24000UL; // Safety timeout if peer vanishes mid-visit

// Progression, Mood/Grudge, Stats Card & Action Menu timings
constexpr uint32_t STATS_CARD_DURATION_MS    = 20000UL; // 2x tap Stats, Trophies & Mods Card duration (20s)
constexpr uint32_t MENU_IDLE_TIMEOUT_MS      = 15000UL; // 3x tap Action Menu auto-exit idle timeout
constexpr uint32_t MENU_SELECT_HOLD_MS       = 350UL;   // Short hold inside Action Menu to select item
constexpr uint8_t  ACTION_MENU_COUNT         = 6;       // Visit/Scan, Skin, Sound, Sleep, Reboot, Exit
constexpr uint32_t MILESTONE_BANNER_MS       = 3200UL;  // LVL UP / NEW SKIN banner duration
constexpr uint32_t GRUDGE_DECAY_INTERVAL_MS  = 90000UL; // Passive -1 grudge every 90s when calm
constexpr uint32_t GRUDGE_FLIP_DURATION_MS   = 2200UL;  // Sassy glare + pixel bird duration
constexpr uint32_t BOOT_RESET_HOLD_MS        = 3000UL;  // Hold button at boot for 3s to wipe NVS save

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
  BODY_BMO = 0,       // Option 5: BMO Game Console Bot (unlocked by default)
  BODY_TV_MECH = 1,   // Option 8: Antenna TV-Head Mech (unlocked by default)
  BODY_COZMO = 2,     // Cozmo Tread Bot (unlocks at 3 prints)
  BODY_CAT = 3,       // Little Cat / Critter (unlocks at 7 prints)
  BODY_DOME = 4,      // Round Dome Bot (SECRET: 3 meltdowns OR 15s Easter egg)
  BODY_MODEL_COUNT = 5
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
  STATE_PINNED,
  STATE_AWAY_VISITING,
  STATE_STATS_CARD,
  STATE_ACTION_MENU,
  STATE_SLEEP,
  STATE_IDLE_ACTIVITY,
  STATE_DESIGN_MOD
};

enum IdleActivity : uint8_t {
  ACT_NAP = 0,
  ACT_VIBE_CODE,
  ACT_DANCE,
  ACT_WORKOUT,
  ACT_SNACK,
  ACT_BUTTERFLY,
  IDLE_ACT_COUNT
};

enum PrinterMod : uint8_t {
  MOD_TURBO_HOTEND = 0, // 25% faster prints
  MOD_DUAL_Z       = 1, // Halves spaghetti fail chance
  MOD_AMS_SPOOLS   = 2, // +10 bonus XP per print
  MOD_LED_LIGHTBAR = 3, // Extra calm grudge (-22 vs -15)
  MOD_AUTO_PROBE   = 4, // -5% spaghetti fail chance
  MOD_ENCLOSURE    = 5, // Halves shake/pin break chance
  PRINTER_MOD_COUNT
};

enum PrintItem : uint8_t {
  PRINT_BENCHY = 0,
  PRINT_ROCKET,
  PRINT_DUCK,
  PRINT_CUBE,
  PRINT_CROWN,
  PRINT_BOARD,
  PRINT_GUITAR,
  PRINT_MINIBOT,
  PRINT_ITEM_COUNT
};

enum ButtonEvent : uint8_t {
  BTN_NONE = 0,
  BTN_SINGLE_TAP,
  BTN_DOUBLE_TAP,
  BTN_TRIPLE_TAP,
  BTN_HOLD_START,
  BTN_HOLD_END
};

enum BleMsgType : uint8_t {
  MSG_HELLO         = 1,
  MSG_VISIT_DEPART  = 2,
  MSG_VISIT_RETURN  = 3,
  MSG_BUDDY_PING    = 4,
  MSG_VISIT_REQUEST = 5
};

enum VisitEvent : uint8_t {
  VISIT_FUN     = 0,  // Laughing, bouncing, floating hearts
  VISIT_PRANK   = 1,  // Tiptoe sneak + pixel mallet bonk + laughing escape
  VISIT_FIGHT   = 2,  // Angry standoff + swirling cartoon dust-cloud brawl (POW!/BAM!)
  VISIT_EVENT_COUNT = 3
};

// Cross-screen-size normalized BLE packet (8 bytes packed)
struct __attribute__((packed)) BlePacket {
  uint8_t magic;      // 0x5B
  uint8_t version;    // 1
  uint8_t msgType;    // BleMsgType
  uint8_t bodyModel;  // 0=BODY_BMO, 1=BODY_TV_MECH
  uint8_t normX;      // 0..255 normalized horizontal position
  uint8_t faceMode;   // logical expression enum
  uint8_t flags;      // bit0=walking, bit1=facingRight
  uint8_t seq;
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

const ToneStep SFX_FRIEND_FOUND[] = {
  {  587, 50, 15 },
  {  784, 50, 15 },
  { 1047, 85,  0 }
};

const ToneStep SFX_VISIT_BYE[] = {
  { 880, 45, 15 },
  { 659, 65,  0 }
};

const ToneStep SFX_LEVEL_UP[] = {
  {  523, 55, 15 },
  {  659, 55, 15 },
  {  784, 55, 15 },
  { 1047, 70, 15 },
  { 1319, 120, 0 }
};

const ToneStep SFX_GRUMPY_BEEP[] = {
  { 220, 75, 20 },
  { 165, 110, 0 }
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
#if OLED_DRIVER_SH1106
Adafruit_SH1106G display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN, I2C_CLOCK_HZ, I2C_CLOCK_HZ);
#else
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN);
#endif

bool      oledReady   = false;
bool      mpuReady    = false;
bool      isMuted     = false;
String    i2cDiagSummary = "";
bool      i2cDiagRepeated = false;
uint32_t  bootDoneMs  = 0;
BodyModel activeBody  = BODY_BMO; // Option 5 default; 4x tap -> Option 8 (TV-Head Mech)

// Screen orientation (0, 1, 2, 3) driven by gravity!
// Initial orientation uses OLED_ROTATION (0 or 2 for landscape, 1 or 3 for portrait)
uint8_t  screenRot          = OLED_ROTATION;
uint8_t  pendingRot         = OLED_ROTATION;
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

// 3D Printer, Mod Upgrades, Floating Shelf & Idle Activity state
bool         printerBuilt       = false;
bool         printActive        = false;
bool         printingModActive  = false;
uint8_t      pendingModBit      = 0xFF;
uint32_t     printElapsedMs     = 0;
uint32_t     nextPrintAllowedMs = 0;
bool         printWillFail      = false;
uint32_t     printFailAtMs      = 0;
bool         pendingMeltdown    = false;
bool         tantrumSfxFired    = false;
uint8_t      tantrumCollected   = 0;
bool         playActive         = false;
uint32_t     playElapsedMs      = 0;
uint32_t     lastProgressMs     = 0;
PrintItem    currentPrintItem   = PRINT_BENCHY;
uint32_t     printDurationMs    = 300000UL;
uint32_t     playDurationMs     = 180000UL;
uint32_t     nextPlayChirpMs    = 0;
uint8_t      printerModsMask    = 0x00;
uint8_t      shelfItems[4]      = { 0xFF, 0xFF, 0xFF, 0xFF };
IdleActivity activeIdleAct      = ACT_NAP;
uint32_t     idleActDurationMs  = 28000UL;
uint32_t     nextIdleActMs      = 0;
uint8_t      idleActLast        = 0xFF;
uint8_t      idleActVariant     = 0;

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

// Button background-timer queue, asymmetric settle debounce & multi-tap state
struct BtnEdge {
  bool     pressed;
  uint32_t ms;
};
constexpr uint8_t  BTN_QUEUE_SIZE = 16;
portMUX_TYPE       btnMux         = portMUX_INITIALIZER_UNLOCKED;
BtnEdge            btnQueue[BTN_QUEUE_SIZE];
volatile uint8_t   btnQueueHead        = 0;
volatile uint8_t   btnQueueTail        = 0;
volatile bool      btnDebouncedPressed = false;
volatile uint8_t   btnPressTicks       = 0;
volatile uint8_t   btnReleaseTicks     = 0;
esp_timer_handle_t btnSampleTimer      = nullptr;

bool     btnStablePressed     = false;
uint32_t btnPressStartMs      = 0;
uint32_t btnLastReleaseMs     = 0;
bool     btnHoldFired         = false;
uint8_t  btnTapCount          = 0;
uint32_t lastButtonActivityMs = 0;

void onButtonSampleTimer(void* /*arg*/) {
  constexpr uint8_t PRESS_TICKS   = (uint8_t)(DEBOUNCE_PRESS_MS / 2UL);
  constexpr uint8_t RELEASE_TICKS = (uint8_t)(DEBOUNCE_RELEASE_MS / 2UL);
  bool rawPressed = (digitalRead(BUTTON_PIN) == LOW);
  uint32_t nowMs  = (uint32_t)(esp_timer_get_time() / 1000ULL);
  portENTER_CRITICAL(&btnMux);
  if (!btnDebouncedPressed) {
    if (rawPressed) {
      if (++btnPressTicks >= PRESS_TICKS) {
        btnDebouncedPressed = true;
        btnPressTicks       = 0;
        btnReleaseTicks     = 0;
        uint8_t nextHead = (uint8_t)((btnQueueHead + 1) % BTN_QUEUE_SIZE);
        if (nextHead != btnQueueTail) {
          btnQueue[btnQueueHead].pressed = true;
          btnQueue[btnQueueHead].ms      = nowMs;
          btnQueueHead = nextHead;
        }
      }
    } else {
      btnPressTicks = 0;
    }
  } else {
    if (!rawPressed) {
      if (++btnReleaseTicks >= RELEASE_TICKS) {
        btnDebouncedPressed = false;
        btnPressTicks       = 0;
        btnReleaseTicks     = 0;
        uint8_t nextHead = (uint8_t)((btnQueueHead + 1) % BTN_QUEUE_SIZE);
        if (nextHead != btnQueueTail) {
          btnQueue[btnQueueHead].pressed = false;
          btnQueue[btnQueueHead].ms      = nowMs;
          btnQueueHead = nextHead;
        }
      }
    } else {
      btnReleaseTicks = 0;
    }
  }
  portEXIT_CRITICAL(&btnMux);
}

bool buttonQueueHasPending() {
  portENTER_CRITICAL(&btnMux);
  bool pending = (btnQueueTail != btnQueueHead);
  portEXIT_CRITICAL(&btnMux);
  return pending;
}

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
uint8_t  mpuZeroSamples     = 0;

// BLE Dual-Role Beacon & Screen-Visiting State
portMUX_TYPE          bleMux             = portMUX_INITIALIZER_UNLOCKED;
BLEServer             bleServer;
BLEService            bleService;
BLECharacteristic     bleLocalChr;
BLEClient             bleClient;
BLERemoteCharacteristic bleRemoteChr;

bool      bleReady            = false;
bool      bleServerConnected  = false;
bool      bleClientConnected  = false;
bool      bleConnected        = false;
bool      bleIsClientRole     = false;
volatile bool bleShouldConnect    = false;
volatile bool bleNeedsRestartAdv  = false;
volatile bool bleServerConnFlag   = false;
volatile bool bleServerDiscFlag   = false;
volatile bool bleClientDiscFlag   = false;
volatile uint8_t bleDiscReason    = 0;
uint8_t   bleTargetAddrBytes[6]   = {0};
uint8_t   bleTargetAddrType       = 0;
volatile bool bleScanSawFlag      = false;
volatile bool bleScanDoneFlag     = false;
volatile uint16_t bleScanSeenCount = 0;
volatile uint16_t bleScanDoneCount = 0;
volatile int8_t bleScanSawRssi    = 0;
uint8_t   bleScanSawBytes[6]      = {0};
uint8_t   bleScanSawType          = 0;
uint32_t  bleLastHelloRxMs        = 0;
uint32_t  bleLastVisitRxMs        = 0;
uint32_t  bleLastReturnRxMs       = 0;
bool      bleHasRxSeq             = false;
uint8_t   bleLastRxSeq            = 0;
uint32_t  bleLastRxSeqMs          = 0;
String    bleLocalName        = "PrintBuddy";
String    bleLocalMacStr      = "";
uint32_t  bleLastScanMs       = 0;
uint32_t  bleLastConnectTryMs = 0;
uint8_t   bleTxSeq            = 0;

// Thread-safe 4-slot RX ring buffer (filled only from BLE callbacks)
constexpr uint8_t BLE_RX_QUEUE_LEN = 4;
BlePacket bleRxQueue[BLE_RX_QUEUE_LEN];
volatile uint8_t bleRxHead = 0;
volatile uint8_t bleRxTail = 0;

// Visiting Choreography State
VisitEvent activeVisitEvent   = VISIT_FUN;
VisitEvent visitorEvent       = VISIT_FUN;
uint8_t   visitorSfxStage     = 0;
bool      visitDepartSent     = false;
bool      visitReturnSent     = false;
bool      visitReturning      = false;
uint32_t  visitReturnStartMs  = 0;
uint32_t  nextAutoVisitMs     = 0;
bool      myTurnToVisit       = false;
bool      visitorActive       = false;
bool      visitorLeaving      = false;
BodyModel visitorBody         = BODY_BMO;
uint32_t  visitorEnterMs      = 0;
uint32_t  visitorLeaveStartMs = 0;
float     visitorX            = -24.0f;

constexpr const char* FW_VERSION = "2.4.2";

// Action Menu & Screen Sleep state
uint8_t   menuIndex              = 0;
uint32_t  menuLastInputMs        = 0;
bool      sleepWakeIgnoreRelease = false;
bool      sleepCleared           = false;
uint8_t   sleepClearedRot        = 0;

// Persistent NVS Progression, Mood/Grudge & Unlocks
Preferences prefs;
uint16_t  petXp                  = 0;
uint16_t  totalPrints            = 0;
uint16_t  totalMeltdowns         = 0;
uint8_t   grudgeLevel            = 0;    // 0..100 (0-29 HAPPY, 30-64 SASSY, 65-100 SALTY)
uint8_t   unlockedSkinsMask      = 0x03; // bit0=BMO, bit1=TV_MECH, bit2=COZMO, bit3=CAT, bit4=DOME
uint8_t   collectedPrintsMask    = 0x00; // bits 0..7 for all 8 printable items
uint32_t  lastGrudgeDecayMs      = 0;
uint32_t  nextGrudgeFlipMs       = 0;
uint32_t  grudgeFlipUntilMs      = 0;
uint32_t  milestoneBannerUntilMs = 0;
char      milestoneText[24]      = "";
bool      secretEggUnlocked      = false;

// =============================================================================
// UTILITIES & SCREEN GEOMETRY HELPERS
// =============================================================================
float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

uint32_t safeElapsed(uint32_t now, uint32_t startMs) {
  int32_t diff = (int32_t)(now - startMs);
  return (diff > 0) ? (uint32_t)diff : 0UL;
}

bool isUntilActive(uint32_t& untilMs, uint32_t now) {
  if (untilMs == 0) return false;
  if ((int32_t)(untilMs - now) > 0) return true;
  untilMs = 0;
  return false;
}

int16_t headTopOffset(BodyModel b) {
  switch (b) {
    case BODY_BMO:     return 44;
    case BODY_TV_MECH: return 40;
    case BODY_COZMO:   return 41;
    case BODY_CAT:     return 37;
    case BODY_DOME:    return 43;
    default:           return 44;
  }
}

inline float waveSin(uint32_t nowMs, float rate) {
  return sinf((float)fmod((double)nowMs * (double)rate, 6.283185307179586));
}

inline float waveCos(uint32_t nowMs, float rate) {
  return cosf((float)fmod((double)nowMs * (double)rate, 6.283185307179586));
}

int16_t scrW() { return display.width(); }
int16_t scrH() { return display.height(); }
int16_t floorY() { return display.height() - 2; }

float roamMinX() { return (scrW() >= 100) ? 24.0f : 18.0f; }
float roamMaxX() { return (float)scrW() - ((scrW() >= 100) ? 24.0f : 18.0f); }

int16_t printerCenterX() {
  return (scrW() >= 100) ? 98 : 48;
}

bool isReactionState(PetState s) {
  return (s == STATE_STUMBLE ||
          s == STATE_KNOCKED_OVER ||
          s == STATE_THROWN_DIZZY ||
          s == STATE_GRAVITY_FALL);
}

bool isVisitHostReacting() {
  return visitorActive && isReactionState(currentState);
}

bool isVisitSceneActive() {
  return visitorActive &&
         currentState != STATE_STATS_CARD &&
         currentState != STATE_ACTION_MENU &&
         currentState != STATE_SLEEP &&
         currentState != STATE_AWAY_VISITING &&
         currentState != STATE_PINNED;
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
    case STATE_AWAY_VISITING: return "AWAY_VISITING";
    case STATE_STATS_CARD:    return "STATS_CARD";
    case STATE_ACTION_MENU:   return "MENU";
    case STATE_SLEEP:         return "SLEEP";
    case STATE_IDLE_ACTIVITY: return "ACTIVITY";
    case STATE_DESIGN_MOD:    return "CAD_MOD";
    default:                  return "UNKNOWN";
  }
}

const char* bodyName(BodyModel b) {
  switch (b) {
    case BODY_BMO:     return "BMO (Option 5)";
    case BODY_TV_MECH: return "TV-Head Mech (Option 8)";
    case BODY_COZMO:   return "Cozmo Tread Bot";
    case BODY_CAT:     return "Little Cat";
    case BODY_DOME:    return "Round Dome Bot";
    default:           return "BMO";
  }
}

const char* bodyShortName(BodyModel b) {
  switch (b) {
    case BODY_BMO:     return "BMO";
    case BODY_TV_MECH: return "TV-MECH";
    case BODY_COZMO:   return "COZMO";
    case BODY_CAT:     return "CAT";
    case BODY_DOME:    return "DOME";
    default:           return "BMO";
  }
}

uint8_t petLevel() {
  uint16_t lvl = 1 + (petXp / 75U);
  return (lvl > 99) ? 99 : (uint8_t)lvl;
}

uint8_t unlockedSkinCount() {
  uint8_t count = 0;
  for (uint8_t i = 0; i < BODY_MODEL_COUNT; i++) {
    if (unlockedSkinsMask & (1U << i)) count++;
  }
  return count;
}

uint8_t collectedPrintCount() {
  uint8_t count = 0;
  for (uint8_t i = 0; i < PRINT_ITEM_COUNT; i++) {
    if (collectedPrintsMask & (1U << i)) count++;
  }
  return count;
}

uint8_t printerModCount() {
  uint8_t count = 0;
  for (uint8_t i = 0; i < PRINTER_MOD_COUNT; i++) {
    if (printerModsMask & (1U << i)) count++;
  }
  return count;
}

bool hasPrinterMod(PrinterMod m) {
  return (printerModsMask & (1U << (uint8_t)m)) != 0;
}

const char* printerModShortName(uint8_t m) {
  switch (m) {
    case MOD_TURBO_HOTEND: return "TURBO NOZ";
    case MOD_DUAL_Z:       return "DUAL Z";
    case MOD_AMS_SPOOLS:   return "AMS RACK";
    case MOD_LED_LIGHTBAR: return "LED BAR";
    case MOD_AUTO_PROBE:   return "BL-TOUCH";
    case MOD_ENCLOSURE:    return "CHAMBER";
    default:               return "MOD";
  }
}

const char* printerModTag3(uint8_t m) {
  switch (m) {
    case MOD_TURBO_HOTEND: return "TRB";
    case MOD_DUAL_Z:       return "DLZ";
    case MOD_AMS_SPOOLS:   return "AMS";
    case MOD_LED_LIGHTBAR: return "LED";
    case MOD_AUTO_PROBE:   return "BLT";
    case MOD_ENCLOSURE:    return "CHM";
    default:               return "MOD";
  }
}

void pushShelfItem(PrintItem item) {
  for (int i = 3; i > 0; i--) {
    shelfItems[i] = shelfItems[i - 1];
  }
  shelfItems[0] = (uint8_t)item;
}

bool hasAnyShelfItem() {
  for (uint8_t i = 0; i < 4; i++) {
    if (shelfItems[i] < PRINT_ITEM_COUNT) return true;
  }
  return false;
}

const char* idleActName(IdleActivity a) {
  switch (a) {
    case ACT_NAP:       return "NAP";
    case ACT_VIBE_CODE: return "VIBE_CODE";
    case ACT_DANCE:     return "DANCE";
    case ACT_WORKOUT:   return "WORKOUT";
    case ACT_SNACK:     return "SNACK";
    case ACT_BUTTERFLY: return "BUTTERFLY";
    default:            return "IDLE";
  }
}

const char* moodName() {
  if (grudgeLevel >= 65) return "SALTY";
  if (grudgeLevel >= 30) return "SASSY";
  return "HAPPY";
}

const char* moodFaceStr() {
  if (grudgeLevel >= 65) return ">:(";
  if (grudgeLevel >= 30) return ":|";
  return ":)";
}

void saveProgress() {
  if (!prefs.begin("printbuddy", false)) return;
  prefs.putUShort("xp", petXp);
  prefs.putUShort("prints", totalPrints);
  prefs.putUShort("melt", totalMeltdowns);
  prefs.putUChar("grudge", grudgeLevel);
  prefs.putUChar("skins", unlockedSkinsMask);
  prefs.putUChar("coll", collectedPrintsMask);
  prefs.putUChar("mods", printerModsMask);
  prefs.putUChar("body", (uint8_t)activeBody);
  prefs.putBytes("shelf", shelfItems, 4);
  prefs.end();
}

void loadProgress() {
  if (!prefs.begin("printbuddy", true)) {
    Serial.println("[NVS] Read open failed; using defaults");
    return;
  }
  petXp               = prefs.getUShort("xp", 0);
  totalPrints         = prefs.getUShort("prints", 0);
  totalMeltdowns      = prefs.getUShort("melt", 0);
  grudgeLevel         = prefs.getUChar("grudge", 0);
  unlockedSkinsMask   = (prefs.getUChar("skins", 0x03) & 0x1F) | 0x03;
  collectedPrintsMask = prefs.getUChar("coll", 0x00);
  printerModsMask     = prefs.getUChar("mods", 0x00) & 0x3F;
  uint8_t savedBody   = prefs.getUChar("body", (uint8_t)BODY_BMO);
  if (prefs.getBytesLength("shelf") == 4) {
    prefs.getBytes("shelf", shelfItems, 4);
  }
  prefs.end();

  for (uint8_t i = 0; i < 4; i++) {
    if (shelfItems[i] >= PRINT_ITEM_COUNT) shelfItems[i] = 0xFF;
  }
  if (grudgeLevel > 100) grudgeLevel = 100;
  if (savedBody < BODY_MODEL_COUNT && (unlockedSkinsMask & (1U << savedBody))) {
    activeBody = (BodyModel)savedBody;
  } else {
    activeBody = BODY_BMO;
  }

  Serial.print("[NVS] Loaded LVL ");
  Serial.print(petLevel());
  Serial.print(" | XP=");
  Serial.print(petXp);
  Serial.print(" | Prints=");
  Serial.print(totalPrints);
  Serial.print(" | Meltdowns=");
  Serial.print(totalMeltdowns);
  Serial.print(" | Grudge=");
  Serial.print(grudgeLevel);
  Serial.print(" | Skins=");
  Serial.print(unlockedSkinCount());
  Serial.println("/5");
}

void triggerMilestoneBanner(const char* text, uint32_t now) {
  strncpy(milestoneText, text, sizeof(milestoneText) - 1);
  milestoneText[sizeof(milestoneText) - 1] = '\0';
  milestoneBannerUntilMs = now + MILESTONE_BANNER_MS;
  if (milestoneBannerUntilMs == 0) milestoneBannerUntilMs = 1;
  playSfx(SFX_LEVEL_UP, sizeof(SFX_LEVEL_UP) / sizeof(ToneStep), false, now);
  Serial.print("[MILESTONE] ");
  Serial.println(milestoneText);
}

void checkMilestones(uint8_t prevLevel, uint32_t now) {
  bool unlockedNew = false;
  if (!(unlockedSkinsMask & (1U << BODY_COZMO)) && totalPrints >= 3) {
    unlockedSkinsMask |= (1U << BODY_COZMO);
    triggerMilestoneBanner("NEW SKIN: COZMO!", now);
    unlockedNew = true;
  } else if (!(unlockedSkinsMask & (1U << BODY_CAT)) && totalPrints >= 7) {
    unlockedSkinsMask |= (1U << BODY_CAT);
    triggerMilestoneBanner("NEW SKIN: CAT!", now);
    unlockedNew = true;
  } else if (!(unlockedSkinsMask & (1U << BODY_DOME)) && (totalMeltdowns >= 3 || secretEggUnlocked)) {
    unlockedSkinsMask |= (1U << BODY_DOME);
    triggerMilestoneBanner("SECRET: DOME BOT!", now);
    unlockedNew = true;
  }
  if (!unlockedNew && petLevel() > prevLevel) {
    char buf[24];
    snprintf(buf, sizeof(buf), "LEVEL UP! LVL %u", (unsigned)petLevel());
    triggerMilestoneBanner(buf, now);
  }
  saveProgress();
}

void adjustGrudge(int16_t delta, bool saveNow) {
  int16_t g = (int16_t)grudgeLevel + delta;
  if (g < 0) g = 0;
  if (g > 100) g = 100;
  uint8_t nextG = (uint8_t)g;
  if (nextG != grudgeLevel) {
    grudgeLevel = nextG;
    if (saveNow) saveProgress();
  }
}

void awardXp(uint16_t amount, uint32_t now) {
  uint8_t prevLvl = petLevel();
  if (petXp <= 65000U - amount) {
    petXp += amount;
  }
  checkMilestones(prevLvl, now);
}

void scheduleNextGrudgeFlip(uint32_t now) {
  nextGrudgeFlipMs = now + (uint32_t)random(14000UL, 22000UL);
}

const char* printItemName(PrintItem item) {
  switch (item) {
    case PRINT_BENCHY:  return "Benchy";
    case PRINT_ROCKET:  return "Rocket";
    case PRINT_DUCK:    return "Duck";
    case PRINT_CUBE:    return "Cube";
    case PRINT_CROWN:   return "Crown";
    case PRINT_BOARD:   return "Board";
    case PRINT_GUITAR:  return "Guitar";
    case PRINT_MINIBOT: return "Bot";
    default:            return "Toy";
  }
}

// =============================================================================
// NON-BLOCKING BUZZER SFX ENGINE (GPIO 7)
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

bool readMpuSample(float& ax, float& ay, float& az, float& gx, float& gy, float& gz, bool* allZero = nullptr) {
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

  if (allZero != nullptr) {
    *allZero = (rawAx == 0 && rawAy == 0 && rawAz == 0 && rawGx == 0 && rawGy == 0 && rawGz == 0);
  }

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
  if (safeElapsed(now, lastImuPollMs) < IMU_POLL_INTERVAL_MS) return MOTION_NONE;
  lastImuPollMs = now;

  float ax, ay, az, gx, gy, gz;
  bool allZero = false;
  if (!readMpuSample(ax, ay, az, gx, gy, gz, &allZero)) {
    return MOTION_NONE;
  }
  if (allZero) {
    if (mpuZeroSamples < 255) mpuZeroSamples++;
    shakeHitCount  = 0;
    pickupGyroHits = 0;
    if (mpuZeroSamples >= 10) {
      mpuZeroSamples = 0;
      Serial.println("[IMU] All-zero samples detected; re-initializing MPU-6050");
      mpuReady = initMPU6050();
    }
    return MOTION_NONE;
  }
  mpuZeroSamples = 0;

  // Check 4-way gravity orientation (when not actively pinned down)
  if (currentState != STATE_PINNED) {
    uint8_t wantRot = detectGravityRotation(ax, ay, az, screenRot);
    if (wantRot != screenRot) {
      if (wantRot != pendingRot) {
        pendingRot        = wantRot;
        pendingRotSinceMs = now;
      } else if (safeElapsed(now, pendingRotSinceMs) >= ORIENT_HOLD_MS) {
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

  float dRawX = IMU_SWAP_XY ? (ay - baseAy) : (ax - baseAx);
  float dRawY = IMU_SWAP_XY ? (ax - baseAx) : (ay - baseAy);
  if (IMU_INVERT_X) dRawX = -dRawX;
  if (IMU_INVERT_Y) dRawY = -dRawY;
  float dScrX = (screenRot == 0) ? dRawX : ((screenRot == 2) ? -dRawX : ((screenRot == 1) ? dRawY : -dRawY));
  if (fabsf(dScrX) > 0.20f) {
    lastImuDeltaX = dScrX;
  }

  // Always smoothly track gravity direction & resting magnitude when not shaking
  if (linearDeltaG < TAP_ACCEL_THRESHOLD_G && gyroMag < 100.0f) {
    baseAx       += (ax - baseAx) * GRAVITY_EMA_ALPHA;
    baseAy       += (ay - baseAy) * GRAVITY_EMA_ALPHA;
    baseAz       += (az - baseAz) * GRAVITY_EMA_ALPHA;
    baseAccelMag += (accelMag - baseAccelMag) * 0.02f;
  }

  if (DEBUG_IMU_VERBOSE && safeElapsed(now, lastVerboseImuMs) >= 200UL) {
    lastVerboseImuMs = now;
    Serial.print("IMU ax="); Serial.print(ax, 2);
    Serial.print(" ay=");    Serial.print(ay, 2);
    Serial.print(" az=");    Serial.print(az, 2);
    Serial.print(" dynG=");  Serial.print(linearDeltaG, 2);
    Serial.print(" gyro=");  Serial.println(gyroMag, 0);
  }

  bool buttonBlanked = btnStablePressed ||
                       (safeElapsed(now, lastButtonActivityMs) < BUTTON_IMU_BLANK_MS);
  if (buttonBlanked || currentState == STATE_PINNED ||
      currentState == STATE_GRAVITY_FALL || currentState == STATE_THROWN_DIZZY) {
    shakeHitCount  = 0;
    pickupGyroHits = 0;
    return MOTION_NONE;
  }

  if (shakeHitCount > 0 && safeElapsed(now, shakeWindowStartMs) > SHAKE_WINDOW_MS) {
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

  bool inCooldown = (safeElapsed(now, lastMotionTrigMs) < MOTION_COOLDOWN_MS);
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
// TIMER-DEBOUNCED MULTI-TAP + HOLD BUTTON HANDLER (INPUT_PULLUP)
// =============================================================================
void playTapTick(uint16_t freq = 1480, uint16_t durMs = 12) {
  if (!isMuted && sfxSeq == nullptr) {
    tone(BUZZER_PIN, freq, durMs);
  }
}

ButtonEvent updateButton(uint32_t now) {
  ButtonEvent ev = BTN_NONE;
  BtnEdge edge;
  bool hasEdge = false;
  uint32_t holdMs = (currentState == STATE_ACTION_MENU) ? MENU_SELECT_HOLD_MS : PIN_HOLD_MS;

  // Pop next debounced edge captured by 500 Hz esp_timer (never dropped during OLED/BLE transfers)
  bool queueHasMore = false;
  portENTER_CRITICAL(&btnMux);
  if (btnQueueTail != btnQueueHead) {
    edge = btnQueue[btnQueueTail];
    btnQueueTail = (uint8_t)((btnQueueTail + 1) % BTN_QUEUE_SIZE);
    hasEdge = true;
  }
  queueHasMore = (btnQueueTail != btnQueueHead);
  portEXIT_CRITICAL(&btnMux);

  if (hasEdge && edge.pressed != btnStablePressed) {
    bool edgePressed = edge.pressed;
    uint32_t edgeTs  = edge.ms;
    btnStablePressed     = edgePressed;
    lastButtonActivityMs = edgeTs;

    if (edgePressed) {
      if (btnTapCount > 0 && safeElapsed(edgeTs, btnLastReleaseMs) > MULTI_TAP_WINDOW_MS) {
        btnTapCount = 0;
      }
      btnPressStartMs = edgeTs;
      btnHoldFired    = false;
      if (currentState == STATE_SLEEP) {
        // Wake instantly on press without knocking pet over or firing hold on release
        btnTapCount            = 0;
        btnHoldFired           = true;
        sleepWakeIgnoreRelease = true;
        ev = BTN_SINGLE_TAP;
      } else {
        uint16_t tickFreq = (currentState == STATE_ACTION_MENU)
                                ? 1650
                                : (uint16_t)(1380 + btnTapCount * 240);
        playTapTick(tickFreq, 12);
      }
    } else {
      btnLastReleaseMs = edgeTs;
      if (sleepWakeIgnoreRelease) {
        sleepWakeIgnoreRelease = false;
        btnHoldFired           = false;
        btnTapCount            = 0;
      } else if (btnHoldFired) {
        if (pinHeldActive) {
          ev = BTN_HOLD_END;
        }
        btnHoldFired = false;
        btnTapCount  = 0;
      } else if (currentState == STATE_ACTION_MENU) {
        // Zero-delay instant navigation inside Action Menu!
        btnTapCount = 0;
        ev = BTN_SINGLE_TAP;
      } else if (currentState == STATE_STATS_CARD) {
        // Ignore accidental trailing bounce right after Stats Card opens
        btnTapCount = 0;
        if (safeElapsed(edgeTs, stateEnterMs) >= STATS_DISMISS_GUARD_MS) {
          ev = BTN_SINGLE_TAP;
        }
      } else {
        btnTapCount++;
        if (btnTapCount >= 3) {
          btnTapCount = 0;
          ev = BTN_TRIPLE_TAP;
        }
      }
    }
  }

  if (btnStablePressed && !btnHoldFired && !queueHasMore &&
      safeElapsed(now, btnPressStartMs) >= holdMs) {
    btnHoldFired = true;
    btnTapCount  = 0;
    ev = BTN_HOLD_START;
  }

  if (btnTapCount > 0 && !btnStablePressed && !queueHasMore &&
      safeElapsed(now, btnLastReleaseMs) > MULTI_TAP_WINDOW_MS) {
    uint8_t count = btnTapCount;
    btnTapCount = 0;
    if (count == 2) {
      ev = BTN_DOUBLE_TAP;
    } else {
      ev = BTN_SINGLE_TAP;
    }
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

void scheduleNextIdleAct(uint32_t now) {
  nextIdleActMs = now + (uint32_t)random(IDLE_ACT_GAP_MIN_MS, IDLE_ACT_GAP_MAX_MS + 1UL);
}

void scheduleNextPrint(uint32_t now) {
  nextPrintAllowedMs = now + (uint32_t)random(PRINT_COOLDOWN_MIN_MS, PRINT_COOLDOWN_MAX_MS + 1UL);
}

uint8_t pickRandomUnownedMod() {
  uint8_t avail[PRINTER_MOD_COUNT];
  uint8_t n = 0;
  for (uint8_t i = 0; i < PRINTER_MOD_COUNT; i++) {
    if (!(printerModsMask & (1U << i))) avail[n++] = i;
  }
  if (n == 0) return 0xFF;
  return avail[random(0, n)];
}

IdleActivity pickNextIdleAct() {
  uint8_t next = (uint8_t)random(0, IDLE_ACT_COUNT);
  if (next == idleActLast) {
    next = (next + 1) % IDLE_ACT_COUNT;
  }
  idleActLast = next;
  idleActVariant = (uint8_t)random(0, 3);
  return (IdleActivity)next;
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

  if (oldState == STATE_DESIGN_MOD && newState != STATE_PRINTING) {
    printingModActive = false;
    pendingModBit     = 0xFF;
  }
  if (oldState == STATE_SLEEP && newState != STATE_SLEEP) {
    sleepCleared = false;
  }
  if (newState != STATE_PINNED) {
    pinHeldActive      = false;
    pinEasterEggActive = false;
  }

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
        if (!printingModActive) {
          currentPrintItem = pickNextPrintItem(currentPrintItem);
        }
        uint32_t baseDur = (uint32_t)random(PRINT_MIN_MS, PRINT_MAX_MS + 1UL);
        if (printingModActive) baseDur = (baseDur * 3UL) / 4UL; // Mod prints slightly brisker (~3.5-4m)
        if (hasPrinterMod(MOD_TURBO_HOTEND)) baseDur = (baseDur * 3UL) / 4UL; // -25% print time!
        printDurationMs  = baseDur;
        uint8_t failChance = PRINT_FAIL_CHANCE_PCT;
        if (hasPrinterMod(MOD_DUAL_Z))     failChance = failChance / 2;
        if (hasPrinterMod(MOD_AUTO_PROBE)) failChance = (failChance > 5) ? (failChance - 5) : 1;
        printWillFail    = (!printingModActive && (random(0, 100) < failChance));
        if (printWillFail) {
          uint32_t failPct = (uint32_t)random(35, 88);
          printFailAtMs    = (printDurationMs * failPct) / 100UL;
        } else {
          printFailAtMs = 0;
        }
        Serial.print(printingModActive ? "[MOD] Printing upgrade " : "[3DP] Printing ");
        Serial.print(printingModActive ? printerModShortName(pendingModBit) : printItemName(currentPrintItem));
        Serial.print(" for ");
        Serial.print(printDurationMs / 1000UL);
        Serial.println(printWillFail ? "s (doomed to spaghetti!)" : "s");
      } else {
        Serial.print("[3DP] Resuming ");
        Serial.print(printingModActive ? printerModShortName(pendingModBit) : printItemName(currentPrintItem));
        Serial.print(" at ");
        Serial.print((int)(clampf((float)printElapsedMs / (float)printDurationMs, 0.0f, 1.0f) * 100.0f));
        Serial.println("%");
      }
      break;

    case STATE_DESIGN_MOD:
      pinHeldActive = false;
      isWalking     = false;
      petX          = (scrW() >= 100) ? 48.0f : ((float)scrW() * 0.5f);
      Serial.print("[MOD] Vibe-CAD designing ");
      Serial.println(printerModShortName(pendingModBit));
      playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
      break;

    case STATE_IDLE_ACTIVITY:
      pinHeldActive     = false;
      isWalking         = false;
      idleActDurationMs = (uint32_t)random(IDLE_ACT_MIN_MS, IDLE_ACT_MAX_MS + 1UL);
      scheduleNextIdleAct(now);
      Serial.print("[ACT] Starting ");
      Serial.print(idleActName(activeIdleAct));
      Serial.print(" for ");
      Serial.print(idleActDurationMs / 1000UL);
      Serial.println("s");
      if (activeIdleAct == ACT_DANCE || activeIdleAct == ACT_WORKOUT) {
        playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
      }
      break;

    case STATE_PLAY_TOY:
      pinHeldActive   = false;
      printActive     = false;
      nextPlayChirpMs = now + 2500UL;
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
      pinHeldActive     = false;
      printActive       = false;
      playActive        = false;
      printingModActive = false;
      pendingModBit     = 0xFF;
      printWillFail     = false;
      pendingMeltdown   = false;
      tantrumSfxFired   = false;
      tantrumCollected  = 0;
      petX              = (scrW() >= 100) ? 46.0f : 22.0f;
      Serial.println("[TANTRUM] Smashing the 3D printer -> picking up parts -> rebuilding!");
      break;

    case STATE_TANTRUM_SCREEN:
      pinHeldActive     = false;
      printActive       = false;
      playActive        = false;
      printingModActive = false;
      pendingModBit     = 0xFF;
      printWillFail     = false;
      pendingMeltdown   = false;
      tantrumSfxFired   = false;
      tantrumCollected  = 0;
      petX             = (float)scrW() * 0.5f;
      Serial.println("[TANTRUM] Breaking the OLED glass -> picking up shards -> fixing glass!");
      break;

    case STATE_STUMBLE:
      lastActivityMs = now;
      adjustGrudge(5, true);
      if (visitorActive) {
        // Sync host X to the rendered visit position so host never teleports onto visitor!
        petX = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
      }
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
      adjustGrudge(10, true);
      if (visitorActive) {
        petX = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() * 0.5f);
      }
      playSfx(SFX_KNOCK_OVER, sizeof(SFX_KNOCK_OVER) / sizeof(ToneStep), false, now);
      break;

    case STATE_THROWN_DIZZY:
      lastActivityMs = now;
      adjustGrudge(14, true);
      if (visitorActive) {
        // Sync host X to the rendered visit position and throw away from visitor on left!
        petX     = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
        throwDir = 1;
      } else if (fabsf(lastImuDeltaX) > 0.20f) {
        throwDir = (lastImuDeltaX > 0.0f) ? 1 : -1;
      } else {
        throwDir = -throwDir;
      }
      throwStartX    = petX;
      if ((printActive || playActive) && !pendingMeltdown) {
        uint8_t brk = hasPrinterMod(MOD_ENCLOSURE) ? (SHAKE_BREAK_PRINT_CHANCE_PCT / 2) : SHAKE_BREAK_PRINT_CHANCE_PCT;
        if (random(0, 100) < brk) {
          pendingMeltdown = true;
          Serial.println("[3DP] Violent shake BROKE the print!");
        }
      }
      playSfx(SFX_WALL_SLAM_DIZZY, sizeof(SFX_WALL_SLAM_DIZZY) / sizeof(ToneStep), false, now);
      break;

    case STATE_GRAVITY_FALL:
      lastActivityMs = now;
      fallY          = 22.0f;
      fallVelY       = 0.8f;
      fallLanded     = false;
      fallLandMs     = 0;
      if (visitorActive) {
        petX = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 18.0f);
        visitorX = (scrW() >= 100) ? ((float)scrW() * 0.33f) : 18.0f;
      } else {
        petX = clampf((float)scrW() * 0.5f, roamMinX(), roamMaxX());
      }
      playSfx(SFX_DROP_FALL, sizeof(SFX_DROP_FALL) / sizeof(ToneStep), false, now);
      break;

    case STATE_PINNED:
      lastActivityMs     = now;
      pinHeldActive      = true;
      pinEasterEggActive = false;
      if ((printActive || playActive) && !pendingMeltdown) {
        uint8_t brk = hasPrinterMod(MOD_ENCLOSURE) ? (PIN_BREAK_PRINT_CHANCE_PCT / 2) : PIN_BREAK_PRINT_CHANCE_PCT;
        if (random(0, 100) < brk) {
          pendingMeltdown = true;
          Serial.println("[3DP] Pressing on him BROKE the print!");
        }
      }
      petX               = clampf(petX, (scrW() >= 100) ? 34.0f : 28.0f, (scrW() >= 100) ? 94.0f : (float)scrW() - 28.0f);
      playSfx(SFX_PANIC_LOOP, sizeof(SFX_PANIC_LOOP) / sizeof(ToneStep), true, now);
      break;

    case STATE_AWAY_VISITING:
      pinHeldActive   = false;
      isWalking       = false;
      visitDepartSent = false;
      visitReturnSent = false;
      visitReturning  = false;
      playSfx(SFX_VISIT_BYE, sizeof(SFX_VISIT_BYE) / sizeof(ToneStep), false, now);
      Serial.println("[BLE] Walking over to visit friend's screen!");
      break;

    case STATE_STATS_CARD:
      pinHeldActive = false;
      isWalking     = false;
      Serial.println("[UI] Showing XP/Stats & Pair Code Card (20s)");
      break;

    case STATE_ACTION_MENU:
      pinHeldActive   = false;
      isWalking       = false;
      menuLastInputMs = now;
      Serial.println("[UI] Opened Action Menu (1x=Next, Hold=Select, 15s idle exit)");
      break;

    case STATE_SLEEP:
      pinHeldActive = false;
      isWalking     = false;
      sleepCleared  = false;
      stopSfx();
      Serial.println("[UI] Screen sleeping (BLE stays active)");
      break;
  }
}

void bleSendPacket(uint8_t msgType);
bool peerLinkConnected();
void peerSendPacket(uint8_t msgType);

const char* visitEventName(VisitEvent ev) {
  switch (ev) {
    case VISIT_FUN:   return "FUN";
    case VISIT_PRANK: return "PRANK";
    case VISIT_FIGHT: return "BRAWL";
    default:          return "FUN";
  }
}

VisitEvent pickRandomVisitEvent() {
  int r = random(0, 100);
  if (r < 40) return VISIT_FUN;
  if (r < 70) return VISIT_PRANK;
  return VISIT_FIGHT;
}

void startVisitWithEvent(VisitEvent ev, const char* reason, uint32_t now) {
  activeVisitEvent = ev;
  Serial.print("[VISIT] Starting event=");
  Serial.print(visitEventName(ev));
  Serial.print(" (");
  Serial.print(reason);
  Serial.println(")");
  setState(STATE_AWAY_VISITING, reason, now);
}

void recallVisitEarly(uint32_t now) {
  if (currentState == STATE_AWAY_VISITING && !visitReturning) {
    visitReturning     = true;
    visitReturnStartMs = now;
    if (!visitReturnSent && visitDepartSent) {
      visitReturnSent = true;
      peerSendPacket(MSG_VISIT_RETURN);
    }
    Serial.println("[LINK] Calling PrintBuddy back home!");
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
  Serial.println(")");
  // Silently track orientation while sleeping, visiting, or viewing menus/stats without interrupting them
  if (currentState == STATE_SLEEP || currentState == STATE_STATS_CARD ||
      currentState == STATE_ACTION_MENU || currentState == STATE_AWAY_VISITING) {
    if (currentState == STATE_AWAY_VISITING && visitDepartSent && !visitReturning) {
      petX = (float)scrW() + 28.0f;
    }
    return;
  }
  setState(STATE_GRAVITY_FALL, "gravity rotation", now);
}

void wakeFromSleep(uint32_t now, const char* reason) {
  if (currentState != STATE_SLEEP) return;
  lastActivityMs = now;
  setState(STATE_IDLE, reason, now);
  playSfx(SFX_PICKUP_BEEP, sizeof(SFX_PICKUP_BEEP) / sizeof(ToneStep), false, now);
}

void doVisitAction(uint32_t now) {
  lastActivityMs = now;
  if (peerLinkConnected()) {
    if (currentState == STATE_AWAY_VISITING) {
      recallVisitEarly(now);
    } else if (!visitorActive && currentState != STATE_PINNED &&
               currentState != STATE_TANTRUM_PRINTER && currentState != STATE_TANTRUM_SCREEN) {
      startVisitWithEvent(pickRandomVisitEvent(), "visit friend", now);
    } else if (currentState == STATE_ACTION_MENU) {
      setState(STATE_IDLE, "menu exit", now);
    }
  } else if (bleReady) {
    Serial.println("[BLE] Scanning now for nearby PrintBuddy...");
    bleLastScanMs = now - BLE_SCAN_INTERVAL_MS;
    playSfx(SFX_PICKUP_BEEP, sizeof(SFX_PICKUP_BEEP) / sizeof(ToneStep), false, now);
    if (currentState == STATE_ACTION_MENU) {
      setState(STATE_IDLE, "ble scan started", now);
    }
  }
}

void doCycleSkin(uint32_t now) {
  uint8_t next = ((uint8_t)activeBody + 1) % BODY_MODEL_COUNT;
  for (uint8_t i = 0; i < BODY_MODEL_COUNT; i++) {
    if (unlockedSkinsMask & (1U << next)) break;
    next = (next + 1) % BODY_MODEL_COUNT;
  }
  activeBody         = (BodyModel)next;
  transformFxUntilMs = now + 900UL;
  if (transformFxUntilMs == 0) transformFxUntilMs = 1;
  lastActivityMs     = now;
  saveProgress();
  Serial.print("[BODY] Switched to ");
  Serial.println(bodyName(activeBody));
  if (currentState != STATE_PINNED) {
    playSfx(SFX_TRANSFORM, sizeof(SFX_TRANSFORM) / sizeof(ToneStep), false, now);
  }
}

void doToggleMute(uint32_t now) {
  isMuted        = !isMuted;
  lastActivityMs = now;
  Serial.print("[AUDIO] Mute ");
  Serial.println(isMuted ? "ON" : "OFF");
  if (isMuted) {
    stopSfx();
  } else if (currentState != STATE_PINNED) {
    playSfx(SFX_UNMUTE, sizeof(SFX_UNMUTE) / sizeof(ToneStep), false, now);
  }
}

void doOpenStatsCard(uint32_t now) {
  lastActivityMs = now;
  if (currentState == STATE_STATS_CARD) {
    setState(STATE_IDLE, "stats card dismissed", now);
  } else if (currentState != STATE_PINNED && currentState != STATE_AWAY_VISITING) {
    setState(STATE_STATS_CARD, "2x tap stats card", now);
  }
}

void executeMenuAction(uint8_t idx, uint32_t now) {
  lastActivityMs = now;
  switch (idx) {
    case 0: // Send Visit / BLE Scan
      doVisitAction(now);
      break;
    case 1: // Cycle Skin (stay in menu so user can flip through skins quickly!)
      doCycleSkin(now);
      break;
    case 2: // Sound On/Off
      doToggleMute(now);
      break;
    case 3: // Screen Sleep
      setState(STATE_SLEEP, "menu sleep screen", now);
      break;
    case 4: // Clean Reboot
      if (oledReady) {
        display.clearDisplay();
        display.drawRect(0, 0, scrW(), scrH(), SSD1306_WHITE);
        drawCenteredTextLine("REBOOTING...", (scrH() / 2) - 4, SSD1306_WHITE);
        display.display();
      }
      Serial.println("[SYS] Menu reboot requested");
      delay(450);
      ESP.restart();
      break;
    default: // Exit
      setState(STATE_IDLE, "menu exit", now);
      break;
  }
}

void handleButtonEvent(ButtonEvent ev, uint32_t now) {
  if (ev == BTN_NONE) return;

  if (currentState == STATE_SLEEP) {
    wakeFromSleep(now, "button wake");
    return;
  }

  if (currentState == STATE_ACTION_MENU) {
    if (ev == BTN_SINGLE_TAP) {
      menuIndex       = (uint8_t)((menuIndex + 1) % ACTION_MENU_COUNT);
      menuLastInputMs = now;
    } else if (ev == BTN_HOLD_START) {
      menuLastInputMs = now;
      executeMenuAction(menuIndex, now);
    }
    return;
  }

  if (ev == BTN_DOUBLE_TAP) {
    doOpenStatsCard(now);
    return;
  }

  if (ev == BTN_TRIPLE_TAP) {
    lastActivityMs = now;
    if (currentState != STATE_PINNED && currentState != STATE_AWAY_VISITING) {
      menuIndex       = 0;
      menuLastInputMs = now;
      setState(STATE_ACTION_MENU, "3x tap action menu", now);
    }
    return;
  }

  if (ev == BTN_HOLD_START) {
    if (currentState == STATE_AWAY_VISITING) {
      recallVisitEarly(now);
      return;
    }
    if (currentState == STATE_STATS_CARD) {
      setState(STATE_IDLE, "stats card dismissed", now);
      return;
    }
    setState(STATE_PINNED, "pinned down", now);
    return;
  }

  if (ev == BTN_HOLD_END) {
    if (!pinHeldActive) return;
    bool hadEasterEgg  = pinEasterEggActive;
    pinHeldActive      = false;
    pinEasterEggActive = false;
    lastActivityMs     = now;
    reliefPopUntilMs   = now + 420UL;
    if (reliefPopUntilMs == 0) reliefPopUntilMs = 1;
    setState(STATE_IDLE, hadEasterEgg ? "pin released (after 15s easter egg)" : "pin released", now);
    if (hadEasterEgg) {
      pinPhraseIndex = (pinPhraseIndex + 1) % CHEEKY_PHRASE_COUNT;
      callMeUntilMs  = now + CALL_ME_DURATION_MS;
      if (callMeUntilMs == 0) callMeUntilMs = 1;
      secretEggUnlocked = true;
      adjustGrudge(-8, false);
      checkMilestones(petLevel(), now);
      playSfx(SFX_WINK_CHIME, sizeof(SFX_WINK_CHIME) / sizeof(ToneStep), false, now);
    } else {
      adjustGrudge(12, true);
      playSfx(SFX_RELIEF_POP, sizeof(SFX_RELIEF_POP) / sizeof(ToneStep), false, now);
    }
    return;
  }

  if (ev == BTN_SINGLE_TAP) {
    if (currentState == STATE_STATS_CARD) {
      setState(STATE_IDLE, "stats card dismissed", now);
      return;
    }
    if (currentState == STATE_AWAY_VISITING) {
      recallVisitEarly(now);
      return;
    }
    setState(STATE_KNOCKED_OVER, "button tap knock-over", now);
    return;
  }
}

void handleMotionEvent(MotionEvent ev, uint32_t now) {
  if (ev == MOTION_NONE) return;

  if (currentState == STATE_SLEEP) {
    if (ev == MOTION_SHAKE) {
      wakeFromSleep(now, "shake wake");
    }
    return;
  }

  if (currentState == STATE_STATS_CARD || currentState == STATE_ACTION_MENU) {
    // Ignore accidental desk bumps while reading XP/Stats or navigating the menu!
    if (ev == MOTION_SHAKE) {
      setState(STATE_IDLE, "shake closed overlay", now);
    }
    return;
  }

  if (currentState == STATE_AWAY_VISITING) {
    recallVisitEarly(now);
    return;
  }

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
  uint32_t elapsed = safeElapsed(now, stateEnterMs);
  uint32_t dt      = safeElapsed(now, lastProgressMs);
  if (dt > 200UL) dt = 200UL;
  lastProgressMs = now;

  switch (currentState) {
    case STATE_IDLE: {
      updateBlinkAndGaze(now);

      // Clamp lastActivityMs once idle delay is satisfied so 24.85-day wraparound never stalls prints
      bool idleDelayDone = (safeElapsed(now, lastActivityMs) >= PRINTER_IDLE_DELAY_MS);
      if (idleDelayDone) {
        lastActivityMs = now - PRINTER_IDLE_DELAY_MS;
      }

      // Resume any interrupted 3D print or toy play right after pop-up / "CALL ME ;)" finishes!
      bool recoveryFxDone = !isUntilActive(reliefPopUntilMs, now) &&
                            !isUntilActive(callMeUntilMs, now);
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

      // Passive grudge decay when calm (-1 every 90s)
      if (grudgeLevel > 0 && safeElapsed(now, lastGrudgeDecayMs) >= GRUDGE_DECAY_INTERVAL_MS) {
        lastGrudgeDecayMs = now;
        adjustGrudge(-1, true);
      }

      // When SALTY (grudge >= 65), occasionally stop and glare + give a tiny pixel middle finger!
      if (!visitorActive && grudgeLevel >= 65 && !isUntilActive(grudgeFlipUntilMs, now) &&
          (int32_t)(now - nextGrudgeFlipMs) >= 0) {
        isWalking         = false;
        grudgeFlipUntilMs = now + GRUDGE_FLIP_DURATION_MS;
        if (grudgeFlipUntilMs == 0) grudgeFlipUntilMs = 1;
        scheduleNextGrudgeFlip(now);
        playSfx(SFX_GRUMPY_BEEP, sizeof(SFX_GRUMPY_BEEP) / sizeof(ToneStep), false, now);
        Serial.println("[MOOD] SALTY glare + cheeky gesture!");
      }

      // Start building / designing a mod / 3D printing on 24/7 pacing (5-10 min cooldown between prints)
      if (!visitorActive && idleDelayDone &&
          (int32_t)(now - nextPrintAllowedMs) >= 0) {
        if (!printerBuilt) {
          setState(STATE_BUILD_PRINTER, "idle -> build 3D printer", now);
          return;
        }
        // Unlock 1 printer mod every 2 completed prints (capped at MAX_PRINTER_MODS)
        uint8_t allowedMods = (uint8_t)(totalPrints / 2U);
        if (allowedMods > MAX_PRINTER_MODS) allowedMods = MAX_PRINTER_MODS;
        if (printerModCount() < allowedMods) {
          uint8_t m = pickRandomUnownedMod();
          if (m < PRINTER_MOD_COUNT) {
            pendingModBit     = m;
            printingModActive = true;
            setState(STATE_DESIGN_MOD, "idle -> CAD random printer mod", now);
            return;
          }
        }
        printingModActive = false;
        setState(STATE_PRINTING, "idle -> start new 3D print", now);
        return;
      }

      // Between prints, rotate through fun living idle activities!
      if (!visitorActive && !printActive && !playActive &&
          (int32_t)(now - nextIdleActMs) >= 0) {
        activeIdleAct = pickNextIdleAct();
        setState(STATE_IDLE_ACTIVITY, idleActName(activeIdleAct), now);
        return;
      }

      // Anchor host position during visits so shaking/tapping never teleports onto visitor
      if (visitorActive) {
        petX      = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
        isWalking = false;
        break;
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
      if (visitorActive) { stateEnterMs += dt; break; }
      if (elapsed >= PRINTER_BUILD_MS) {
        printerBuilt = true;
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_PRINTING, "printer built -> start first print", now);
      }
      break;
    }

    case STATE_PRINTING: {
      updateBlinkAndGaze(now);
      if (visitorActive) {
        petX      = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
        isWalking = false;
        break;
      }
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

      if (!visitorActive) {
        printElapsedMs += dt;
        if (printWillFail && printElapsedMs >= printFailAtMs) {
          printActive    = false;
          printWillFail  = false;
          printElapsedMs = 0;
          PetState tantrum = (random(0, 2) == 0) ? STATE_TANTRUM_PRINTER : STATE_TANTRUM_SCREEN;
          setState(tantrum, "spaghetti print failure -> meltdown!", now);
          break;
        }
        if (printElapsedMs >= printDurationMs) {
          printActive    = false;
          printElapsedMs = 0;
          if (printingModActive && pendingModBit < PRINTER_MOD_COUNT) {
            printerModsMask |= (1U << pendingModBit);
            char mbuf[24];
            snprintf(mbuf, sizeof(mbuf), "MOD: %s!", printerModShortName(pendingModBit));
            printingModActive = false;
            pendingModBit     = 0xFF;
            scheduleNextPrint(now);
            scheduleNextIdleAct(now);
            awardXp(35, now);
            triggerMilestoneBanner(mbuf, now);
            setState(STATE_IDLE, "installed 3D-printed printer mod!", now);
          } else {
            totalPrints++;
            collectedPrintsMask |= (1U << (uint8_t)currentPrintItem);
            pushShelfItem(currentPrintItem);
            adjustGrudge(hasPrinterMod(MOD_LED_LIGHTBAR) ? -22 : -15, false);
            awardXp(hasPrinterMod(MOD_AMS_SPOOLS) ? 35 : 25, now);
            setState(STATE_PLAY_TOY, "print finished -> play with toy", now);
          }
        }
      }
      break;
    }

    case STATE_DESIGN_MOD: {
      updateBlinkAndGaze(now);
      if (visitorActive) { stateEnterMs += dt; break; }
      if (elapsed >= DESIGN_MOD_MS) {
        printingModActive = true;
        setState(STATE_PRINTING, "CAD done -> print mod upgrade", now);
      }
      break;
    }

    case STATE_IDLE_ACTIVITY: {
      if (visitorActive) {
        stateEnterMs += dt;
        petX      = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
        isWalking = false;
        break;
      }
      updateBlinkAndGaze(now);
      if (activeIdleAct == ACT_BUTTERFLY) {
        bool perched = (idleActDurationMs > 3000UL && elapsed > idleActDurationMs - 3000UL);
        if (perched) {
          isWalking   = false;
          lookTargetX = 0.0f;
          lookTargetY = -2.5f;
        } else {
          float bx = (float)scrW() * 0.5f + sinf((float)elapsed * 0.0017f) * ((scrW() >= 100) ? 46.0f : 20.0f);
          petX += (clampf(bx, roamMinX(), roamMaxX()) - petX) * 0.06f;
          walkPhase += 0.30f;
          lookTargetX = (bx > petX) ? 2.5f : -2.5f;
          lookTargetY = -1.5f;
        }
      } else if (activeIdleAct == ACT_DANCE) {
        float center = (float)scrW() * 0.5f;
        float span   = (scrW() >= 100) ? 14.0f : 6.0f;
        petX = center + sinf((float)elapsed * 0.0022f) * span;
        walkPhase += 0.36f;
      } else {
        petX += ((float)scrW() * 0.5f - petX) * 0.08f;
      }
      if (elapsed >= idleActDurationMs) {
        scheduleNextIdleAct(now);
        setState(STATE_IDLE, "idle activity done", now);
      }
      break;
    }

    case STATE_TANTRUM_PRINTER: {
      if (visitorActive) { stateEnterMs += dt; break; }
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
        totalMeltdowns++;
        awardXp(10, now);
        lastActivityMs = now - (PRINTER_IDLE_DELAY_MS - 2500UL);
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_IDLE, "rebuilt smashed 3D printer!", now);
      }
      break;
    }

    case STATE_TANTRUM_SCREEN: {
      if (visitorActive) { stateEnterMs += dt; break; }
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
        totalMeltdowns++;
        awardXp(10, now);
        lastActivityMs = now - (PRINTER_IDLE_DELAY_MS - 2500UL);
        playSfx(SFX_PRINTER_READY, sizeof(SFX_PRINTER_READY) / sizeof(ToneStep), false, now);
        setState(STATE_IDLE, "rebuilt broken screen glass!", now);
      }
      break;
    }

    case STATE_PLAY_TOY: {
      updateBlinkAndGaze(now);
      if (visitorActive) {
        petX      = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
        isWalking = false;
        break;
      }
      // Play with the finished 3D-printed toy (keep clear of printer on right in Landscape!)
      float center = (scrW() >= 100) ? 38.0f : 26.0f;
      float span   = (scrW() >= 100) ? 14.0f : 8.0f;
      petX = center + sinf((float)playElapsedMs * 0.0014f) * span;
      walkPhase += 0.25f;
      lookTargetX = (cosf((float)playElapsedMs * 0.0014f) >= 0.0f) ? 2.0f : -2.0f;
      lookTargetY = -1.0f;

      // Occasional cute happy chirp while playing (every ~25s)
      if (!visitorActive && (int32_t)(now - nextPlayChirpMs) >= 0) {
        nextPlayChirpMs = now + (uint32_t)random(22000UL, 35000UL);
        playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
      }

      if (!visitorActive) {
        playElapsedMs += dt;
        if (playElapsedMs >= playDurationMs) {
          playActive    = false;
          playElapsedMs = 0;
          scheduleNextPrint(now);
          scheduleNextIdleAct(now);
          setState(STATE_IDLE, "done playing -> relaxing until next print", now);
        }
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
      } else if (safeElapsed(now, fallLandMs) >= GRAVITY_RECOVER_MS) {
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

    case STATE_AWAY_VISITING: {
      float offX = (float)scrW() + 28.0f;
      if (!visitReturning) {
        if (elapsed < VISIT_WALK_MS) {
          // Walk smoothly off right edge
          float t = (float)elapsed / (float)VISIT_WALK_MS;
          petX += (offX - petX) * (0.12f + t * 0.25f);
          walkPhase += 0.36f;
        } else {
          if (!visitDepartSent) {
            visitDepartSent = true;
            petX = offX;
            peerSendPacket(MSG_VISIT_DEPART);
          }
          if (elapsed >= VISIT_DURATION_MS || !peerLinkConnected()) {
            visitReturning     = true;
            visitReturnStartMs = now;
            if (!visitReturnSent) {
              visitReturnSent = true;
              peerSendPacket(MSG_VISIT_RETURN);
            }
          }
        }
      } else {
        uint32_t retEl = safeElapsed(now, visitReturnStartMs);
        float t = clampf((float)retEl / (float)VISIT_WALK_MS, 0.0f, 1.0f);
        float homeX = (float)scrW() * 0.5f;
        petX = offX + (homeX - offX) * t;
        walkPhase += 0.36f;
        if (retEl >= VISIT_WALK_MS) {
          petX            = homeX;
          myTurnToVisit   = false;
          nextAutoVisitMs = now + (uint32_t)random(VISIT_AUTO_MIN_MS, VISIT_AUTO_MAX_MS + 1UL);
          if (nextAutoVisitMs == 0) nextAutoVisitMs = 1;
          if (visitDepartSent) {
            adjustGrudge(-20, false);
            awardXp(15, now);
          }
          setState(STATE_IDLE, "returned from visiting friend", now);
        }
      }
      break;
    }

    case STATE_STATS_CARD:
      if (elapsed >= STATS_CARD_DURATION_MS) {
        setState(STATE_IDLE, "stats card timeout", now);
      }
      break;

    case STATE_ACTION_MENU:
      if (safeElapsed(now, menuLastInputMs) >= MENU_IDLE_TIMEOUT_MS) {
        setState(STATE_IDLE, "action menu timeout", now);
      }
      break;

    case STATE_SLEEP:
      // Keep OLED dark & idle loops paused; BLE stays alive!
      break;
  }

  // Host-side visitor walk-in / multi-event choreography / walk-out animation
  if (visitorActive) {
    bool hostOverlayHidden = (currentState == STATE_SLEEP ||
                              currentState == STATE_STATS_CARD ||
                              currentState == STATE_ACTION_MENU);
    bool hostBusyOrPinned = isReactionState(currentState) ||
                            currentState == STATE_PINNED ||
                            currentState == STATE_AWAY_VISITING ||
                            hostOverlayHidden;
    float meetX = (scrW() >= 100) ? ((float)scrW() * 0.33f) : 16.0f;
    float hostX = (scrW() >= 100) ? ((float)scrW() * 0.67f) : ((float)scrW() - 16.0f);
    uint32_t vEl = safeElapsed(now, visitorEnterMs);
    if (!visitorLeaving) {
      if (hostBusyOrPinned) {
        // Keep visitor startled on the safe opposite side while host is reacting/pinned
        float safeX = meetX;
        if (currentState == STATE_THROWN_DIZZY) {
          safeX = (throwDir > 0) ? ((scrW() >= 100) ? 28.0f : 16.0f) : ((scrW() >= 100) ? ((float)scrW() - 28.0f) : ((float)scrW() - 16.0f));
        } else if (currentState == STATE_STUMBLE || currentState == STATE_KNOCKED_OVER) {
          safeX = (petX >= (float)scrW() * 0.5f) ? ((scrW() >= 100) ? 26.0f : 16.0f) : ((scrW() >= 100) ? ((float)scrW() - 26.0f) : ((float)scrW() - 16.0f));
        }
        visitorX += (safeX - visitorX) * 0.22f;
      } else if (visitorEvent == VISIT_FUN) {
        visitorX += (meetX - visitorX) * 0.16f;
        if (visitorSfxStage == 0 && vEl >= 2500UL) {
          visitorSfxStage = 1;
          playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
        } else if (visitorSfxStage == 1 && vEl >= 6500UL) {
          visitorSfxStage = 2;
          playSfx(SFX_PLAY_CHIRP, sizeof(SFX_PLAY_CHIRP) / sizeof(ToneStep), false, now);
        }
      } else if (visitorEvent == VISIT_PRANK) {
        // Slow tiptoe closer, bonk at 3.8s, hop laughing, flee at 10s
        float sneakTarget = (scrW() >= 100) ? ((float)scrW() * 0.48f) : 22.0f;
        if (vEl < 3200UL) visitorX += (sneakTarget - visitorX) * 0.08f;
        else if (vEl < 4200UL) visitorX += (sneakTarget + 6.0f - visitorX) * 0.25f;
        else visitorX += (meetX - visitorX) * 0.12f;
        if (visitorSfxStage == 0 && vEl >= 3800UL) {
          visitorSfxStage = 1;
          playSfx(SFX_KNOCK_OVER, sizeof(SFX_KNOCK_OVER) / sizeof(ToneStep), false, now);
        } else if (visitorSfxStage == 1 && vEl >= 5200UL) {
          visitorSfxStage = 2;
          playSfx(SFX_SURPRISED, sizeof(SFX_SURPRISED) / sizeof(ToneStep), false, now);
        }
      } else if (visitorEvent == VISIT_FIGHT) {
        float midX = (float)scrW() * 0.45f;
        if (vEl < 2200UL) visitorX += (meetX - visitorX) * 0.14f;
        else if (vEl < 9500UL) visitorX += (midX - visitorX) * 0.28f;
        else visitorX += (meetX - visitorX) * 0.18f;
        if (visitorSfxStage == 0 && vEl >= 2900UL) {
          visitorSfxStage = 1;
          playSfx(SFX_RAGE_SMASH, sizeof(SFX_RAGE_SMASH) / sizeof(ToneStep), false, now);
        } else if (visitorSfxStage == 1 && vEl >= 5200UL) {
          visitorSfxStage = 2;
          playSfx(SFX_WALL_SLAM_DIZZY, sizeof(SFX_WALL_SLAM_DIZZY) / sizeof(ToneStep), false, now);
        }
      }
      if (hostOverlayHidden) {
        // Keep visitor quiet behind Sleep/Stats/Menu until safety timeout expires
        if (safeElapsed(now, visitorEnterMs) >= VISITOR_TIMEOUT_MS || !peerLinkConnected()) {
          visitorLeaving      = true;
          visitorLeaveStartMs = now;
        }
      } else if (safeElapsed(now, visitorEnterMs) >= VISITOR_TIMEOUT_MS || !peerLinkConnected()) {
        visitorLeaving      = true;
        visitorLeaveStartMs = now;
      }
    } else {
      float fleeSpeed = (visitorEvent == VISIT_PRANK) ? 3.2f : 2.2f;
      visitorX -= fleeSpeed;
      if (visitorX < -28.0f || safeElapsed(now, visitorLeaveStartMs) >= VISIT_WALK_MS + 250UL) {
        if (visitorEvent == VISIT_FUN) {
          adjustGrudge(-20, false);
          awardXp(15, now);
        } else if (visitorEvent == VISIT_PRANK) {
          adjustGrudge(6, false);
          awardXp(15, now);
        } else if (visitorEvent == VISIT_FIGHT) {
          adjustGrudge(5, false);
          awardXp(20, now);
        }
        // Keep host seamlessly at the visit spot when transitioning back to idle!
        if (currentState == STATE_IDLE || currentState == STATE_PRINTING || currentState == STATE_PLAY_TOY) {
          petX = clampf(hostX, roamMinX(), roamMaxX());
        }
        visitorActive   = false;
        visitorLeaving  = false;
        visitorSfxStage = 0;
        myTurnToVisit   = true;
        nextAutoVisitMs = now + (uint32_t)random(VISIT_AUTO_MIN_MS, VISIT_AUTO_MAX_MS + 1UL);
        if (nextAutoVisitMs == 0) nextAutoVisitMs = 1;
        Serial.print("[VISIT] Finished event=");
        Serial.println(visitEventName(visitorEvent));
      }
    }
  }

  // Trigger periodic random multi-event auto-visit every 5-10 minutes when connected and calm
  if (peerLinkConnected() && !visitorActive &&
      (currentState == STATE_IDLE || currentState == STATE_PRINTING ||
       currentState == STATE_PLAY_TOY || currentState == STATE_IDLE_ACTIVITY)) {
    if (myTurnToVisit && nextAutoVisitMs > 0 && (int32_t)(now - nextAutoVisitMs) >= 0) {
      startVisitWithEvent(pickRandomVisitEvent(), "auto-visit random event", now);
    }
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

void drawFaceEyes(int16_t fcx, int16_t fcy, int16_t sep, uint8_t mode, uint32_t now, BodyModel eyeBody = activeBody) {
  // mode: 0=idle, 1=shocked, 2=dizzy(spiral), 3=wince, 4=panic(pinned), 6=happy(playing!)
  if (mode == 2) {
    float spin = (float)fmod((double)now * 0.014, 6.283185307179586);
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
    int16_t px = (int16_t)(waveSin(now, 0.045f) * 1.4f);
    int16_t py = (int16_t)(waveCos(now, 0.055f) * 1.0f);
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
    int16_t eh = (eyeBody == BODY_BMO) ? 5 : 6;
    int16_t ew = (eyeBody == BODY_BMO) ? 4 : 5;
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

  if (mode == 10) {
    // Grumpy / Salty side-eye! Slanted annoyed brows + flat frown
    display.drawLine(fcx - sep - 3, fcy - 3, fcx - sep + 2, fcy - 2, SSD1306_WHITE);
    display.drawLine(fcx + sep - 2, fcy - 2, fcx + sep + 3, fcy - 3, SSD1306_WHITE);
    display.fillRect(fcx - sep, fcy - 1, 3, 3, SSD1306_WHITE);
    display.fillRect(fcx + sep, fcy - 1, 3, 3, SSD1306_WHITE);
    display.drawLine(fcx - 3, fcy + 4, fcx + 3, fcy + 4, SSD1306_WHITE);
    return;
  }

  if (mode == 11) {
    // Peaceful sleeping closed eyes (- -)
    display.drawLine(fcx - sep - 3, fcy, fcx - sep + 2, fcy, SSD1306_WHITE);
    display.drawLine(fcx + sep - 2, fcy, fcx + sep + 3, fcy, SSD1306_WHITE);
    display.drawLine(fcx - 1, fcy + 4, fcx + 1, fcy + 4, SSD1306_WHITE);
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
    int16_t eh = (eyeBody == BODY_BMO) ? 5 : 7;
    int16_t ew = (eyeBody == BODY_BMO) ? 4 : 5;
    display.fillRoundRect(lx - ew / 2, ey - eh / 2, ew, eh, 1, SSD1306_WHITE);
    display.fillRoundRect(rx - ew / 2, ey - eh / 2, ew, eh, 1, SSD1306_WHITE);
  }
  if (eyeBody == BODY_BMO) {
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

    case PRINT_BOARD:
      // Mini skateboard with twin wheels!
      px(cx - 5, baseY); px(cx - 4, baseY); px(cx + 4, baseY); px(cx + 5, baseY);
      px(cx - 5, baseY - 1); px(cx - 4, baseY - 1); px(cx + 4, baseY - 1); px(cx + 5, baseY - 1);
      hline(cx - 7, cx + 7, baseY - 2);
      hline(cx - 8, cx - 6, baseY - 3); hline(cx + 6, cx + 8, baseY - 3);
      hline(cx - 6, cx + 6, baseY - 3);
      break;

    case PRINT_GUITAR:
      // Mini electric guitar!
      hline(cx - 4, cx + 2, baseY);
      hline(cx - 5, cx + 3, baseY - 1);
      hline(cx - 5, cx + 3, baseY - 2);
      hline(cx - 4, cx + 2, baseY - 3);
      hline(cx - 3, cx + 1, baseY - 4);
      px(cx - 1, baseY - 5); px(cx, baseY - 5);
      px(cx - 1, baseY - 6); px(cx, baseY - 6);
      px(cx - 1, baseY - 7); px(cx, baseY - 7);
      px(cx - 1, baseY - 8); px(cx, baseY - 8);
      px(cx - 1, baseY - 9); px(cx, baseY - 9);
      hline(cx - 2, cx + 1, baseY - 10);
      hline(cx - 2, cx + 1, baseY - 11);
      break;

    case PRINT_MINIBOT:
      // Mini companion robot!
      px(cx - 3, baseY); px(cx - 2, baseY); px(cx + 2, baseY); px(cx + 3, baseY);
      hline(cx - 4, cx + 4, baseY - 1);
      hline(cx - 4, cx + 4, baseY - 2);
      hline(cx - 4, cx + 4, baseY - 3);
      hline(cx - 4, cx + 4, baseY - 4);
      hline(cx - 2, cx + 2, baseY - 5);
      hline(cx - 4, cx + 4, baseY - 6);
      px(cx - 4, baseY - 7); px(cx - 3, baseY - 7); px(cx + 3, baseY - 7); px(cx + 4, baseY - 7);
      px(cx - 4, baseY - 8); px(cx, baseY - 8); px(cx + 4, baseY - 8);
      hline(cx - 4, cx + 4, baseY - 9);
      px(cx, baseY - 10);
      px(cx, baseY - 11);
      break;

    default:
      break;
  }
}

void drawModGearPart(int16_t cx, int16_t baseY, float progress) {
  int16_t maxH = 12;
  int16_t visH = (int16_t)roundf(clampf(progress, 0.0f, 1.0f) * (float)maxH);
  if (visH <= 0) return;
  int16_t topY = baseY - visH;
  for (int16_t y = baseY; y >= topY; y--) {
    int16_t r = baseY - y;
    int16_t hw = (r == 0 || r == 11) ? 3 : ((r == 4 || r == 7) ? 6 : 5);
    display.drawLine(cx - hw, y, cx + hw, y, SSD1306_WHITE);
    if (r >= 4 && r <= 7) {
      display.drawLine(cx - 1, y, cx + 1, y, SSD1306_BLACK);
    }
  }
}

void drawMiniShelfIcon(PrintItem item, int16_t cx, int16_t shelfY) {
  // Compact ~8x7 px silhouette sitting on shelfY
  switch (item) {
    case PRINT_BENCHY:
      display.drawLine(cx - 3, shelfY - 1, cx + 3, shelfY - 1, SSD1306_WHITE);
      display.drawLine(cx - 2, shelfY - 2, cx + 2, shelfY - 2, SSD1306_WHITE);
      display.drawRect(cx - 2, shelfY - 5, 4, 3, SSD1306_WHITE);
      display.drawFastVLine(cx, shelfY - 7, 2, SSD1306_WHITE);
      break;
    case PRINT_ROCKET:
      display.drawPixel(cx - 2, shelfY - 1, SSD1306_WHITE);
      display.drawPixel(cx + 2, shelfY - 1, SSD1306_WHITE);
      display.fillRect(cx - 1, shelfY - 5, 3, 5, SSD1306_WHITE);
      display.drawPixel(cx, shelfY - 6, SSD1306_WHITE);
      display.drawPixel(cx, shelfY - 7, SSD1306_WHITE);
      break;
    case PRINT_DUCK:
      display.fillRect(cx - 3, shelfY - 3, 6, 3, SSD1306_WHITE);
      display.fillRect(cx, shelfY - 6, 3, 3, SSD1306_WHITE);
      display.drawPixel(cx + 3, shelfY - 5, SSD1306_WHITE);
      break;
    case PRINT_CUBE:
      display.drawRect(cx - 3, shelfY - 6, 6, 6, SSD1306_WHITE);
      display.drawPixel(cx - 1, shelfY - 4, SSD1306_WHITE);
      display.drawPixel(cx + 1, shelfY - 2, SSD1306_WHITE);
      break;
    case PRINT_CROWN:
      display.fillRect(cx - 3, shelfY - 2, 7, 2, SSD1306_WHITE);
      display.drawPixel(cx - 3, shelfY - 4, SSD1306_WHITE);
      display.drawPixel(cx, shelfY - 5, SSD1306_WHITE);
      display.drawPixel(cx + 3, shelfY - 4, SSD1306_WHITE);
      break;
    case PRINT_BOARD:
      display.drawLine(cx - 3, shelfY - 2, cx + 3, shelfY - 2, SSD1306_WHITE);
      display.drawPixel(cx - 2, shelfY - 1, SSD1306_WHITE);
      display.drawPixel(cx + 2, shelfY - 1, SSD1306_WHITE);
      break;
    case PRINT_GUITAR:
      display.fillRect(cx - 2, shelfY - 3, 4, 3, SSD1306_WHITE);
      display.drawFastVLine(cx, shelfY - 7, 4, SSD1306_WHITE);
      display.drawPixel(cx + 1, shelfY - 7, SSD1306_WHITE);
      break;
    case PRINT_MINIBOT:
      display.fillRect(cx - 2, shelfY - 5, 5, 4, SSD1306_WHITE);
      display.drawPixel(cx - 1, shelfY - 4, SSD1306_BLACK);
      display.drawPixel(cx + 1, shelfY - 4, SSD1306_BLACK);
      display.drawPixel(cx, shelfY - 7, SSD1306_WHITE);
      display.drawPixel(cx - 1, shelfY - 1, SSD1306_WHITE);
      display.drawPixel(cx + 1, shelfY - 1, SSD1306_WHITE);
      break;
    default:
      break;
  }
}

void drawFloatingShelf(int16_t w) {
  if (!hasAnyShelfItem()) return;
  int16_t sx = (w >= 100) ? 3 : 6;
  int16_t sw = (w >= 100) ? 46 : 52;
  int16_t sy = (w >= 100) ? 21 : 42;
  display.fillRect(sx, sy, sw, 2, SSD1306_WHITE);
  display.drawLine(sx + 2, sy + 2, sx + 5, sy + 4, SSD1306_WHITE);
  display.drawLine(sx + sw - 3, sy + 2, sx + sw - 6, sy + 4, SSD1306_WHITE);
  for (uint8_t i = 0; i < 4; i++) {
    if (shelfItems[i] < PRINT_ITEM_COUNT) {
      int16_t ix = sx + 6 + i * ((w >= 100) ? 11 : 13);
      drawMiniShelfIcon((PrintItem)shelfItems[i], ix, sy);
    }
  }
}

void draw3DPrinter(int16_t px, int16_t fy, float buildProg, bool isPrinting, float printProg, PrintItem item, uint32_t now) {
  // Compact Cartesian 3D printer: 36px wide in landscape, 26px wide in portrait + 6 visual mods!
  int16_t halfW = (scrW() >= 100) ? 18 : 13;
  int16_t left  = px - halfW;
  int16_t right = px + halfW;
  int16_t fullW = halfW * 2;
  int16_t top   = fy - 38;
  int16_t bedY  = fy - 6;

  // MOD_ENCLOSURE: Sleek chamber frame around the printer!
  if (buildProg >= 0.90f && hasPrinterMod(MOD_ENCLOSURE)) {
    display.drawRect(left - 2, top - 2, fullW + 4, fy - top + 2, SSD1306_WHITE);
  }

  // Stage 1 (0..25%): Base & heated print bed
  if (buildProg >= 0.05f) {
    display.drawRoundRect(left, fy - 5, fullW, 5, 1, SSD1306_WHITE);
    display.drawLine(left + 4, bedY, right - 4, bedY, SSD1306_WHITE);
  }
  // Stage 2 (25..55%): Vertical Z-gantry rails (+ MOD_DUAL_Z leadscrews!)
  if (buildProg >= 0.25f) {
    float railT = clampf((buildProg - 0.25f) / 0.30f, 0.0f, 1.0f);
    int16_t railH = (int16_t)roundf(railT * 33.0f);
    display.fillRect(left + 2,  fy - 5 - railH, 2, railH, SSD1306_WHITE);
    display.fillRect(right - 4, fy - 5 - railH, 2, railH, SSD1306_WHITE);
    if (hasPrinterMod(MOD_DUAL_Z) && railH > 12) {
      for (int16_t y = fy - 8; y > fy - 5 - railH; y -= 4) {
        display.drawPixel(left + 5, y, SSD1306_WHITE);
        display.drawPixel(right - 6, y, SSD1306_WHITE);
      }
    }
  }
  // Stage 3 (55..80%): Top frame crossbar + spool(s) (+ MOD_AMS_SPOOLS & MOD_LED_LIGHTBAR!)
  if (buildProg >= 0.55f) {
    display.fillRect(left + 1, top, fullW - 2, 2, SSD1306_WHITE);
    if (hasPrinterMod(MOD_LED_LIGHTBAR)) {
      int16_t blink = ((now / 260UL) % 2 == 0) ? 1 : 0;
      for (int16_t lx = left + 5 + blink; lx < right - 5; lx += 4) {
        display.drawPixel(lx, top + 3, SSD1306_WHITE);
      }
    }
    int16_t sp = ((now / (hasPrinterMod(MOD_TURBO_HOTEND) ? 110UL : 180UL)) % 2 == 0) ? 2 : -2;
    if (hasPrinterMod(MOD_AMS_SPOOLS)) {
      int16_t s1 = px - 7;
      int16_t s2 = px;
      int16_t s3 = px + 7;
      display.drawCircle(s1, top - 5, 3, SSD1306_WHITE);
      display.drawCircle(s2, top - 5, 3, SSD1306_WHITE);
      display.drawCircle(s3, top - 5, 3, SSD1306_WHITE);
      if (isPrinting) {
        display.drawLine(s1 - sp / 2, top - 5, s1 + sp / 2, top - 5, SSD1306_WHITE);
        display.drawLine(s2 + sp / 2, top - 5, s2 - sp / 2, top - 5, SSD1306_WHITE);
        display.drawLine(s3 - sp / 2, top - 5, s3 + sp / 2, top - 5, SSD1306_WHITE);
      }
    } else {
      int16_t spoolX = px + (halfW / 2);
      display.drawCircle(spoolX, top - 5, 4, SSD1306_WHITE);
      if (isPrinting) {
        display.drawLine(spoolX - sp, top - 5, spoolX + sp, top - 5, SSD1306_WHITE);
      }
    }
  }
  // Stage 4 (80..100%): X-gantry + moving hotend nozzle (+ MOD_TURBO_HOTEND & MOD_AUTO_PROBE!)
  if (buildProg >= 0.80f) {
    int16_t layerH = isPrinting ? (int16_t)roundf(printProg * 14.0f) : 14;
    int16_t nozzleY = bedY - 1 - layerH;
    int16_t gantryY = nozzleY - 6;
    if (gantryY < top + 4) gantryY = top + 4;
    display.drawLine(left + 4, gantryY, right - 4, gantryY, SSD1306_WHITE);

    int16_t nozzleX = px;
    if (isPrinting) {
      float sweep = (scrW() >= 100) ? 6.0f : 4.0f;
      float rate  = hasPrinterMod(MOD_TURBO_HOTEND) ? 0.021f : 0.012f;
      nozzleX = px + (int16_t)roundf(sinf((float)now * rate) * sweep);
    }
    int16_t cw = hasPrinterMod(MOD_TURBO_HOTEND) ? 7 : 5;
    display.fillRect(nozzleX - cw / 2, gantryY - 2, cw, 5, SSD1306_WHITE);
    display.drawLine(nozzleX, gantryY + 3, nozzleX, nozzleY, SSD1306_WHITE);
    if (hasPrinterMod(MOD_AUTO_PROBE) && ((now / 300UL) % 2 == 0)) {
      display.drawFastVLine(nozzleX + cw / 2 + 2, gantryY, 5, SSD1306_WHITE);
    }

    if (isPrinting) {
      if (printingModActive) {
        drawModGearPart(px, bedY - 1, printProg);
      } else {
        drawPrintObject(item, px, bedY - 1, printProg);
      }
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

void drawBannerText(const char* txt, int16_t iconLeft, uint16_t color) {
  if (txt == nullptr || txt[0] == '\0') return;
  int16_t w = scrW();
  display.setTextSize(1);
  display.setTextColor(color);
  if (w >= 100) {
    // Center safely within [1, iconLeft - 2] so Mute/BLE/Wi-Fi icons never overlap
    int16_t textW = (int16_t)strlen(txt) * 6;
    int16_t availW = iconLeft - 3;
    int16_t x = 1 + (availW - textW) / 2;
    if (x < 1) x = 1;
    display.setCursor(x, 3);
    display.print(txt);
  } else {
    // Portrait 64x128 has plenty of empty sky below the y=2..9 icon row
    drawCenteredTextLine(txt, 12, color);
  }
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

  // Mini BLE status icon (solid rune when connected, subtle blinking dot while scanning)
  int16_t iconRight = isMuted ? (w - 13) : (w - 2);
  if (bleConnected) {
    int16_t bx = iconRight - 6;
    // Crisp 5x7 Bluetooth rune
    display.drawLine(bx + 2, 2, bx + 2, 8, SSD1306_WHITE);
    display.drawLine(bx + 2, 2, bx + 4, 4, SSD1306_WHITE);
    display.drawLine(bx + 4, 4, bx,     6, SSD1306_WHITE);
    display.drawLine(bx + 2, 8, bx + 4, 6, SSD1306_WHITE);
    display.drawLine(bx + 4, 6, bx,     4, SSD1306_WHITE);
    iconRight = bx - 2;
  } else if (bleReady && ((now / 700UL) % 2 == 0)) {
    int16_t bx = iconRight - 3;
    display.fillRect(bx, 3, 2, 2, SSD1306_WHITE);
    iconRight = bx - 2;
  }

  int16_t iconLeft = iconRight + 1;

  // Milestone unlock / Level Up bold banner overrides top band
  if (isUntilActive(milestoneBannerUntilMs, now)) {
    if (w < 100 && strlen(milestoneText) > 10) {
      char line1[16], line2[16];
      const char* sp = strchr(milestoneText, ' ');
      size_t len = strlen(milestoneText);
      size_t split = (sp != nullptr && (size_t)(sp - milestoneText) <= 10 && (len - (size_t)(sp - milestoneText) - 1) <= 10)
                     ? (size_t)(sp - milestoneText) : 10;
      if (split >= sizeof(line1)) split = sizeof(line1) - 1;
      memcpy(line1, milestoneText, split);
      line1[split] = '\0';
      const char* rest = milestoneText + ((milestoneText[split] == ' ') ? (split + 1) : split);
      strncpy(line2, rest, sizeof(line2) - 1);
      line2[sizeof(line2) - 1] = '\0';
      display.fillRoundRect(1, 1, w - 2, 22, 2, SSD1306_WHITE);
      drawCenteredTextLine(line1, 3, SSD1306_BLACK);
      drawCenteredTextLine(line2, 12, SSD1306_BLACK);
    } else {
      display.fillRoundRect(1, 1, w - 2, 13, 2, SSD1306_WHITE);
      drawCenteredTextLine(milestoneText, 4, SSD1306_BLACK);
    }
    return;
  }

  // Visiting buddy banner overrides top band when a friend owns the scene
  // (for host reaction states during a visit, let reaction FX render)
  bool visitScene = isVisitSceneActive();
  bool hostReacting = isVisitHostReacting();
  if (visitScene && !hostReacting) {
    const char* banner = (w >= 100) ? "BUDDY FUN!" : "FUN!";
    if (visitorEvent == VISIT_PRANK) banner = (w >= 100) ? "PRANKED!" : "PRANK!";
    if (visitorEvent == VISIT_FIGHT) banner = (w >= 100) ? "BUDDY BRAWL!" : "BRAWL!";
    drawBannerText(banner, iconLeft, SSD1306_WHITE);
    return;
  }

  if (currentState == STATE_AWAY_VISITING) {
    const char* banner = (w >= 100) ? "VISITING!" : "VISIT!";
    if (activeVisitEvent == VISIT_PRANK) banner = (w >= 100) ? "PRANK RUN!" : "PRANK!";
    if (activeVisitEvent == VISIT_FIGHT) banner = (w >= 100) ? "FIGHT RUN!" : "FIGHT!";
    drawBannerText(banner, iconLeft, SSD1306_WHITE);
    return;
  }

  // Body-switch sparkle burst
  if (isUntilActive(transformFxUntilMs, now)) {
    int16_t cx = (int16_t)roundf(petX);
    uint32_t rem = safeElapsed(transformFxUntilMs, now);
    if (rem > 900UL) rem = 900UL;
    int16_t sp = (int16_t)((900UL - rem) / 25UL);
    display.drawLine(cx - 12 - sp / 2, 7, cx - 8 - sp / 2, 7, SSD1306_WHITE);
    display.drawLine(cx - 10 - sp / 2, 5, cx - 10 - sp / 2, 9, SSD1306_WHITE);
    display.drawLine(cx + 8 + sp / 2, 7, cx + 12 + sp / 2, 7, SSD1306_WHITE);
    display.drawLine(cx + 10 + sp / 2, 5, cx + 10 + sp / 2, 9, SSD1306_WHITE);
  }

  int16_t cx = (int16_t)roundf(petX);
  uint32_t elapsed = safeElapsed(now, stateEnterMs);

  switch (currentState) {
    case STATE_BUILD_PRINTER: {
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(3, 3);
      display.print("BUILD");
      int16_t barX = (w >= 100) ? 38 : 3;
      int16_t barY = (w >= 100) ? 4  : 13;
      int16_t barW = (w >= 100) ? 58 : (w - 6);
      int16_t barH = (w >= 100) ? 6  : 5;
      float p = clampf((float)elapsed / (float)PRINTER_BUILD_MS, 0.0f, 1.0f);
      display.drawRect(barX, barY, barW, barH, SSD1306_WHITE);
      display.fillRect(barX + 1, barY + 1, (int16_t)((barW - 2) * p), barH - 2, SSD1306_WHITE);
      break;
    }

    case STATE_PRINTING: {
      float p = clampf((float)printElapsedMs / (float)printDurationMs, 0.0f, 1.0f);
      int pct = (int)(p * 100.0f);
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(3, 3);
      if (w >= 100) {
        display.print(printingModActive ? "MOD" : printItemName(currentPrintItem));
        display.print(" ");
        display.print(pct);
        display.print("%");
        // Ends at x=98 so top-right Mute+BLE+Wi-Fi icons (x>=103) never overlap!
        display.drawRect(71, 4, 27, 6, SSD1306_WHITE);
        display.fillRect(72, 5, (int16_t)(25.0f * p), 4, SSD1306_WHITE);
      } else {
        display.print(printingModActive ? "M " : "");
        display.print(pct);
        display.print("%");
        // Below top-right icons in portrait mode
        display.drawRect(3, 13, w - 6, 5, SSD1306_WHITE);
        display.fillRect(4, 14, (int16_t)((w - 8) * p), 3, SSD1306_WHITE);
      }
      break;
    }

    case STATE_DESIGN_MOD: {
      const char* cadMsgs[3]  = { "VIBE CAD!", "AI SLOP CAD", "GEN MOD..." };
      const char* pCadMsgs[3] = { "VIBE CAD!", "AI CAD!",     "GEN MOD.." };
      uint32_t idx = (elapsed / 4000UL) % 3UL;
      drawBannerText((w >= 100) ? cadMsgs[idx] : pCadMsgs[idx], iconLeft, SSD1306_WHITE);
      break;
    }

    case STATE_IDLE_ACTIVITY: {
      const char* cap = "";
      switch (activeIdleAct) {
        case ACT_VIBE_CODE: {
          const char* msgs[5] = { "VIBE CODING", "AI SLOP!!", "PROMPT: FIX", "0 ERRORS?!", "SHIP IT!!" };
          const char* pmsgs[5] = { "VIBE CODE", "AI SLOP!", "FIX PLS", "0 ERRS?!", "SHIP IT!" };
          cap = (w >= 100) ? msgs[(elapsed / 4500UL) % 5UL] : pmsgs[(elapsed / 4500UL) % 5UL];
          break;
        }
        case ACT_NAP:       cap = (idleActDurationMs > 2500UL && elapsed > idleActDurationMs - 2500UL) ? "YAWN..." : "Zzz..."; break;
        case ACT_DANCE:     cap = (w >= 100) ? "DANCE PARTY" : "BOOGIE!"; break;
        case ACT_WORKOUT: {
          uint8_t rep = (uint8_t)((elapsed / 1600UL) % 8UL) + 1;
          static char rbuf[16];
          if (idleActDurationMs > 3000UL && elapsed > idleActDurationMs - 3000UL) {
            cap = "GAINS!!";
          } else {
            snprintf(rbuf, sizeof(rbuf), "REP %u/8", (unsigned)rep);
            cap = rbuf;
          }
          break;
        }
        case ACT_SNACK:     cap = (idleActVariant == 0) ? "COFFEE..." : ((idleActDurationMs > 2500UL && elapsed > idleActDurationMs - 2500UL) ? "*BURP*" : "NOM NOM"); break;
        case ACT_BUTTERFLY: cap = (idleActDurationMs > 3000UL && elapsed > idleActDurationMs - 3000UL) ? "GOTCHA!" : "OOOH!"; break;
        default: break;
      }
      if (cap[0] != '\0') drawBannerText(cap, iconLeft, SSD1306_WHITE);
      break;
    }

    case STATE_PLAY_TOY: {
      // Cute floating sparkles / mini heart in top band (shift right when wearing Crown/Duck!)
      uint8_t playStage = (uint8_t)((playElapsedMs / 15000UL) % 3UL);
      bool wearingTopToy = (currentPrintItem == PRINT_CROWN) || (currentPrintItem == PRINT_DUCK && playStage == 2);
      int16_t baseHx = wearingTopToy ? (cx + 22) : cx;
      int16_t maxHx = (iconLeft - 8 > 14) ? (iconLeft - 8) : (w - 16);
      int16_t hx = (int16_t)clampf(baseHx, 14, maxHx);
      int16_t hy = 5 + (int16_t)(waveSin(now, 0.008f) * 2.0f);
      display.fillCircle(hx - 2, hy, 2, SSD1306_WHITE);
      display.fillCircle(hx + 2, hy, 2, SSD1306_WHITE);
      display.fillTriangle(hx - 4, hy + 1, hx + 4, hy + 1, hx, hy + 5, SSD1306_WHITE);
      break;
    }

    case STATE_STUMBLE: {
      int16_t maxX = (iconLeft - 11 > 16) ? (iconLeft - 11) : (w - 16);
      int16_t x = (int16_t)clampf(cx, 12, maxX);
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
      int16_t baseY = (w >= 100) ? 13 : 16;
      for (uint8_t i = 0; i < 3; i++) {
        float a = ang + i * 2.0944f;
        int16_t sx = ox + (int16_t)(cosf(a) * rx);
        int16_t sy = baseY + (int16_t)(sinf(a) * 3.0f);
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
      if (isUntilActive(callMeUntilMs, now)) {
        display.fillRoundRect(2, 1, w - 4, 13, 2, SSD1306_WHITE);
        drawCenteredTextLine("CALL ME ;)", 4, SSD1306_BLACK);
      } else if (isUntilActive(grudgeFlipUntilMs, now)) {
        display.fillRoundRect(2, 1, w - 4, 13, 2, SSD1306_WHITE);
        drawCenteredTextLine("HEY! >:|", 4, SSD1306_BLACK);
      } else {
        // Compact idle badge in top-left corner (Level + Mood)
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 3);
        display.print("L");
        display.print(petLevel());
        display.print(" ");
        display.print(moodFaceStr());
      }
      break;
    }

    case STATE_TANTRUM_PRINTER: {
      if (elapsed < 3600UL) {
        const char* t = (elapsed < 1400UL) ? ((w >= 100) ? "SPAGHETTI!!" : "SPAGHETTI")
                                           : ((w >= 100) ? "#@!% SMASH!" : "SMASH!!");
        drawBannerText(t, iconLeft, SSD1306_WHITE);
      } else if (elapsed < 8200UL) {
        drawBannerText((w >= 100) ? "OOPS... PARTS" : "OOPS...", iconLeft, SSD1306_WHITE);
      } else {
        float fp = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 3);
        display.print("FIX 3DP");
        if (w >= 100) {
          display.drawRect(48, 4, 48, 6, SSD1306_WHITE);
          display.fillRect(49, 5, (int16_t)(46.0f * fp), 4, SSD1306_WHITE);
        } else {
          display.drawRect(3, 13, w - 6, 5, SSD1306_WHITE);
          display.fillRect(4, 14, (int16_t)((w - 8) * fp), 3, SSD1306_WHITE);
        }
      }
      break;
    }

    case STATE_TANTRUM_SCREEN: {
      if (elapsed < 1300UL) {
        drawBannerText((w >= 100) ? "#@!% RAGE!!" : "RAGE!!", iconLeft, SSD1306_WHITE);
      } else if (elapsed < 3500UL) {
        drawBannerText("CRACK!!", iconLeft, SSD1306_WHITE);
      } else if (elapsed < 8200UL) {
        drawBannerText("UH OH...", iconLeft, SSD1306_WHITE);
      } else {
        float fp = clampf((float)(elapsed - 8200UL) / 4300.0f, 0.0f, 1.0f);
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 3);
        display.print("FIX GLASS");
        if (w >= 100) {
          display.drawRect(60, 4, 36, 6, SSD1306_WHITE);
          display.fillRect(61, 5, (int16_t)(34.0f * fp), 4, SSD1306_WHITE);
        } else {
          display.drawRect(3, 13, w - 6, 5, SSD1306_WHITE);
          display.fillRect(4, 14, (int16_t)((w - 8) * fp), 3, SSD1306_WHITE);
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
  drawFaceEyes(bx, top + 9, 5, faceMode, now, BODY_BMO);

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
  drawFaceEyes(bx - 3, top + 11, 6, faceMode, now, BODY_TV_MECH);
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

void drawCozmoStanding(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  int16_t bob = (int16_t)roundf(fabsf(walkSin) * -1.5f);
  int16_t bx  = cx + (int16_t)roundf(tiltX);
  int16_t top = baseY - 41 + bob;

  // Chunky visor head (32x23) + inner visor (26x17)
  display.drawRoundRect(bx - 16, top, 32, 23, 5, SSD1306_WHITE);
  display.drawRoundRect(bx - 13, top + 3, 26, 17, 3, SSD1306_WHITE);
  drawFaceEyes(bx, top + 11, 6, faceMode, now, BODY_COZMO);

  // Neck + chassis
  display.fillRect(bx - 9, top + 23, 18, 7, SSD1306_WHITE);

  // Mini forklift side arms
  int16_t lift = (int16_t)roundf(armWave * 5.0f);
  display.drawLine(bx - 17, top + 18, bx - 24, top + 25 + lift, SSD1306_WHITE);
  display.drawLine(bx - 17, top + 19, bx - 24, top + 26 + lift, SSD1306_WHITE);
  display.drawLine(bx + 17, top + 18, bx + 24, top + 25 - lift, SSD1306_WHITE);
  display.drawLine(bx + 17, top + 19, bx + 24, top + 26 - lift, SSD1306_WHITE);

  // Left & right tank treads (15x12) with wheel circles
  int16_t ty = baseY - 13;
  display.drawRoundRect(cx - 20, ty, 15, 12, 4, SSD1306_WHITE);
  display.drawRoundRect(cx + 5,  ty, 15, 12, 4, SSD1306_WHITE);
  display.drawCircle(cx - 15, ty + 6, 3, SSD1306_WHITE);
  display.drawCircle(cx - 9,  ty + 6, 3, SSD1306_WHITE);
  display.drawCircle(cx + 10, ty + 6, 3, SSD1306_WHITE);
  display.drawCircle(cx + 16, ty + 6, 3, SSD1306_WHITE);
}

void drawCatStanding(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  int16_t bob = (int16_t)roundf(fabsf(walkSin) * -2.0f);
  int16_t bx  = cx + (int16_t)roundf(tiltX);
  int16_t top = baseY - 37 + bob;

  // Pointy ears
  display.drawLine(bx - 13, top + 2, bx - 12, top - 7, SSD1306_WHITE);
  display.drawLine(bx - 12, top - 7, bx - 5,  top,     SSD1306_WHITE);
  display.drawLine(bx + 13, top + 2, bx + 12, top - 7, SSD1306_WHITE);
  display.drawLine(bx + 12, top - 7, bx + 5,  top,     SSD1306_WHITE);

  // Rounded cat head (28x20)
  display.drawRoundRect(bx - 14, top, 28, 20, 6, SSD1306_WHITE);
  drawFaceEyes(bx, top + 9, 6, faceMode, now, BODY_CAT);
  // Whiskers
  display.drawLine(bx - 20, top + 10, bx - 14, top + 11, SSD1306_WHITE);
  display.drawLine(bx - 20, top + 14, bx - 14, top + 13, SSD1306_WHITE);
  display.drawLine(bx + 14, top + 11, bx + 20, top + 10, SSD1306_WHITE);
  display.drawLine(bx + 14, top + 13, bx + 20, top + 14, SSD1306_WHITE);

  // Rounded cat body (22x14) + paws
  display.drawRoundRect(bx - 11, top + 19, 22, 14, 5, SSD1306_WHITE);
  int16_t legL = (int16_t)roundf(walkSin * 2.5f);
  int16_t legR = (int16_t)roundf(-walkSin * 2.5f);
  display.fillRoundRect(cx - 9 + legL, baseY - 5, 5, 5, 2, SSD1306_WHITE);
  display.fillRoundRect(cx + 4 + legR, baseY - 5, 5, 5, 2, SSD1306_WHITE);

  // Animated wagging curled tail
  int16_t wag = (int16_t)roundf(sinf((float)now * 0.008f + armWave) * 3.0f);
  display.drawLine(bx + 11, top + 28, bx + 19, top + 26 + wag, SSD1306_WHITE);
  display.drawLine(bx + 19, top + 26 + wag, bx + 22, top + 18 + wag, SSD1306_WHITE);
  display.drawLine(bx + 22, top + 18 + wag, bx + 19, top + 15 + wag, SSD1306_WHITE);
}

void drawDomeStanding(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  int16_t hover = (int16_t)roundf(sinf((float)now * 0.005f) * 2.0f + fabsf(walkSin) * -1.5f);
  int16_t bx    = cx + (int16_t)roundf(tiltX);
  int16_t top   = baseY - 43 + hover;

  // Sleek rounded dome head (30x19) with visor
  display.drawRoundRect(bx - 15, top, 30, 19, 9, SSD1306_WHITE);
  display.drawRoundRect(bx - 11, top + 4, 22, 11, 4, SSD1306_WHITE);
  drawFaceEyes(bx, top + 9, 5, faceMode, now, BODY_DOME);

  // Tapered hover egg torso (26x17)
  display.drawRoundRect(bx - 13, top + 21, 26, 17, 8, SSD1306_WHITE);

  // Floating side flippers (5x12)
  int16_t flip = (int16_t)roundf(armWave * 4.0f);
  display.drawRoundRect(bx - 21, top + 22 + flip, 5, 12, 2, SSD1306_WHITE);
  display.drawRoundRect(bx + 16, top + 22 - flip, 5, 12, 2, SSD1306_WHITE);

  // Hover shadow line on floor
  int16_t shW = 9 - (hover < 0 ? 1 : 0);
  display.drawLine(cx - shW, baseY - 1, cx + shW, baseY - 1, SSD1306_WHITE);
}

void drawStandingBodyForModel(BodyModel model, int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  switch (model) {
    case BODY_BMO:     drawBMOStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
    case BODY_TV_MECH: drawTVMechStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
    case BODY_COZMO:   drawCozmoStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
    case BODY_CAT:     drawCatStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
    case BODY_DOME:    drawDomeStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
    default:           drawBMOStanding(cx, baseY, faceMode, walkSin, armWave, tiltX, now); break;
  }
}

void drawStandingBody(int16_t cx, int16_t baseY, uint8_t faceMode, float walkSin, float armWave, float tiltX, uint32_t now) {
  drawStandingBodyForModel(activeBody, cx, baseY, faceMode, walkSin, armWave, tiltX, now);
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
  } else if (activeBody == BODY_COZMO) {
    int16_t y = fy - 18;
    display.drawRoundRect(x - 20, y, 40, 15, 4, SSD1306_WHITE);
    drawFaceEyes(x, y + 7, 8, faceMode, now);
    display.drawRoundRect(x - 30, fy - 10, 10, 9, 3, SSD1306_WHITE);
    display.drawRoundRect(x + 20, fy - 10, 10, 9, 3, SSD1306_WHITE);
    if (flailLimbs || isPinned) {
      display.drawLine(x - 21, y + 5, x - 31, y - 4 + flail, SSD1306_WHITE);
      display.drawLine(x + 21, y + 5, x + 31, y - 4 - flail, SSD1306_WHITE);
    }
  } else if (activeBody == BODY_CAT) {
    int16_t y = fy - 17;
    display.drawRoundRect(x - 22, y, 44, 14, 5, SSD1306_WHITE);
    // Pinned-flat ears
    display.drawLine(x - 21, y + 2, x - 29, y - 2, SSD1306_WHITE);
    display.drawLine(x - 29, y - 2, x - 22, y + 7, SSD1306_WHITE);
    display.drawLine(x + 21, y + 2, x + 29, y - 2, SSD1306_WHITE);
    display.drawLine(x + 29, y - 2, x + 22, y + 7, SSD1306_WHITE);
    drawFaceEyes(x, y + 6, 8, faceMode, now);
    if (flailLimbs || isPinned) {
      display.fillRect(x - 16, fy - 3 - abs(flail / 2), 6, 3, SSD1306_WHITE);
      display.fillRect(x + 10, fy - 3 - abs(flail / 2), 6, 3, SSD1306_WHITE);
    }
  } else if (activeBody == BODY_DOME) {
    int16_t y = fy - 17;
    display.drawRoundRect(x - 22, y, 44, 15, 7, SSD1306_WHITE);
    drawFaceEyes(x, y + 7, 8, faceMode, now);
    int16_t fw = flailLimbs ? (flail / 2) : 0;
    display.drawRoundRect(x - 32, y - 2 + fw, 8, 5, 2, SSD1306_WHITE);
    display.drawRoundRect(x + 24, y - 2 - fw, 8, 5, 2, SSD1306_WHITE);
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
void drawButtonFeedbackOverlay(uint32_t now) {
  int16_t w = scrW();
  if (currentState == STATE_ACTION_MENU) {
    if (btnStablePressed && !btnHoldFired) {
      uint32_t held  = safeElapsed(now, btnPressStartMs);
      int16_t  maxW  = w - 4;
      int16_t  fillW = (int16_t)(((uint32_t)maxW * held) / MENU_SELECT_HOLD_MS);
      if (fillW > maxW) fillW = maxW;
      if (fillW > 0) {
        display.fillRect(2, scrH() - 3, fillW, 2, SSD1306_WHITE);
      }
    }
    return;
  }

  if (currentState == STATE_SLEEP || currentState == STATE_STATS_CARD || currentState == STATE_PINNED) {
    return;
  }

  uint8_t activeTaps = btnTapCount + ((btnStablePressed && !btnHoldFired && !sleepWakeIgnoreRelease) ? 1 : 0);
  if (activeTaps == 0) return;

  if (btnStablePressed && !btnHoldFired && safeElapsed(now, btnPressStartMs) >= 220UL) {
    constexpr int16_t pillW = 36;
    constexpr int16_t pillH = 9;
    int16_t px = (w - pillW) / 2;
    int16_t py = 1;
    display.fillRect(px, py, pillW, pillH, SSD1306_BLACK);
    display.drawRect(px, py, pillW, pillH, SSD1306_WHITE);
    uint32_t held = safeElapsed(now, btnPressStartMs) - 220UL;
    uint32_t span = PIN_HOLD_MS - 220UL;
    int16_t  maxW = pillW - 4;
    int16_t  fillW = (int16_t)(((uint32_t)maxW * held) / span);
    if (fillW > maxW) fillW = maxW;
    if (fillW > 0) {
      display.fillRect(px + 2, py + 2, fillW, pillH - 4, SSD1306_WHITE);
    }
    return;
  }

  constexpr int16_t pillW = 30;
  constexpr int16_t pillH = 11;
  int16_t px = (w - pillW) / 2;
  int16_t py = 1;
  display.fillRect(px, py, pillW, pillH, SSD1306_BLACK);
  display.drawRect(px, py, pillW, pillH, SSD1306_WHITE);
  uint8_t filled = (activeTaps > 3) ? 3 : activeTaps;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t dx = px + 6 + (int16_t)i * 9;
    int16_t dy = py + 4;
    if (i < filled) {
      display.fillCircle(dx, dy, 2, SSD1306_WHITE);
    } else {
      display.drawCircle(dx, dy, 2, SSD1306_WHITE);
    }
  }
  if (!btnStablePressed && btnTapCount > 0) {
    uint32_t el = safeElapsed(now, btnLastReleaseMs);
    if (el < MULTI_TAP_WINDOW_MS) {
      int16_t maxW = pillW - 4;
      int16_t remW = (int16_t)(((uint32_t)maxW * (MULTI_TAP_WINDOW_MS - el)) / MULTI_TAP_WINDOW_MS);
      if (remW > 0) {
        display.drawFastHLine(px + 2, py + 9, remW, SSD1306_WHITE);
      }
    }
  }
}

void renderFrame(uint32_t now) {
  if (!oledReady) return;

  // Screen Sleep: pure black OLED pushed once (and on rotation); BLE stays active
  if (currentState == STATE_SLEEP) {
    if (!sleepCleared || sleepClearedRot != screenRot) {
      display.clearDisplay();
      display.display();
      sleepCleared    = true;
      sleepClearedRot = screenRot;
    }
    return;
  }

  int16_t w  = scrW();
  int16_t fy = floorY();

  display.clearDisplay();
  if (currentState != STATE_STATS_CARD && currentState != STATE_ACTION_MENU) {
    display.drawLine(2, fy, w - 3, fy, SSD1306_WHITE);
    drawTopBandEffects(now);
  }

  uint32_t elapsed = safeElapsed(now, stateEnterMs);
  int16_t cx = (int16_t)roundf(petX);
  bool visitScene   = isVisitSceneActive();
  bool hostReacting = isVisitHostReacting();
  // When a visitor owns a calm scene (idle/printer/play/tantrum), SKIP switch(currentState)
  // completely so there is NEVER a duplicate host character or overlapping printer/toy/crack!
  bool skipHostSwitch = visitScene && !hostReacting;

  // Draw floating wall shelf without overlapping pet head / dream bubble in Landscape!
  bool showShelf = !skipHostSwitch;
  if (showShelf) {
    if (w >= 100) {
      showShelf = (currentState == STATE_IDLE && petX > 62.0f) ||
                  (currentState == STATE_IDLE_ACTIVITY && activeIdleAct != ACT_NAP && petX > 62.0f);
    } else {
      showShelf = (currentState == STATE_IDLE || currentState == STATE_IDLE_ACTIVITY ||
                   currentState == STATE_DESIGN_MOD || currentState == STATE_BUILD_PRINTER ||
                   currentState == STATE_PRINTING || currentState == STATE_PLAY_TOY);
    }
  }
  if (showShelf) {
    drawFloatingShelf(w);
  }

  if (!skipHostSwitch) switch (currentState) {
    case STATE_IDLE: {
      bool inCallMe = isUntilActive(callMeUntilMs, now);
      bool inFlip   = isUntilActive(grudgeFlipUntilMs, now);
      float wSin = (!inCallMe && !inFlip && isWalking) ? sinf(walkPhase) : 0.0f;
      float aWav = (!inCallMe && !inFlip && isWalking) ? sinf(walkPhase) * 0.7f : waveSin(now, 0.0025f) * 0.25f;
      int16_t popOffset = 0;
      if (isUntilActive(reliefPopUntilMs, now)) {
        uint32_t prem = safeElapsed(reliefPopUntilMs, now);
        if (prem > 420UL) prem = 420UL;
        float pt = (float)prem / 420.0f;
        popOffset = -(int16_t)(sinf(pt * 3.14159f) * 5.0f);
      }
      uint8_t idleFace = 0;
      if (inCallMe) {
        idleFace = 8;
      } else if (inFlip || grudgeLevel >= 65) {
        idleFace = 10;
      } else if (grudgeLevel >= 30 && ((now / 3500UL) % 3 == 0)) {
        idleFace = 10;
      }
      drawStandingBody(cx, fy + popOffset, idleFace, wSin, aWav, 0.0f, now);
      // Tiny cheeky pixel middle-finger gesture when SALTY glare fires!
      if (inFlip) {
        int16_t fx = (cx < w - 26) ? (cx + 21) : (cx - 24);
        int16_t hy = fy - 24;
        display.fillRect(fx, hy, 3, 4, SSD1306_WHITE);       // Fist
        display.fillRect(fx + 1, hy - 3, 1, 3, SSD1306_WHITE); // Middle pixel sticking up!
      }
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

    case STATE_DESIGN_MOD: {
      // Pet sits at mini laptop vibe-CADing a random 3D printer mod!
      int16_t lx = (w >= 100) ? (cx + 22) : (cx + 12);
      display.fillRect(lx - 8, fy - 2, 16, 2, SSD1306_WHITE); // laptop base
      display.drawRect(lx - 6, fy - 13, 12, 11, SSD1306_WHITE); // laptop screen
      // Rotating wireframe mod preview on screen
      int16_t sp = ((now / 160UL) % 3) - 1;
      display.drawRect(lx - 2 + sp, fy - 9, 4, 4, SSD1306_WHITE);
      float typeArm = sinf((float)now * 0.03f) * 0.9f;
      drawStandingBody(cx, fy, 6, 0.0f, typeArm, 0.0f, now);
      if (w >= 100) {
        draw3DPrinter(printerCenterX(), fy, 1.0f, false, 0.0f, currentPrintItem, now);
      }
      break;
    }

    case STATE_IDLE_ACTIVITY: {
      switch (activeIdleAct) {
        case ACT_NAP: {
          if (elapsed > idleActDurationMs - 2500UL) {
            // Yawn & stretch awake!
            drawStandingBody(cx, fy, 1, 0.0f, -1.3f, 0.0f, now);
          } else {
            drawBodyHorizontal(cx, fy, 11, false, false, now);
            int16_t lift = (int16_t)((now / 260UL) % 14UL);
            display.setTextSize(1);
            display.setTextColor(SSD1306_WHITE);
            display.setCursor(cx + 12, fy - 24 - lift / 2);
            display.print((lift < 7) ? "z" : "Z");
            // Dream bubble showing a mini Benchy or heart!
            if (w >= 100 || elapsed > 2000UL) {
              int16_t bx = (int16_t)clampf(cx - 22, 16, w - 16);
              int16_t by = fy - 36;
              display.drawCircle(bx, by, 9, SSD1306_WHITE);
              display.drawPixel(bx + 8, by + 9, SSD1306_WHITE);
              display.drawPixel(bx + 12, by + 13, SSD1306_WHITE);
              if (idleActVariant == 0) drawFloatingHeart(bx, by - 2);
              else drawMiniShelfIcon(PRINT_BENCHY, bx, by + 4);
            }
          }
          break;
        }
        case ACT_VIBE_CODE: {
          int16_t lx = (int16_t)clampf(cx + ((w >= 100) ? 20 : 12), 14, w - 12);
          int16_t lapX = lx - 7;
          display.fillRect(lapX, fy - 2, 14, 2, SSD1306_WHITE);
          display.drawRect(lapX + 1, fy - 12, 12, 10, SSD1306_WHITE);
          // Flickering "AI code" lines
          int16_t row = (int16_t)((now / 140UL) % 3UL);
          display.drawLine(lapX + 3, fy - 9, lapX + 9 - row, fy - 9, SSD1306_WHITE);
          display.drawLine(lapX + 3, fy - 6, lapX + 6 + row, fy - 6, SSD1306_WHITE);
          uint8_t face = ((elapsed / 4500UL) % 5UL == 1) ? 9 : (((elapsed / 4500UL) % 5UL == 4) ? 6 : 0);
          float arm = sinf((float)now * 0.04f) * 1.1f;
          int16_t hop = (face == 6) ? -(int16_t)(fabsf(sinf((float)now * 0.015f)) * 4.0f) : 0;
          drawStandingBody(cx, fy + hop, face, 0.0f, arm, 0.0f, now);
          break;
        }
        case ACT_DANCE: {
          int16_t hop = -(int16_t)(fabsf(sinf((float)now * 0.016f)) * 6.0f);
          float arm = sinf((float)now * 0.024f) * 1.6f;
          float sway = sinf((float)now * 0.012f) * 3.0f;
          drawStandingBody(cx, fy + hop, 6, sinf(walkPhase) * 1.2f, arm, sway, now);
          // Floating eighth-notes
          int16_t ny = fy - 34 - (int16_t)((now / 120UL) % 10UL);
          int16_t nx = (int16_t)clampf(cx + 22, 12, w - 8);
          display.fillCircle(nx, ny + 4, 2, SSD1306_WHITE);
          display.drawFastVLine(nx + 2, ny - 2, 6, SSD1306_WHITE);
          display.drawLine(nx + 2, ny - 2, nx + 5, ny, SSD1306_WHITE);
          break;
        }
        case ACT_WORKOUT: {
          if (elapsed > idleActDurationMs - 3000UL) {
            // Proud flex!
            drawStandingBody(cx, fy, 6, 0.0f, -1.6f, 0.0f, now);
          } else if (((elapsed / 6400UL) % 2) == 0) {
            // Pushups
            int16_t bob = (int16_t)(fabsf(sinf((float)elapsed * 0.004f)) * 6.0f);
            drawBodyHorizontal(cx, fy - bob, 9, false, false, now);
            if (((now / 250UL) % 2) == 0) {
              display.drawPixel(cx - 18, fy - 24 - bob, SSD1306_WHITE);
            }
          } else {
            // Jumping jacks
            bool up = ((elapsed / 380UL) % 2) == 0;
            int16_t hop = up ? -6 : 0;
            drawStandingBody(cx, fy + hop, 6, up ? 1.4f : 0.0f, up ? -1.6f : 1.0f, 0.0f, now);
          }
          break;
        }
        case ACT_SNACK: {
          drawStandingBody(cx, fy, 6, 0.0f, 0.5f + sinf((float)now * 0.008f) * 0.4f, 0.0f, now);
          int16_t hx = cx + ((w >= 100) ? 18 : 14);
          int16_t hy = fy - 18;
          if (idleActVariant == 0) {
            // Steaming coffee mug
            display.fillRect(hx, hy, 7, 7, SSD1306_WHITE);
            display.drawRect(hx + 7, hy + 1, 2, 4, SSD1306_WHITE);
            int16_t sy = (int16_t)((now / 180UL) % 5UL);
            display.drawPixel(hx + 2, hy - 2 - sy, SSD1306_WHITE);
            display.drawPixel(hx + 5, hy - 4 - (sy / 2), SSD1306_WHITE);
          } else {
            // Pixel pizza slice + falling crumb
            display.fillTriangle(hx, hy, hx + 9, hy - 3, hx + 4, hy + 6, SSD1306_WHITE);
            int16_t cy = (int16_t)((now / 140UL) % 8UL);
            display.drawPixel(hx + 4, hy + 7 + cy, SSD1306_WHITE);
          }
          break;
        }
        case ACT_BUTTERFLY: {
          bool perched = (idleActDurationMs > 3000UL && elapsed > idleActDurationMs - 3000UL);
          int16_t bfx = perched ? cx
                        : (int16_t)(w * 0.5f + sinf((float)elapsed * 0.0017f) * ((w >= 100) ? 46.0f : 20.0f));
          int16_t bfy = perched
                        ? (fy - headTopOffset(activeBody) - 2)
                        : (fy - 26 - (int16_t)(fabsf(sinf((float)elapsed * 0.0045f)) * 18.0f));
          int16_t hop = perched ? 0 : -(int16_t)(fabsf(sinf((float)elapsed * 0.01f)) * 5.0f);
          drawStandingBody(cx, fy + hop, perched ? 6 : 1, perched ? 0.0f : sinf(walkPhase), -1.0f, 0.0f, now);
          bool flap = ((now / 90UL) % 2) == 0;
          display.drawPixel(bfx, bfy, SSD1306_WHITE);
          if (flap) {
            display.fillCircle(bfx - 3, bfy - 1, 2, SSD1306_WHITE);
            display.fillCircle(bfx + 3, bfy - 1, 2, SSD1306_WHITE);
          } else {
            display.drawLine(bfx - 2, bfy - 3, bfx + 2, bfy - 3, SSD1306_WHITE);
          }
          break;
        }
        default:
          drawStandingBody(cx, fy, 0, 0.0f, 0.0f, 0.0f, now);
          break;
      }
      break;
    }

    case STATE_PLAY_TOY: {
      // Deep 3-stage interactive routines for ALL 8 printable toys!
      if (w >= 100) {
        draw3DPrinter(printerCenterX(), fy, 1.0f, false, 0.0f, currentPrintItem, now);
      }
      uint8_t stage = (uint8_t)((playElapsedMs / 15000UL) % 3UL);
      float aWav = waveSin(now, 0.012f) * 1.1f;
      float wSin = sinf(walkPhase);
      int16_t maxTX = (w >= 100) ? 64 : (w - 12);
      int16_t headY = fy - headTopOffset(activeBody) - 1;
      int16_t toyDrawX = (int16_t)clampf(cx + 20, 14, maxTX);
      int16_t toyDrawY = fy - 1;
      int16_t petHop = 0;
      uint8_t pFace = 6;

      switch (currentPrintItem) {
        case PRINT_BENCHY:
          if (stage == 0) {
            // Sailing on pixel waves with smokestack puffs
            int16_t bob = (int16_t)(sinf((float)now * 0.008f) * 2.0f);
            toyDrawY = fy - 4 + bob;
            for (int16_t wx = toyDrawX - 10; wx <= toyDrawX + 10; wx += 4) {
              display.drawPixel(wx, fy - 1 + ((wx + (int16_t)(now / 150UL)) % 2), SSD1306_WHITE);
            }
            display.drawCircle(toyDrawX - 1, toyDrawY - 15 - (int16_t)((now / 220UL) % 5UL), 1, SSD1306_WHITE);
          } else if (stage == 1) {
            // Captain salute!
            aWav = -1.3f;
            toyDrawY = fy - 1 - (int16_t)(fabsf(sinf((float)now * 0.01f)) * 4.0f);
          } else {
            // Wave splash hop!
            petHop = -(int16_t)(fabsf(sinf((float)now * 0.012f)) * 4.0f);
            toyDrawY = fy - 1 - (int16_t)(fabsf(sinf((float)now * 0.012f + 1.5f)) * 8.0f);
          }
          break;
        case PRINT_ROCKET:
          if (stage == 0) {
            // Countdown rumble + smoke
            int16_t vib = ((now / 60UL) % 2) ? 1 : -1;
            toyDrawX += vib;
            display.drawCircle(toyDrawX - 3, fy - 2, 2, SSD1306_WHITE);
            display.drawCircle(toyDrawX + 3, fy - 2, 2, SSD1306_WHITE);
          } else if (stage == 1) {
            // Blastoff with flame trail!
            int16_t lift = (int16_t)(((playElapsedMs % 15000UL) * 34UL) / 15000UL);
            int16_t minRY = (w >= 100) ? 20 : 16;
            toyDrawY = fy - 4 - lift;
            if (toyDrawY < minRY) toyDrawY = minRY;
            display.fillTriangle(toyDrawX - 3, toyDrawY + 1, toyDrawX + 3, toyDrawY + 1, toyDrawX, toyDrawY + 8, SSD1306_WHITE);
            pFace = 1;
          } else {
            // Swaying parachute descent (keep clear of printer in Landscape)
            float desc = 1.0f - ((float)(playElapsedMs % 15000UL) / 15000.0f);
            toyDrawX = (int16_t)clampf(toyDrawX + waveSin(now, 0.008f) * 5.0f, 8.0f, (float)maxTX);
            toyDrawY = fy - 2 - (int16_t)(desc * 24.0f);
            display.drawLine(toyDrawX - 5, toyDrawY - 16, toyDrawX + 5, toyDrawY - 16, SSD1306_WHITE);
            display.drawLine(toyDrawX - 5, toyDrawY - 16, toyDrawX, toyDrawY - 12, SSD1306_WHITE);
            display.drawLine(toyDrawX + 5, toyDrawY - 16, toyDrawX, toyDrawY - 12, SSD1306_WHITE);
          }
          break;
        case PRINT_DUCK:
          if (stage == 0) {
            // Chase waddling duck
            toyDrawX = (int16_t)clampf(cx + 20 + waveSin(now, 0.005f) * 6.0f, 12, maxTX);
            toyDrawY = fy - 1 - (int16_t)(fabsf(waveSin(now, 0.014f)) * 3.0f);
          } else if (stage == 1) {
            // Splash droplets
            display.drawPixel(toyDrawX - 7, fy - 4 - (int16_t)((now / 110UL) % 5UL), SSD1306_WHITE);
            display.drawPixel(toyDrawX + 7, fy - 4 - (int16_t)((now / 130UL) % 5UL), SSD1306_WHITE);
            toyDrawY = fy - 1 - (int16_t)(fabsf(waveSin(now, 0.01f)) * 5.0f);
          } else {
            // Rides proudly on pet's head!
            toyDrawX = cx;
            toyDrawY = headY;
          }
          break;
        case PRINT_CUBE:
          if (stage == 0) {
            // Juggling cubes (clamped clear of edges & printer!)
            float a = (float)fmod((double)now * 0.009, 6.283185307179586);
            int16_t cMaxX = (w >= 100) ? 70 : (w - 6);
            toyDrawX = (int16_t)clampf(cx + cosf(a) * 16.0f, 6.0f, (float)cMaxX);
            toyDrawY = fy - 24 - (int16_t)(fabsf(sinf(a)) * 12.0f);
            int16_t c2x = (int16_t)clampf(cx - cosf(a) * 16.0f, 6.0f, (float)cMaxX);
            display.fillRect(c2x - 2, fy - 24 - (int16_t)(fabsf(cosf(a)) * 10.0f), 5, 5, SSD1306_WHITE);
          } else if (stage == 1) {
            // Balancing cube tower!
            display.drawRect(toyDrawX - 4, fy - 20, 8, 8, SSD1306_WHITE);
            display.drawRect(toyDrawX - 3, fy - 27, 6, 6, SSD1306_WHITE);
          } else {
            // Tumbling laugh!
            petHop = -(int16_t)(fabsf(waveSin(now, 0.012f)) * 5.0f);
            toyDrawY = fy - 1 - (int16_t)(fabsf(waveSin(now, 0.018f)) * 6.0f);
          }
          break;
        case PRINT_CROWN:
          toyDrawX = cx;
          if (stage == 0) {
            toyDrawY = headY;
            if (((now / 200UL) % 2) == 0) display.drawPixel(cx - 10, toyDrawY - 6, SSD1306_WHITE);
          } else if (stage == 1) {
            petHop = 2;
            toyDrawY = headY + 2;
            drawFloatingHeart(cx + 18, fy - 34);
          } else {
            float tossMax = (w >= 100) ? 5.0f : 10.0f;
            int16_t toss = (int16_t)(fabsf(waveSin(now, 0.009f)) * tossMax);
            toyDrawY = headY - toss;
          }
          break;
        case PRINT_BOARD:
          if (stage == 0) {
            // Rides skateboard cruising!
            toyDrawX = cx;
            toyDrawY = fy - 1;
            petHop = -3;
            if (((now / 150UL) % 2) == 0) display.drawLine(cx - 18, fy - 4, cx - 10, fy - 4, SSD1306_WHITE);
          } else if (stage == 1) {
            // Ollie kickflip jump (capped in Landscape so head stays inside top band!)
            float ollieMax = (w >= 100) ? 6.0f : 12.0f;
            int16_t ollie = (int16_t)(fabsf(waveSin(now, 0.009f)) * ollieMax);
            toyDrawX = cx;
            toyDrawY = fy - 1 - ollie;
            petHop = -((w >= 100) ? 2 : 4) - ollie;
          } else {
            // Smooth landing + fist pump
            petHop = -3;
            toyDrawX = cx;
            toyDrawY = fy - 1;
            aWav = -1.5f;
          }
          break;
        case PRINT_GUITAR:
          toyDrawX = cx + 8;
          toyDrawY = fy - 12;
          if (stage == 0) {
            aWav = waveSin(now, 0.035f) * 1.4f;
            int16_t ny = fy - 34 - (int16_t)((now / 120UL) % 10UL);
            int16_t nx = (int16_t)clampf(cx + 18, 8.0f, (float)((w >= 100) ? 70 : (w - 8)));
            display.fillCircle(nx, ny + 4, 2, SSD1306_WHITE);
            display.drawFastVLine(nx + 2, ny - 2, 6, SSD1306_WHITE);
          } else if (stage == 1) {
            petHop = -(int16_t)(fabsf(waveSin(now, 0.02f)) * 6.0f);
            toyDrawY += petHop;
          } else {
            // Solo star bursts
            aWav = -1.4f;
            display.drawLine(cx - 18, fy - 34, cx - 14, fy - 34, SSD1306_WHITE);
            display.drawLine(cx - 16, fy - 36, cx - 16, fy - 32, SSD1306_WHITE);
          }
          break;
        case PRINT_MINIBOT:
          if (stage == 0) {
            // Mirror dance steps!
            toyDrawY = fy - 1 - (int16_t)(fabsf(waveSin(now, 0.015f)) * 4.0f);
          } else if (stage == 1) {
            // Playing catch (clamped clear of printer in Landscape)
            float bt = fabsf(waveSin(now, 0.008f));
            int16_t bx = (int16_t)clampf(cx + 6 + waveSin(now, 0.004f) * 12.0f, 6.0f, (float)((w >= 100) ? 70 : (w - 6)));
            int16_t by = fy - 18 - (int16_t)(bt * 12.0f);
            display.fillCircle(bx, by, 2, SSD1306_WHITE);
          } else {
            // High-five hop with heart!
            petHop = -(int16_t)(fabsf(sinf((float)now * 0.014f)) * 4.0f);
            drawFloatingHeart((cx + toyDrawX) / 2, fy - 30);
          }
          break;
        default:
          break;
      }

      drawStandingBody(cx, fy + petHop, pFace, wSin, aWav, 0.0f, now);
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
        uint32_t landElapsed = safeElapsed(now, fallLandMs);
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

    case STATE_AWAY_VISITING: {
      // Draw pet walking off or returning on right edge
      uint8_t awayFace = (activeVisitEvent == VISIT_FIGHT) ? 9 :
                         (activeVisitEvent == VISIT_PRANK ? 8 : 6);
      drawStandingBody(cx, fy, awayFace, sinf(walkPhase), sinf((float)now * 0.015f) * 1.2f, 0.0f, now);
      // Pulsing portal arrows at right edge while pet is over on friend's screen
      if (!visitReturning && elapsed >= VISIT_WALK_MS) {
        int16_t ax = w - 18 + (int16_t)((now / 160UL) % 4UL) * 2;
        int16_t ay = fy - 24;
        for (int8_t i = 0; i < 3; i++) {
          int16_t px = ax - i * 6;
          display.drawLine(px - 3, ay - 4, px, ay, SSD1306_WHITE);
          display.drawLine(px - 3, ay + 4, px, ay, SSD1306_WHITE);
        }
      }
      break;
    }

    case STATE_STATS_CARD: {
      // Full Stats, 8-Toy Trophy Icons & Active Printer Mods Card (landscape & portrait)
      display.clearDisplay();
      display.drawRect(0, 0, w, scrH(), SSD1306_WHITE);
      display.setTextSize(1);
      static const char trophyLetters[PRINT_ITEM_COUNT] = { 'B', 'R', 'D', 'C', 'W', 'S', 'G', 'M' };

      if (w >= 100) {
        display.fillRect(0, 0, w, 11, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(3, 2);
        display.print("L");
        display.print(petLevel());
        display.setCursor(30, 2);
        display.print("XP:");
        display.print(petXp);
        int16_t vx = w - 3 - (int16_t)(1 + strlen(FW_VERSION)) * 6;
        display.setCursor(vx, 2);
        display.print("v");
        display.print(FW_VERSION);

        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 13);
        display.print("PRNT:");
        display.print(totalPrints);
        display.setCursor(58, 13);
        display.print("SKIN:");
        display.print(unlockedSkinCount());
        display.print("/5");
        display.setCursor(105, 13);
        char sk3[4];
        snprintf(sk3, sizeof(sk3), "%.3s", bodyShortName(activeBody));
        display.print(sk3);

        display.setCursor(3, 23);
        display.print("MOOD:");
        display.print(moodName());
        display.drawRect(68, 23, 56, 6, SSD1306_WHITE);
        int16_t fillW = (int16_t)((54UL * grudgeLevel) / 100UL);
        if (fillW > 0) display.fillRect(69, 24, fillW, 4, SSD1306_WHITE);

        display.drawLine(2, 32, w - 3, 32, SSD1306_WHITE);
        for (uint8_t i = 0; i < PRINT_ITEM_COUNT; i++) {
          int16_t bx = 4 + (int16_t)i * 15;
          if (collectedPrintsMask & (1U << i)) {
            display.fillRoundRect(bx, 35, 13, 10, 2, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(bx + 4, 36);
            display.print(trophyLetters[i]);
          } else {
            display.drawRoundRect(bx, 35, 13, 10, 2, SSD1306_WHITE);
            display.drawPixel(bx + 6, 40, SSD1306_WHITE);
          }
        }

        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 49);
        display.print("MODS:");
        uint8_t mc = 0;
        for (uint8_t m = 0; m < PRINTER_MOD_COUNT; m++) {
          if (printerModsMask & (1U << m)) {
            display.print(" ");
            display.print(printerModTag3(m));
            mc++;
          }
        }
        if (mc == 0) {
          display.print(" NONE (0/3)");
        }
      } else {
        // Portrait 64x128 layout (full 8-toy trophy icons + active printer mods)
        display.fillRect(0, 0, w, 12, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        drawCenteredTextLine("STATS", 2, SSD1306_BLACK);

        display.setTextColor(SSD1306_WHITE);
        char lineBuf[16];
        snprintf(lineBuf, sizeof(lineBuf), "L%u v%.5s", (unsigned)petLevel(), FW_VERSION);
        display.setCursor(3, 14);
        display.print(lineBuf);
        display.setCursor(3, 23);
        display.print("XP:");
        display.print(petXp);
        display.setCursor(3, 32);
        display.print("PRNT:");
        display.print(totalPrints);
        snprintf(lineBuf, sizeof(lineBuf), "S%u/5 %.5s", (unsigned)unlockedSkinCount(), bodyShortName(activeBody));
        display.setCursor(3, 41);
        display.print(lineBuf);
        display.setCursor(3, 50);
        display.print(moodName());
        display.drawRect(3, 59, 58, 6, SSD1306_WHITE);
        int16_t fillW = (int16_t)((56UL * grudgeLevel) / 100UL);
        if (fillW > 0) display.fillRect(4, 60, fillW, 4, SSD1306_WHITE);

        display.setCursor(3, 68);
        display.print("TOYS:");
        display.print(collectedPrintCount());
        display.print("/8");
        for (uint8_t i = 0; i < PRINT_ITEM_COUNT; i++) {
          int16_t bx = 3 + (int16_t)(i % 4) * 15;
          int16_t by = (i < 4) ? 77 : 89;
          if (collectedPrintsMask & (1U << i)) {
            display.fillRoundRect(bx, by, 13, 10, 2, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(bx + 4, by + 1);
            display.print(trophyLetters[i]);
          } else {
            display.drawRoundRect(bx, by, 13, 10, 2, SSD1306_WHITE);
            display.drawPixel(bx + 6, by + 5, SSD1306_WHITE);
          }
        }

        display.setTextColor(SSD1306_WHITE);
        display.setCursor(3, 102);
        display.print("MODS:");
        display.print(printerModCount());
        display.print("/3");
        uint8_t slot = 0;
        for (uint8_t m = 0; m < PRINTER_MOD_COUNT && slot < MAX_PRINTER_MODS; m++) {
          if (printerModsMask & (1U << m)) {
            display.setCursor(3 + (int16_t)slot * 20, 111);
            display.print(printerModTag3(m));
            slot++;
          }
        }
        if (slot == 0) {
          display.setCursor(3, 111);
          display.print("NONE");
        }
      }
      // Subtle 2px remaining-time bar along bottom inside frame
      {
        float rem = 1.0f - clampf((float)elapsed / (float)STATS_CARD_DURATION_MS, 0.0f, 1.0f);
        int16_t rw = (int16_t)(((float)(w - 4)) * rem);
        if (rw > 0) display.fillRect(2, scrH() - 3, rw, 2, SSD1306_WHITE);
      }
      break;
    }

    case STATE_ACTION_MENU: {
      // Full-screen Action Menu (1x Tap = Next instantly, Short Hold = Select/Toggle)
      display.clearDisplay();
      display.drawRect(0, 0, w, scrH(), SSD1306_WHITE);
      display.setTextSize(1);

      char skinLbl[20];
      char skinPort[12];
      snprintf(skinLbl, sizeof(skinLbl), "SKIN: %s", bodyShortName(activeBody));
      snprintf(skinPort, sizeof(skinPort), "SK:%.5s", bodyShortName(activeBody));
      const char* soundLbl = isMuted ? "SOUND: OFF" : "SOUND: ON";
      const char* visitLbl = peerLinkConnected() ? "SEND VISIT" : "BLE SCAN";

      const char* itemsLand[ACTION_MENU_COUNT] = {
        visitLbl,
        skinLbl,
        soundLbl,
        "SLEEP SCREEN",
        "REBOOT",
        "EXIT"
      };
      const char* itemsPort[ACTION_MENU_COUNT] = {
        peerLinkConnected() ? "VISIT" : "SCAN",
        skinPort,
        isMuted ? "SND:OFF" : "SND:ON",
        "SLEEP",
        "REBOOT",
        "EXIT"
      };

      if (w >= 100) {
        display.fillRect(0, 0, w, 12, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(3, 2);
        display.print("MENU");
        display.setCursor(44, 2);
        display.print("TAP:v HLD:OK");

        const uint8_t visRows = 4;
        uint8_t topIdx = 0;
        if (menuIndex >= visRows) {
          topIdx = menuIndex - (visRows - 1);
        }
        if (topIdx > ACTION_MENU_COUNT - visRows) {
          topIdx = ACTION_MENU_COUNT - visRows;
        }
        for (uint8_t r = 0; r < visRows; r++) {
          uint8_t idx = topIdx + r;
          int16_t ry = 14 + r * 12;
          if (idx == menuIndex) {
            display.fillRect(2, ry, w - 8, 11, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(4, ry + 2);
            display.print(">");
          } else {
            display.setTextColor(SSD1306_WHITE);
            display.setCursor(4, ry + 2);
            display.print(" ");
          }
          display.setCursor(11, ry + 2);
          display.print(itemsLand[idx]);
        }
        // Thin scrollbar thumb on right edge
        int16_t trackH = 46;
        int16_t thumbH = (trackH * visRows) / ACTION_MENU_COUNT;
        int16_t thumbY = 14 + ((trackH - thumbH) * topIdx) / (ACTION_MENU_COUNT - visRows);
        display.drawFastVLine(w - 4, 14, trackH, SSD1306_WHITE);
        display.fillRect(w - 5, thumbY, 3, thumbH, SSD1306_WHITE);
      } else {
        // Portrait 64x128: all 6 rows visible at once!
        display.fillRect(0, 0, w, 12, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
        drawCenteredTextLine("MENU", 2, SSD1306_BLACK);
        display.setTextColor(SSD1306_WHITE);
        drawCenteredTextLine("TAP:v HLD", 14, SSD1306_WHITE);
        for (uint8_t idx = 0; idx < ACTION_MENU_COUNT; idx++) {
          int16_t ry = 28 + idx * 15;
          if (idx == menuIndex) {
            display.fillRect(2, ry, w - 4, 12, SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(4, ry + 2);
            display.print(">");
          } else {
            display.setTextColor(SSD1306_WHITE);
            display.setCursor(4, ry + 2);
            display.print(" ");
          }
          display.setCursor(10, ry + 2);
          display.print(itemsPort[idx]);
        }
      }
      break;
    }
  }

  // Render visiting friend cleanly (MAXIMUM 2 characters on screen, EVER!):
  //   - If hostReacting: switch(currentState) already drew THE reacting host; draw ONLY the startled visitor!
  //   - Otherwise (calm state): switch(currentState) was skipped; draw the full 2-character visit event!
  if (visitScene) {
    uint32_t vEl = safeElapsed(now, visitorEnterMs);
    float wave   = sinf((float)now * 0.012f) * 1.1f;
    float bounce = (visitorLeaving) ? sinf((float)now * 0.03f) : 0.0f;
    int16_t vx    = (int16_t)roundf(visitorX);
    int16_t hostX = (w >= 100) ? (int16_t)(w * 0.67f) : (w - 16);
    int16_t hostFlatX = (w >= 100) ? hostX : (w / 2);
    int16_t midX  = (vx + hostX) / 2;

    if (hostReacting) {
      // Draw ONLY the visitor reacting startled/shocked while the host performs their actual reaction!
      int16_t vy = fy;
      uint8_t vFace = 1; // shocked
      int16_t vHop = 0;
      float vArms = 1.4f;
      float vTilt = (vx < cx) ? -2.0f : 2.0f;

      if (currentState == STATE_GRAVITY_FALL) {
        if (!fallLanded) {
          vy = (int16_t)roundf(fallY);
          vFace = 1;
        } else {
          uint32_t le = safeElapsed(now, fallLandMs);
          vHop = (le < 360UL) ? -(int16_t)(sinf((float)le / 360.0f * 3.14159f) * 6.0f) : 0;
          vFace = (le < 360UL) ? 1 : 0;
        }
      } else if (currentState == STATE_THROWN_DIZZY) {
        vFace = (elapsed < 1200UL) ? 4 : 1;
        vHop = (elapsed < 700UL) ? -(int16_t)(fabsf(sinf((float)elapsed * 0.018f)) * 7.0f) : 0;
        // In portrait, when host lies flat across screen (760..2680ms), lift startled visitor above host
        if (w < 100 && elapsed >= 760UL && elapsed < 2680UL) {
          vy = fy - 22;
        }
      } else if (currentState == STATE_KNOCKED_OVER) {
        vFace = 1;
        vHop = (elapsed < 600UL) ? -(int16_t)(fabsf(sinf((float)elapsed * 0.018f)) * 5.0f) : 0;
        if (w < 100 && elapsed < 1750UL) {
          vy = fy - 22;
        }
      } else if (currentState == STATE_STUMBLE) {
        vFace = 1;
        vHop = (elapsed < 450UL) ? -(int16_t)(sinf((float)elapsed / 450.0f * 3.14159f) * 5.0f) : 0;
      }

      drawStandingBodyForModel(visitorBody, vx, vy + vHop, vFace, bounce, vArms, vTilt, now);
      // Small startled callout above visitor (avoid top band!)
      if (vy + vHop - 52 > 12) {
        const char* ex = (currentState == STATE_THROWN_DIZZY) ? "WHOA!" : "!!";
        int16_t exW = (int16_t)strlen(ex) * 6;
        int16_t exX = (int16_t)clampf((float)(vx - exW / 2), 2.0f, (float)(w - exW - 2));
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(exX, vy + vHop - 52);
        display.print(ex);
      }
    } else if (visitorEvent == VISIT_FUN) {
      int16_t hHop = -(int16_t)(fabsf(sinf((float)now * 0.009f)) * 4.0f);
      int16_t vHop = -(int16_t)(fabsf(cosf((float)now * 0.009f)) * 4.0f);
      drawStandingBodyForModel(activeBody, hostX, fy + hHop, 6, 0.0f, -wave, 0.0f, now);
      drawStandingBodyForModel(visitorBody, vx, fy + vHop, 6, bounce, wave, 0.0f, now);
      if (((now / 1100UL) % 2) == 0) {
        int16_t lift = (int16_t)((now / 110UL) % 10UL);
        int16_t hx = (int16_t)clampf((float)midX, 8.0f, (float)(w - 8));
        drawFloatingHeart(hx, fy - 34 - lift);
      } else {
        int16_t tx = (int16_t)clampf((float)(midX - 8), 2.0f, (float)(w - 20));
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(tx, fy - 42);
        display.print(((now / 350UL) % 2) ? "HA!" : "LOL");
      }
    } else if (visitorEvent == VISIT_PRANK) {
      if (vEl < 3200UL) {
        // Host oblivious, visitor tiptoe-sneaking with cheeky wink!
        drawStandingBodyForModel(activeBody, hostX, fy, 0, 0.0f, 0.0f, 0.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy + 2, 8, sinf((float)now * 0.015f) * 0.4f, 0.5f, 2.0f, now);
        if (vx > 0) {
          int16_t tx = (int16_t)clampf((float)(vx - 10), 2.0f, (float)(w - 20));
          display.setTextSize(1);
          display.setTextColor(SSD1306_WHITE);
          display.setCursor(tx, fy - 42);
          display.print("...");
        }
      } else if (vEl < 4500UL) {
        // Pixel mallet bonk!
        bool down = (vEl >= 3800UL);
        drawStandingBodyForModel(activeBody, hostX, fy, down ? 1 : 0, 0.0f, 0.0f, 0.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy, 8, 0.0f, 1.4f, 2.0f, now);
        int16_t mx = down ? (hostX - 6) : (vx + 10);
        int16_t my = down ? (fy - 26) : (fy - 40);
        display.drawLine(vx + 8, fy - 20, mx, my, SSD1306_WHITE);
        display.fillRect(mx - 4, my - 4, 8, 6, SSD1306_WHITE);
        if (down) {
          int16_t tx = (int16_t)clampf((float)(hostX - 14), 2.0f, (float)(w - 32));
          display.setTextSize(1);
          display.setTextColor(SSD1306_WHITE);
          display.setCursor(tx, (w >= 100) ? (fy - 44) : (fy - 58));
          display.print("BONK!");
        }
      } else if (vEl < 9500UL) {
        // Host flat shocked, visitor hops laughing!
        int16_t hop = -(int16_t)(fabsf(sinf((float)now * 0.018f)) * 5.0f);
        int16_t vY = (w >= 100) ? (fy + hop) : (fy - 22 + hop);
        drawBodyHorizontal(hostFlatX, fy, 1, true, false, now);
        drawStandingBodyForModel(visitorBody, vx, vY, 6, 0.0f, 1.4f, 0.0f, now);
        int16_t tx = (int16_t)clampf((float)(vx - 14), 2.0f, (float)(w - 32));
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(tx, vY - 43);
        display.print(((now / 260UL) % 2) ? "HEHE!" : "HA HA");
      } else {
        // Host gets up glaring while visitor runs away laughing
        drawStandingBodyForModel(activeBody, hostX, fy, 10, 0.0f, 0.3f, 0.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy, 6, sinf((float)now * 0.04f) * 1.4f, 1.2f, -2.0f, now);
      }
    } else if (visitorEvent == VISIT_FIGHT) {
      if (vEl < 2200UL) {
        // Angry standoff!
        drawStandingBodyForModel(activeBody, hostX, fy, 9, 0.0f, 1.1f, -2.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy, 9, 0.0f, 1.1f, 2.0f, now);
        int16_t tx = (int16_t)clampf((float)(midX - 4), 2.0f, (float)(w - 14));
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(tx, fy - 40);
        display.print("!!");
      } else if (vEl < 3000UL) {
        // Charge into the center!
        int16_t chargeHost = (int16_t)(hostX - ((hostX - w * 0.5f) * (float)(vEl - 2200UL) / 800.0f));
        drawStandingBodyForModel(activeBody, chargeHost, fy, 9, sinf((float)now * 0.05f), 1.4f, -3.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy, 9, sinf((float)now * 0.05f), 1.4f, 3.0f, now);
      } else if (vEl < 9500UL) {
        // Classic swirling cartoon dust-cloud brawl!
        int16_t cxB = (w / 2) + (((now / 45UL) % 2) ? -2 : 2);
        int16_t cyB = fy - 18 + (((now / 60UL) % 2) ? -1 : 1);
        display.fillCircle(cxB, cyB, 14, SSD1306_WHITE);
        display.fillCircle(cxB - 11, cyB + 2, 10, SSD1306_WHITE);
        display.fillCircle(cxB + 11, cyB + 1, 10, SSD1306_WHITE);
        display.fillCircle(cxB - 6, cyB - 9, 8, SSD1306_WHITE);
        display.fillCircle(cxB + 7, cyB - 8, 8, SSD1306_WHITE);
        // Poking fists & feet flying out of the cloud
        int16_t angIdx = (int16_t)((now / 90UL) % 4UL);
        int16_t fx = cxB + ((angIdx % 2 == 0) ? -20 : 20);
        int16_t fyF = cyB + ((angIdx < 2) ? -6 : 6);
        display.fillCircle(fx, fyF, 3, SSD1306_WHITE);
        display.drawLine(cxB, cyB, fx, fyF, SSD1306_WHITE);
        // Impact word inside cloud!
        const char* words[3] = { "POW!", "BAM!", "ZAP!" };
        const char* word = words[(now / 380UL) % 3UL];
        display.setTextSize(1);
        display.setTextColor(SSD1306_BLACK);
        display.setCursor(cxB - 11, cyB - 3);
        display.print(word);
        // Orbiting stars above cloud
        int16_t sx1 = cxB + (int16_t)(cosf((float)now * 0.014f) * 18.0f);
        int16_t sy1 = cyB - 16 + (int16_t)(sinf((float)now * 0.014f) * 4.0f);
        display.drawPixel(sx1, sy1, SSD1306_WHITE);
        display.drawLine(sx1 - 2, sy1, sx1 + 2, sy1, SSD1306_WHITE);
        display.drawLine(sx1, sy1 - 2, sx1, sy1 + 2, SSD1306_WHITE);
      } else {
        // Both pop apart dizzy!
        drawStandingBodyForModel(activeBody, hostX, fy, 2, 0.0f, 0.4f, 2.0f, now);
        drawStandingBodyForModel(visitorBody, vx, fy, 2, 0.0f, 0.4f, -2.0f, now);
      }
    }
  }

  drawButtonFeedbackOverlay(now);
  display.display();
}

// =============================================================================
// BLE DUAL-ROLE BEACON, CONNECTION & PROTOCOL (Cross-Board ESP32 Core 4.x)
// =============================================================================
void bleEnqueuePacket(const uint8_t* data, size_t len) {
  if (len != sizeof(BlePacket)) return;
  BlePacket pkt;
  memcpy(&pkt, data, sizeof(BlePacket));
  if (pkt.magic != 0x5B || pkt.version != 1) return;

  portENTER_CRITICAL(&bleMux);
  uint8_t nextHead = (bleRxHead + 1) % BLE_RX_QUEUE_LEN;
  if (nextHead != bleRxTail) {
    bleRxQueue[bleRxHead] = pkt;
    bleRxHead = nextHead;
  }
  portEXIT_CRITICAL(&bleMux);
}

bool bleDequeuePacket(BlePacket& outPkt) {
  bool hasData = false;
  portENTER_CRITICAL(&bleMux);
  if (bleRxTail != bleRxHead) {
    outPkt = bleRxQueue[bleRxTail];
    bleRxTail = (bleRxTail + 1) % BLE_RX_QUEUE_LEN;
    hasData = true;
  }
  portEXIT_CRITICAL(&bleMux);
  return hasData;
}

void bleSendPacket(uint8_t msgType) {
  if (!bleConnected) return;
  BlePacket pkt;
  pkt.magic     = 0x5B;
  pkt.version   = 1;
  pkt.msgType   = msgType;
  pkt.bodyModel = (uint8_t)activeBody;
  float normF   = clampf(petX / (float)scrW(), 0.0f, 1.0f);
  pkt.normX     = (uint8_t)roundf(normF * 255.0f);
  pkt.faceMode  = (currentState == STATE_PINNED) ? 4 : 6;
  pkt.flags     = (isWalking ? 0x01 : 0x00) | (facingDir >= 0 ? 0x02 : 0x00) | (((uint8_t)activeVisitEvent & 0x07) << 4);
  pkt.seq       = bleTxSeq++;

  if (bleIsClientRole && bleRemoteChr) {
    bleRemoteChr.writeValue(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt), false);
  } else if (bleLocalChr) {
    bleLocalChr.notify(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
}

void handleBlePacket(const BlePacket& pkt, uint32_t now) {
  // Deduplicate repeated sequence numbers within 500ms
  if (bleHasRxSeq && pkt.seq == bleLastRxSeq && safeElapsed(now, bleLastRxSeqMs) < 500UL) {
    return;
  }
  bleHasRxSeq   = true;
  bleLastRxSeq  = pkt.seq;
  bleLastRxSeqMs = now;

  BodyModel peerModel = (pkt.bodyModel < (uint8_t)BODY_MODEL_COUNT) ? (BodyModel)pkt.bodyModel : BODY_BMO;
  switch (pkt.msgType) {
    case MSG_HELLO:
      if (bleLastHelloRxMs != 0 && safeElapsed(now, bleLastHelloRxMs) < 5000UL) break;
      bleLastHelloRxMs = (now == 0) ? 1 : now;
      Serial.print("[BLE] Peer says HELLO! Body=");
      Serial.println(bodyName(peerModel));
      if (currentState != STATE_SLEEP && currentState != STATE_PINNED) {
        playSfx(SFX_FRIEND_FOUND, sizeof(SFX_FRIEND_FOUND) / sizeof(ToneStep), false, now);
      }
      if (!bleIsClientRole) {
        // Server replies with its own hello and waits for Client's first turn
        bleSendPacket(MSG_BUDDY_PING);
        myTurnToVisit   = false;
        nextAutoVisitMs = 0;
      }
      break;

    case MSG_BUDDY_PING:
      Serial.print("[BLE] Peer acknowledged link! Body=");
      Serial.println(bodyName(peerModel));
      break;

    case MSG_VISIT_DEPART:
      if (bleLastVisitRxMs != 0 && safeElapsed(now, bleLastVisitRxMs) < 3000UL) break;
      bleLastVisitRxMs = (now == 0) ? 1 : now;
      if (currentState != STATE_AWAY_VISITING) {
        wakeFromSleep(now, "incoming buddy visit");
        uint8_t ev = (pkt.flags >> 4) & 0x07;
        visitorEvent    = (ev < (uint8_t)VISIT_EVENT_COUNT) ? (VisitEvent)ev : VISIT_FUN;
        visitorSfxStage = 0;
        visitorActive   = true;
        visitorLeaving  = false;
        visitorBody     = peerModel;
        visitorEnterMs  = now;
        visitorX        = -24.0f;
        if (isVisitSceneActive() && !isReactionState(currentState)) {
          playSfx(SFX_FRIEND_FOUND, sizeof(SFX_FRIEND_FOUND) / sizeof(ToneStep), false, now);
        }
        Serial.print("[BLE] Friend visiting! Event=");
        Serial.print(visitEventName(visitorEvent));
        Serial.print(" Body=");
        Serial.println(bodyName(peerModel));
      }
      break;

    case MSG_VISIT_RETURN:
      if (bleLastReturnRxMs != 0 && safeElapsed(now, bleLastReturnRxMs) < 1000UL) break;
      bleLastReturnRxMs = (now == 0) ? 1 : now;
      if (visitorActive && !visitorLeaving) {
        visitorLeaving      = true;
        visitorLeaveStartMs = now;
        if (isVisitSceneActive() && !isReactionState(currentState)) {
          playSfx(SFX_VISIT_BYE, sizeof(SFX_VISIT_BYE) / sizeof(ToneStep), false, now);
        }
        Serial.println("[BLE] Friend heading back to their screen.");
      }
      break;

    case MSG_VISIT_REQUEST:
      if (bleLastVisitRxMs != 0 && safeElapsed(now, bleLastVisitRxMs) < 3000UL) break;
      bleLastVisitRxMs = (now == 0) ? 1 : now;
      if (peerLinkConnected() && !visitorActive &&
          (currentState == STATE_IDLE || currentState == STATE_PRINTING ||
           currentState == STATE_PLAY_TOY || currentState == STATE_IDLE_ACTIVITY)) {
        startVisitWithEvent(pickRandomVisitEvent(), "invited by friend", now);
      }
      break;
  }
}

void initBLE() {
  BTStatus st = BLE.begin("PrintBuddy");
  if (!st) {
    Serial.print("[BLE] Init failed: ");
    Serial.println(st.toString());
    bleReady = false;
    return;
  }
  BLE.setPower(9);
  Serial.print("[BLE] TX Power: ");
  Serial.print(BLE.getPower());
  Serial.println(" dBm");

  bleLocalMacStr = BLE.getAddress().toString();
  bleLocalMacStr.toLowerCase();
  String suffix = (bleLocalMacStr.length() >= 5)
                  ? bleLocalMacStr.substring(bleLocalMacStr.length() - 5)
                  : String("0000");
  suffix.replace(":", "");
  suffix.toUpperCase();
  bleLocalName = "PrintBuddy-" + suffix;

  // Dual-role GATT Server
  bleServer = BLE.createServer();
  bleServer.onConnect([](BLEServer &, const BLEConnInfo &) {
    bleServerConnFlag = true;
  });
  bleServer.onDisconnect([](BLEServer &, const BLEConnInfo &, uint8_t reason) {
    bleDiscReason      = reason;
    bleServerDiscFlag  = true;
    bleNeedsRestartAdv = true;
  });

  bleService = bleServer.createService(PB_BLE_SVC_UUID);
  bleLocalChr = bleService.createCharacteristic(
    PB_BLE_CHR_UUID,
    BLEProperty::Read | BLEProperty::Write | BLEProperty::WriteNR | BLEProperty::Notify,
    BLEPermission::ReadWriteOpen
  );
  bleLocalChr.onWrite([](BLECharacteristic &chr, const BLEConnInfo &) {
    size_t len = 0;
    const uint8_t* data = chr.getValue(&len);
    if (data && len == sizeof(BlePacket)) {
      bleEnqueuePacket(data, len);
    }
  });
  BTStatus srvSt = bleServer.start();
  Serial.print("[BLE] Server start: ");
  Serial.print(srvSt ? "OK" : srvSt.toString());
  Serial.print(" | SVC=");
  Serial.println(PB_BLE_SVC_UUID.toString());

  BLEAdvertising adv = BLE.getAdvertising();
  adv.addServiceUUID(PB_BLE_SVC_UUID);
  adv.setScanResponse(true);
  BTStatus advSt = adv.start();
  Serial.print("[BLE] Advertising start: ");
  Serial.println(advSt ? "OK" : advSt.toString());

  // Dual-role Client callback setup
  bleClient = BLE.createClient();
  bleClient.onDisconnect([](BLEClient &, const BLEConnInfo &, uint8_t reason) {
    bleDiscReason     = reason;
    bleClientDiscFlag = true;
  });

  // Async non-blocking active scanner with deterministic lower-MAC tie-breaker
  BLEScan scan = BLE.getScan();
  scan.setActiveScan(true);
  scan.setFilterDuplicates(false);
  scan.setInterval(80);
  scan.setWindow(60);
  scan.onResult([](const BLEAdvertisedDevice &dev) {
    bleScanSeenCount++;
    if (bleConnected || bleShouldConnect) return;
    // Require exact PrintBuddy service UUID (no name-only spoofing)
    if (!dev.isAdvertisingService(PB_BLE_SVC_UUID)) return;
    int8_t rssi = (int8_t)dev.getRSSI();
    if (rssi < BLE_MIN_RSSI) return;
    BTAddress peerAddr = dev.getAddress();
    const uint8_t* pb = peerAddr.data();
    char macBuf[18];
    snprintf(macBuf, sizeof(macBuf), "%02x:%02x:%02x:%02x:%02x:%02x",
             pb[5], pb[4], pb[3], pb[2], pb[1], pb[0]);
    if (bleLocalMacStr == macBuf) return;
    // Copy only raw 6-byte address + type inside critical section (no C++ object copy!)
    portENTER_CRITICAL(&bleMux);
    memcpy(bleScanSawBytes, pb, 6);
    bleScanSawType = (uint8_t)peerAddr.type();
    bleScanSawRssi = rssi;
    bleScanSawFlag = true;
    // Deterministic role: lower MAC initiates as Client; higher MAC stays Server
    if (strcmp(bleLocalMacStr.c_str(), macBuf) < 0) {
      memcpy(bleTargetAddrBytes, pb, 6);
      bleTargetAddrType = (uint8_t)peerAddr.type();
      bleShouldConnect  = true;
    }
    portEXIT_CRITICAL(&bleMux);
  });
  scan.onComplete([](const BLEScan::Results &) {
    bleScanDoneCount = bleScanSeenCount;
    bleScanDoneFlag  = true;
  });

  bleReady      = true;
  bleLastScanMs = millis() - (BLE_SCAN_INTERVAL_MS - 1500UL);
  Serial.print("[BLE] Advertising as ");
  Serial.print(bleLocalName);
  Serial.print(" (MAC ");
  Serial.print(bleLocalMacStr);
  Serial.println(")");
}

void updateBLE(uint32_t now) {
  if (!bleReady) return;

  // Log scan events on main loop thread (never inside BLE callbacks)
  if (bleScanSawFlag) {
    uint8_t sb[6];
    int8_t sr;
    portENTER_CRITICAL(&bleMux);
    bleScanSawFlag = false;
    memcpy(sb, bleScanSawBytes, 6);
    sr = bleScanSawRssi;
    portEXIT_CRITICAL(&bleMux);
    char mb[18];
    snprintf(mb, sizeof(mb), "%02x:%02x:%02x:%02x:%02x:%02x", sb[5], sb[4], sb[3], sb[2], sb[1], sb[0]);
    Serial.print("[BLE] Saw PrintBuddy (UUID match): mac=");
    Serial.print(mb);
    Serial.print(" rssi=");
    Serial.println(sr);
  }
  if (bleScanDoneFlag) {
    bleScanDoneFlag = false;
    if (!bleConnected && !bleShouldConnect) {
      Serial.print("[BLE] Scan complete: ");
      Serial.print(bleScanDoneCount);
      Serial.println(" adv packets seen");
    }
  }

  // Handle server connect event on main thread
  if (bleServerConnFlag) {
    bleServerConnFlag  = false;
    bleServerConnected = true;
    bleIsClientRole    = false;
    Serial.println("[BLE] Friend connected (I am Host/Server)");
    if (currentState != STATE_SLEEP && currentState != STATE_PINNED) {
      playSfx(SFX_FRIEND_FOUND, sizeof(SFX_FRIEND_FOUND) / sizeof(ToneStep), false, now);
    }
  }

  // Handle server disconnect event on main thread
  if (bleServerDiscFlag) {
    bleServerDiscFlag  = false;
    bleServerConnected = false;
    bleNeedsRestartAdv = true;
    Serial.print("[BLE] Friend disconnected (Server role, reason=0x");
    if (bleDiscReason < 0x10) Serial.print('0');
    Serial.print(bleDiscReason, HEX);
    Serial.println(")");
  }

  // Handle client disconnect event on main thread
  if (bleClientDiscFlag) {
    bleClientDiscFlag  = false;
    bleClientConnected = false;
    bleNeedsRestartAdv = true;
    Serial.print("[BLE] Friend disconnected (Client role, reason=0x");
    if (bleDiscReason < 0x10) Serial.print('0');
    Serial.print(bleDiscReason, HEX);
    Serial.println(")");
  }

  // Restart advertising after disconnect
  if (bleNeedsRestartAdv && !bleServerConnected && !bleClientConnected) {
    bleNeedsRestartAdv = false;
    BLE.getAdvertising().start();
    bleLastScanMs = now;
  }

  // Update unified link state
  bool nowConnected = (bleServerConnected || bleClientConnected);
  if (!nowConnected && bleConnected) {
    myTurnToVisit   = false;
    nextAutoVisitMs = 0;
  }
  bleConnected = nowConnected;

  // Connect as Client if scanner found a higher-MAC PrintBuddy
  if (bleShouldConnect && !bleConnected) {
    if (bleLastConnectTryMs == 0 || safeElapsed(now, bleLastConnectTryMs) >= 2500UL) {
      uint8_t tb[6];
      uint8_t tt;
      portENTER_CRITICAL(&bleMux);
      bleShouldConnect = false;
      memcpy(tb, bleTargetAddrBytes, 6);
      tt = bleTargetAddrType;
      portEXIT_CRITICAL(&bleMux);
      BTAddress targetAddr(tb, (BTAddress::Type)tt);

      bleLastConnectTryMs = (now == 0) ? 1 : now;
      if (BLE.getScan().isScanning()) {
        BLE.getScan().stop();
        delay(20);
      }
      Serial.print("[BLE] Connecting to peer ");
      Serial.println(targetAddr.toString());
      BTStatus cSt = bleClient.connect(targetAddr, 5000);
      if (cSt) {
        BLERemoteService rSvc = bleClient.getService(PB_BLE_SVC_UUID);
        if (rSvc) {
          bleRemoteChr = rSvc.getCharacteristic(PB_BLE_CHR_UUID);
          if (bleRemoteChr) {
            BTStatus subSt = bleRemoteChr.subscribe(BLESubscription::Notify,
              [](BLERemoteCharacteristic &, const uint8_t *data, size_t len, BLESubscription) {
                if (data && len == sizeof(BlePacket)) {
                  bleEnqueuePacket(data, len);
                }
              });
            Serial.print("[BLE] Subscribe status: ");
            Serial.println(subSt ? "OK" : subSt.toString());
            if (subSt) {
              bleClientConnected = true;
              bleConnected       = true;
              bleIsClientRole    = true;
              myTurnToVisit      = true;
              nextAutoVisitMs    = now + VISIT_FIRST_DELAY_MS;
              if (nextAutoVisitMs == 0) nextAutoVisitMs = 1;
              BLE.getAdvertising().stop();
              Serial.println("[BLE] Connected to friend (I am Client, visiting first!)");
              bleSendPacket(MSG_HELLO);
            } else {
              bleClient.disconnect();
              bleNeedsRestartAdv = true;
            }
          } else {
            Serial.println("[BLE] Characteristic not found on peer.");
            bleClient.disconnect();
            bleNeedsRestartAdv = true;
          }
        } else {
          Serial.println("[BLE] Service UUID not found on peer.");
          bleClient.disconnect();
          bleNeedsRestartAdv = true;
        }
      } else {
        Serial.print("[BLE] Connect failed: ");
        Serial.println(cSt.toString());
        bleNeedsRestartAdv = true;
      }
    }
  }

  // Periodic non-blocking beacon scan while unconnected
  if (!bleConnected && !bleShouldConnect && !BLE.getScan().isScanning() &&
      safeElapsed(now, bleLastScanMs) >= BLE_SCAN_INTERVAL_MS) {
    bleLastScanMs = now;
    bleScanSeenCount = 0;
    BTStatus sSt = BLE.getScan().start(BLE_SCAN_DURATION_MS, false);
    if (!sSt) {
      Serial.print("[BLE] Scan start failed: ");
      Serial.println(sSt.toString());
    }
  }

  // Drain received packets safely on main loop thread
  BlePacket rx;
  while (bleDequeuePacket(rx)) {
    handleBlePacket(rx, now);
  }
}

// =============================================================================
// BLE PEER TRANSPORT WRAPPERS
// =============================================================================
bool peerLinkConnected() {
  return bleConnected;
}

void peerSendPacket(uint8_t msgType) {
  if (bleConnected) {
    bleSendPacket(msgType);
  }
}

// =============================================================================
// SETUP & LOOP
// =============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  uint32_t serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart) < 2500UL) {
    delay(10);
  }
  Serial.println();
  Serial.print("=== PrintBuddy V2 [");
  Serial.print(BOARD_LABEL);
  Serial.println("] Booting ===");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);

  // Real I2C bus scan (auto-probes right-edge candidate pairs on ESP32-S3)
  uint8_t i2cFoundCount = 0;
  uint8_t detectedOledAddr = 0;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  // Sample raw idle levels BEFORE any Wire.begin() call
  pinMode(4, INPUT); pinMode(5, INPUT); pinMode(6, INPUT); pinMode(7, INPUT);
  delay(5);
  int idle4 = digitalRead(4), idle5 = digitalRead(5), idle6 = digitalRead(6), idle7 = digitalRead(7);
  String rawIdle = String("[I2C] Raw idle (no pullup): GPIO4=") + idle4 +
                   " GPIO5=" + idle5 + " GPIO6=" + idle6 + " GPIO7=" + idle7;
  Serial.println(rawIdle);
  i2cDiagSummary = rawIdle + "\n";

  // Safe open-drain crosstalk / short test between GPIO 5 and GPIO 6
  pinMode(5, OUTPUT_OPEN_DRAIN); digitalWrite(5, LOW); delayMicroseconds(200);
  int p5_5 = digitalRead(5), p5_6 = digitalRead(6);
  pinMode(5, INPUT); delayMicroseconds(200);

  pinMode(6, OUTPUT_OPEN_DRAIN); digitalWrite(6, LOW); delayMicroseconds(200);
  int p6_5 = digitalRead(5), p6_6 = digitalRead(6);
  pinMode(6, INPUT); delayMicroseconds(200);

  String pinTest = String("[I2C] PinTest pull5Low=(5=") + p5_5 + ",6=" + p5_6 +
                   ") pull6Low=(5=" + p6_5 + ",6=" + p6_6 + ")";
  Serial.println(pinTest);
  i2cDiagSummary += pinTest + "\n";

  // Minimal ~50 kHz bit-bang I2C ACK probe if GPIO 5 & 6 toggle independently
  if (p5_5 == 0 && p5_6 == 1 && p6_5 == 1 && p6_6 == 0) {
    auto bbProbe = [](uint8_t sda, uint8_t scl, uint8_t addr) -> int {
      auto hi = [](uint8_t p) { pinMode(p, INPUT); };
      auto lo = [](uint8_t p) { pinMode(p, OUTPUT_OPEN_DRAIN); digitalWrite(p, LOW); };
      hi(sda); hi(scl); delayMicroseconds(10);
      lo(sda); delayMicroseconds(10);
      lo(scl); delayMicroseconds(10);
      uint8_t b = (uint8_t)(addr << 1);
      for (int i = 7; i >= 0; i--) {
        if (b & (1 << i)) hi(sda); else lo(sda);
        delayMicroseconds(10);
        hi(scl); delayMicroseconds(10);
        lo(scl); delayMicroseconds(10);
      }
      hi(sda); delayMicroseconds(10);
      hi(scl); delayMicroseconds(10);
      int nack = digitalRead(sda);
      lo(scl); delayMicroseconds(10);
      lo(sda); delayMicroseconds(10);
      hi(scl); delayMicroseconds(10);
      hi(sda); delayMicroseconds(10);
      return nack; // 0 = ACK, 1 = NACK
    };
    int a65_3C = bbProbe(6, 5, 0x3C), a65_3D = bbProbe(6, 5, 0x3D), a65_68 = bbProbe(6, 5, 0x68);
    int a56_3C = bbProbe(5, 6, 0x3C), a56_3D = bbProbe(5, 6, 0x3D), a56_68 = bbProbe(5, 6, 0x68);
    String bbLine = String("[I2C] BitBang (6,5): 3C=") + a65_3C + " 3D=" + a65_3D + " 68=" + a65_68 +
                    " | (5,6): 3C=" + a56_3C + " 3D=" + a56_3D + " 68=" + a56_68;
    Serial.println(bbLine);
    i2cDiagSummary += bbLine + "\n";
  }

  const uint8_t s3Pairs[4][2] = { {6, 5}, {5, 6}, {5, 4}, {4, 5} };
  uint8_t activeSda = I2C_SDA_PIN;
  uint8_t activeScl = I2C_SCL_PIN;
  bool foundAnyPair = false;
  for (uint8_t pIdx = 0; pIdx < 4; pIdx++) {
    uint8_t sda = s3Pairs[pIdx][0];
    uint8_t scl = s3Pairs[pIdx][1];

    Wire.begin(sda, scl);
    Wire.setClock(I2C_CLOCK_HZ);
    delay(50);

    uint8_t foundHere = 0;
    uint8_t oledHere = 0;
    String foundList = "";
    for (uint8_t addr = 0x01; addr <= 0x7E; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        foundHere++;
        char hx[8];
        snprintf(hx, sizeof(hx), "0x%02X", addr);
        Serial.print("[I2C] Found ");
        Serial.println(hx);
        foundList += String(hx) + " ";
        if (addr == OLED_I2C_ADDR) {
          oledHere = addr;
        } else if ((addr == 0x3C || addr == 0x3D) && oledHere == 0) {
          oledHere = addr;
        }
      }
      delay(1);
    }
    Wire.beginTransmission(0x3C); uint8_t e3c = Wire.endTransmission();
    Wire.beginTransmission(0x3D); uint8_t e3d = Wire.endTransmission();
    Wire.beginTransmission(MPU_I2C_ADDR); uint8_t e68 = Wire.endTransmission();

    String pairLine = String("[I2C] Pair (SDA=") + sda + ", SCL=" + scl + ") found=" + foundHere +
                      " err3C=" + e3c + " err3D=" + e3d + " err68=" + e68 +
                      (foundList.length() ? (String(" [") + foundList + "]") : String(""));
    Serial.println(pairLine);
    i2cDiagSummary += pairLine + "\n";

    if (foundHere > 0) {
      i2cFoundCount = foundHere;
      detectedOledAddr = oledHere;
      activeSda = sda;
      activeScl = scl;
      foundAnyPair = true;
      break;
    }
    Wire.end();
  }
  if (!foundAnyPair) {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    delay(50);
  } else {
    String lockLine = String("[I2C] Locked on SDA=") + activeSda + " SCL=" + activeScl;
    Serial.println(lockLine);
    i2cDiagSummary += lockLine + "\n";
  }
#else
  // Check idle external pull-up levels before enabling Wire
  pinMode(I2C_SDA_PIN, INPUT);
  pinMode(I2C_SCL_PIN, INPUT);
  delay(5);
  Serial.print("[I2C] Idle lines (no internal pullup): SDA=");
  Serial.print(digitalRead(I2C_SDA_PIN));
  Serial.print(" SCL=");
  Serial.println(digitalRead(I2C_SCL_PIN));

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  delay(80);

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      i2cFoundCount++;
      Serial.print("[I2C] Found 0x");
      if (addr < 0x10) Serial.print('0');
      Serial.println(addr, HEX);
      if (addr == OLED_I2C_ADDR) {
        detectedOledAddr = addr;
      } else if ((addr == 0x3C || addr == 0x3D) && detectedOledAddr == 0) {
        detectedOledAddr = addr;
      }
    }
    delay(1);
  }
#endif
  Serial.print("[I2C] Total devices found: ");
  Serial.println(i2cFoundCount);

  Wire.beginTransmission(0x3C);
  uint8_t err3C = Wire.endTransmission();
  Wire.beginTransmission(0x3D);
  uint8_t err3D = Wire.endTransmission();
  Wire.beginTransmission(MPU_I2C_ADDR);
  uint8_t err68 = Wire.endTransmission();
  Serial.print("[I2C] Probe err: 0x3C=");
  Serial.print(err3C);
  Serial.print(" 0x3D=");
  Serial.print(err3D);
  Serial.print(" 0x68=");
  Serial.println(err68);

  if (detectedOledAddr != 0) {
#if OLED_DRIVER_SH1106
    oledReady = display.begin(detectedOledAddr, true);
    if (oledReady) {
      display.setContrast(255);
    }
#else
    oledReady = display.begin(SSD1306_SWITCHCAPVCC, detectedOledAddr);
#endif
  } else {
    oledReady = false;
  }

  if (oledReady) {
    display.setRotation(screenRot);
    display.clearDisplay();
    display.display();
    Serial.print("OLED OK (");
#if OLED_DRIVER_SH1106
    Serial.print("SH1106");
#else
    Serial.print("SSD1306");
#endif
    Serial.print(" @ 0x");
    if (detectedOledAddr < 0x10) Serial.print('0');
    Serial.print(detectedOledAddr, HEX);
    Serial.println(")");

    // Hold button for 3s at boot to factory-reset NVS save data
    if (digitalRead(BUTTON_PIN) == LOW) {
      uint32_t holdStart = millis();
      bool doReset = false;
      while (digitalRead(BUTTON_PIN) == LOW) {
        uint32_t held = millis() - holdStart;
        float p = clampf((float)held / (float)BOOT_RESET_HOLD_MS, 0.0f, 1.0f);
        display.clearDisplay();
        drawCenteredTextLine("HOLD TO RESET", 18, SSD1306_WHITE);
        display.drawRect(14, 34, 100, 8, SSD1306_WHITE);
        display.fillRect(15, 35, (int16_t)(98.0f * p), 6, SSD1306_WHITE);
        display.display();
        if (held >= BOOT_RESET_HOLD_MS) {
          doReset = true;
          break;
        }
        delay(20);
      }
      if (doReset) {
        if (prefs.begin("printbuddy", false)) {
          prefs.clear();
          prefs.end();
        }
        display.clearDisplay();
        drawCenteredTextLine("SAVE WIPED!", 26, SSD1306_WHITE);
        display.display();
        Serial.println("[NVS] Factory reset complete!");
        tone(BUZZER_PIN, 784, 120);
        delay(800);
      }
    }
  } else if (detectedOledAddr == 0) {
    Serial.println("OLED NOT FOUND on I2C (no ACK at 0x3C or 0x3D)");
  } else {
    Serial.print("OLED FAIL (init failed at 0x");
    if (detectedOledAddr < 0x10) Serial.print('0');
    Serial.print(detectedOledAddr, HEX);
    Serial.println(")");
  }

  mpuReady = initMPU6050();
  if (mpuReady) {
    calibrateImuBaseline();
  }

  randomSeed(esp_random());
  loadProgress();

  uint32_t now       = millis();
  stateEnterMs       = now;
  lastActivityMs     = now;
  lastProgressMs     = now;
  lastGrudgeDecayMs  = now;
  // First boot shows fun idle activities right away, then 24/7 pacing (5-10m between prints)
  nextIdleActMs      = now + (uint32_t)random(12000UL, 22000UL);
  nextPrintAllowedMs = now + (uint32_t)random(45000UL, 90000UL);
  scheduleNextBlink(now);
  scheduleNextLook(now);
  scheduleNextRoam(now);
  scheduleNextGrudgeFlip(now);

  playSfx(SFX_BOOT, sizeof(SFX_BOOT) / sizeof(ToneStep), false, now);
  initBLE();
  i2cDiagSummary += String("[I2C] oledReady=") + (oledReady ? "1" : "0") + " mpuReady=" + (mpuReady ? "1" : "0");
  // Discard any boot-time button edges and sync 500 Hz debouncer cleanly
  bool pressedNow = (digitalRead(BUTTON_PIN) == LOW);
  portENTER_CRITICAL(&btnMux);
  btnQueueHead        = 0;
  btnQueueTail        = 0;
  btnDebouncedPressed = pressedNow;
  btnPressTicks       = 0;
  btnReleaseTicks     = 0;
  portEXIT_CRITICAL(&btnMux);
  btnStablePressed = pressedNow;
  btnTapCount      = 0;
  btnHoldFired     = pressedNow;

  esp_timer_create_args_t btnTimerArgs = {};
  btnTimerArgs.callback = &onButtonSampleTimer;
  btnTimerArgs.name     = "btn_poll";
  if (esp_timer_create(&btnTimerArgs, &btnSampleTimer) == ESP_OK) {
    esp_timer_start_periodic(btnSampleTimer, BTN_SAMPLE_INTERVAL_US);
  }

  bootDoneMs = millis();
  Serial.print("Desk Pet V2 Ready! (BLE-Only) FW=v");
  Serial.print(FW_VERSION);
  Serial.print(" Body=");
  Serial.println(bodyName(activeBody));
}

void loop() {
  uint32_t now = millis();

  if (!i2cDiagRepeated && safeElapsed(now, bootDoneMs) >= 3000UL) {
    i2cDiagRepeated = true;
    Serial.println("=== [I2C DIAG RECAP] ===");
    Serial.println(i2cDiagSummary);
    Serial.println("========================");
  }

  updateBLE(now);

  // Quick Serial commands: 's' = force BLE scan, 'v' = send visit / recall
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == 's' || ch == 'S') {
      Serial.println("[BLE] Serial 's': forcing immediate scan");
      bleLastScanMs = now - BLE_SCAN_INTERVAL_MS;
    } else if (ch == 'v' || ch == 'V') {
      if (peerLinkConnected()) {
        if (currentState == STATE_AWAY_VISITING) {
          recallVisitEarly(now);
        } else if (!visitorActive && currentState != STATE_PINNED) {
          startVisitWithEvent(pickRandomVisitEvent(), "serial 'v' random visit", now);
        }
      } else {
        Serial.println("[BLE] Serial 'v': no peer connected yet; forcing BLE scan");
        bleLastScanMs = now - BLE_SCAN_INTERVAL_MS;
      }
    }
  }

  // Refresh now right before updateButton so timer edge.ms is never ahead of now!
  now = millis();
  for (uint8_t btnIter = 0; btnIter < BTN_QUEUE_SIZE; btnIter++) {
    ButtonEvent btnEv = updateButton(now);
    if (btnEv != BTN_NONE) {
      handleButtonEvent(btnEv, now);
      now = millis();
    }
    if (!buttonQueueHasPending()) break;
  }

  MotionEvent motEv = updateIMU(now);
  handleMotionEvent(motEv, now);

  // Refresh now so timestamps written by button/IMU callbacks are never ahead of now!
  now = millis();
  updateStateMachine(now);

  if (safeElapsed(now, lastFrameMs) >= FRAME_INTERVAL_MS) {
    lastFrameMs = now;
    now = millis();
    renderFrame(now);
  }

  updateSfx(now);
}
