#include <Arduino.h>
#include <Wire.h>
#include <time.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "opening_video.h"

namespace Config {
constexpr int W = 128;
constexpr int H = 64;
constexpr uint8_t OLED_ADDR = 0x3C;

// Layar OLED I2C
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;

// 5 Tombol (INPUT_PULLUP: aktif LOW)
constexpr int PIN_DOWN   = 4; // Bawah
constexpr int PIN_RIGHT  = 3; // Kanan
constexpr int PIN_CENTER = 2; // Tengah / OK
constexpr int PIN_LEFT   = 1; // Kiri
constexpr int PIN_UP     = 0; // Atas (jangan ditahan saat boot)

// DFPlayer Mini UART (sesuai kabel: DFPlayer RX -> pin 5, DFPlayer TX -> pin 6)
constexpr int PIN_DF_RX = 6; // ESP RX <- DFPlayer TX
constexpr int PIN_DF_TX = 5; // ESP TX -> DFPlayer RX

constexpr unsigned long DEBOUNCE_MS = 100;
constexpr unsigned long DOUBLE_CLICK_MS = 380;

// Volume tap-to-step + hold-to-repeat
constexpr unsigned long VOL_HOLD_DELAY_MS = 320;
constexpr unsigned long VOL_REPEAT_MS     = 80;
constexpr int VOL_MIN = 0;
constexpr int VOL_MAX = 100;

// Snake
constexpr int SNAKE_CELL = 4;
constexpr int SNAKE_GRID_W = W / SNAKE_CELL;                  // 32
constexpr int SNAKE_TOP_BAR = 12;
constexpr int SNAKE_GRID_H = (H - SNAKE_TOP_BAR) / SNAKE_CELL; // 13
constexpr int SNAKE_MAX_LEN = SNAKE_GRID_W * SNAKE_GRID_H;

// Dino
constexpr int DINO_GROUND_Y = 55;
constexpr int DINO_X = 18;
constexpr float DINO_JUMP_VEL = -6.8f;
constexpr float DINO_GRAVITY = 1.05f;
constexpr float DINO_FAST_FALL = 1.2f;
constexpr unsigned long DINO_FRAME_MS = 35;

constexpr int MAX_TRACKS = 32;
} // namespace Config

enum class AppScreen {
  MENU,
  SNAKE,
  DINO,
  MUSIC_MENU,
  MUSIC_PLAY,
  STOPWATCH,
  CLOCK,
  SETTINGS
};

enum class SdStatus {
  UNKNOWN,
  NOT_DETECTED,
  EMPTY,
  READY
};

struct Point {
  int8_t x;
  int8_t y;
};

struct ButtonEdge {
  int pin;
  bool prevLow = false;
  unsigned long lastEdgeMs = 0;
  unsigned long pressStartMs = 0;
  unsigned long lastRepeatMs = 0;

  void begin() { pinMode(pin, INPUT_PULLUP); }
  bool isHeld() const { return digitalRead(pin) == LOW; }

  bool pressedEdge(unsigned long now) {
    bool low = isHeld();
    bool fired = false;
    if (low && !prevLow && (now - lastEdgeMs >= Config::DEBOUNCE_MS)) {
      fired = true;
      lastEdgeMs = now;
      pressStartMs = now;
      lastRepeatMs = now;
    }
    prevLow = low;
    return fired;
  }

  bool pollTapOrRepeat(unsigned long now,
                       unsigned long holdDelayMs = Config::VOL_HOLD_DELAY_MS,
                       unsigned long repeatMs = Config::VOL_REPEAT_MS) {
    if (pressedEdge(now)) return true;
    if (isHeld() && (now - pressStartMs >= holdDelayMs) &&
        (now - lastRepeatMs >= repeatMs)) {
      lastRepeatMs = now;
      return true;
    }
    return false;
  }
};

struct CenterClickDetector {
  ButtonEdge btn{Config::PIN_CENTER};
  bool waitingSecond_ = false;
  unsigned long firstClickMs_ = 0;

  void begin() { btn.begin(); }
  bool isHeld() const { return btn.isHeld(); }

  void reset() {
    waitingSecond_ = false;
    firstClickMs_ = 0;
  }

  uint8_t poll(unsigned long now, unsigned long windowMs = Config::DOUBLE_CLICK_MS) {
    if (btn.pressedEdge(now)) {
      if (waitingSecond_ && (now - firstClickMs_ <= windowMs)) {
        waitingSecond_ = false;
        return 2;
      }
      waitingSecond_ = true;
      firstClickMs_ = now;
      return 0;
    }
    if (waitingSecond_ && (now - firstClickMs_ > windowMs)) {
      waitingSecond_ = false;
      return 1;
    }
    return 0;
  }
};

struct DinoObstacle {
  bool active = false;
  bool isBird = false;
  int x = 0, y = 0, w = 0, h = 0;
};

// Driver UART DFPlayer Mini tanpa library eksternal
class DfPlayerRaw {
public:
  void begin(HardwareSerial& serial, int rxPin, int txPin) {
    serial_ = &serial;
    serial_->begin(9600, SERIAL_8N1, rxPin, txPin);
  }

  void flushRx() {
    if (!serial_) return;
    while (serial_->available()) serial_->read();
  }

  void sendCmd(uint8_t cmd, uint16_t param, uint8_t feedback = 0) {
    if (!serial_) return;
    uint8_t ph = static_cast<uint8_t>((param >> 8) & 0xFF);
    uint8_t pl = static_cast<uint8_t>(param & 0xFF);
    int16_t sum = -(0xFF + 0x06 + cmd + feedback + ph + pl);
    uint8_t ch = static_cast<uint8_t>((sum >> 8) & 0xFF);
    uint8_t cl = static_cast<uint8_t>(sum & 0xFF);

    uint8_t frame[10] = {0x7E, 0xFF, 0x06, cmd, feedback, ph, pl, ch, cl, 0xEF};
    serial_->write(frame, sizeof(frame));
  }

  void setVolume0To30(uint8_t vol) {
    if (vol > 30) vol = 30;
    sendCmd(0x06, vol, 0);
  }

  void playTrack1Based(uint16_t track) {
    sendCmd(0x03, track, 0);
  }

  void pause() {
    sendCmd(0x0E, 0x0000, 0);
  }

  void resume() {
    sendCmd(0x0D, 0x0000, 0);
  }

  void dumpRxHex(const char* tag, unsigned long windowMs = 450) {
    if (!serial_) return;
    unsigned long start = millis();
    int n = 0;
    Serial.printf("[DF %s] ", tag);
    while (millis() - start < windowMs) {
      while (serial_->available()) {
        uint8_t b = static_cast<uint8_t>(serial_->read());
        Serial.printf("%02X ", b);
        n++;
      }
      delay(2);
    }
    if (n == 0) Serial.print("<TIMEOUT: 0 byte>");
    Serial.println();
  }

  // >=0 jumlah file, -1 jika tidak ada respon / SD tidak terdeteksi
  int querySdFileCount(unsigned long timeoutMs = 450) {
    if (!serial_) return -1;
    flushRx();
    sendCmd(0x48, 0x0000, 0);

    uint8_t buf[10];
    int idx = 0;
    int result = -1;
    unsigned long start = millis();

    while (millis() - start < timeoutMs) {
      while (serial_->available()) {
        uint8_t b = static_cast<uint8_t>(serial_->read());
        if (idx == 0) {
          Serial.printf("[DF RX] ");
          if (b != 0x7E) {
            Serial.printf("skip(%02X) ", b);
            continue;
          }
        }
        buf[idx++] = b;
        Serial.printf("%02X ", b);
        if (idx == 10) {
          Serial.println();
          if (buf[9] == 0xEF) {
            uint8_t cmd = buf[3];
            uint16_t val = (static_cast<uint16_t>(buf[5]) << 8) | buf[6];
            if (cmd == 0x48) {
              result = static_cast<int>(val);
            } else if (cmd == 0x3F && val == 0) {
              result = 0;
            }
          }
          idx = 0;
        }
      }
      delay(2);
    }
    if (idx > 0) Serial.println();
    return result;
  }

private:
  HardwareSerial* serial_ = nullptr;
};

// Bitmap ikon menu 24x24 (1-bit)
static const uint8_t PROGMEM ICON_SNAKE_24[72] = {
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00,
  0x00,0x0C,0x00, 0x00,0x1E,0x00, 0x00,0x0C,0x00, 0x00,0x00,0x00,
  0x00,0x00,0x00, 0x03,0xFF,0x80, 0x07,0xFF,0xC0, 0x06,0x00,0xC0,
  0x06,0x00,0xC0, 0x06,0xFF,0xC0, 0x07,0xFF,0x80, 0x00,0x00,0x00,
  0x00,0xC0,0x00, 0x01,0xE0,0x00, 0x01,0xE0,0x00, 0x00,0xC0,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

static const uint8_t PROGMEM ICON_DINO_24[72] = {
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x7E,0x00, 0x00,0x72,0x00,
  0x00,0x7E,0x00, 0x00,0x7E,0x00, 0x00,0x78,0x00, 0x00,0x7F,0x00,
  0x00,0x7C,0x00, 0x00,0x7C,0x00, 0x00,0x7C,0x00, 0x00,0x7C,0x00,
  0x07,0xFC,0x00, 0x0F,0xFC,0x00, 0x07,0xFC,0x00, 0x03,0xFC,0x00,
  0x00,0x7C,0x00, 0x00,0x6C,0x00, 0x00,0x66,0x00, 0x00,0x00,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

static const uint8_t PROGMEM ICON_MUSIC_24[72] = {
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x07,0x80, 0x00,0x07,0xE0,
  0x00,0x06,0x70, 0x00,0x06,0x30, 0x00,0x06,0x30, 0x00,0x06,0x00,
  0x00,0x06,0x00, 0x00,0x06,0x00, 0x00,0x06,0x00, 0x00,0x06,0x00,
  0x00,0x06,0x00, 0x00,0x06,0x00, 0x00,0x06,0x00, 0x00,0x06,0x00,
  0x03,0xFE,0x00, 0x07,0xFE,0x00, 0x07,0xFE,0x00, 0x03,0xFC,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

static const uint8_t PROGMEM ICON_CLOCK_24[72] = {
  0x00,0x00,0x00, 0x00,0x3C,0x00, 0x00,0x24,0x00, 0x03,0xFF,0xC0,
  0x07,0x81,0xE0, 0x0E,0x00,0x70, 0x1C,0x18,0x38, 0x18,0x18,0x18,
  0x30,0x18,0x0C, 0x30,0x18,0x0C, 0x30,0x1C,0x0C, 0x30,0x3E,0x0C,
  0x30,0x18,0x0C, 0x30,0x00,0x0C, 0x18,0x00,0x18, 0x1C,0x00,0x38,
  0x0E,0x00,0x70, 0x07,0x81,0xE0, 0x03,0xFF,0xC0, 0x00,0x00,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

static const uint8_t PROGMEM ICON_CALENDAR_24[72] = {
  0x00,0x00,0x00, 0x03,0x24,0xC0, 0x03,0x24,0xC0, 0x1F,0xFF,0xF8,
  0x1F,0xFF,0xF8, 0x18,0x00,0x18, 0x18,0xDB,0x18, 0x18,0xDB,0x18,
  0x18,0x00,0x18, 0x18,0xDB,0x18, 0x18,0xDB,0x18, 0x18,0x00,0x18,
  0x18,0xDB,0x18, 0x18,0xDB,0x18, 0x18,0x00,0x18, 0x18,0xC0,0x18,
  0x1F,0xFF,0xF8, 0x1F,0xFF,0xF8, 0x00,0x00,0x00, 0x00,0x00,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

static const uint8_t PROGMEM ICON_GEAR_24[72] = {
  0x00,0x00,0x00, 0x00,0x3C,0x00, 0x00,0x3C,0x00, 0x01,0xC3,0x80,
  0x07,0x81,0xE0, 0x06,0x00,0x60, 0x0C,0x3C,0x30, 0x3C,0x7E,0x3C,
  0x38,0x66,0x1C, 0x38,0x66,0x1C, 0x3C,0x7E,0x3C, 0x0C,0x3C,0x30,
  0x06,0x00,0x60, 0x07,0x81,0xE0, 0x01,0xC3,0x80, 0x00,0x3C,0x00,
  0x00,0x3C,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00,
  0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00, 0x00,0x00,0x00
};

class MiniConsole {
public:
  void begin() {
    Serial.begin(115200);
    btnDown_.begin();
    btnRight_.begin();
    centerBtn_.begin();
    btnLeft_.begin();
    btnUp_.begin();

    prefs_.begin("miniconsole", false);
    loadSettings();

    dfPlayer_.begin(dfSerial_, Config::PIN_DF_RX, Config::PIN_DF_TX);
    applyDfVolume();

    Wire.begin(Config::PIN_SDA, Config::PIN_SCL);
    oledOk_ = display_.begin(SSD1306_SWITCHCAPVCC, Config::OLED_ADDR);
    if (!oledOk_) {
      Serial.println("OLED gagal terdeteksi. Cek SDA=8, SCL=9, 0x3C.");
      return;
    }
    applyOledDim();

    initRTCClock();
    randomSeed(micros());
    if (bootVideoEnabled_) {
      playBootVideo();
    }
    menuAngle_ = 0.0f;
    menuTargetAngle_ = 0.0f;
    drawMenuAngle(menuAngle_);
  }

  void update() {
    if (!oledOk_) return;
    unsigned long now = millis();

    bool isMusicScreen = !exitPromptOpen_ &&
                         (screen_ == AppScreen::MUSIC_MENU || screen_ == AppScreen::MUSIC_PLAY);

    bool up    = isMusicScreen ? btnUp_.pollTapOrRepeat(now)    : btnUp_.pressedEdge(now);
    bool down  = isMusicScreen ? btnDown_.pollTapOrRepeat(now)  : btnDown_.pressedEdge(now);
    bool left  = isMusicScreen ? btnLeft_.pollTapOrRepeat(now)  : btnLeft_.pressedEdge(now);
    bool right = isMusicScreen ? btnRight_.pollTapOrRepeat(now) : btnRight_.pressedEdge(now);

    uint8_t centerEvt = centerBtn_.poll(now);
    bool centerSingle = (centerEvt == 1);
    bool centerDouble = (centerEvt == 2);

    if (exitPromptOpen_) {
      updateExitPrompt(left, right, centerSingle || centerDouble || up || down);
      return;
    }

    switch (screen_) {
      case AppScreen::MENU:
        updateMenu(now, left, right, centerSingle || centerDouble || up || down);
        break;
      case AppScreen::SNAKE:
        updateSnake(now, up, down, left, right, centerSingle);
        break;
      case AppScreen::DINO:
        updateDino(now, up, down, left, right, centerSingle, centerDouble);
        break;
      case AppScreen::MUSIC_MENU:
        updateMusicMenu(up, down, left, right, centerSingle, centerDouble);
        break;
      case AppScreen::MUSIC_PLAY:
        updateMusicPlay(now, up, down, left, right, centerSingle, centerDouble);
        break;
      case AppScreen::STOPWATCH:
        updateStopwatch(now, down, left, right, centerSingle || centerDouble);
        break;
      case AppScreen::CLOCK:
        updateClock(now, up, down, left, right, centerSingle || centerDouble);
        break;
      case AppScreen::SETTINGS:
        updateSettings(up, down, left, right, centerSingle || centerDouble);
        break;
    }
  }

private:
  static constexpr int MENU_COUNT = 6;
  static constexpr int SETTINGS_COUNT = 4;

  Adafruit_SSD1306 display_{Config::W, Config::H, &Wire, -1};
  HardwareSerial dfSerial_{1};
  DfPlayerRaw dfPlayer_;
  Preferences prefs_;
  bool oledOk_ = false;

  ButtonEdge btnDown_{Config::PIN_DOWN};
  ButtonEdge btnRight_{Config::PIN_RIGHT};
  CenterClickDetector centerBtn_;
  ButtonEdge btnLeft_{Config::PIN_LEFT};
  ButtonEdge btnUp_{Config::PIN_UP};

  AppScreen screen_ = AppScreen::MENU;
  bool exitPromptOpen_ = false;
  int exitChoice_ = 0; // 0 = YA, 1 = TIDAK

  int menuIdx_ = 0;
  float menuAngle_ = 0.0f;
  float menuTargetAngle_ = 0.0f;
  unsigned long lastMenuAnim_ = 0;

  // --- Pengaturan tersimpan ---
  bool oledDim_ = false;
  bool bootVideoEnabled_ = true;
  bool snakeWrap_ = true;
  int settingsIdx_ = 0;
  const char* settingsMsg_ = nullptr;

  // --- Jam Waktu & Tanggal ---
  long timeOffsetSec_ = 0;
  unsigned long clockLastDrawMs_ = 0;

  // --- Stopwatch ---
  bool swRunning_ = false;
  unsigned long swElapsedMs_ = 0;
  unsigned long swLastTickMs_ = 0;
  unsigned long swLapMs_ = 0;
  int swLapCount_ = 0;
  unsigned long swLastDrawMs_ = 0;

  // --- Musik & SD Card ---
  SdStatus sdStatus_ = SdStatus::UNKNOWN;
  int trackCount_ = 0;
  int selectedTrack_ = 0;
  int playingTrack_ = -1;
  bool musicPaused_ = false;
  int volume_ = 60;
  int scrollX_ = 0;
  unsigned long lastScrollMs_ = 0;

  // --- Snake ---
  Point snake_[Config::SNAKE_MAX_LEN];
  int snakeLen_ = 3;
  int8_t sDirX_ = 1, sDirY_ = 0, sNextX_ = 1, sNextY_ = 0;
  Point sFood_{16, 6};
  int sScore_ = 0, sBest_ = 0;
  bool sGameOver_ = false;
  unsigned long sLastStep_ = 0;

  // --- Dino ---
  float dY_ = Config::DINO_GROUND_Y, dVelY_ = 0.0f;
  bool dGrounded_ = true, dDucking_ = false;
  static constexpr int DINO_MAX_OBS = 3;
  DinoObstacle dObs_[DINO_MAX_OBS];
  float dSpeed_ = 3.6f;
  int dScore_ = 0, dBest_ = 0;
  int dGroundScroll_ = 0, dAnim_ = 0;
  bool dGameOver_ = false;
  unsigned long dLastFrame_ = 0, dNextSpawn_ = 0;

  void loadSettings() {
    oledDim_ = prefs_.getBool("dim", false);
    bootVideoEnabled_ = prefs_.getBool("vid", true);
    snakeWrap_ = prefs_.getBool("wrap", true);
    volume_ = constrain(prefs_.getInt("vol", 60), Config::VOL_MIN, Config::VOL_MAX);
    sBest_ = prefs_.getInt("sBest", 0);
    dBest_ = prefs_.getInt("dBest", 0);
    timeOffsetSec_ = prefs_.getLong("tOff", 0);
  }

  void saveSettings() {
    prefs_.putBool("dim", oledDim_);
    prefs_.putBool("vid", bootVideoEnabled_);
    prefs_.putBool("wrap", snakeWrap_);
    prefs_.putInt("vol", volume_);
    prefs_.putInt("sBest", sBest_);
    prefs_.putInt("dBest", dBest_);
    prefs_.putLong("tOff", timeOffsetSec_);
  }

  void applyOledDim() {
    display_.ssd1306_command(SSD1306_SETCONTRAST);
    display_.ssd1306_command(oledDim_ ? 0x05 : 0xCF);
  }

  void applyDfVolume() {
    uint8_t dfVol = static_cast<uint8_t>(
      map(constrain(volume_, Config::VOL_MIN, Config::VOL_MAX), 0, 100, 0, 30)
    );
    dfPlayer_.setVolume0To30(dfVol);
  }

  void scanSdCard() {
    int count = -1;
    for (int attempt = 0; attempt < 3; ++attempt) {
      Serial.printf("[DF] Query 0x48 attempt %d\n", attempt + 1);
      count = dfPlayer_.querySdFileCount(450);
      Serial.printf("[DF] Parsed count=%d\n", count);
      if (count >= 0) break;
      delay(120);
    }

    if (count < 0) {
      dfPlayer_.dumpRxHex("EXTRA_WAIT", 300);
      sdStatus_ = SdStatus::NOT_DETECTED;
      trackCount_ = 0;
      playingTrack_ = -1;
      Serial.println("DFPlayer UART: tidak ada respon / SD card tidak terdeteksi.");
      return;
    }

    if (count == 0) {
      sdStatus_ = SdStatus::EMPTY;
      trackCount_ = 0;
      playingTrack_ = -1;
      return;
    }

    sdStatus_ = SdStatus::READY;
    trackCount_ = min(count, Config::MAX_TRACKS);
    if (selectedTrack_ >= trackCount_) selectedTrack_ = 0;
    applyDfVolume();
  }

  void initRTCClock() {
    setenv("TZ", "WITA-8", 1);
    tzset();
    struct tm tmInit = {};
    tmInit.tm_year = 2026 - 1900;
    tmInit.tm_mon  = 12 - 1;
    tmInit.tm_mday = 23;
    tmInit.tm_hour = 23;
    tmInit.tm_min  = 14;
    tmInit.tm_sec  = 0;
    time_t epoch = mktime(&tmInit);
    struct timeval tv = {epoch, 0};
    settimeofday(&tv, nullptr);
  }

  void adjustClockMinutes(int deltaMin) {
    timeOffsetSec_ += static_cast<long>(deltaMin) * 60L;
    prefs_.putLong("tOff", timeOffsetSec_);
  }

  void playBootVideo() {
    uint8_t frameBuf[1024];
    int total = TOTAL_FRAMES;
    if (total <= 0) return;

    size_t arrayCount = sizeof(video_frames) / sizeof(video_frames[0]);
    if (static_cast<size_t>(total) > arrayCount) {
      total = static_cast<int>(arrayCount);
    }

    for (int f = 0; f < total; ++f) {
      unsigned long frameStart = millis();
      for (int i = 0; i < 1024; ++i) {
        frameBuf[i] = pgm_read_byte(&video_frames[f][i]);
      }
      display_.clearDisplay();
      display_.drawBitmap(0, 0, frameBuf, Config::W, Config::H, SSD1306_WHITE);
      display_.display();

      while ((millis() - frameStart) < static_cast<unsigned long>(FRAME_DELAY)) {
        if (centerBtn_.isHeld()) {
          delay(120);
          return;
        }
        delay(2);
      }
    }
  }

  const uint8_t* iconPtr(int idx) const {
    if (idx == 0) return ICON_SNAKE_24;
    if (idx == 1) return ICON_DINO_24;
    if (idx == 2) return ICON_MUSIC_24;
    if (idx == 3) return ICON_CLOCK_24;
    if (idx == 4) return ICON_CALENDAR_24;
    return ICON_GEAR_24;
  }

  void openExitPrompt() {
    centerBtn_.reset();
    exitPromptOpen_ = true;
    exitChoice_ = 0;
    drawExitPrompt();
  }

  void updateExitPrompt(bool left, bool right, bool confirm) {
    if (left || right) { exitChoice_ = 1 - exitChoice_; drawExitPrompt(); }
    if (confirm) {
      exitPromptOpen_ = false;
      centerBtn_.reset();
      if (exitChoice_ == 0) {
        swRunning_ = false;
        screen_ = AppScreen::MENU;
        menuAngle_ = menuIdx_ * ((2.0f * PI) / MENU_COUNT);
        menuTargetAngle_ = menuAngle_;
        drawMenuAngle(menuAngle_);
      } else {
        if (screen_ == AppScreen::SNAKE) { if (sGameOver_) drawGameOver("SNAKE", sScore_, sBest_); else drawSnake(); }
        else if (screen_ == AppScreen::DINO) { if (dGameOver_) drawGameOver("DINO", dScore_, dBest_); else drawDinoGame(); }
        else if (screen_ == AppScreen::MUSIC_MENU) { drawMusicMenu(); }
        else if (screen_ == AppScreen::MUSIC_PLAY) { drawMusicNowPlaying(); }
        else if (screen_ == AppScreen::STOPWATCH) { swLastTickMs_ = millis(); drawStopwatch(); }
        else if (screen_ == AppScreen::CLOCK) { drawClock(); }
      }
    }
  }

  void drawExitPrompt() {
    display_.fillRect(10, 12, 108, 40, SSD1306_BLACK);
    display_.drawRect(10, 12, 108, 40, SSD1306_WHITE);
    display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(32, 18); display_.println("KELUAR?");

    if (exitChoice_ == 0) { display_.fillRect(20, 33, 38, 13, SSD1306_WHITE); display_.setTextColor(SSD1306_BLACK); }
    else { display_.drawRect(20, 33, 38, 13, SSD1306_WHITE); display_.setTextColor(SSD1306_WHITE); }
    display_.setCursor(33, 36); display_.print("YA");

    if (exitChoice_ == 1) { display_.fillRect(66, 33, 44, 13, SSD1306_WHITE); display_.setTextColor(SSD1306_BLACK); }
    else { display_.drawRect(66, 33, 44, 13, SSD1306_WHITE); display_.setTextColor(SSD1306_WHITE); }
    display_.setCursor(73, 36); display_.print("TIDAK");

    display_.setTextColor(SSD1306_WHITE); display_.display();
  }

  void updateMenu(unsigned long now, bool left, bool right, bool select) {
    const float step = (2.0f * PI) / MENU_COUNT;
    if (left) { menuIdx_ = (menuIdx_ + MENU_COUNT - 1) % MENU_COUNT; menuTargetAngle_ -= step; }
    if (right) { menuIdx_ = (menuIdx_ + 1) % MENU_COUNT; menuTargetAngle_ += step; }
    if (select) {
      centerBtn_.reset();
      if (menuIdx_ == 0) { resetSnake(); screen_ = AppScreen::SNAKE; return; }
      if (menuIdx_ == 1) { resetDino(); screen_ = AppScreen::DINO; return; }
      if (menuIdx_ == 2) { scanSdCard(); screen_ = AppScreen::MUSIC_MENU; drawMusicMenu(); return; }
      if (menuIdx_ == 3) { swLastTickMs_ = now; swLastDrawMs_ = 0; screen_ = AppScreen::STOPWATCH; drawStopwatch(); return; }
      if (menuIdx_ == 4) { clockLastDrawMs_ = 0; screen_ = AppScreen::CLOCK; drawClock(); return; }
      settingsIdx_ = 0; settingsMsg_ = nullptr; screen_ = AppScreen::SETTINGS; drawSettings(); return;
    }

    if (now - lastMenuAnim_ >= 20) {
      lastMenuAnim_ = now;
      float diff = menuTargetAngle_ - menuAngle_;
      if (fabsf(diff) > 0.005f) menuAngle_ += diff * 0.28f;
      else menuAngle_ = menuTargetAngle_;
      drawMenuAngle(menuAngle_);
    }
  }

  void drawMenuAngle(float baseAngle) {
    display_.clearDisplay();
    display_.fillTriangle(4, 32, 10, 27, 10, 37, SSD1306_WHITE);
    display_.fillTriangle(123, 32, 117, 27, 117, 37, SSD1306_WHITE);

    const float step = (2.0f * PI) / MENU_COUNT;
    const int centerX = Config::W / 2;

    for (int i = 0; i < MENU_COUNT; ++i) {
      float angle = (i * step) - baseAngle;
      while (angle >  PI) angle -= 2.0f * PI;
      while (angle < -PI) angle += 2.0f * PI;

      float s = sinf(angle), c = cosf(angle);
      if (c < -0.35f) continue;

      int x = centerX + static_cast<int>(s * 44.0f) - 12;
      int y = 24 - static_cast<int>(c * 9.0f);

      if (x > -26 && x < Config::W + 4) {
        display_.drawBitmap(x, y, iconPtr(i), 24, 24, SSD1306_WHITE);
        if (c > 0.85f) display_.drawRoundRect(x - 4, y - 4, 32, 32, 4, SSD1306_WHITE);
      }
    }

    for (int i = 0; i < MENU_COUNT; ++i) {
      int dotX = centerX - ((MENU_COUNT - 1) * 6) + i * 12;
      if (i == menuIdx_) display_.fillCircle(dotX, 59, 3, SSD1306_WHITE);
      else display_.drawCircle(dotX, 59, 2, SSD1306_WHITE);
    }
    display_.display();
  }

  // --- Menu Musik (DFPlayer Track 0001..N) ---
  void updateMusicMenu(bool up, bool down, bool left, bool right, bool centerSingle, bool centerDouble) {
    if (centerDouble) { openExitPrompt(); return; }

    if (sdStatus_ != SdStatus::READY) {
      if (centerSingle) { scanSdCard(); drawMusicMenu(); }
      return;
    }

    bool changed = false;
    if (up && trackCount_ > 0) { selectedTrack_ = (selectedTrack_ + trackCount_ - 1) % trackCount_; changed = true; }
    if (down && trackCount_ > 0) { selectedTrack_ = (selectedTrack_ + 1) % trackCount_; changed = true; }
    if (right && volume_ < Config::VOL_MAX) { volume_ += 1; prefs_.putInt("vol", volume_); applyDfVolume(); changed = true; }
    if (left && volume_ > Config::VOL_MIN) { volume_ -= 1; prefs_.putInt("vol", volume_); applyDfVolume(); changed = true; }
    if (centerSingle && trackCount_ > 0) {
      startPlayingTrack(selectedTrack_);
      return;
    }
    if (changed) drawMusicMenu();
  }

  void startPlayingTrack(int idx) {
    playingTrack_ = idx;
    selectedTrack_ = idx;
    musicPaused_ = false;
    scrollX_ = 0;
    lastScrollMs_ = millis();
    applyDfVolume();
    dfPlayer_.playTrack1Based(static_cast<uint16_t>(playingTrack_ + 1));
    screen_ = AppScreen::MUSIC_PLAY;
    drawMusicNowPlaying();
  }

  void drawMusicMenu() {
    display_.clearDisplay();

    if (sdStatus_ == SdStatus::NOT_DETECTED) {
      display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
      display_.setCursor(8, 28); display_.print("sd card tidak terdeteksi");
      display_.display();
      return;
    }

    if (sdStatus_ == SdStatus::EMPTY || trackCount_ <= 0) {
      display_.display();
      return;
    }

    display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.printf("PILIH LAGU (%d)", trackCount_);
    display_.drawFastHLine(0, 11, Config::W, SSD1306_WHITE);

    const int visibleRows = 4;
    int startIdx = selectedTrack_ - (visibleRows / 2);
    if (startIdx < 0) startIdx = 0;
    if (startIdx > max(0, trackCount_ - visibleRows)) startIdx = max(0, trackCount_ - visibleRows);

    for (int r = 0; r < visibleRows; ++r) {
      int idx = startIdx + r;
      if (idx >= trackCount_) break;
      int y = 14 + r * 10;
      if (idx == selectedTrack_) { display_.fillRect(0, y - 1, Config::W, 9, SSD1306_WHITE); display_.setTextColor(SSD1306_BLACK); }
      else { display_.setTextColor(SSD1306_WHITE); }
      display_.setCursor(2, y);
      display_.printf("%s Track %04d", (idx == playingTrack_) ? ">" : " ", idx + 1);
    }

    display_.setTextColor(SSD1306_WHITE);
    display_.drawFastHLine(0, 54, Config::W, SSD1306_WHITE);
    display_.setCursor(2, 56); display_.printf("VOL:%3d", volume_);
    if (playingTrack_ >= 0) { display_.setCursor(66, 56); display_.printf("PLAY:%04d", playingTrack_ + 1); }
    display_.display();
  }

  // --- Tampilan Saat Lagu Diputar ---
  void updateMusicPlay(unsigned long now, bool up, bool down, bool left, bool right,
                       bool centerSingle, bool centerDouble) {
    if (centerDouble) {
      screen_ = AppScreen::MUSIC_MENU;
      drawMusicMenu();
      return;
    }

    bool changed = false;
    if (centerSingle) {
      musicPaused_ = !musicPaused_;
      if (musicPaused_) dfPlayer_.pause();
      else dfPlayer_.resume();
      changed = true;
    }
    if (right && trackCount_ > 0) {
      startPlayingTrack((playingTrack_ + 1) % trackCount_);
      return;
    }
    if (left && trackCount_ > 0) {
      startPlayingTrack((playingTrack_ + trackCount_ - 1) % trackCount_);
      return;
    }
    if (up && volume_ < Config::VOL_MAX) {
      volume_ += 1;
      prefs_.putInt("vol", volume_);
      applyDfVolume();
      changed = true;
    }
    if (down && volume_ > Config::VOL_MIN) {
      volume_ -= 1;
      prefs_.putInt("vol", volume_);
      applyDfVolume();
      changed = true;
    }

    char title[24];
    snprintf(title, sizeof(title), "Track %04d", playingTrack_ + 1);
    int textPx = static_cast<int>(strlen(title)) * 6;
    if (!musicPaused_ && textPx > Config::W - 8 && (now - lastScrollMs_ >= 160)) {
      lastScrollMs_ = now;
      scrollX_ += 2;
      if (scrollX_ > textPx + 16) scrollX_ = -Config::W + 8;
      changed = true;
    }

    if (changed) drawMusicNowPlaying();
  }

  void drawMusicNowPlaying() {
    char title[24];
    snprintf(title, sizeof(title), "Track %04d", playingTrack_ + 1);

    display_.clearDisplay();
    display_.setTextSize(1);
    display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1);
    display_.printf("MUSIC #%d/%d", playingTrack_ + 1, max(1, trackCount_));
    display_.setCursor(86, 1);
    display_.print(musicPaused_ ? "PAUSE" : "PLAY");
    display_.drawFastHLine(0, 11, Config::W, SSD1306_WHITE);

    int textPx = static_cast<int>(strlen(title)) * 6;
    int tx = (textPx <= Config::W - 8) ? ((Config::W - textPx) / 2) : (4 - scrollX_);
    display_.setCursor(tx, 23);
    display_.print(title);

    display_.drawFastHLine(0, 42, Config::W, SSD1306_WHITE);

    // Ikon prev & next
    display_.fillRect(4, 49, 2, 10, SSD1306_WHITE);
    display_.fillTriangle(7, 54, 14, 49, 14, 59, SSD1306_WHITE);
    display_.fillTriangle(15, 54, 22, 49, 22, 59, SSD1306_WHITE);

    display_.fillTriangle(32, 49, 39, 54, 32, 59, SSD1306_WHITE);
    display_.fillTriangle(40, 49, 47, 54, 40, 59, SSD1306_WHITE);
    display_.fillRect(48, 49, 2, 10, SSD1306_WHITE);

    // Speaker + bar volume 0..100
    int vx = 66;
    display_.fillRect(vx, 52, 3, 5, SSD1306_WHITE);
    display_.fillTriangle(vx + 3, 52, vx + 8, 48, vx + 8, 60, SSD1306_WHITE);
    if (volume_ > 0)  display_.drawLine(vx + 10, 52, vx + 10, 57, SSD1306_WHITE);
    if (volume_ > 50) display_.drawLine(vx + 12, 50, vx + 12, 59, SSD1306_WHITE);

    display_.drawRect(82, 50, 22, 8, SSD1306_WHITE);
    int fillW = (volume_ * 18) / Config::VOL_MAX;
    if (fillW > 0) display_.fillRect(84, 52, fillW, 4, SSD1306_WHITE);
    display_.setCursor(106, 51);
    display_.printf("%3d", volume_);

    display_.display();
  }

  void updateSettings(bool up, bool down, bool left, bool right, bool exitReq) {
    if (exitReq) {
      saveSettings();
      screen_ = AppScreen::MENU;
      menuAngle_ = menuIdx_ * ((2.0f * PI) / MENU_COUNT);
      menuTargetAngle_ = menuAngle_;
      drawMenuAngle(menuAngle_);
      return;
    }

    bool changed = false;
    if (up) { settingsIdx_ = (settingsIdx_ + SETTINGS_COUNT - 1) % SETTINGS_COUNT; settingsMsg_ = nullptr; changed = true; }
    if (down) { settingsIdx_ = (settingsIdx_ + 1) % SETTINGS_COUNT; settingsMsg_ = nullptr; changed = true; }
    if (left || right) {
      if (settingsIdx_ == 0) { oledDim_ = !oledDim_; applyOledDim(); prefs_.putBool("dim", oledDim_); }
      else if (settingsIdx_ == 1) { bootVideoEnabled_ = !bootVideoEnabled_; prefs_.putBool("vid", bootVideoEnabled_); }
      else if (settingsIdx_ == 2) { snakeWrap_ = !snakeWrap_; prefs_.putBool("wrap", snakeWrap_); }
      else if (settingsIdx_ == 3) { sBest_ = 0; dBest_ = 0; volume_ = 60; timeOffsetSec_ = 0; saveSettings(); settingsMsg_ = "RESET OK"; }
      changed = true;
    }
    if (changed) drawSettings();
  }

  void drawSettings() {
    display_.clearDisplay(); display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.print("PENGATURAN"); display_.drawFastHLine(0, 11, Config::W, SSD1306_WHITE);

    const char* labels[SETTINGS_COUNT] = { "OLED Dim", "Boot Video", "Snake Wall", "Reset Data" };
    const char* vals[SETTINGS_COUNT] = {
      oledDim_ ? "ON" : "OFF",
      bootVideoEnabled_ ? "ON" : "OFF",
      snakeWrap_ ? "WRAP" : "SOLID",
      settingsMsg_ ? settingsMsg_ : "L/R"
    };

    for (int i = 0; i < SETTINGS_COUNT; ++i) {
      int y = 16 + i * 11;
      if (i == settingsIdx_) { display_.fillRect(0, y - 1, Config::W, 10, SSD1306_WHITE); display_.setTextColor(SSD1306_BLACK); }
      else { display_.setTextColor(SSD1306_WHITE); }
      display_.setCursor(2, y); display_.print(labels[i]);
      display_.setCursor(82, y); display_.print(vals[i]);
    }
    display_.setTextColor(SSD1306_WHITE); display_.display();
  }

  void updateClock(unsigned long now, bool up, bool down, bool left, bool right, bool exitReq) {
    if (exitReq) { openExitPrompt(); return; }
    bool changed = false;
    if (up) { adjustClockMinutes(60); changed = true; }
    if (down) { adjustClockMinutes(-60); changed = true; }
    if (right) { adjustClockMinutes(1); changed = true; }
    if (left) { adjustClockMinutes(-1); changed = true; }
    if (changed || (now - clockLastDrawMs_ >= 500)) { clockLastDrawMs_ = now; drawClock(); }
  }

  void drawClock() {
    time_t nowSec = time(nullptr) + timeOffsetSec_;
    struct tm tmNow; localtime_r(&nowSec, &tmNow);
    display_.clearDisplay(); display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.print("JAM & TANGGAL"); display_.drawFastHLine(0, 11, Config::W, SSD1306_WHITE);
    display_.setTextSize(2); display_.setCursor(16, 18); display_.printf("%02d:%02d:%02d", tmNow.tm_hour, tmNow.tm_min, tmNow.tm_sec);
    static const char* DAYS[7] = {"MIN", "SEN", "SEL", "RAB", "KAM", "JUM", "SAB"};
    display_.setTextSize(1); display_.setCursor(16, 44);
    display_.printf("%s, %02d-%02d-%04d", DAYS[tmNow.tm_wday % 7], tmNow.tm_mday, tmNow.tm_mon + 1, tmNow.tm_year + 1900);
    display_.display();
  }

  void updateStopwatch(unsigned long now, bool down, bool left, bool right, bool toggleRun) {
    if (left) { swRunning_ = false; openExitPrompt(); return; }
    if (swRunning_) swElapsedMs_ += (now - swLastTickMs_);
    swLastTickMs_ = now;
    bool needDraw = false;
    if (toggleRun) { swRunning_ = !swRunning_; needDraw = true; }
    if (right) { swLapCount_++; swLapMs_ = swElapsedMs_; needDraw = true; }
    if (down) { swRunning_ = false; swElapsedMs_ = 0; swLapMs_ = 0; swLapCount_ = 0; needDraw = true; }
    if (needDraw || (now - swLastDrawMs_ >= 40)) { swLastDrawMs_ = now; drawStopwatch(); }
  }

  void formatTime(unsigned long ms, char* out, size_t len) const {
    unsigned long totalCs = ms / 10, cs = totalCs % 100, totalSec = totalCs / 100, sec = totalSec % 60, min = totalSec / 60;
    snprintf(out, len, "%02lu:%02lu.%02lu", min, sec, cs);
  }

  void drawStopwatch() {
    display_.clearDisplay(); display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.print(swRunning_ ? "STOPWATCH [RUN]" : "STOPWATCH [STOP]");
    display_.drawFastHLine(0, 11, Config::W, SSD1306_WHITE);
    char buf[16]; formatTime(swElapsedMs_, buf, sizeof(buf));
    display_.setTextSize(2); display_.setCursor(10, 20); display_.print(buf);
    display_.setTextSize(1); display_.setCursor(10, 46);
    if (swLapCount_ > 0) { char lapBuf[16]; formatTime(swLapMs_, lapBuf, sizeof(lapBuf)); display_.printf("LAP %d: %s", swLapCount_, lapBuf); }
    else display_.print("LAP: --:--.--");
    display_.display();
  }

  void resetSnake() {
    snakeLen_ = 3; sDirX_ = 1; sDirY_ = 0; sNextX_ = 1; sNextY_ = 0; sScore_ = 0; sGameOver_ = false;
    int sx = Config::SNAKE_GRID_W / 2, sy = Config::SNAKE_GRID_H / 2;
    for (int i = 0; i < snakeLen_; ++i) snake_[i] = {static_cast<int8_t>(sx - i), static_cast<int8_t>(sy)};
    spawnSnakeFood(); sLastStep_ = millis(); drawSnake();
  }
  bool onSnake(int8_t x, int8_t y, int len) const { for (int i = 0; i < len; ++i) if (snake_[i].x == x && snake_[i].y == y) return true; return false; }
  void spawnSnakeFood() {
    for (int i = 0; i < 200; ++i) {
      int8_t fx = static_cast<int8_t>(random(0, Config::SNAKE_GRID_W)), fy = static_cast<int8_t>(random(0, Config::SNAKE_GRID_H));
      if (!onSnake(fx, fy, snakeLen_)) { sFood_ = {fx, fy}; return; }
    }
  }
  void updateSnake(unsigned long now, bool up, bool down, bool left, bool right, bool centerSingle) {
    if (centerSingle) { openExitPrompt(); return; }
    if (sGameOver_) { if (up || down || right || left) resetSnake(); return; }
    if (up && sDirY_ != 1) { sNextX_ = 0; sNextY_ = -1; }
    if (down && sDirY_ != -1) { sNextX_ = 0; sNextY_ = 1; }
    if (left && sDirX_ != 1) { sNextX_ = -1; sNextY_ = 0; }
    if (right && sDirX_ != -1) { sNextX_ = 1; sNextY_ = 0; }
    unsigned long interval = (160 > (unsigned long)(sScore_ / 3)) ? (160 - (sScore_ / 3)) : 65;
    if (interval < 65) interval = 65;
    if (now - sLastStep_ >= interval) {
      sLastStep_ = now; sDirX_ = sNextX_; sDirY_ = sNextY_;
      int nx = snake_[0].x + sDirX_, ny = snake_[0].y + sDirY_;
      if (snakeWrap_) {
        if (nx < 0) nx = Config::SNAKE_GRID_W - 1; else if (nx >= Config::SNAKE_GRID_W) nx = 0;
        if (ny < 0) ny = Config::SNAKE_GRID_H - 1; else if (ny >= Config::SNAKE_GRID_H) ny = 0;
      } else if (nx < 0 || nx >= Config::SNAKE_GRID_W || ny < 0 || ny >= Config::SNAKE_GRID_H) {
        sGameOver_ = true; drawGameOver("SNAKE", sScore_, sBest_); return;
      }
      Point head{static_cast<int8_t>(nx), static_cast<int8_t>(ny)};
      bool ate = (head.x == sFood_.x && head.y == sFood_.y);
      if (onSnake(head.x, head.y, ate ? snakeLen_ : (snakeLen_ - 1))) { sGameOver_ = true; drawGameOver("SNAKE", sScore_, sBest_); return; }
      int newLen = ate ? min(snakeLen_ + 1, Config::SNAKE_MAX_LEN) : snakeLen_;
      for (int i = newLen - 1; i > 0; --i) snake_[i] = snake_[i - 1];
      snake_[0] = head; snakeLen_ = newLen;
      if (ate) { sScore_ += 10; if (sScore_ > sBest_) { sBest_ = sScore_; prefs_.putInt("sBest", sBest_); } spawnSnakeFood(); }
      drawSnake();
    }
  }
  void drawSnake() {
    display_.clearDisplay(); display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.printf("S:%d HI:%d", sScore_, sBest_);
    display_.fillRect(sFood_.x * Config::SNAKE_CELL + 1, Config::SNAKE_TOP_BAR + sFood_.y * Config::SNAKE_CELL + 1, Config::SNAKE_CELL - 2, Config::SNAKE_CELL - 2, SSD1306_WHITE);
    for (int i = 0; i < snakeLen_; ++i) {
      int px = snake_[i].x * Config::SNAKE_CELL, py = Config::SNAKE_TOP_BAR + snake_[i].y * Config::SNAKE_CELL;
      if (i == 0) display_.fillRect(px, py, Config::SNAKE_CELL, Config::SNAKE_CELL, SSD1306_WHITE);
      else display_.fillRect(px + 1, py + 1, Config::SNAKE_CELL - 2, Config::SNAKE_CELL - 2, SSD1306_WHITE);
    }
    display_.display();
  }

  void resetDino() {
    dY_ = Config::DINO_GROUND_Y; dVelY_ = 0.0f; dGrounded_ = true; dDucking_ = false;
    dSpeed_ = 3.6f; dScore_ = 0; dGroundScroll_ = 0; dAnim_ = 0; dGameOver_ = false;
    for (int i = 0; i < DINO_MAX_OBS; ++i) dObs_[i].active = false;
    spawnDinoObs(Config::W + 10); dNextSpawn_ = millis() + random(900, 1450); dLastFrame_ = millis(); drawDinoGame();
  }
  void spawnDinoObs(int startX) {
    for (int i = 0; i < DINO_MAX_OBS; ++i) {
      if (!dObs_[i].active) {
        dObs_[i].active = true; dObs_[i].x = startX;
        bool bird = (dScore_ >= 150) && (random(0, 100) < 35);
        if (bird) { dObs_[i].isBird = true; dObs_[i].w = 12; dObs_[i].h = 7; dObs_[i].y = (random(0, 2) == 0) ? (Config::DINO_GROUND_Y - 16) : (Config::DINO_GROUND_Y - 8); }
        else { dObs_[i].isBird = false; dObs_[i].w = (random(0, 2) == 0) ? 7 : 13; dObs_[i].h = 13; dObs_[i].y = Config::DINO_GROUND_Y - dObs_[i].h; }
        return;
      }
    }
  }
  void updateDino(unsigned long now, bool up, bool down, bool left, bool right, bool centerSingle, bool centerDouble) {
    if (up) { openExitPrompt(); return; }
    if (dGameOver_) { if (centerSingle || centerDouble || down || right || left) resetDino(); return; }
    if (centerBtn_.isHeld() && dGrounded_) { dVelY_ = Config::DINO_JUMP_VEL; dGrounded_ = false; }
    if (!dGrounded_ && btnDown_.isHeld()) dVelY_ += Config::DINO_FAST_FALL;
    if (now - dLastFrame_ >= Config::DINO_FRAME_MS) {
      dLastFrame_ = now; dAnim_++; dDucking_ = dGrounded_ && btnDown_.isHeld();
      if (!dGrounded_) { dY_ += dVelY_; dVelY_ += Config::DINO_GRAVITY; if (dY_ >= Config::DINO_GROUND_Y) { dY_ = Config::DINO_GROUND_Y; dVelY_ = 0.0f; dGrounded_ = true; } }
      dSpeed_ = min(8.2f, 3.6f + (dScore_ / 220.0f)); dGroundScroll_ = (dGroundScroll_ + static_cast<int>(dSpeed_)) % 16;
      if (now >= dNextSpawn_) { int minGap = max(620, 1250 - dScore_); spawnDinoObs(Config::W + 4); dNextSpawn_ = now + random(minGap, minGap + 550); }
      int dW = dDucking_ ? 16 : 9, dH = dDucking_ ? 8 : 14;
      int dLeft = Config::DINO_X + 1, dTop = static_cast<int>(dY_) - dH + 1, dRight = dLeft + dW - 2, dBottom = static_cast<int>(dY_);
      for (int i = 0; i < DINO_MAX_OBS; ++i) {
        if (!dObs_[i].active) continue;
        dObs_[i].x -= static_cast<int>(max(2.0f, dSpeed_));
        if (dObs_[i].x + dObs_[i].w < 0) { dObs_[i].active = false; dScore_ += 10; if (dScore_ > dBest_) { dBest_ = dScore_; prefs_.putInt("dBest", dBest_); } continue; }
        int oL = dObs_[i].x + 1, oR = dObs_[i].x + dObs_[i].w - 1, oT = dObs_[i].y + 1, oB = dObs_[i].y + dObs_[i].h;
        if (!(dRight < oL || dLeft > oR || dBottom < oT || dTop > oB)) { dGameOver_ = true; drawGameOver("DINO", dScore_, dBest_); return; }
      }
      drawDinoGame();
    }
  }
  void drawDinoSprite() {
    int baseY = static_cast<int>(dY_), x = Config::DINO_X;
    if (dDucking_) {
      display_.fillRect(x - 6, baseY - 6, 3, 2, SSD1306_WHITE); display_.fillRect(x - 3, baseY - 7, 4, 4, SSD1306_WHITE);
      display_.fillRect(x + 1, baseY - 8, 12, 6, SSD1306_WHITE); display_.fillRect(x + 11, baseY - 10, 5, 4, SSD1306_WHITE);
      display_.drawPixel(x + 14, baseY - 9, SSD1306_BLACK); display_.fillRect(x + 3 + ((dAnim_ / 3) % 2) * 4, baseY - 2, 2, 2, SSD1306_WHITE);
    } else {
      display_.fillRect(x - 7, baseY - 9, 2, 2, SSD1306_WHITE); display_.fillRect(x - 5, baseY - 9, 3, 4, SSD1306_WHITE);
      display_.fillRect(x - 2, baseY - 9, 3, 5, SSD1306_WHITE); display_.fillRect(x + 3, baseY - 14, 6, 5, SSD1306_WHITE);
      display_.fillRect(x + 1, baseY - 9, 6, 6, SSD1306_WHITE); display_.drawPixel(x + 7, baseY - 12, SSD1306_BLACK);
      if (!dGrounded_) { display_.fillRect(x + 2, baseY - 3, 2, 3, SSD1306_WHITE); display_.fillRect(x + 5, baseY - 3, 2, 3, SSD1306_WHITE); }
      else { int lx = ((dAnim_ / 3) % 2 == 0) ? (x + 2) : (x + 5); display_.fillRect(lx, baseY - 3, 2, 3, SSD1306_WHITE); }
    }
  }
  void drawDinoGame() {
    display_.clearDisplay(); display_.setTextSize(1); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 1); display_.printf("S:%d HI:%d", dScore_, dBest_);
    display_.drawFastHLine(0, Config::DINO_GROUND_Y, Config::W, SSD1306_WHITE);
    for (int x = -dGroundScroll_; x < Config::W; x += 16) { display_.drawPixel(x + 3, Config::DINO_GROUND_Y + 3, SSD1306_WHITE); display_.drawPixel(x + 11, Config::DINO_GROUND_Y + 5, SSD1306_WHITE); }
    drawDinoSprite();
    for (int i = 0; i < DINO_MAX_OBS; ++i) {
      if (!dObs_[i].active) continue;
      if (dObs_[i].isBird) { int wing = ((dAnim_ / 3) % 2 == 0) ? -3 : 3; display_.fillRect(dObs_[i].x + 2, dObs_[i].y + 2, 8, 3, SSD1306_WHITE); display_.drawLine(dObs_[i].x, dObs_[i].y + 3, dObs_[i].x + 4, dObs_[i].y + 3 + wing, SSD1306_WHITE); }
      else { display_.fillRect(dObs_[i].x + dObs_[i].w / 2 - 1, dObs_[i].y, 3, dObs_[i].h, SSD1306_WHITE); display_.fillRect(dObs_[i].x, dObs_[i].y + 4, dObs_[i].w, 3, SSD1306_WHITE); }
    }
    display_.display();
  }
  void drawGameOver(const char* title, int score, int best) {
    display_.clearDisplay(); display_.setTextSize(2); display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(10, 8); display_.println("GAME OVER"); display_.setTextSize(1);
    display_.setCursor(10, 31); display_.printf("%s  S:%d  HI:%d", title, score, best);
    display_.setCursor(10, 46); display_.println("OK=Ulang"); display_.display();
  }
};

MiniConsole consoleApp;

void setup() { consoleApp.begin(); }
void loop() { consoleApp.update(); }