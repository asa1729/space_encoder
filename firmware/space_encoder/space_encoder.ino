#include <ArduinoBLE.h>
#include "Arduino_LED_Matrix.h"

// ===== 設定 =====
#define ENCODER_DUMMY 1   // 1: エンコーダ未接続(ダミー値を送る) / 0: 実機

const uint8_t ENC_A = 2, ENC_B = 3;
const int  ENC_DETENTS_PER_REV = 20;                       // 1周のクリック数(部品の仕様で確認)
const int  ENC_COUNTS_PER_REV  = ENC_DETENTS_PER_REV * 4;  // 4逓倍でカウント
const int  ENC_RANGE_DEG       = 300;                      // 可動範囲(±150°)
const bool ENC_REVERSE         = false;                    // 回転方向が逆なら true
const int32_t ENC_MAX_COUNTS = (int32_t)ENC_COUNTS_PER_REV * (ENC_RANGE_DEG / 2) / 360;

// ボタン: bit0 左, 1 右, 2 低速, 3 決定, 4 予備, 5 ポーズ, 6 タイトルへ
const uint8_t BTN_COUNT = 7;
const uint8_t BTN_PINS[BTN_COUNT]    = {4, 5, 6, 7, 8, 9, 10};
const uint8_t DEBOUNCE_MS[BTN_COUNT] = {5, 5, 5, 5, 5, 10, 10};  // 細いスイッチは長め

const unsigned long MIN_INTERVAL_MS = 15;   // 送信の最短間隔(約66Hz)
const unsigned long HEARTBEAT_MS    = 250;  // 変化がなくても定期送信(取りこぼし対策)

// ===== BLE =====
#define SERVICE_UUID "6e400011-b5a3-f393-e0a9-e50e24dcca9e"
#define STATE_UUID   "6e400012-b5a3-f393-e0a9-e50e24dcca9e" // Notify: 3バイト
#define COMMAND_UUID "6e400013-b5a3-f393-e0a9-e50e24dcca9e" // Write : 表示コマンド

BLEService gameService(SERVICE_UUID);
// 状態パケット: [0]=ボタン(bitmask) [1..2]=ダイヤル角度(int16, 0.1度単位, リトルエンディアン)
BLECharacteristic stateChar(STATE_UUID, BLERead | BLENotify, 3);
BLECharacteristic commandChar(COMMAND_UUID, BLEWrite | BLEWriteWithoutResponse, 4);

ArduinoLEDMatrix matrix;

// ===== ボタン(デバウンス) =====
uint8_t stableState = 0;
bool lastRaw[BTN_COUNT] = {false};
unsigned long lastChangeMs[BTN_COUNT] = {0};

void updateButtons(unsigned long now) {
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    bool raw = (digitalRead(BTN_PINS[i]) == LOW);   // 押下 = LOW
    if (raw != lastRaw[i]) { lastRaw[i] = raw; lastChangeMs[i] = now; }
    bool cur = (stableState >> i) & 1;
    if (raw != cur && (now - lastChangeMs[i]) >= DEBOUNCE_MS[i]) {
      if (raw) stableState |= (1 << i);
      else     stableState &= ~(1 << i);
    }
  }
}

// ===== エンコーダ(割り込み、4逓倍、範囲内にクランプ) =====
volatile int32_t encCount = 0;
volatile uint8_t encPrev = 0;
const int8_t ENC_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void encoderISR() {
  uint8_t cur = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  int32_t d = ENC_TABLE[(encPrev << 2) | cur];
  if (ENC_REVERSE) d = -d;
  int32_t v = encCount + d;
  if (v >  ENC_MAX_COUNTS) v =  ENC_MAX_COUNTS;
  if (v < -ENC_MAX_COUNTS) v = -ENC_MAX_COUNTS;
  encCount = v;
  encPrev = cur;
}

void zeroEncoder() {
  noInterrupts(); encCount = 0; interrupts();
}

// 角度を 0.1度単位で返す(正面 = 0)
int16_t readAngleDeci() {
#if ENCODER_DUMMY
  float t = millis() / 1000.0f;
  return (int16_t)(1200.0f * sin(t * 2.0f * PI / 8.0f));   // ±120°を8秒周期で往復
#else
  noInterrupts(); int32_t c = encCount; interrupts();
  return (int16_t)(c * 3600L / ENC_COUNTS_PER_REV);
#endif
}

// ===== LEDマトリクス (12x8) =====
uint8_t frame[8][12];
uint8_t lives = 3;      // 0〜3
uint8_t power = 6;      // 0〜12
unsigned long flashUntil = 0;

void drawStatus() {      // 上2行: 残機(2x2ドット) / 下4行: パワーバー
  memset(frame, 0, sizeof(frame));
  for (uint8_t i = 0; i < lives; i++)
    for (uint8_t r = 0; r < 2; r++)
      for (uint8_t c = 0; c < 2; c++) frame[r][i * 4 + c] = 1;
  for (uint8_t x = 0; x < power; x++)
    for (uint8_t y = 4; y < 8; y++) frame[y][x] = 1;
  matrix.renderBitmap(frame, 8, 12);
}

void drawAll(bool on) {
  memset(frame, on ? 1 : 0, sizeof(frame));
  matrix.renderBitmap(frame, 8, 12);
}

void drawWaiting(bool on) {   // 接続待ち: 中央の点が点滅
  memset(frame, 0, sizeof(frame));
  if (on) { frame[3][5] = frame[3][6] = frame[4][5] = frame[4][6] = 1; }
  matrix.renderBitmap(frame, 8, 12);
}

// ===== ブラウザからのコマンド =====
//  0x10        : ダイヤルの現在位置を正面(0°)にする
//  0x20 L P    : 残機L(0〜3)、パワーP(0〜12)を表示
//  0x21        : 被弾フラッシュ
//  0x22        : 表示を消す
bool forceSend = false;

void handleCommand(const uint8_t *d, int len) {
  if (len < 1) return;
  switch (d[0]) {
    case 0x10:
      zeroEncoder(); forceSend = true; break;
    case 0x20:
      if (len >= 3) {
        lives = d[1] > 3  ? 3  : d[1];
        power = d[2] > 12 ? 12 : d[2];
        if (millis() >= flashUntil) drawStatus();
      }
      break;
    case 0x21:
      flashUntil = millis() + 150; drawAll(true); break;
    case 0x22:
      lives = 0; power = 0; drawStatus(); break;
  }
}

// ===== 状態の送信 =====
uint8_t lastSentButtons = 0xFF;
int16_t lastSentAngle = 0x7FFF;
unsigned long lastSendMs = 0;

void sendState(int16_t angle, unsigned long now) {
  uint8_t buf[3] = { stableState, (uint8_t)(angle & 0xFF), (uint8_t)((angle >> 8) & 0xFF) };
  stateChar.writeValue(buf, 3);
  lastSentButtons = stableState;
  lastSentAngle = angle;
  lastSendMs = now;
  forceSend = false;
}

bool wasConnected = false;
bool lastBlink = false;

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < BTN_COUNT; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);

#if !ENCODER_DUMMY
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  encPrev = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
#endif

  matrix.begin();

  if (!BLE.begin()) {
    Serial.println("BLE init failed");
    while (1);
  }
  BLE.setLocalName("SpaceEncoder");
  BLE.setAdvertisedService(gameService);
  BLE.setConnectionInterval(0x0006, 0x000C);   // 7.5〜15ms(希望値。最終的には接続側が決める)
  gameService.addCharacteristic(stateChar);
  gameService.addCharacteristic(commandChar);
  BLE.addService(gameService);
  uint8_t init[3] = {0, 0, 0};
  stateChar.writeValue(init, 3);
  BLE.advertise();
  Serial.println("Advertising as SpaceEncoder");
}

void loop() {
  BLE.poll();
  unsigned long now = millis();
  updateButtons(now);

  if (BLE.connected()) {
    if (!wasConnected) {
      wasConnected = true;
      forceSend = true;
      drawStatus();
      Serial.println("Connected");
    }
    if (commandChar.written()) handleCommand(commandChar.value(), commandChar.valueLength());
    if (flashUntil && now >= flashUntil) { flashUntil = 0; drawStatus(); }

    int16_t angle = readAngleDeci();
    bool changed = (stableState != lastSentButtons) || (angle != lastSentAngle);
    bool heartbeat = (now - lastSendMs) >= HEARTBEAT_MS;
    if ((forceSend || changed || heartbeat) && (now - lastSendMs) >= MIN_INTERVAL_MS) {
      sendState(angle, now);
    }
  } else {
    if (wasConnected) {
      wasConnected = false;
      Serial.println("Disconnected");
      BLE.advertise();               // 切断後に再び検出されるようにする
    }
    bool blink = ((now / 500) % 2) == 0;
    if (blink != lastBlink) { lastBlink = blink; drawWaiting(blink); }
  }
}
