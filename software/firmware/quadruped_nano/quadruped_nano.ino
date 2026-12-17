/*
* ミニ四脚歩行ロボット ファームウェア (Arduino Nano 互換機 + PCA9685)
*
* Nano compile on 2026-12-17 for arduino:avr:nano, with gait smoothing, IMU
* sample buffer initialization, and millis() wrap handling, used 15,934 of
* 30,720 bytes of Flash (51%) and 841 of 2,048 bytes of static SRAM (41%).
* Built with Arduino CLI 1.6.0, arduino:avr 1.8.8, Adafruit BusIO 1.17.4,
* and Adafruit PWM Servo Driver Library 3.0.3.
*
* フラッシュ書き込みと実機動作の確認は未実施 (docs/BRINGUP.md の Stage A)。
*
* シリアルコマンド (9600 bps, 改行終端): 起動時は歩行せず中立姿勢で保持する。
*   n = 中立姿勢, c = 全サーボ raw 90°, s <ch> <deg> = 個別サーボ指定,
*   g = 歩行の開始/停止トグル, p = 姿勢ログの開始/停止トグル,
*   u <stride> <duty> <turn> = 歩容パラメータ変更 (再起動で既定値に戻る),
*   i = PCA9685 状態表示, ? = ヘルプ表示。校正手順は docs/BRINGUP.md。
*
* 依存ライブラリ: Adafruit PWM Servo Driver Library
* (ライブラリマネージャからインストール。Wire は標準ライブラリ)
*
* 構成: Nano --(I2C)--> PCA9685 --(PWM)--> MG90S x8
*       Nano --(I2C)--> MPU-6050 (任意。未接続でも動作する。docs/POSTURE.md)
* 歩容パラメータと計算式は PC 側 gait.cpp / leg_ik.cpp と同一。
* パラメータを変更したら C++ 側 (GaitConfig) と揃えること。
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ===================== パラメータ (ここに集約) =====================
// 脚寸法 [mm] (leg_ik.hpp の LegGeometry と同じ)
const float L1 = 50.0; // 上リンク
const float L2 = 60.0; // 下リンク

// 歩容 (gait.hpp の GaitConfig と同じ)
const float HIP_HEIGHT = 95.0; // 股関節高さ = 足先 z [mm]
const float STRIDE = 36.0; // 足先の前後移動量 [mm]
const float STEP_HEIGHT = 14.0; // 足上げ高さ [mm]
const float DUTY = 0.5; // 支持期の割合 (トロット)
const float DIRECTION = 1.0; // +1: 前進, -1: 後退
const float TURN = 0.0; // -1..+1: 左右のストライド倍率 (gait.hpp の turn と同じ)。左脚 x(1-TURN), 右脚 x(1+TURN)
const unsigned long CYCLE_MS = 1600; // 1周期の時間 [ms] (ゆっくり)
// millis() は 2^32 ms で 0 に戻る。2^32 は CYCLE_MS の倍数ではないため、
// 折り返しごとに位相をこの量だけ進めて歩容位相を連続に保つ。
const uint32_t MILLIS_WRAP_PHASE_MS = (uint32_t)((4294967296ULL) % CYCLE_MS);
const unsigned long UPDATE_MS = 20; // サーボ更新間隔 [ms]
const unsigned long BLEND_MS = 500; // Smoothstep duration from the first gait tick

// PWM (PCA9685, 50Hz)
const int PWM_FREQ = 50;
const int PULSE_MIN_US = 500; // 0 deg
const int PULSE_MAX_US = 2500; // 180 deg

// サーボ変換の校正 (実機で詰める。gait.hpp の *_offset / *_dir に対応)
const float SERVO_CENTER = 90.0;

// 脚の定義: 0=FL(前左), 1=FR(前右), 2=RL(後左), 3=RR(後右)
const float PHASE_OFFSET[4] = {0.0, 0.5, 0.5, 0.0}; // トロット (対角ペア)
const int HIP_DIR[4] = {1, 1, 1, 1};
const int KNEE_DIR[4] = {1, 1, 1, 1};
const float HIP_OFFSET[4] = {0.0, 0.0, 0.0, 0.0};
const float KNEE_OFFSET[4] = {-25.0, -25.0, -25.0, -25.0};
const int CH_HIP[4] = {0, 2, 4, 6}; // PCA9685 チャンネル
const int CH_KNEE[4] = {1, 3, 5, 7};

// MPU-6050 (PCA9685 と同じ I2C バス。レンジは起動時の既定値のまま)
const uint8_t IMU_ADDR = 0x68; // AD0 = low
const float ACCEL_LSB_PER_G = 16384.0; // +/-2 g
const float GYRO_LSB_PER_DPS = 131.0; // +/-250 deg/s
const float FILTER_ALPHA = 0.98; // posture.hpp の ComplementaryFilter と同じ
const unsigned long LOG_MS = 200; // 姿勢ログの出力間隔 [ms]

// ===================== 実装 =====================
// 実行時の歩容パラメータ (u コマンドで変更。起動時は上の既定値)
struct GaitParams { float stride, duty, turn; };
GaitParams gait = {STRIDE, DUTY, TURN};
GaitParams blendFrom, pending;
float servoCmd[8], blendFromPose[8];
uint32_t blendStartMs;
bool gaitRunning = false;
bool blending = false, fromIsGait, blendClockStarted, pendingValid;

void startBlend(bool sourceIsGait) {
    fromIsGait = sourceIsGait;
    blending = true;
    blendClockStarted = false;
}

void changeGait(const GaitParams &params) {
    if (gaitRunning) {
        blendFrom = gait;
        startBlend(true);
    }
    gait = params;
}

void stopGait() {
    gaitRunning = blending = false;
    if (pendingValid) gait = pending;
    pendingValid = false;
}

float blendWeight(uint32_t now) {
    if (!blending) return 1.0f;
    if (!blendClockStarted) {
        blendStartMs = now;
        blendClockStarted = true;
    }
    const uint32_t elapsed = now - blendStartMs;
    if (elapsed >= BLEND_MS) return 1.0f;
    const float s = elapsed / (float)BLEND_MS;
    return s * s * (3.0f - 2.0f * s);
}

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
bool pcaBootPresent = false;
uint16_t pcaWriteFailures = 0;
int8_t pcaLastFailedChannel = -1;

float clampServoAngle(float deg) {
    if (deg < 0.0f) return 0.0f;
    if (deg > 180.0f) return 180.0f;
    return deg;
}

void setServoAngle(int ch, float deg) {
deg = clampServoAngle(deg);
servoCmd[ch] = deg;
float us = PULSE_MIN_US + (PULSE_MAX_US - PULSE_MIN_US) * deg / 180.0;
int counts = (int)(us * 4096.0 * PWM_FREQ / 1000000.0);
if (pwm.setPWM(ch, 0, counts) != 0) {
if (pcaWriteFailures < UINT16_MAX) pcaWriteFailures++;
pcaLastFailedChannel = ch;
}
}

// 足先軌跡: gait.cpp の foot_position と同じ (支持期=直線, 遊脚期=楕円の上半分)
// phase は [0,1)、戻り値は股関節基準の (x, z) [mm]、z は下方 +
// stride は脚ごとの実効ストライド (旋回時は左右で異なる)
void footPosition(float phase, float stride, float duty, float &x, float &z) {
float u = phase - floor(phase);
float half = stride / 2.0;
float lift;
if (u < duty) {
x = half - stride * (u / duty);
lift = 0.0;
} else {
float v = (u - duty) / (1.0 - duty);
x = -half * cos(PI * v);
lift = STEP_HEIGHT * sin(PI * v);
}
x *= DIRECTION;
z = HIP_HEIGHT - lift;
}

// 逆運動学: leg_ik.cpp の inverse_kinematics と同じ (elbow_sign=+1, 膝後ろ配置)
// 到達不能の場合はリーチ内に丸める (実機保護のため例外ではなくクランプ)
void inverseKinematics(float x, float z, float &a1deg, float &a2deg) {
float r = sqrt(x * x + z * z);
float maxR = L1 + L2 - 0.01;
if (r > maxR) { x *= maxR / r; z *= maxR / r; r = maxR;}
float cosA2 = (x * x + z * z - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
if (cosA2 > 1.0) cosA2 = 1.0;
if (cosA2 < -1.0) cosA2 = -1.0;
float a2 = acos(cosA2);
float a1 = atan2(x, z) - atan2(L2 * sin(a2), L1 + L2 * cos(a2));
a1deg = a1 * 180.0 / PI;
a2deg = a2 * 180.0 / PI;
}

void legAngles(int leg, float basePhase, const GaitParams &params, float &hip, float &knee) {
    float x, z, a1, a2;
    bool right = (leg == 1 || leg == 3); // FR, RR
    float stride = params.stride * (right ? (1.0 + params.turn) : (1.0 - params.turn));
    footPosition(basePhase + PHASE_OFFSET[leg], stride, params.duty, x, z);
    inverseKinematics(x, z, a1, a2);
    hip = SERVO_CENTER + HIP_DIR[leg] * a1 + HIP_OFFSET[leg];
    knee = SERVO_CENTER + KNEE_DIR[leg] * a2 + KNEE_OFFSET[leg];
}

float mixServoAngle(float from, float to, float weight) {
    from = clampServoAngle(from);
    to = clampServoAngle(to);
    return from + (to - from) * weight;
}

void updateLeg(int leg, float basePhase, float weight) {
    float hip, knee;
    legAngles(leg, basePhase, gait, hip, knee);
    if (weight < 1.0f) {
        float fromHip, fromKnee;
        if (fromIsGait) {
            legAngles(leg, basePhase, blendFrom, fromHip, fromKnee);
        } else {
            fromHip = blendFromPose[CH_HIP[leg]];
            fromKnee = blendFromPose[CH_KNEE[leg]];
        }
        hip = mixServoAngle(fromHip, hip, weight);
        knee = mixServoAngle(fromKnee, knee, weight);
    }
    setServoAngle(CH_HIP[leg], hip);
    setServoAngle(CH_KNEE[leg], knee);
}

// ===================== 姿勢推定 (MPU-6050) =====================
bool imuPresent = false;
bool postureLogging = false;
bool postureFresh = false; // 前回のログ出力以降に有効なサンプルがあったか
float pitchDeg = 0.0; // + で機首下げ
float rollDeg = 0.0; // + で左側上げ

bool imuWrite(uint8_t reg, uint8_t value) {
Wire.beginTransmission(IMU_ADDR);
Wire.write(reg);
Wire.write(value);
return Wire.endTransmission() == 0;
}

// reg から len バイト読む。失敗や不足があれば false (buf は使わないこと)
bool imuRead(uint8_t reg, uint8_t *buf, uint8_t len) {
Wire.beginTransmission(IMU_ADDR);
Wire.write(reg);
if (Wire.endTransmission(false) != 0) return false;
if (Wire.requestFrom(IMU_ADDR, len) != len) return false;
for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
return true;
}

void initImu() {
uint8_t id = 0;
if (!imuRead(0x75, &id, 1) || id != 0x68) return; // WHO_AM_I
if (!imuWrite(0x6B, 0x00)) return; // PWR_MGMT_1: スリープ解除
delay(100); // ジャイロの起動待ち
imuPresent = true;
}

int16_t toInt16(const uint8_t *p) {
return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

// 相補フィルタ: posture.cpp の accel_tilt / ComplementaryFilter::update と同じ
// (Arduino ビルドは PC 側モジュールをリンクできないためここに写している)
// 機体座標は x 前, y 左, z 上。センサは軸を揃えて搭載する (docs/POSTURE.md)
void updatePosture() {
static unsigned long lastRead = 0;
static unsigned long lastSample = 0;
unsigned long now = millis();
if (!imuPresent || now - lastRead < UPDATE_MS) return;
lastRead = now;

uint8_t b[14] = {}; // accel xyz, temp, gyro xyz (各 2 バイト)
if (!imuRead(0x3B, b, sizeof(b))) return; // 失敗したサンプルは使わない
float ax = toInt16(b) / ACCEL_LSB_PER_G;
float ay = toInt16(b + 2) / ACCEL_LSB_PER_G;
float az = toInt16(b + 4) / ACCEL_LSB_PER_G;
// 全軸ゼロは実測ではあり得ない (センサが再起動してスリープ中など)
if (ax == 0.0 && ay == 0.0 && az == 0.0) return;
float rollRate = toInt16(b + 8) / GYRO_LSB_PER_DPS; // gx
float pitchRate = toInt16(b + 10) / GYRO_LSB_PER_DPS; // gy

float dt = (now - lastSample) / 1000.0;
if (dt > 0.1) dt = UPDATE_MS / 1000.0; // 初回や欠落後は公称周期を使う
lastSample = now;

float accelPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
float accelRoll = atan2(ay, az) * 180.0 / PI;
pitchDeg = FILTER_ALPHA * (pitchDeg + pitchRate * dt) + (1.0 - FILTER_ALPHA) * accelPitch;
rollDeg = FILTER_ALPHA * (rollDeg + rollRate * dt) + (1.0 - FILTER_ALPHA) * accelRoll;
postureFresh = true;
}

void logPosture() {
static unsigned long lastLog = 0;
unsigned long now = millis();
if (!postureLogging || !postureFresh || now - lastLog < LOG_MS) return;
lastLog = now;
postureFresh = false; // 読めていない間は古い値を出力しない
Serial.print("P ");
Serial.print(pitchDeg);
Serial.print(" R ");
Serial.println(rollDeg);
}

// ===================== シリアル校正モード =====================
void setNeutralPose() {
for (int leg = 0; leg < 4; leg++) {
float a1, a2;
inverseKinematics(0.0, HIP_HEIGHT, a1, a2);
float hip = SERVO_CENTER + HIP_DIR[leg] * a1 + HIP_OFFSET[leg];
float knee = SERVO_CENTER + KNEE_DIR[leg] * a2 + KNEE_OFFSET[leg];
setServoAngle(CH_HIP[leg], hip);
setServoAngle(CH_KNEE[leg], knee);
}
}

void setAllCenter() {
for (int ch = 0; ch < 8; ch++) setServoAngle(ch, SERVO_CENTER);
}

void printHelp() {
Serial.println(F("cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, p=posture log on/off, u <stride> <duty> <turn>=gait params, i=PCA9685 status, ?=help"));
}

void printPcaStatus() {
Serial.print(F("pca9685 boot="));
Serial.print(pcaBootPresent ? F("present") : F("absent"));
Serial.print(F(" write_failures="));
Serial.print(pcaWriteFailures);
Serial.print(F(" last_channel="));
Serial.println(static_cast<int>(pcaLastFailedChannel));
}

// 空白で区切られた数値を 1 つ読み、[lo, hi] 内なら true。p は読んだ分だけ進む
// (AVR の sscanf は標準では %f に対応しないため strtod を使う)
bool parseInRange(const char *&p, float lo, float hi, float &out) {
if (*p != ' ') return false;
char *end;
out = strtod(p, &end);
if (end == p) return false;
p = end;
return out >= lo && out <= hi; // NaN もここで弾かれる
}

// args は "s" より後ろ。ch (0-7) と有限の deg を読めたら true。deg の範囲はここでは見ない
// (setServoAngle が 0-180 に丸める)。受け付ける入力は従来の "%d %f" 書式と同じで、
// 先頭と間の空白は読み飛ばし、deg の後ろは見ない (AVR の sscanf は標準では %f 非対応のため strtol/strtod)
bool parseServoArgs(const char *args, int &ch, float &deg) {
char *end;
long c = strtol(args, &end, 10);
if (end == args || c < 0 || c >= 8) return false;
const char *p = end;
float d = strtod(p, &end);
if (end == p) return false;
// NaN は比較が常に偽で 0-180 の丸めを素通りするため、inf (float に収まらない値を含む) と共に拒否する
if (isnan(d) || isinf(d)) return false;
ch = (int)c;
deg = d;
return true;
}

void printGaitUsage() {
Serial.println("usage: u <stride 10-60> <duty 0.4-0.75> <turn -0.6..0.6>");
}

// args は "u" より後ろ。3 つとも正しいときだけ反映する
void setGaitParams(const char *args) {
float stride, duty, turn;
bool ok = parseInRange(args, 10.0f, 60.0f, stride) &&
parseInRange(args, 0.4f, 0.75f, duty) &&
parseInRange(args, -0.6f, 0.6f, turn);
while (ok && *args == ' ') args++;
if (!ok || *args != '\0') { printGaitUsage(); return; }
const GaitParams params = {stride, duty, turn};
if (blending) {
    pending = params;
    pendingValid = true;
} else {
    changeGait(params);
}
Serial.println("ok");
}

char cmdBuf[32];
int cmdLen = 0;
bool cmdTruncated = false; // 行がバッファに収まらなかった

void runCommand(char *line) {
if (line[0] == 'n') { stopGait(); setNeutralPose(); Serial.println("neutral"); }
else if (line[0] == 'c') { stopGait(); setAllCenter(); Serial.println("center"); }
else if (line[0] == 'g') {
    if (gaitRunning) {
        stopGait();
    } else {
        for (int ch = 0; ch < 8; ch++) blendFromPose[ch] = servoCmd[ch];
        gaitRunning = true;
        startBlend(false);
    }
    Serial.println(gaitRunning ? "gait on" : "gait off");
}
else if (line[0] == 's') {
int ch; float deg;
if (parseServoArgs(line + 1, ch, deg)) {
stopGait();
setServoAngle(ch, deg);
Serial.println("set");
} else { Serial.println("usage: s <ch 0-7> <deg>"); }
}
else if (line[0] == 'p') {
if (!imuPresent) { Serial.println("no imu"); return; }
postureLogging = !postureLogging;
Serial.println(postureLogging ? "log on" : "log off");
}
else if (line[0] == 'u') { setGaitParams(line + 1); }
else if (line[0] == 'i') { if (cmdLen == 1) printPcaStatus(); }
else if (line[0] == '?') { printHelp(); }
}

void pollSerial() {
while (Serial.available() > 0) {
char c = (char)Serial.read();
if (c == '\n' || c == '\r') {
if (cmdLen > 0) {
cmdBuf[cmdLen] = '\0';
// 切り詰められた u は途中の値を反映しないよう拒否する
if (cmdTruncated && cmdBuf[0] == 'u') printGaitUsage();
else runCommand(cmdBuf);
cmdLen = 0;
cmdTruncated = false;
}
} else if (cmdLen < (int)sizeof(cmdBuf) - 1) {
cmdBuf[cmdLen++] = c;
} else {
cmdTruncated = true;
}
}
}

void setup() {
Serial.begin(9600);
Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
Wire.setWireTimeout(25000, true); // バス異常で停止し続けないようにする
#endif
pcaBootPresent = pwm.begin();
pwm.setPWMFreq(PWM_FREQ);
setNeutralPose();
initImu();
printHelp();
}

// 位相基準時刻 [ms]: now を折り返し分だけ補正して CYCLE_MS で割った余り
uint32_t gaitClockMs(uint32_t now) {
static uint32_t prev = 0;
static uint32_t wrapOffset = 0; // 折り返しの累積位相ずれ [ms], [0, CYCLE_MS)
if (now < prev) wrapOffset = (wrapOffset + MILLIS_WRAP_PHASE_MS) % CYCLE_MS;
prev = now;
return (now % CYCLE_MS + wrapOffset) % CYCLE_MS;
}

void loop() {
pollSerial();
updatePosture(); // 歩行中でなくても推定を続ける
logPosture();
const uint32_t now = millis();
const uint32_t cycleMs = gaitClockMs(now); // 停止中も折り返しを検出する
if (!gaitRunning) return;
static uint32_t last = 0;
if (now - last < UPDATE_MS) return;
last = now;

const float basePhase = cycleMs / (float)CYCLE_MS;
const float weight = blendWeight(now);
for (int leg = 0; leg < 4; leg++) {
    updateLeg(leg, basePhase, weight);
}
if (blending && weight == 1.0f) {
    blending = false;
    // Write the completed target frame before promoting the latest update.
    if (pendingValid) {
        pendingValid = false;
        changeGait(pending);
    }
}
}
