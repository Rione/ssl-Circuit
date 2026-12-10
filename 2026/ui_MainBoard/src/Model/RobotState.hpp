#pragma once
#include <Arduino.h>

enum TabMode : uint8_t {
  TAB_SENSOR = 0,
  TAB_TEST = 1
};

enum CapStatusMode : uint8_t {
  CAP_SAFE = 0,       // 未充電・安全
  CAP_CHARGING = 1,   // 充電中（赤）
  CAP_READY = 2,      // 満充電・高電圧（赤または緑）
  CAP_DISCHARGING = 3 // 放電中（赤枠・文字）
};

enum ImuStatusMode : uint8_t {
  IMU_LEVEL = 0,   // 水平・正常
  IMU_TILT  = 1,   // 傾き・スタック
  IMU_SHOCK = 2,   // 衝突・衝撃検知
  IMU_ERROR = 3    // 通信エラー・未接続
};

enum DirtyFlag : uint8_t {
  DIRTY_NONE    = 0,
  DIRTY_HEADER  = 1 << 0, // バッテリー、4輪通信状態
  DIRTY_SIDEBAR = 1 << 1, // タブ選択、チャージ状態、E-STOP
  DIRTY_MAIN    = 1 << 2, // メインエリア (Sensor / Test の中身)
  DIRTY_ALL     = DIRTY_HEADER | DIRTY_SIDEBAR | DIRTY_MAIN
};

struct MotorState {
  bool ok = true;
  float velocity = 0.0f; // rad/s
};

struct ImuState {
  bool ok = true;
  ImuStatusMode status = IMU_LEVEL;
  float pitch = 0.0f;    // 前後傾き角度 [deg] (-90〜+90)
  float roll = 0.0f;     // 左右傾き角度 [deg] (-90〜+90)
  float accelG = 1.00f;  // 合成加速度 [G] (通常 1.00G)
  int8_t dotOffsetX = 0; // 水準器ドット変位 (-18〜+18)
  int8_t dotOffsetY = 0; // 水準器ドット変位 (-18〜+18)
};

struct RobotState {
  // --- 電源・安全系 (Tier 1 & 2) ---
  float batteryVoltage = 16.18f;
  int batteryPercent = 78;

  bool capCharging = false;     // STM32からの充電フラグ (chargeState)
  uint8_t capPercent = 0;       // キャパシタ充電率 0〜100%
  bool isDischarging = false;   // 放電コマンド実行中フラグ
  uint32_t dischargeStartTime = 0;

  // --- センサー系 (Tier 3) ---
  bool ballDetected = true;     // ボール検知
  MotorState motors[4];         // 4輪モーター
  ImuState imu;                 // 加速度/IMU (ミニ水準器・姿勢)

  // --- UI操作・テスト状態 ---
  TabMode currentTab = TAB_SENSOR;

  bool dribblerOn = false;
  bool isMotorTesting = false;
  uint32_t motorTestStartTime = 0;
  int motorTestRemainingSec = 0;

  uint32_t kickFeedbackTime = 0;
  uint32_t chipFeedbackTime = 0;
  bool eStopTriggered = false;

  // --- STM32送信キュー ---
  uint8_t sendMode = 0;
  uint8_t sendEmergencyStop = 0;
  uint8_t sendChargeState = 0;
  uint8_t sendTestCommand = 0;

  // --- 描画制御 ---
  bool isDirty = true; // 状態変化があったらtrueにし、再描画完了後にfalseにする
  uint8_t dirtyFlags = DIRTY_ALL; // エリア別更新フラグ

  void markDirty(uint8_t flags) {
    dirtyFlags |= flags;
    isDirty = true;
  }

  // キャパシタの現在の総合ステータスを計算
  CapStatusMode getCapStatus() const {
    if (isDischarging) {
      return CAP_DISCHARGING;
    }
    if (capCharging) {
      return CAP_CHARGING;
    }
    if (capPercent >= 90) {
      return CAP_READY;
    }
    return CAP_SAFE;
  }

  // キック操作がロックされているか (放電中のみ不可)
  bool isKickLocked() const {
    return isDischarging;
  }
};
