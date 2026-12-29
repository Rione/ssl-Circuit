#ifndef BLDC_H_
#define BLDC_H_

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "config.h"
#include "flash.h"
#include "main.h"
#include "mymath.h"
#include "pwm_out.h"
#include "timer.h"

#define MAX_DUTY 0.99f                     // 最大デューティ比
#define MIN_DUTY 0.01f                     // 最小デューティ比
#define MAX_ADC_VAL 4095                   // ADCの最大値(12bit)
#define SPEED_LPF 0.5f                     // 角速度のローパスフィルタ係数
#define SPEED_LPF_INV 0.5f                 // (1.0 - SPEED_LPF) 事前計算値
#define SPEED_MEAS_MIN_DT 0.005f           // 速度計測の最小サンプリング間隔 [s]（量子化ノイズ低減）
#define K_SPEED_FF 0.052f                  // 速度フィードフォワードゲイン [V/(rad/s)] (=60/(Kv×2π), Kv=185rpm/V)
#define K_FRICTION_FF 0.25f                // 静止摩擦補償フィードフォワード電圧 [V] (要実機調整)
#define FRICTION_FF_DEADBAND 0.5f          // 摩擦補償を有効にする目標角速度しきい値 [rad/s] (ゼロ点でのチャタリング防止)
#define AMP_LPF_COEF 0.5f                  // 振幅ローパスフィルタ係数
#define AMP_VOLT_LPF_COEF 0.5f             // 電圧振幅ローパスフィルタ係数
#define K_ADV 0.01f                        // 進角ゲイン (フラッシュの較正が世代 2 でない基板)
#define ADV_LIMIT 1.5f                     // 進角の上限 [rad] (同上)
// フラッシュの較正が世代 2 (BLDC_CALIB_GEN2) の基板の既定の値。直した式の較正と組で使う。
// 15 番機の床で、横の加速の 左 ÷ 右 が 0.836 → 1.058 になった組 (ssl-RAVEN-Alula lab 2026-12-23-fw-lr-fix-switch-floor の設定 3)。
// 世代 2 では、角度の読みの飛びも捨てる (捨てないと、進角を上げたぶん失速しやすい)
#define K_ADV_GEN2 0.012f
#define ADV_LIMIT_GEN2 2.2f
// 角度の読みの飛びを捨てるとき、直前の角度と速さから見込む角度とこれより違う読みは捨てて、見込みの角度を使う。
// 100 us に角度が進む量は 200 rad/s でも 0.02 rad で、見込みとの差は加速中でも 0.01 rad に満たない
#define ANGLE_JUMP_LIMIT 0.1f              // [rad] (機械角)
#define ANGLE_JUMP_HOLD_US 5000u           // 続けて捨てる時間の上限。超えたら読みのほうを信じる
#define LOW_SPEED_GAIN_THRESHOLD 20.0f     // 速度ゲインスケジューリングのしきい値 [rad/s] (要実機調整)
#define LOW_SPEED_GAIN_MAX 5.0f            // 速度0付近でのkp/ki倍率 (要実機調整)
#define ADC2RADIAN 0.0015339807878856412f  // AC値をラジアンに変換する係数(2π/4096)

typedef struct {
  uint32_t max_encoder_val;    // エンコーダーの最大値
  uint32_t min_encoder_val;    // エンコーダーの最小値
  float encoder_offset_theta;  // エンコーダーのオフセット値
  uint32_t id;                 // モーターID (1-4)。位置を変えない (Wing のブートローダーも読む)
  // 較正の世代。BLDC_CALIB_GEN2 は、直した式 (低速用のローパスフィルタを通さない角度) の BLDC_SetEncoder で
  // 測ったオフセット。この欄が無かったころの基板は、消去したままの 0xFFFFFFFF (世代なし) と読める
  uint32_t calib_gen;
} BLDCFlashData;

#define BLDC_CALIB_GEN2 2u
// MainBoard へ返す状態バイトの bit3: フラッシュの較正が世代 2。MainBoard は、この車輪の電圧の表を世代 2 のものにする
// (MainBoard_V26_2 の src/control/wheel_voltage.c)。bit0〜2 は今までどおり (mode≠0・電源電圧範囲外・過熱)
#define BLDC_STATUS_GEN2 0x08u

typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float prev_error;
  float d_term;
  float d_lpf;
  float output_limit;
} PIDController;

typedef struct {
  uint32_t id;                 // モーターID (1-4)
  float dt;                    // 制御周期 [s]
  float amp;                   // 電圧振幅 [0 to 1]
  float amp_volt;              // 電圧振幅 [v]
  float encoder_offset_theta;  // エンコーダオフセット値
  uint16_t max_encoder_val;
  uint16_t min_encoder_val;
  float mech_theta;         // 機械角度 [rad]
  float elec_theta;         // 電気角度 [rad]
  float angular_speed;      // 角速度 [rad/s]
  float angular_accel;      // 角加速度 [rad/s^2]
  uint8_t pole_pairs;       // 極対数 (磁石の数/2)
  PIDController speed_pid;  // 角速度制御用PID
} SensoredVectorControl;

void BLDC_Init(bool do_set_encoder, uint32_t id, uint16_t* encoder_val);
void BLDC_Stop();
void BLDC_ForceLowSide(void);
void BLDC_OpenLoopDrive(float amp, float freq);
void BLDC_SensoredVectorControlDrive(uint16_t encoder_value, float supply_volt);
void BLDC_AngularSpeedControl(float target_angular_speed);
void BLDC_VoltageControl(float target_volt);

float BLDC_GetAngularSpeed(void);
// フラッシュの較正が世代 2 か (既定の値と、状態バイトの BLDC_STATUS_GEN2 を決める)
bool BLDC_IsCalibGen2(void);
// ふだんの進角のゲインと上限 (世代で決まる)
float BLDC_DefaultKAdv(void);
float BLDC_DefaultAdvLimit(void);
// 進角・その上限・読みの飛びを捨てるかを、世代で決まるふだんの値にする (起動のときと、試験で変えた後)
void BLDC_ApplyDefaults(void);
float BLDC_GetAngularAccel(void);
float BLDC_GetMechTheta(void);
float BLDC_GetElecTheta(void);
float BLDC_GetAmpVolt(void);
uint32_t BLDC_GetId(void);

#if WHEEL_DIAG
uint32_t BLDC_DiagGetMax(void);
uint32_t BLDC_DiagGetMin(void);
float BLDC_DiagGetOffset(void);
float BLDC_DiagRawTheta(uint16_t encoder_val);
void BLDC_DiagSet(float offset, uint32_t enc_max, uint32_t enc_min, float k_adv, float adv_limit);
void BLDC_DiagCalib(uint16_t* encoder_val);
#endif

#endif  // BLDC_H_
