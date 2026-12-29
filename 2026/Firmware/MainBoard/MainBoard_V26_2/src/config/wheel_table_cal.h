#ifndef WHEEL_TABLE_CAL_H_
#define WHEEL_TABLE_CAL_H_

// 機体ごとの電圧の表 (車輪を浮かせて一定の電圧をかけたときの定常の回転数)。較正が世代 2 の車輪に使う
// (wheel_voltage.c)。車輪ごとのばらつきを機体ごとに持つためのもので、セクター 7 (CommonLib-C/flash/flash.h の
// ユーザー領域) の 0x194 に保存する。保存した表が無いか壊れていれば、世代 2 用の共通の表を使う。
//
// セクター 7 の先頭 0x200 byte の割り当て:
//   0x000 IMU の較正値 (imu.c)   0x100 調整値 (volt_tune.c)
//   0x180 電池の換算 (ssl-RAVEN-Wing の firmware/mainboard-2026 の batt_cal.c。このリポジトリには無いが、場所を空けておく)
//   0x194 この表 (108 byte、0x200 まで)
// IMU の較正値と調整値を保存する処理は、先頭 0x200 byte を読んで自分の分だけ差し替えて書き直すので、
// この表は消えない。書き込むのは tools/set-wheel-table.sh (ST-LINK・DAPLink)。

#include <stdbool.h>
#include <stdint.h>

#include "wheel_voltage.h"

#define WHEEL_TABLE_CAL_FLASH_OFFSET 0x194U
#define WHEEL_TABLE_CAL_MAGIC 0x32425457U  // "WTB2"
#define WHEEL_TABLE_CAL_VERSION 1U
#define WHEEL_TABLE_CAL_SCALE 0.01f      // 保存した値 1 あたりの回転数 [rad/s]
#define WHEEL_TABLE_CAL_MAX_RAW 20000    // 200 rad/s

// 表の各点の回転数を電圧で割った値の範囲 [rad/s/V]。ssl-RAVEN-Wing の internal/wheelparams (MinRadSPerVolt・
// MaxRadSPerVolt) と同じ。小さすぎる表で走らせると、車輪に強い電圧がかかって急に回る
#define WHEEL_TABLE_CAL_MIN_RADPS_PER_VOLT 20.0f
#define WHEEL_TABLE_CAL_MAX_RADPS_PER_VOLT 45.0f

// フラッシュに保存する形 (108 byte)。回転数は rad/s × 100。車輪 0〜3 の順に、正転 6 点・逆転 6 点 (逆転も正の数)。
// 電圧の刻みは wheel_voltage.c の表と同じ。ssl-RAVEN-Wing の車輪の値のパケット (0x1B) と同じ並び
typedef struct {
  uint32_t magic;    // WHEEL_TABLE_CAL_MAGIC
  uint32_t version;  // WHEEL_TABLE_CAL_VERSION
  int16_t omega[4][2][WHEEL_VOLT_TABLE_N];
  uint32_t checksum;  // WheelTableCal_Checksum
} WheelTableCalFlashBlock;

// フラッシュから読む。正しい表が保存されていればその表を、無ければ NULL を返す。
const WheelVoltTable* WheelTableCal_Load(void);
uint32_t WheelTableCal_Checksum(const WheelTableCalFlashBlock* b);
// b が正しければ out に入れて true。volt は表の電圧の刻み (WHEEL_VOLT_TABLE_N 個)
bool WheelTableCal_Parse(const WheelTableCalFlashBlock* b, const float* volt, WheelVoltTable* out);

#endif
