#ifndef __WHEEL_VOLTAGE_H_
#define __WHEEL_VOLTAGE_H_

// 電圧制御 (疑似トルク制御) のフィードフォワードのうち、速度を保つ分:
//   V = f(輪,向き, ω*) + Vd(輪)·s(ω*)   (Vd は床の負荷分、WHEEL_VOLT_USE_LOAD_FF で有効)
// ω* [rad/s] は各輪の目標角速度。f は車輪を浮かせて一定電圧をかけたときの定常回転数の表
// (引き継ぎ文書 5.3 の測り直し) を輪ごと・向きごとに逆に引いたもの。表は輪ごとに、WheelUnit の較正の世代で
// 選ぶ (wheel_voltage.c の先頭)。加減速ぶんは omni_drive.c で機体の加速度から力の配分で足す。

#include <stdbool.h>

#define WHEEL_VOLT_TABLE_N 6  // 表の電圧の刻みの数 (0.5・1.0・1.5・2.0・3.0・4.0 V)

// WheelUnit の状態バイトの bit3: フラッシュの較正が世代 2 (直した式でやり直した較正。WheelDriver_V26_3 の
// src/bldc/bldc.h の BLDC_STATUS_GEN2 と同じ値)。世代 2 の WheelUnit は、進角 0.012・上限 2.2 rad・角度の読みの
// 飛びを捨てる、で動く。世代の欄が無い WheelUnit (今までの較正) は 0
#define WHEEL_STATUS_GEN2 0x08u

// 電圧の表 1 機体ぶん。並びは [輪][電圧]、回転数 [rad/s] (逆転も正の数)
typedef struct {
  float pos[4][WHEEL_VOLT_TABLE_N];
  float neg[4][WHEEL_VOLT_TABLE_N];
} WheelVoltTable;

// 輪 wheel (0-3) を角速度 omega_ref [rad/s] で回し続けるのに要る電圧 [V] を返す (±WHEEL_VOLT_MAX でクランプ済み)
float WheelVoltage_Feedforward(int wheel, float omega_ref);

// 輪 wheel の WheelUnit の較正が世代 2 か。呼ぶのは OmniDrive_Recv だけ。
// 世代 2 の輪には、保存した機体ごとの表 (無ければ世代 2 用の共通の表) を使う
void WheelVoltage_SetWheelGen2(int wheel, bool gen2);
// フラッシュに保存した機体ごとの表 (config/wheel_table_cal.c)。無ければ NULL。起動のときに 1 回呼ぶ
void WheelVoltage_SetSavedTable(const WheelVoltTable* table);

#endif  // __WHEEL_VOLTAGE_H_
