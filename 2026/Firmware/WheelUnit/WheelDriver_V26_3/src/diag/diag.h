#ifndef DIAG_H_
#define DIAG_H_

// 車輪を浮かせた試験 (make DIAG=1 のときだけ入る)。DAPLink から RAM の diag を書いて動かす。
//  - 命令が無い間は、ふだんのファームと同じ動き (MainBoard の指令に従う)
//  - 試験の間だけ、MainBoard の指令 0 の代わりにこの試験の電圧をかける
//  - heartbeat が 1 秒変わらない (線が抜けた・PC が止まった) ときは自分で止まる
//  - フラッシュには書かない
// ssl-RAVEN-Alula lab 2026-12-23-fw-encoder-offset-r15

#include <stdbool.h>
#include <stdint.h>

#ifndef WHEEL_DIAG
#define WHEEL_DIAG 0
#endif

#define DIAG_MAGIC 0x31474457u  // "WDG1"
#define DIAG_MAX_STEP 16
#define DIAG_MAX_TRACE 2400
#define DIAG_TRACE_MS 5
#define DIAG_POLES 8

enum { DIAG_CMD_NONE = 0, DIAG_CMD_SPEED = 1, DIAG_CMD_CALIB = 2 };
enum { DIAG_IDLE = 0, DIAG_RUNNING = 1, DIAG_DONE = 2, DIAG_ABORTED = 3 };
enum {
  DIAG_REASON_NONE = 0,
  DIAG_REASON_PC = 1,         // PC が止めた
  DIAG_REASON_HEARTBEAT = 2,  // PC からの合図が途切れた
  DIAG_REASON_OVERSPEED = 3,
  DIAG_REASON_TEMP = 4,
  DIAG_REASON_SUPPLY = 5,  // 電源電圧の範囲外・ゲートドライバの準備ができていない
  DIAG_REASON_FAULT = 6,   // STSPIN32G4 のフォルト
  DIAG_REASON_MAINBOARD = 7,  // MainBoard から 0 でない指令が来た (人が動かそうとしている)
  DIAG_REASON_PARAM = 8
};

// 並びは PC の道具 (tools/bench.py の Shared) と同じにする。全部 4 バイトの項目で、最後の trace だけ int16
typedef struct {
  uint32_t magic;
  uint32_t size;
  // PC → 板
  uint32_t cmd_seq;    // 1 つ進めると cmd を始める
  uint32_t cmd;        // DIAG_CMD_*
  uint32_t abort;      // 0 以外で止める
  uint32_t heartbeat;  // 動いている間、進め続ける
  float k_adv;         // 進角 [rad/(rad/s)]
  float adv_limit;     // 進角の上限 [rad]
  float offset;        // エンコーダのオフセット [機械角 rad]
  uint32_t enc_max;    // エンコーダの最大値・最小値 (オフセットと同じ較正のもの)
  uint32_t enc_min;
  uint32_t n_step;
  uint32_t settle_ms;   // 電圧を変えてから平均を始めるまで
  uint32_t measure_ms;  // 平均を取る長さ
  float volt[DIAG_MAX_STEP];
  int32_t pre_poles;  // 較正の前に進めておく極の数 (始めの角度を変える)
  float dir;          // 較正で回す向き (+1 は今の較正と同じ、-1 は逆)
  // 板 → PC
  uint32_t state;
  uint32_t done_seq;
  uint32_t reason;
  uint32_t step_now;
  uint32_t encoder;
  float supply_volt;
  float temperature;
  float angular_speed;
  uint32_t flash_max, flash_min;
  float flash_offset;
  uint32_t flash_id;
  float speed[DIAG_MAX_STEP];      // エンコーダの角度の進みから [rad/s]
  float speed_fw[DIAG_MAX_STEP];   // MainBoard に送る速さの平均 [rad/s]
  float step_supply[DIAG_MAX_STEP];
  float temp_max;
  float supply_min;
  uint32_t cal_max, cal_min;
  float cal_old;  // 今の較正の式のオフセット [機械角 rad]
  float cal_raw;  // 直した式のオフセット [機械角 rad]
  float cal_old_pole[DIAG_POLES];
  float cal_raw_pole[DIAG_POLES];
  uint32_t n_trace;
  int16_t trace[DIAG_MAX_TRACE];  // 回転数 ×100 [rad/s]、DIAG_TRACE_MS ごと
} DiagShared;

#if WHEEL_DIAG
extern volatile DiagShared diag;

void Diag_Init(void);
// 毎周期呼ぶ。試験の電圧をかけるときだけ true を返し、*volt に入れる
bool Diag_Update(uint16_t* encoder_val, float supply_volt, float temperature, bool drive_ok, bool fault, bool mainboard_cmd, float* volt);
// 較正の中 (1 ms ごと) から呼ぶ。止めるべきなら true
bool Diag_CalibShouldStop(void);
#endif

#endif  // DIAG_H_
