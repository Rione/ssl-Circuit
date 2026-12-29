#include "diag.h"

#if WHEEL_DIAG

#include <string.h>

#include "bldc.h"
#include "main.h"
#include "mymath.h"
#include "timer.h"

#define DIAG_HEARTBEAT_TIMEOUT_MS 1000
#define DIAG_OVERSPEED 200.0f     // [rad/s]
#define DIAG_OVERSPEED_MS 20
#define DIAG_TEMP_LIMIT 55.0f     // [°C] ふだんの保護 (60 °C) より手前で止める
#define DIAG_MAX_VOLT 4.0f        // [V]
#define DIAG_MAX_STEP_MS 3000

volatile DiagShared diag;

static uint32_t hb_last, hb_ms;
static uint32_t over_since_ms;
static uint32_t step_start_ms, trace_ms;
static uint32_t n_sum;
static float sum_fw, sum_supply;
static bool measuring;
static float theta_prev, theta_sum;
static Timer measure_timer;

void Diag_Init(void) {
  memset((void*)&diag, 0, sizeof(diag));
  diag.flash_max = BLDC_DiagGetMax();
  diag.flash_min = BLDC_DiagGetMin();
  diag.flash_offset = BLDC_DiagGetOffset();
  diag.flash_id = BLDC_GetId();
  diag.k_adv = BLDC_DefaultKAdv();
  diag.adv_limit = BLDC_DefaultAdvLimit();
  diag.offset = diag.flash_offset;
  diag.enc_max = diag.flash_max;
  diag.enc_min = diag.flash_min;
  diag.dir = 1;
  diag.size = sizeof(diag);
  diag.magic = DIAG_MAGIC;
}

// 試験を終え、ふだんのファームの値 (フラッシュの較正と、世代で決まる進角・読みの飛びの扱い) に戻す
static void Diag_Finish(uint32_t state, uint32_t reason) {
  BLDC_Stop();
  // 過熱・電源電圧の異常で止めた枝は BLDC_SensoredVectorControlDrive を呼ばず、PWM が最後の値のまま残って
  // モーターに直流が流れ続ける。ここで 3 相を同じ電圧に戻す
  BLDC_OpenLoopDrive(0, 0);
  BLDC_DiagSet(diag.flash_offset, diag.flash_max, diag.flash_min, BLDC_DefaultKAdv(), BLDC_DefaultAdvLimit());
  BLDC_ApplyDefaults();
  diag.reason = reason;
  diag.state = state;
  diag.done_seq = diag.cmd_seq;
}

static bool Diag_HeartbeatLost(void) {
  if (diag.heartbeat != hb_last) {
    hb_last = diag.heartbeat;
    hb_ms = HAL_GetTick();
  }
  return HAL_GetTick() - hb_ms > DIAG_HEARTBEAT_TIMEOUT_MS;
}

bool Diag_CalibShouldStop(void) {
  if (diag.abort) diag.reason = DIAG_REASON_PC;
  if (Diag_HeartbeatLost()) diag.reason = DIAG_REASON_HEARTBEAT;
  return diag.reason != DIAG_REASON_NONE;
}

static void Diag_StartStep(void) {
  step_start_ms = HAL_GetTick();
  measuring = false;
}

static bool Diag_ParamOk(void) {
  if (diag.cmd == DIAG_CMD_CALIB) return diag.pre_poles >= 0 && diag.pre_poles < 64 && (diag.dir == 1.0f || diag.dir == -1.0f);
  if (diag.cmd != DIAG_CMD_SPEED) return false;
  if (diag.n_step == 0 || diag.n_step > DIAG_MAX_STEP) return false;
  if (diag.measure_ms == 0 || diag.settle_ms + diag.measure_ms > DIAG_MAX_STEP_MS) return false;
  if (!(diag.k_adv >= 0.0f && diag.k_adv <= 0.02f)) return false;
  if (!(diag.adv_limit >= 0.0f && diag.adv_limit <= 2.5f)) return false;
  if (!(diag.offset >= -10.0f && diag.offset <= 10.0f)) return false;
  if (diag.enc_max > MAX_ADC_VAL || diag.enc_max < diag.enc_min + 2000) return false;
  for (uint32_t i = 0; i < diag.n_step; i++) {
    if (!(diag.volt[i] >= -DIAG_MAX_VOLT && diag.volt[i] <= DIAG_MAX_VOLT)) return false;
  }
  return true;
}

bool Diag_Update(uint16_t* encoder_val, float supply_volt, float temperature, bool drive_ok, bool fault, bool mainboard_cmd, float* volt) {
  diag.encoder = *encoder_val;
  diag.supply_volt = supply_volt;
  diag.temperature = temperature;
  diag.angular_speed = BLDC_GetAngularSpeed();

  if (diag.state != DIAG_RUNNING) {
    if (diag.cmd_seq == diag.done_seq) return false;
    // 始める
    diag.reason = DIAG_REASON_NONE;
    diag.step_now = 0;
    diag.n_trace = 0;
    diag.temp_max = temperature;
    diag.supply_min = supply_volt;
    hb_last = diag.heartbeat;
    hb_ms = HAL_GetTick();
    over_since_ms = 0;
    if (!Diag_ParamOk()) {
      Diag_Finish(DIAG_ABORTED, DIAG_REASON_PARAM);
      return false;
    }
    diag.state = DIAG_RUNNING;
    if (diag.cmd == DIAG_CMD_SPEED) {
      BLDC_DiagSet(diag.offset, diag.enc_max, diag.enc_min, diag.k_adv, diag.adv_limit);
      trace_ms = HAL_GetTick();
      Diag_StartStep();
    }
  }

  // 止める条件
  if (temperature > diag.temp_max) diag.temp_max = temperature;
  if (supply_volt < diag.supply_min) diag.supply_min = supply_volt;
  uint32_t reason = DIAG_REASON_NONE;
  if (diag.abort) reason = DIAG_REASON_PC;
  if (Diag_HeartbeatLost()) reason = DIAG_REASON_HEARTBEAT;
  if (mainboard_cmd) reason = DIAG_REASON_MAINBOARD;
  if (temperature > DIAG_TEMP_LIMIT) reason = DIAG_REASON_TEMP;
  if (!drive_ok) reason = DIAG_REASON_SUPPLY;
  if (fault) reason = DIAG_REASON_FAULT;
  if (Abs(diag.angular_speed) > DIAG_OVERSPEED) {
    if (over_since_ms == 0) over_since_ms = HAL_GetTick();
    if (HAL_GetTick() - over_since_ms > DIAG_OVERSPEED_MS) reason = DIAG_REASON_OVERSPEED;
  } else {
    over_since_ms = 0;
  }
  if (reason != DIAG_REASON_NONE) {
    Diag_Finish(DIAG_ABORTED, reason);
    return false;
  }

  if (diag.cmd == DIAG_CMD_CALIB) {
    BLDC_Stop();
    BLDC_DiagCalib(encoder_val);
    Diag_Finish(diag.reason == DIAG_REASON_NONE ? DIAG_DONE : DIAG_ABORTED, diag.reason);
    return false;
  }

  // 電圧の段
  uint32_t now = HAL_GetTick();
  uint32_t i = diag.step_now;
  uint32_t t = now - step_start_ms;
  if (now - trace_ms >= DIAG_TRACE_MS && diag.n_trace < DIAG_MAX_TRACE) {
    trace_ms += DIAG_TRACE_MS;
    diag.trace[diag.n_trace] = (int16_t)(diag.angular_speed * 100.0f);
    diag.n_trace++;
  }
  if (t >= diag.settle_ms) {
    float theta = BLDC_DiagRawTheta(*encoder_val);
    if (!measuring) {
      measuring = true;
      Timer_Reset(&measure_timer);
      theta_prev = theta;
      theta_sum = 0;
      n_sum = 0;
      sum_fw = 0;
      sum_supply = 0;
    } else {
      theta_sum += GapRadians(theta, theta_prev);
      theta_prev = theta;
      sum_fw += diag.angular_speed;
      sum_supply += supply_volt;
      n_sum++;
    }
  }
  if (t >= diag.settle_ms + diag.measure_ms) {
    diag.speed[i] = theta_sum / Timer_Read(&measure_timer);
    diag.speed_fw[i] = n_sum ? sum_fw / n_sum : 0;
    diag.step_supply[i] = n_sum ? sum_supply / n_sum : 0;
    i++;
    diag.step_now = i;
    if (i >= diag.n_step) {
      Diag_Finish(DIAG_DONE, DIAG_REASON_NONE);
      return false;
    }
    Diag_StartStep();
  }
  *volt = diag.volt[i];
  return true;
}

#endif  // WHEEL_DIAG
