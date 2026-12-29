#include "bldc.h"

#include "diag.h"

// 今使っている進角のゲインと上限。ふだんはフラッシュの較正の世代で決まる値で、試験 (diag.c) が変える
static float k_adv_now = K_ADV;
static float adv_limit_now = ADV_LIMIT;
static float flash_offset_theta;  // フラッシュの較正のオフセット
static bool calib_gen2 = false;   // フラッシュの較正が世代 2 か (BLDC_Init が読む)

static SensoredVectorControl svc;

static PwmOut u_pwm;
static PwmOut v_pwm;
static PwmOut w_pwm;

static Timer dt_timer;
static Timer speed_dt_timer;
static Timer accel_dt_timer;

static Timer wheel_rock_timer;

static float x_filt = 1.0f, y_filt = 0.0f;  // 低速用のローパスフィルタの中身

static bool reject_jump = false;
static bool jump_has_prev = false;
static bool jump_holding = false;
static float jump_theta;  // 直前に使った角度 (オフセットを引く前)
static Timer jump_dt_timer;
static Timer jump_hold_timer;

// 角度の読みの飛びを捨てる。エンコーダはアナログの電圧なので、1 回転の境目 (最大 → 0) を途中の値で
// 読むことがある。そのまま使うと速さが数百 rad/s 飛び、進角が逆を向いて車輪が失速する
static float BLDC_RejectJump(float theta) {
  const float dt = jump_has_prev ? Timer_Read(&jump_dt_timer) : 0.0f;
  Timer_Reset(&jump_dt_timer);
  if (!jump_has_prev || dt > 0.002f) {  // 始めと、制御が止まっていた後
    jump_has_prev = true;
    jump_holding = false;
    jump_theta = theta;
    return theta;
  }
  const float expect = NormalizeRadians(jump_theta + svc.angular_speed * dt);
  if (Abs(GapRadians(theta, expect)) <= ANGLE_JUMP_LIMIT) {
    jump_holding = false;
    jump_theta = theta;
    return theta;
  }
  if (!jump_holding) {
    jump_holding = true;
    Timer_Reset(&jump_hold_timer);
  } else if (Timer_ReadUs(&jump_hold_timer) > ANGLE_JUMP_HOLD_US) {
    jump_holding = false;
    jump_theta = theta;
    return theta;
  }
  jump_theta = expect;
  return expect;
}

static inline void BLDC_GetEncoder(uint16_t encoder_val) {
  uint16_t clamped_encoder_val = Constrain(encoder_val, svc.min_encoder_val, svc.max_encoder_val);
  float encoder_range = (float)(svc.max_encoder_val - svc.min_encoder_val);
  float theta = ((float)(clamped_encoder_val - svc.min_encoder_val) / encoder_range) * TWO_PI;

  if (reject_jump) theta = BLDC_RejectJump(theta);

  // ローパスフィルタ
  float enc_lpf = Constrain((50 - Abs(svc.angular_speed)) * 0.02, 0, 0.9);  // フィルタ強度

  if (Abs(svc.angular_speed) <= 20) {
    float x = Cos(theta);
    float y = Sin(theta);

    x_filt = x * (1 - enc_lpf) + x_filt * enc_lpf;
    y_filt = y * (1 - enc_lpf) + y_filt * enc_lpf;
    svc.mech_theta = NormalizeRadians(Atan2(y_filt, x_filt));
  } else {
    svc.mech_theta = theta;
  }

  svc.mech_theta = NormalizeRadians(svc.mech_theta - svc.encoder_offset_theta);
}

static inline void BLDC_CalculateAngularSpeed(void) {
  static float pre_theta = 0;

  // 固定間隔(SPEED_MEAS_MIN_DT)ごとに角度差から速度を求める
  float dt = Timer_Read(&speed_dt_timer);
  if (dt < SPEED_MEAS_MIN_DT) return;  // 低速時の量子化ノイズ低減のため計測間隔を延長
  Timer_Reset(&speed_dt_timer);

  float delta_theta = svc.mech_theta - pre_theta;
  pre_theta = svc.mech_theta;

  // 0と2πの境目を跨いだ場合の補正
  if (delta_theta > PI) delta_theta -= TWO_PI;
  if (delta_theta < -PI) delta_theta += TWO_PI;

  float speed = delta_theta / dt;
  // ローパスフィルタ
  svc.angular_speed = speed * SPEED_LPF_INV + svc.angular_speed * SPEED_LPF;
}

static inline float BLDC_PIDControl(PIDController* pid, float error, float dt) {
  // dtが不正(0や負)だと微分でNaNが出るため保護する
  if (dt <= 1e-6f) {
    // 比例項
    float p_term = pid->kp * error;

    // 積分項(微小なdtでも影響が小さいためそのまま累積)
    pid->integral += pid->ki * error * dt;
    pid->integral = Constrain(pid->integral, -pid->output_limit, pid->output_limit);

    // 微分項は更新しない
    pid->d_term = 0.0f;
    pid->prev_error = error;

    float output = p_term + pid->integral + pid->d_term;
    output = Constrain(output, -pid->output_limit, pid->output_limit);
    return output;
  }

  // 比例項
  float p_term = pid->kp * error;

  // 積分項
  pid->integral += pid->ki * error * dt;
  pid->integral = Constrain(pid->integral, -pid->output_limit, pid->output_limit);

  // 微分項
  float raw_d_term = pid->kd * (error - pid->prev_error) / dt;
  pid->d_term = pid->d_term * pid->d_lpf + raw_d_term * (1.0f - pid->d_lpf);
  pid->prev_error = error;

  // 出力の計算
  float output = p_term + pid->integral + pid->d_term;
  output = Constrain(output, -pid->output_limit, pid->output_limit);

  return output;
}

// エンコーダー値をそのまま機械角度 [rad] (0〜2π) に直す。ローパスフィルタと Sin/Cos の表 (1度単位) を通さない
static inline float BLDC_RawMechTheta(uint16_t encoder_val) {
  uint16_t clamped_encoder_val = Constrain(encoder_val, svc.min_encoder_val, svc.max_encoder_val);
  float encoder_range = (float)(svc.max_encoder_val - svc.min_encoder_val);
  return ((float)(clamped_encoder_val - svc.min_encoder_val) / encoder_range) * TWO_PI;
}

static inline void BLDC_SetEncoder(uint16_t* encoder_val) {
  svc.encoder_offset_theta = 0;  // オフセット計測前は0で初期化
  svc.max_encoder_val = 0;
  svc.min_encoder_val = MAX_ADC_VAL;

  // エンコーダー出力の最大値を取得する
  float phase = 0;
  for (uint16_t i = 0; i < 3000; i++) {
    phase += 0.2;
    if (svc.max_encoder_val < *encoder_val) svc.max_encoder_val = *encoder_val;
    if (svc.min_encoder_val > *encoder_val) svc.min_encoder_val = *encoder_val;
    BLDC_OpenLoopDrive(0.15, phase);
    HAL_Delay(1);
  }

  // 電気角度を0にオフセットする
  float offset_sum = 0;
  for (uint8_t i = 0; i < POLE_PAIRS; i++) {
    float theta_sum = 0;
    BLDC_OpenLoopDrive(0.2, 0);
    HAL_Delay(200);
    BLDC_OpenLoopDrive(0.4, 0);
    HAL_Delay(100);
    // BLDC_GetEncoder は使わない: 低速用のローパスフィルタに1つ前の極の角度が残っていて、
    // 平均するとオフセットが同じ向きに電気角で約10〜20度ずれる (正転と逆転の力の差になる)。
    // 0と2πの境目をまたいでも崩れないように、最初の値からの差で平均する
    const float theta_base = BLDC_RawMechTheta(*encoder_val);
    for (uint16_t j = 0; j < 200; j++) {
      theta_sum += GapRadians(BLDC_RawMechTheta(*encoder_val), theta_base);
      HAL_Delay(1);
    }
    offset_sum += theta_base + theta_sum * 0.005f;

    phase = 0;
    for (uint16_t i = 0; i < (TWO_PI * 10); i++) {
      phase += 0.1;
      BLDC_OpenLoopDrive(0.15, phase);
      HAL_Delay(1);
    }
  }
  svc.encoder_offset_theta = offset_sum / POLE_PAIRS;

  printf("(Measure)max_encoder_val: %lu, min_encoder_val: %lu, encoder_offset_theta: %.6f\n",
         (unsigned long)svc.max_encoder_val,
         (unsigned long)svc.min_encoder_val,
         svc.encoder_offset_theta);
}

static inline void BLDC_WritePwm(float u, float v, float w) {
  u = Constrain(u, MIN_DUTY, MAX_DUTY);
  v = Constrain(v, MIN_DUTY, MAX_DUTY);
  w = Constrain(w, MIN_DUTY, MAX_DUTY);

  PwmOut_Write(&u_pwm, u);
  PwmOut_Write(&v_pwm, v);
  PwmOut_Write(&w_pwm, w);
}

void BLDC_Init(bool do_set_encoder, uint32_t id, uint16_t* encoder_val) {
  printf("BLDC_Init\n");
  PwmOut_Init(&u_pwm, &htim1, TIM_CHANNEL_1);
  PwmOut_Init(&v_pwm, &htim1, TIM_CHANNEL_2);
  PwmOut_Init(&w_pwm, &htim1, TIM_CHANNEL_3);

  Timer_Init(&dt_timer);
  Timer_Init(&speed_dt_timer);
  Timer_Init(&accel_dt_timer);  // フラッシュから読み込み
  Timer_Init(&wheel_rock_timer);
  Timer_Init(&jump_dt_timer);
  Timer_Init(&jump_hold_timer);

  // フラッシュに書き込み
  if (do_set_encoder) {
    printf("BLDC_EncoderOffset\n");
    BLDCFlashData read_data;
    Flash_ReadData(FLASH_USER_START_ADDR, &read_data, sizeof(read_data));
    printf("(From Flash)id: %u\n", read_data.id);
    svc.id = read_data.id;
    BLDC_SetEncoder(encoder_val);
    // この BLDC_SetEncoder は直した式なので、世代 2 と書く
    BLDCFlashData write_data = {svc.max_encoder_val, svc.min_encoder_val, (float)svc.encoder_offset_theta, (id == 0) ? svc.id : id,
                                BLDC_CALIB_GEN2};
    if (Flash_WriteData(FLASH_USER_START_ADDR, &write_data, sizeof(write_data)) != HAL_OK) {
      printf("Flash write error\n");
    }
  }

  // フラッシュから読み込み
  BLDCFlashData read_data;
  Flash_ReadData(FLASH_USER_START_ADDR, &read_data, sizeof(read_data));
  printf("(From Flash)max_encoder_val: %lu, min_encoder_val: %lu, encoder_offset_theta: %.6f, id: %u\n",
         (unsigned long)read_data.max_encoder_val,
         (unsigned long)read_data.min_encoder_val,
         read_data.encoder_offset_theta,
         read_data.id);

  svc.max_encoder_val = (uint16_t)read_data.max_encoder_val;
  svc.min_encoder_val = (uint16_t)read_data.min_encoder_val;
  svc.encoder_offset_theta = read_data.encoder_offset_theta;
  flash_offset_theta = read_data.encoder_offset_theta;
  svc.id = read_data.id;
  calib_gen2 = read_data.calib_gen == BLDC_CALIB_GEN2;
  printf("(From Flash)calib_gen: %s\n", calib_gen2 ? "2" : "none");
  BLDC_ApplyDefaults();  // 世代に合うふだんの値にする

  // PIDコントローラ
  // 角速度制御
  svc.speed_pid.kp = 0.05;
  svc.speed_pid.ki = 0.5;
  svc.speed_pid.kd = 0;
  svc.speed_pid.d_term = 0;
  svc.speed_pid.d_lpf = 0.0f;
  svc.speed_pid.output_limit = MAX_AMP_VOLT;
}

void BLDC_Stop() {
  svc.amp = 0;
  svc.amp_volt = 0;
  // アンチワインドアップ:停止中はPID積分項を積み上げない。
  // これをしないと、ゲートドライバ無効中などモーターが動けない間に
  // 積分項が飽和し、駆動開始の瞬間にフル電圧が出て急加速する。
  svc.speed_pid.integral = 0;
  svc.speed_pid.prev_error = 0;
  svc.speed_pid.d_term = 0;
}

// 全相をローサイドONにする(ハイサイド完全OFF, duty=0)。
// ブートストラップ・コンデンサの充電に使う。MIN_DUTYのクランプを通さず生の0を書く。
void BLDC_ForceLowSide(void) {
  PwmOut_Write(&u_pwm, 0.0f);
  PwmOut_Write(&v_pwm, 0.0f);
  PwmOut_Write(&w_pwm, 0.0f);
}

void BLDC_OpenLoopDrive(float amp, float phase) {
  phase = NormalizeRadians(phase);

  float u = 0.5 + 0.5 * amp * Cos(phase);
  float v = 0.5 + 0.5 * amp * Cos(phase - TWO_THIRDS_PI);
  float w = 0.5 + 0.5 * amp * Cos(phase + TWO_THIRDS_PI);

  BLDC_WritePwm(u, v, w);
}

void BLDC_SensoredVectorControlDrive(uint16_t encoder_value, float supply_volt) {
  // 制御周期の取得
  svc.dt = Timer_Read(&dt_timer);
  Timer_Reset(&dt_timer);
  if (svc.dt > 0.001) svc.dt = 0.001;  // 制御周期が大きすぎる場合は無視

  // エンコーダ値を処理
  BLDC_GetEncoder(encoder_value);  // ラジアン(0〜2π)に変換
  BLDC_CalculateAngularSpeed();    // 角速度を計算

  // 電気角度を計算
  svc.elec_theta = svc.mech_theta * POLE_PAIRS;                       // 電気角度 = 機械角度 * 極対数 + 位相合わせオフセット
  svc.elec_theta += Constrain(svc.angular_speed * k_adv_now, -adv_limit_now, adv_limit_now);  // 進角を加算(これがあると高速回転時に安定する)
  svc.elec_theta = NormalizeRadians(svc.elec_theta);

  if (svc.amp_volt != MAX_AMP_VOLT) {
    Timer_Reset(&wheel_rock_timer);
  }
  if (Timer_Read(&wheel_rock_timer) > 1) {
    if (Timer_Read(&wheel_rock_timer) > 5) {
      Timer_Reset(&wheel_rock_timer);
    }
    svc.amp_volt = 0;
  }

  svc.amp = svc.amp * AMP_LPF_COEF + (svc.amp_volt / supply_volt) * AMP_VOLT_LPF_COEF;
  svc.amp = Constrain(svc.amp, -0.5, 0.5);

  // SVPWM (min-max offset injection)
  float u_ref = svc.amp * Sin(svc.elec_theta);
  float v_ref = svc.amp * Sin(svc.elec_theta - TWO_THIRDS_PI);
  float w_ref = svc.amp * Sin(svc.elec_theta + TWO_THIRDS_PI);
  float v_max = u_ref > v_ref ? (u_ref > w_ref ? u_ref : w_ref) : (v_ref > w_ref ? v_ref : w_ref);
  float v_min = u_ref < v_ref ? (u_ref < w_ref ? u_ref : w_ref) : (v_ref < w_ref ? v_ref : w_ref);
  float offset = 0.5f * (v_max + v_min);
  float u = 0.5f + u_ref - offset;
  float v = 0.5f + v_ref - offset;
  float w = 0.5f + w_ref - offset;
  BLDC_WritePwm(u, v, w);
}

void BLDC_AngularSpeedControl(float target_angular_speed) {
  // 最大角速度制限
  target_angular_speed = Constrain(target_angular_speed, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED);

  // 最大角加速度制限
  static float prev_target_angular_speed = 0;
  // svc.dtが0の場合は制御をスキップしてNaN発生を防ぐ
  if (svc.dt <= 1e-6f) {
    return;
  }

  float accel = (target_angular_speed - prev_target_angular_speed) / svc.dt;
  accel = Constrain(accel, -MAX_ANGULAR_ACCEL, MAX_ANGULAR_ACCEL);
  target_angular_speed = prev_target_angular_speed + accel * svc.dt;
  prev_target_angular_speed = target_angular_speed;

  // 低速ゲインスケジューリング: 低速域は逆起電力によるフィードフォワードが効きにくく、
  // 静止摩擦の補償をPIDのフィードバックだけで背負うため、目標値が小さいほどkp/kiを連続的に増幅する。
  // ノイズが乗った測定速度ではなく目標値(スルーレート制限後)でスケジューリングすることで、
  // 速度ノイズがゲイン自体を揺らして発振を助長する事態を避けている。
  float speed_ratio = Constrain(Abs(target_angular_speed) / LOW_SPEED_GAIN_THRESHOLD, 0.0f, 1.0f);
  float gain_scale = LOW_SPEED_GAIN_MAX - (LOW_SPEED_GAIN_MAX - 1.0f) * speed_ratio;

  PIDController scaled_pid = svc.speed_pid;
  // scaled_pid.kp *= gain_scale;
  scaled_pid.ki *= gain_scale;

  float pid_out = BLDC_PIDControl(&scaled_pid, target_angular_speed - svc.angular_speed, svc.dt);
  svc.speed_pid.integral = scaled_pid.integral;
  svc.speed_pid.prev_error = scaled_pid.prev_error;
  svc.speed_pid.d_term = scaled_pid.d_term;

  // 静止摩擦フィードフォワード: K_SPEED_FFは粘性摩擧(速度比例)分のみ補償するため、
  // 低速域で支配的な静止摩擦はPIDの積分項だけで補うと応答遅れ・振動の原因になる。
  // 目標値の符号に応じて一定電圧を上乗せし、PIDの負担を減らす。
  // デッドバンド内(±FRICTION_FF_DEADBAND)では補償を切り、ゼロ点通過時のキックを防ぐ。
  float friction_ff = 0.0f;
  if (target_angular_speed > FRICTION_FF_DEADBAND) {
    friction_ff = K_FRICTION_FF;
  } else if (target_angular_speed < -FRICTION_FF_DEADBAND) {
    friction_ff = -K_FRICTION_FF;
  }

  svc.amp_volt = Constrain(pid_out + target_angular_speed * K_SPEED_FF + friction_ff, -MAX_AMP_VOLT, MAX_AMP_VOLT);
}

void BLDC_VoltageControl(float target_volt) {
  svc.amp_volt = target_volt;
}

float BLDC_GetAngularSpeed(void) { return svc.angular_speed; }
float BLDC_GetAngularAccel(void) { return svc.angular_accel; }
float BLDC_GetMechTheta(void) { return svc.mech_theta; }
float BLDC_GetElecTheta(void) { return svc.elec_theta; }
float BLDC_GetAmpVolt(void) { return svc.amp_volt; }
uint32_t BLDC_GetId(void) { return svc.id; }

bool BLDC_IsCalibGen2(void) { return calib_gen2; }
float BLDC_DefaultKAdv(void) { return calib_gen2 ? K_ADV_GEN2 : K_ADV; }
float BLDC_DefaultAdvLimit(void) { return calib_gen2 ? ADV_LIMIT_GEN2 : ADV_LIMIT; }

void BLDC_ApplyDefaults(void) {
  svc.encoder_offset_theta = flash_offset_theta;
  k_adv_now = BLDC_DefaultKAdv();
  adv_limit_now = BLDC_DefaultAdvLimit();
  reject_jump = calib_gen2;
  jump_has_prev = false;
}

#if WHEEL_DIAG
uint32_t BLDC_DiagGetMax(void) { return svc.max_encoder_val; }
uint32_t BLDC_DiagGetMin(void) { return svc.min_encoder_val; }
float BLDC_DiagGetOffset(void) { return svc.encoder_offset_theta; }
float BLDC_DiagRawTheta(uint16_t encoder_val) { return BLDC_RawMechTheta(encoder_val); }

void BLDC_DiagSet(float offset, uint32_t enc_max, uint32_t enc_min, float k_adv, float adv_limit) {
  svc.max_encoder_val = (uint16_t)enc_max;
  svc.min_encoder_val = (uint16_t)enc_min;
  svc.encoder_offset_theta = offset;
  k_adv_now = k_adv;
  adv_limit_now = adv_limit;
  reject_jump = false;  // 試験は、読みの飛びを捨てずに測る
}

// 較正を 1 回し、同じ止まり方から「直す前の式」と「直した式」のオフセットを両方出す。フラッシュには書かず、終わったら元の値に戻す。
// 位相・振幅・待ち時間・ループの回数は直す前の BLDC_SetEncoder と同じ。dir と pre_poles だけを足した
void BLDC_DiagCalib(uint16_t* encoder_val) {
  const uint16_t keep_max = svc.max_encoder_val, keep_min = svc.min_encoder_val;
  const float keep_offset = svc.encoder_offset_theta;
  const float dir = diag.dir;

  // 電源を入れた直後と同じ状態から始める
  svc.encoder_offset_theta = 0;
  svc.angular_speed = 0;
  x_filt = 1.0f;
  y_filt = 0.0f;

  // 始めの極をずらす
  for (int32_t n = 0; n < (int32_t)(diag.pre_poles * TWO_PI * 10); n++) {
    BLDC_OpenLoopDrive(0.15, dir * n * 0.1f);
    HAL_Delay(1);
    if (Diag_CalibShouldStop()) goto end;
  }

  svc.max_encoder_val = 0;
  svc.min_encoder_val = MAX_ADC_VAL;
  float phase = 0;
  for (uint16_t i = 0; i < 3000; i++) {
    phase += 0.2;
    if (svc.max_encoder_val < *encoder_val) svc.max_encoder_val = *encoder_val;
    if (svc.min_encoder_val > *encoder_val) svc.min_encoder_val = *encoder_val;
    BLDC_OpenLoopDrive(0.15, dir * phase);
    HAL_Delay(1);
    if (Diag_CalibShouldStop()) goto end;
  }
  diag.cal_max = svc.max_encoder_val;
  diag.cal_min = svc.min_encoder_val;

  float old_sum = 0, raw_sum = 0;
  for (uint8_t i = 0; i < POLE_PAIRS; i++) {
    float theta_sum = 0, gap_sum = 0;
    BLDC_OpenLoopDrive(0.2, 0);
    HAL_Delay(200);
    BLDC_OpenLoopDrive(0.4, 0);
    HAL_Delay(100);
    const float theta_base = BLDC_RawMechTheta(*encoder_val);
    for (uint16_t j = 0; j < 200; j++) {
      const uint16_t e = *encoder_val;
      BLDC_GetEncoder(e);
      theta_sum += svc.mech_theta;
      gap_sum += GapRadians(BLDC_RawMechTheta(e), theta_base);
      HAL_Delay(1);
      if (Diag_CalibShouldStop()) goto end;
    }
    diag.cal_old_pole[i] = theta_sum * 0.005f;
    diag.cal_raw_pole[i] = theta_base + gap_sum * 0.005f;
    old_sum += theta_sum * 0.005f;
    raw_sum += theta_base + gap_sum * 0.005f;

    phase = 0;
    for (uint16_t j = 0; j < (TWO_PI * 10); j++) {
      phase += 0.1;
      BLDC_OpenLoopDrive(0.15, dir * phase);
      HAL_Delay(1);
      if (Diag_CalibShouldStop()) goto end;
    }
  }
  diag.cal_old = old_sum / POLE_PAIRS;
  diag.cal_raw = raw_sum / POLE_PAIRS;

end:
  BLDC_OpenLoopDrive(0, 0);
  svc.max_encoder_val = keep_max;
  svc.min_encoder_val = keep_min;
  svc.encoder_offset_theta = keep_offset;
}
#endif
