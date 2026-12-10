#include "AppController.hpp"
#include "View/Theme.hpp"

void AppController::init() {
  touch->begin();

  // STM32通信用UART
  Serial1.setTX(28);
  Serial1.setRX(29);
  Serial1.begin(115200);
}

void AppController::updateInput(RobotState& state) {
  touch->read();

  bool isTouchedNow = touch->isTouched;
  static uint32_t lastTouchActionTime = 0;

  // タップされた瞬間 (チャタリング防止に120ms間隔を確保)
  if (isTouchedNow && !wasTouched && (millis() - lastTouchActionTime > 120)) {
    lastTouchActionTime = millis();
    int tx = touch->point.x;
    int ty = touch->point.y;

    // 右サイドバーの当たり判定をマージン広め (X >= 225) に設定
    if (tx >= 225) {
      handleSidebarTouch(tx, ty, state);
    } else {
      if (state.currentTab == TAB_TEST) {
        handleTestAreaTouch(tx, ty, state);
      }
    }
  }

  wasTouched = isTouchedNow;
}

void AppController::handleSidebarTouch(int tx, int ty, RobotState& state) {
  // 1. Mode 切替大型トグルボタン (Sensor ⇔ Test) (Y: 0〜76)
  if (ty >= 0 && ty <= 76) {
    state.currentTab = (state.currentTab == TAB_SENSOR) ? TAB_TEST : TAB_SENSOR;
    // TODO(引き継ぎ): タブ切替時に即座にSTM32へモード変更を通知する必要があるか通信仕様を確認すること
    state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
    media->setBuzzerType(playType::NOTIFY);
  }
  // 2. Charge / Discharge ボタン (Y: 77〜150)
  else if (ty >= 77 && ty <= 150) {
    CapStatusMode capMode = state.getCapStatus();
    if (capMode == CAP_SAFE) {
      // 未充電 -> 充電開始 (ON)
      state.sendChargeState = 1;
      sendStmSerial(state);
      state.sendChargeState = 0;
      state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
      media->setBuzzerType(playType::NOTIFY);
    } else {
      // 蓄電中 / 充電中 -> 放電開始 (OFF)
      state.isDischarging = true;
      state.dischargeStartTime = millis();
      state.sendTestCommand = 5; // CMD_DISCHARGE
      sendStmSerial(state);
      state.sendTestCommand = 0;
      state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
      media->setBuzzerType(playType::NOTIFY);
    }
  }
  // 3. E-STOP 超大型非常停止ボタン (Y: 151〜240)
  else if (ty >= 151 && ty <= 240) {
    state.dribblerOn = false;
    state.isMotorTesting = false;

    // キャパシタも即座に強制放電 (Discharge)
    state.isDischarging = true;
    state.dischargeStartTime = millis();

    // 非常停止フラグ (bit 5) + 放電コマンド (CMD_DISCHARGE = 5) を同時送信
    // TODO(引き継ぎ): STM32側でE-STOP受信時に同一フレームのCMD_DISCHARGEが処理されるか通信仕様と実機で確認すること
    state.sendEmergencyStop = 1;
    state.sendTestCommand = 5; // CMD_DISCHARGE
    sendStmSerial(state);
    state.sendEmergencyStop = 0;
    state.sendTestCommand = 0;

    state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
    media->setBuzzerType(playType::SUCCESS);
  }
}

void AppController::handleTestAreaTouch(int tx, int ty, RobotState& state) {
  int x = 12;
  int w = UITheme::MAIN_W - 24;
  int gridY = 98;
  int btnW = (w - 8) / 2;
  int btnH = 64;

  int col0X = x;
  int col1X = x + btnW + 8;
  int row0Y = gridY;
  int row1Y = gridY + btnH + 8;

  // ① ドリブラ (左上: col0X, row0Y)
  if (tx >= col0X && tx <= col0X + btnW && ty >= row0Y && ty <= row0Y + btnH) {
    state.dribblerOn = !state.dribblerOn;
    state.sendTestCommand = 3; // CMD_DRIBBLER
    sendStmSerial(state);
    state.sendTestCommand = 0;
    state.markDirty(DIRTY_MAIN);
    media->setBuzzerType(playType::NOTIFY);
  }
  // ② キック (右上: col1X, row0Y)
  else if (tx >= col1X && tx <= col1X + btnW && ty >= row0Y && ty <= row0Y + btnH) {
    if (state.isKickLocked()) {
      media->setBuzzerType(playType::ERROR); // 放電中はエラー音
    } else {
      state.kickFeedbackTime = millis();
      state.sendTestCommand = 1; // CMD_KICK
      sendStmSerial(state);
      state.sendTestCommand = 0;
      state.markDirty(DIRTY_MAIN);
      media->setBuzzerType(playType::NOTIFY);
    }
  }
  // ③ チップキック (左下: col0X, row1Y)
  else if (tx >= col0X && tx <= col0X + btnW && ty >= row1Y && ty <= row1Y + btnH) {
    if (state.isKickLocked()) {
      media->setBuzzerType(playType::ERROR); // 放電中はエラー音
    } else {
      state.chipFeedbackTime = millis();
      state.sendTestCommand = 2; // CMD_CHIP_KICK
      sendStmSerial(state);
      state.sendTestCommand = 0;
      state.markDirty(DIRTY_MAIN);
      media->setBuzzerType(playType::NOTIFY);
    }
  }
  // ④ モーター (右下: col1X, row1Y)
  else if (tx >= col1X && tx <= col1X + btnW && ty >= row1Y && ty <= row1Y + btnH) {
    state.isMotorTesting = true;
    state.motorTestStartTime = millis();
    state.motorTestRemainingSec = 3;
    state.sendTestCommand = 4; // CMD_MOTOR_TEST
    sendStmSerial(state);
    state.sendTestCommand = 0;
    state.markDirty(DIRTY_MAIN);
    media->setBuzzerType(playType::NOTIFY);
  }
}

void AppController::updateTimers(RobotState& state) {
  uint32_t now = millis();

  // モーターテスト自動停止タイマー (3秒)
  if (state.isMotorTesting) {
    uint32_t elapsed = now - state.motorTestStartTime;
    if (elapsed >= 3000) {
      state.isMotorTesting = false;
      state.motorTestRemainingSec = 0;
      state.markDirty(DIRTY_MAIN);
    } else {
      int remain = 3 - (int)(elapsed / 1000);
      if (remain != state.motorTestRemainingSec) {
        state.motorTestRemainingSec = remain;
        state.markDirty(DIRTY_MAIN);
      }
    }
  }

  // キック・チップキックの視覚フィードバック復帰 (250ms)
  if (state.kickFeedbackTime > 0 && (now - state.kickFeedbackTime >= 250)) {
    state.kickFeedbackTime = 0;
    state.markDirty(DIRTY_MAIN);
  }
  if (state.chipFeedbackTime > 0 && (now - state.chipFeedbackTime >= 250)) {
    state.chipFeedbackTime = 0;
    state.markDirty(DIRTY_MAIN);
  }

  // 放電アクションタイマー (750ms)
  if (state.isDischarging) {
    if (now - state.dischargeStartTime >= 750) {
      state.isDischarging = false;
      state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
    }
  }

  // IMU Gメータードットの連動計算 (前後/左右加速度[G]から座標とステータスを更新: 1.0G = 12px)
  int targetX = constrain((int)(state.imu.accelY * 12.0f), -18, 18);
  int targetY = constrain((int)(-state.imu.accelX * 12.0f), -18, 18);
  float planarG = sqrtf(state.imu.accelX * state.imu.accelX + state.imu.accelY * state.imu.accelY);
  float effectiveG = (state.imu.accelG > planarG) ? state.imu.accelG : planarG;

  // 状態判定 (0.15G以上でDRIVE、2.0G以上でSHOCK)
  ImuStatusMode newStatus = IMU_IDLE;
  if (!state.imu.ok) {
    newStatus = IMU_ERROR;
  } else if (effectiveG >= 2.0f) {
    newStatus = IMU_SHOCK;
  } else if (effectiveG >= 0.15f) {
    newStatus = IMU_ACTIVE;
  }

  if (state.imu.dotOffsetX != targetX || state.imu.dotOffsetY != targetY ||
      state.imu.status != newStatus || abs(state.imu.accelG - effectiveG) > 0.01f) {
    state.imu.dotOffsetX = targetX;
    state.imu.dotOffsetY = targetY;
    state.imu.accelG = effectiveG;
    state.imu.status = newStatus;
    if (state.currentTab == TAB_SENSOR) {
      state.markDirty(DIRTY_MAIN);
    }
  }
}

void AppController::sendStmSerial(RobotState& state) {
  static const uint8_t HEADER = 0xFF;

  uint8_t modeData = 0;
  modeData |= (state.currentTab & 0x1F); // mode 5bit
  if (state.sendEmergencyStop) modeData |= (1 << 5);
  if (state.sendChargeState)   modeData |= (1 << 6);

  Serial1.write(HEADER);
  Serial1.write(modeData);
  Serial1.write(state.sendTestCommand);
}

void AppController::processSerial(RobotState& state) {
  static const uint8_t HEADER = 0xFF;
  // TODO(引き継ぎ): IMU加速度データ (ok, accelX, accelY, accelG) のUART受信処理はSTM32側の通信資料待ちのため未実装。
  // 仕様確定後に dataSize を拡張し、受信バイトを state.imu へ反映すること（現状は初期値 IDLE / 0.00G 固定）。
  static const uint8_t dataSize = 21;
  static bool headerReceived = false;
  static uint8_t index = 0;
  static uint8_t buffer[dataSize] = {0};

  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    if (!headerReceived) {
      index = 0;
      if (b == HEADER) headerReceived = true;
    } else {
      buffer[index++] = b;

      if (index == dataSize) {
        headerReceived = false;
        index = 0;

        float v = (float)buffer[0] / 10.0f;
        uint8_t capData = buffer[1];
        bool charging = (capData & 0x01) != 0;
        uint8_t capVal = (capData >> 1) & 0x7F;
        uint8_t buzzer = buffer[2];
        bool ball = buffer[3] > 0;

        float vel[4];
        memcpy(&vel[0], &buffer[4], 4);
        memcpy(&vel[1], &buffer[8], 4);
        memcpy(&vel[2], &buffer[12], 4);
        memcpy(&vel[3], &buffer[16], 4);

        uint8_t mStatus = buffer[20];
        bool ok0 = (mStatus & 0x01) != 0;
        bool ok1 = (mStatus & 0x02) != 0;
        bool ok2 = (mStatus & 0x04) != 0;
        bool ok3 = (mStatus & 0x08) != 0;

        // 状態変化チェック -> 変化のあった領域をmarkDirty
        if (abs(state.batteryVoltage - v) > 0.1f) {
          state.batteryVoltage = v;
          int pct = (int)((v - 14.0f) / 2.8f * 100.0f);
          state.batteryPercent = constrain(pct, 0, 100);
          state.markDirty(DIRTY_HEADER);
        }

        if (state.capCharging != charging || abs((int)state.capPercent - (int)capVal) >= 2) {
          state.capCharging = charging;
          state.capPercent = capVal;
          state.markDirty(DIRTY_SIDEBAR | DIRTY_MAIN);
        }

        if (state.ballDetected != ball) {
          state.ballDetected = ball;
          state.markDirty(DIRTY_HEADER | DIRTY_MAIN);
        }

        if (state.motors[0].ok != ok0 || state.motors[1].ok != ok1 ||
            state.motors[2].ok != ok2 || state.motors[3].ok != ok3) {
          state.motors[0].ok = ok0;
          state.motors[1].ok = ok1;
          state.motors[2].ok = ok2;
          state.motors[3].ok = ok3;
          state.markDirty(DIRTY_HEADER | DIRTY_MAIN);
        }

        // 車輪速度の更新 (微小値は0.0に丸め、停止時は確実に0.0を表示)
        for (int i = 0; i < 4; i++) {
          float v = (abs(vel[i]) < 0.5f) ? 0.0f : vel[i];
          bool stopped = (v == 0.0f && state.motors[i].velocity != 0.0f);
          if (abs(state.motors[i].velocity - v) >= 1.0f || stopped) {
            state.motors[i].velocity = v;
            if (state.currentTab == TAB_SENSOR) {
              state.markDirty(DIRTY_MAIN);
            }
          }
        }

        if (buzzer > 0) {
          media->setBuzzerType((playType)buzzer);
        }

        // TODO(引き継ぎ): STM32側の通信仕様確定後、ここで state.imu (ok, accelX, accelY, accelG) を更新し
        // 変化時に state.markDirty(DIRTY_HEADER | DIRTY_MAIN) を呼ぶ。
      }
    }
  }
}
