#include "UIRenderer.hpp"

void UIRenderer::init() {
  sprite->createSprite(UITheme::SCREEN_W, UITheme::SCREEN_H);
  sprite->setColorDepth(16); // 16bit フルカラー (RGB565) で Apple の繊細な境界線とオフホワイトを忠実に再現
}

void UIRenderer::render(RobotState& state, bool forceFull) {
  uint8_t flags = forceFull ? DIRTY_ALL : state.dirtyFlags;
  if (!flags) {
    state.isDirty = false;
    return;
  }

  // タッチ等で2.5MHzに低下したSPIクロックを最高速(80MHz)に確実に復帰
  SPI.beginTransaction(SPISettings(SPI_FREQUENCY, MSBFIRST, TFT_SPI_MODE));

  if (forceFull || flags == DIRTY_ALL) {
    // 初回・全画面強制描画: 全体を一括で描画・転送
    sprite->fillScreen(UITheme::COLOR_BG);
    drawHeader(state);
    drawSidebar(state);
    if (state.currentTab == TAB_SENSOR) {
      drawSensorView(state);
    } else {
      drawTestView(state);
    }
    sprite->pushSprite(0, 0);
  } else {
    // 部分更新 (Dirty Rect): 変化のあったタイル領域のみをピンポイントで更新・転送

    // 1. 上部ヘッダー (X: 0〜244, Y: 0〜58)
    if (flags & DIRTY_HEADER) {
      sprite->fillRect(0, 0, UITheme::MAIN_W, UITheme::HEADER_H, UITheme::COLOR_BG);
      drawHeader(state);
      sprite->pushSprite(0, 0, 0, 0, UITheme::MAIN_W, UITheme::HEADER_H);
    }

    // 2. 右サイドバー (X: 244〜320, Y: 0〜240)
    if (flags & DIRTY_SIDEBAR) {
      sprite->fillRect(UITheme::MAIN_W, 0, UITheme::SIDEBAR_W, UITheme::SCREEN_H, UITheme::COLOR_BG);
      drawSidebar(state);
      sprite->pushSprite(UITheme::MAIN_W, 0, UITheme::MAIN_W, 0, UITheme::SIDEBAR_W, UITheme::SCREEN_H);
    }

    // 3. メインエリア (X: 0〜244, Y: 58〜240)
    if (flags & DIRTY_MAIN) {
      sprite->fillRect(0, UITheme::HEADER_H, UITheme::MAIN_W, UITheme::SCREEN_H - UITheme::HEADER_H, UITheme::COLOR_BG);
      if (state.currentTab == TAB_SENSOR) {
        drawSensorView(state);
      } else {
        drawTestView(state);
      }
      sprite->pushSprite(0, UITheme::HEADER_H, 0, UITheme::HEADER_H, UITheme::MAIN_W, UITheme::SCREEN_H - UITheme::HEADER_H);
    }
  }

  SPI.endTransaction();

  // フラグをクリア
  state.dirtyFlags = 0;
  state.isDirty = false;
}

void UIRenderer::drawCard(int x, int y, int w, int h, uint16_t bg, uint16_t border) {
  sprite->fillRoundRect(x, y, w, h, UITheme::CARD_RADIUS, bg);
  if (border != bg) {
    sprite->drawRoundRect(x, y, w, h, UITheme::CARD_RADIUS, border);
  }
}

void UIRenderer::drawHeader(const RobotState& state) {
  int x = 12;
  int y = 6;

  // --- LiPo 残量 & 電圧 ---
  sprite->setTextDatum(TL_DATUM);
  sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_BG);
  sprite->drawString("LiPo", x, y + 6, 2);

  // 大文字 % (Font 4: クッキリ美麗・爆速)
  String pctStr = String(state.batteryPercent) + "%";
  uint16_t pctCol = (state.batteryPercent <= 20) ? UITheme::COLOR_DANGER : UITheme::COLOR_TEXT_MAIN;
  sprite->setTextColor(pctCol, UITheme::COLOR_BG);
  sprite->drawString(pctStr, x + 40, y, 4);

  // 電圧表示 (右寄せ)
  sprite->setTextDatum(TR_DATUM);
  String vStr = String(state.batteryVoltage, 2) + " V";
  uint16_t vCol = (state.batteryPercent <= 20) ? UITheme::COLOR_DANGER : UITheme::COLOR_TEXT_MAIN;
  sprite->setTextColor(vCol, UITheme::COLOR_BG);
  sprite->drawString(vStr, UITheme::MAIN_W - 12, y + 6, 2);

  // --- プログレスバー ---
  int barX = x;
  int barY = y + 26;
  int barW = UITheme::MAIN_W - 24;
  int barH = 4;
  sprite->fillRoundRect(barX, barY, barW, barH, 2, UITheme::COLOR_CARD_BG);
  
  int fillW = constrain((barW * state.batteryPercent) / 100, 0, barW);
  uint16_t barCol = (state.batteryPercent <= 20) ? UITheme::COLOR_DANGER : UITheme::COLOR_TEXT_MAIN;
  sprite->fillRoundRect(barX, barY, fillW, barH, 2, barCol);

  // --- 5系統通信状態サマリー (1 OK  2 OK  3 OK  4 OK  IMU OK) ---
  int sumY = barY + 9;
  int colW = barW / 5;
  for (int i = 0; i < 4; i++) {
    int itemX = barX + i * colW + colW / 2;
    sprite->setTextDatum(TC_DATUM);
    bool ok = state.motors[i].ok;
    String statusText = String(i + 1) + (ok ? " OK" : " ERR");
    sprite->setTextColor(ok ? UITheme::COLOR_TEXT_MAIN : UITheme::COLOR_DANGER, UITheme::COLOR_BG);
    sprite->drawString(statusText, itemX, sumY, 2);
  }
  // 5番目: IMU 状態サマリー ＆ ボール検知インジケーター（青い丸 ●）
  {
    int itemX = barX + 4 * colW + colW / 2 - 4;
    sprite->setTextDatum(TC_DATUM);
    if (!state.imu.connected || state.imu.status == IMU_NONE) {
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_BG);
      sprite->drawString("IMU --", itemX, sumY, 2);
    } else if (!state.imu.ok || state.imu.status == IMU_ERROR) {
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_BG);
      sprite->drawString("IMU ERR", itemX, sumY, 2);
    } else {
      sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_BG);
      sprite->drawString("IMU OK", itemX, sumY, 2);
    }

    // ボール検知インジケーター (青い丸 ●)
    // Test画面でもボールを保持しているか一目で確認可能
    int ballDotX = barX + barW - 4;
    int ballDotY = sumY + 8;
    if (state.ballDetected) {
      sprite->fillCircle(ballDotX, ballDotY, 3, UITheme::COLOR_ACCENT); // 鮮やかなApple Blue
    } else {
      sprite->drawCircle(ballDotX, ballDotY, 3, UITheme::COLOR_BORDER); // 非検知時は目立たない極淡グレー輪郭
    }
  }
}

void UIRenderer::drawSidebar(const RobotState& state) {
  int x = UITheme::BTN_SIDE_X;
  int w = UITheme::BTN_SIDE_W;

  // 1. Mode 統合大型トグルボタン (Sensor ⇔ Test)
  {
    int y = 8;
    int h = 66;
    uint16_t bg = UITheme::COLOR_DARK_BTN;
    uint16_t border = UITheme::COLOR_DARK_BTN;
    uint16_t fg = UITheme::COLOR_TEXT_WHITE;

    drawCard(x, y, w, h, bg, border);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(fg, bg);

    if (state.currentTab == TAB_SENSOR) {
      sprite->drawString("Sensor", x + w / 2, y + 20, 2);
      sprite->setTextColor(UITheme::COLOR_ACCENT, bg);
      sprite->drawString("> Test", x + w / 2, y + 44, 2);
    } else {
      sprite->drawString("Test", x + w / 2, y + 20, 2);
      sprite->setTextColor(UITheme::COLOR_ACCENT, bg);
      sprite->drawString("> Sensor", x + w / 2, y + 44, 2);
    }
  }

  // 2. Charge / Discharge ボタン (大型 66px)
  {
    int y = 82;
    int h = 66;
    CapStatusMode capMode = state.getCapStatus();

    if (capMode == CAP_SAFE) {
      drawCard(x, y, w, h, UITheme::COLOR_CARD_BG, UITheme::COLOR_BORDER);
      sprite->setTextDatum(MC_DATUM);
      sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_CARD_BG);
      sprite->drawString("Charge", x + w / 2, y + 20, 2);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString("Start", x + w / 2, y + 44, 2);
    } else {
      drawCard(x, y, w, h, UITheme::COLOR_CARD_BG, UITheme::COLOR_DANGER);
      sprite->setTextDatum(MC_DATUM);
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
      sprite->drawString("Dischg", x + w / 2, y + 20, 2);

      const char* sub = (capMode == CAP_CHARGING) ? "Charging" :
                        (capMode == CAP_DISCHARGING) ? "Dischging" : "High Volt";
      sprite->drawString(sub, x + w / 2, y + 44, 2);
    }
  }

  // 3. E-STOP 超大型非常停止ボタン (特大 76px)
  {
    int y = 156;
    int h = 76;
    drawCard(x, y, w, h, UITheme::COLOR_ESTOP_BG, UITheme::COLOR_ESTOP_BG);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(UITheme::COLOR_TEXT_WHITE, UITheme::COLOR_ESTOP_BG);
    sprite->drawString("E-STOP", x + w / 2, y + 24, 2);
    sprite->drawString("ALL CUT", x + w / 2, y + 50, 2);
  }
}

void UIRenderer::drawSensorView(const RobotState& state) {
  int x = 12;
  int w = UITheme::MAIN_W - 24; // 220px

  // 1. 上段: コンパクトセンサーバー (CAPACITOR & BALL SENSOR 左右2連カード: H: 36px)
  {
    int y = 60;
    int h = 36;
    int cardW = (w - 8) / 2;   // 106px
    int capX = x;              // 12px
    int ballX = x + cardW + 8; // 126px

    // --- 左側: キャパシタ (コンパクト) ---
    CapStatusMode capMode = state.getCapStatus();
    uint16_t cBorder = (capMode == CAP_SAFE) ? UITheme::COLOR_BORDER : UITheme::COLOR_DANGER;
    drawCard(capX, y, cardW, h, UITheme::COLOR_CARD_BG, cBorder);

    sprite->setTextDatum(ML_DATUM);
    sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
    sprite->drawString("CAP", capX + 8, y + h / 2, 2);

    sprite->setTextColor((capMode == CAP_SAFE) ? UITheme::COLOR_TEXT_MAIN : UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
    sprite->drawString(String(state.capPercent) + "%", capX + 38, y + h / 2, 2);

    sprite->setTextDatum(MR_DATUM);
    const char* cModeStr = (capMode == CAP_SAFE) ? "SAFE" :
                           (capMode == CAP_CHARGING) ? "CHG" :
                           (capMode == CAP_DISCHARGING) ? "DIS" : "RDY";
    sprite->drawString(cModeStr, capX + cardW - 8, y + h / 2, 2);

    // --- 右側: ボールセンサー (コンパクト) ---
    uint16_t bBg = state.ballDetected ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_CARD_BG;
    uint16_t bBorder = state.ballDetected ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_BORDER;
    uint16_t bFg = state.ballDetected ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MAIN;
    drawCard(ballX, y, cardW, h, bBg, bBorder);

    sprite->setTextDatum(ML_DATUM);
    sprite->setTextColor(bFg, bBg);
    sprite->drawString("BALL", ballX + 10, y + h / 2, 2);

    // 青いドット + 状態文字
    sprite->setTextDatum(MR_DATUM);
    if (state.ballDetected) {
      sprite->drawString("YES", ballX + cardW - 18, y + h / 2, 2);
      sprite->fillCircle(ballX + cardW - 8, y + h / 2, 3, UITheme::COLOR_ACCENT);
    } else {
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, bBg);
      sprite->drawString("NO", ballX + cardW - 10, y + h / 2, 2);
    }
  }

  // 2. 中段: ★大型 IMU & G-METER モーションカード (H: 70px)
  {
    int y = 102;
    int h = 70;
    uint16_t border = (state.imu.status == IMU_ERROR)  ? UITheme::COLOR_DANGER :
                      (state.imu.status == IMU_SHOCK)  ? UITheme::COLOR_DANGER :
                      (state.imu.status == IMU_ACTIVE) ? UITheme::COLOR_ACCENT : UITheme::COLOR_BORDER;
    drawCard(x, y, w, h, UITheme::COLOR_CARD_BG, border);

    // --- 左側: 2D Gメーター (Acceleration Circle) ---
    int cx = x + 38;
    int cy = y + 35;

    // 外枠円 (半径 24: 最大±2.0G目安)
    sprite->drawCircle(cx, cy, 24, UITheme::COLOR_BORDER);
    // 十字クロスヘア
    sprite->drawFastHLine(cx - 20, cy, 41, UITheme::COLOR_BG);
    sprite->drawFastVLine(cx, cy - 20, 41, UITheme::COLOR_BG);
    // 1.0G 目安リング (半径 12)
    sprite->drawCircle(cx, cy, 12, UITheme::COLOR_BORDER);

    // 連動して動く Gボールドット (未接続時はグレー小ドット)
    if (!state.imu.connected || state.imu.status == IMU_NONE) {
      sprite->fillCircle(cx, cy, 3, UITheme::COLOR_BORDER);
    } else {
      int bx = constrain(cx + state.imu.dotOffsetX, cx - 18, cx + 18);
      int by = constrain(cy + state.imu.dotOffsetY, cy - 18, cy + 18);
      uint16_t bCol = (!state.imu.ok || state.imu.status == IMU_ERROR) ? UITheme::COLOR_DANGER :
                      (state.imu.status == IMU_SHOCK)                  ? UITheme::COLOR_DANGER :
                      (state.imu.accelG >= 1.0f)                       ? UITheme::COLOR_WARNING : UITheme::COLOR_ACCENT;
      sprite->fillCircle(bx, by, 5, bCol);
      sprite->fillCircle(bx - 1, by - 1, 1, UITheme::COLOR_TEXT_WHITE); // Apple風ハイライト
    }

    // --- 右側: 詳細加速度データ ---
    int dataX = x + 74;

    // 上段: タイトル ＆ ステータスバッジ
    sprite->setTextDatum(TL_DATUM);
    sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
    sprite->drawString("ACCEL / IMU", dataX, y + 8, 2);

    sprite->setTextDatum(TR_DATUM);
    if (!state.imu.connected || state.imu.status == IMU_NONE) {
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString("NO IMU", x + w - 10, y + 8, 2);

      sprite->setTextDatum(TL_DATUM);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString("---", dataX, y + 28, 2);
    } else if (!state.imu.ok || state.imu.status == IMU_ERROR) {
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
      sprite->drawString("ERR", x + w - 10, y + 8, 2);

      sprite->setTextDatum(TL_DATUM);
      sprite->drawString("Sensor error", dataX, y + 28, 2);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString("Total: --- G", dataX, y + 48, 2);
    } else {
      if (state.imu.status == IMU_SHOCK) {
        sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
        sprite->drawString("SHOCK", x + w - 10, y + 8, 2);
      } else if (state.imu.status == IMU_ACTIVE) {
        sprite->setTextColor(UITheme::COLOR_ACCENT, UITheme::COLOR_CARD_BG);
        sprite->drawString("DRIVE", x + w - 10, y + 8, 2);
      } else {
        sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
        sprite->drawString("IDLE", x + w - 10, y + 8, 2);
      }

      // 中段: 前後 X / 左右 Y 加速度 [G] (Font 2)
      sprite->setTextDatum(TL_DATUM);
      sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_CARD_BG);
      char accBuf[32];
      snprintf(accBuf, sizeof(accBuf), "X:%+.2f Y:%+.2f", state.imu.accelX, state.imu.accelY);
      sprite->drawString(accBuf, dataX, y + 28, 2);

      // 下段: 合成加速度 G値 (Font 2)
      char gBuf[24];
      snprintf(gBuf, sizeof(gBuf), "Total: %.2f G", state.imu.accelG);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString(gBuf, dataX, y + 48, 2);
    }
  }

  // 3. 下段: 車輪回転速度 (コンパクト 1行4輪レイアウト: H: 56px)
  {
    int y = 178;
    int h = 56;
    drawCard(x, y, w, h, UITheme::COLOR_CARD_BG, UITheme::COLOR_BORDER);

    sprite->setTextDatum(TL_DATUM);
    sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
    sprite->drawString("WHEEL SPEED", x + 10, y + 6, 2);

    sprite->setTextDatum(TR_DATUM);
    sprite->drawString("rad/s", x + w - 10, y + 6, 2);

    int colW = w / 4; // 55px
    int rowY = y + 28;

    for (int i = 0; i < 4; i++) {
      int itemX = x + i * colW + 6;
      bool ok = state.motors[i].ok;

      sprite->setTextDatum(TL_DATUM);
      sprite->setTextColor(ok ? UITheme::COLOR_TEXT_MUTED : UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
      sprite->drawString(String(i + 1) + ":", itemX, rowY, 2);

      sprite->setTextColor(ok ? UITheme::COLOR_TEXT_MAIN : UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
      String valStr = ok ? String(state.motors[i].velocity, 1) : "---";
      sprite->drawString(valStr, itemX + 16, rowY, 2);
    }
  }
}

void UIRenderer::drawTestView(const RobotState& state) {
  int x = 12;
  int w = UITheme::MAIN_W - 24; // 220px

  // 1. 上段: キャパシタ状態 (左) ＋ ミニ 2D 加速度Gメーター (右)
  {
    int y = 60;
    int h = 38;
    CapStatusMode capMode = state.getCapStatus();
    sprite->setTextDatum(TL_DATUM);

    // --- 左側: キャパシタ状態 (X: 12〜106) ---
    if (capMode == CAP_CHARGING) {
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_BG);
      sprite->drawString("CAP " + String(state.capPercent) + "% CHG", x, y + 2, 2);
      sprite->drawString("High voltage", x, y + 20, 2);
    } else if (capMode == CAP_READY) {
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_BG);
      sprite->drawString("CAP " + String(state.capPercent) + "% RDY", x, y + 2, 2);
      sprite->drawString("High voltage", x, y + 20, 2);
    } else if (capMode == CAP_DISCHARGING) {
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_BG);
      sprite->drawString("CAP " + String(state.capPercent) + "% DIS", x, y + 2, 2);
      sprite->drawString("High voltage", x, y + 20, 2);
    } else {
      sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_BG);
      sprite->drawString("CAP " + String(state.capPercent) + "% SAFE", x, y + 2, 2);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_BG);
      sprite->drawString("Not charged", x, y + 20, 2);
    }

    // --- 右側: ミニ 2D 加速度 Gメーターカード (X: 112〜232, W: 120, H: 38) ---
    int imuX = 112;
    int imuW = 120;
    uint16_t imuBorder = (state.imu.status == IMU_ERROR)  ? UITheme::COLOR_DANGER :
                         (state.imu.status == IMU_SHOCK)  ? UITheme::COLOR_DANGER :
                         (state.imu.status == IMU_ACTIVE) ? UITheme::COLOR_ACCENT : UITheme::COLOR_BORDER;
    drawCard(imuX, y, imuW, h, UITheme::COLOR_CARD_BG, imuBorder);

    // ミニ円形 Gメーター (中心: 130, 79, 外半径 14)
    int cx = imuX + 18;
    int cy = y + h / 2;
    sprite->drawCircle(cx, cy, 14, UITheme::COLOR_BORDER);
    sprite->drawFastHLine(cx - 11, cy, 23, UITheme::COLOR_BG);
    sprite->drawFastVLine(cx, cy - 11, 23, UITheme::COLOR_BG);
    sprite->drawCircle(cx, cy, 7, UITheme::COLOR_BORDER);

    if (!state.imu.connected || state.imu.status == IMU_NONE) {
      sprite->fillCircle(cx, cy, 2, UITheme::COLOR_BORDER);

      int tx = imuX + 36;
      sprite->setTextDatum(TL_DATUM);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString("---", tx, y + 2, 2);

      sprite->setTextDatum(TL_DATUM);
      sprite->drawString("NO IMU", tx, y + 20, 2);
    } else if (!state.imu.ok || state.imu.status == IMU_ERROR) {
      sprite->fillCircle(cx, cy, 3, UITheme::COLOR_DANGER);

      int tx = imuX + 36;
      sprite->setTextDatum(TL_DATUM);
      sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
      sprite->drawString("---", tx, y + 2, 2);

      sprite->setTextDatum(TR_DATUM);
      sprite->drawString("ERR", imuX + imuW - 6, y + 2, 2);

      sprite->setTextDatum(TL_DATUM);
      sprite->drawString("IMU ERR", tx, y + 20, 2);
    } else {
      int bx = constrain(cx + (state.imu.dotOffsetX * 10) / 18, cx - 10, cx + 10);
      int by = constrain(cy + (state.imu.dotOffsetY * 10) / 18, cy - 10, cy + 10);
      uint16_t bCol = (state.imu.status == IMU_SHOCK) ? UITheme::COLOR_DANGER :
                      (state.imu.accelG >= 1.0f)      ? UITheme::COLOR_WARNING : UITheme::COLOR_ACCENT;
      sprite->fillCircle(bx, by, 3, bCol);

      // 数値: 上段に Total G + 状態, 下段に X/Y 加速度
      int tx = imuX + 36;
      sprite->setTextDatum(TL_DATUM);
      char gStr[16];
      snprintf(gStr, sizeof(gStr), "%.2fG", state.imu.accelG);
      sprite->setTextColor(UITheme::COLOR_TEXT_MAIN, UITheme::COLOR_CARD_BG);
      sprite->drawString(gStr, tx, y + 2, 2);

      sprite->setTextDatum(TR_DATUM);
      if (state.imu.status == IMU_SHOCK) {
        sprite->setTextColor(UITheme::COLOR_DANGER, UITheme::COLOR_CARD_BG);
        sprite->drawString("SHK", imuX + imuW - 6, y + 2, 2);
      } else if (state.imu.status == IMU_ACTIVE) {
        sprite->setTextColor(UITheme::COLOR_ACCENT, UITheme::COLOR_CARD_BG);
        sprite->drawString("DRV", imuX + imuW - 6, y + 2, 2);
      } else {
        sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
        sprite->drawString("IDL", imuX + imuW - 6, y + 2, 2);
      }

      sprite->setTextDatum(TL_DATUM);
      char xyStr[24];
      snprintf(xyStr, sizeof(xyStr), "%+.1f/%+.1f", state.imu.accelX, state.imu.accelY);
      sprite->setTextColor(UITheme::COLOR_TEXT_MUTED, UITheme::COLOR_CARD_BG);
      sprite->drawString(xyStr, tx, y + 20, 2);
    }
  }

  // 2. 2x2 テストボタン
  int gridY = 102;
  int btnW = (w - 8) / 2;
  int btnH = 62;
  int col0X = x;
  int col1X = x + btnW + 8;
  int row0Y = gridY;
  int row1Y = gridY + btnH + 8;

  // ① ドリブラ (左上)
  {
    bool on = state.dribblerOn;
    uint16_t bg = on ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_CARD_BG;
    uint16_t border = on ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_BORDER;
    uint16_t tCol = on ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MAIN;
    uint16_t sCol = on ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MUTED;
    const char* sub = on ? "RUNNING" : "STOPPED";

    drawCard(col0X, row0Y, btnW, btnH, bg, border);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(tCol, bg);
    sprite->drawString("Dribbler", col0X + btnW / 2, row0Y + 20, 2);
    sprite->setTextColor(sCol, bg);
    sprite->drawString(sub, col0X + btnW / 2, row0Y + 44, 2);
  }

  // ② キック (右上 - タップ時に視覚フィードバック反転)
  {
    bool active = (state.kickFeedbackTime > 0);
    uint16_t bg = active ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_CARD_BG;
    uint16_t border = active ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_BORDER;
    uint16_t tCol = active ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MAIN;
    uint16_t sCol = active ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MUTED;
    const char* sub = active ? "FIRING!" : "Power 50%";

    drawCard(col1X, row0Y, btnW, btnH, bg, border);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(tCol, bg);
    sprite->drawString("Kick", col1X + btnW / 2, row0Y + 20, 2);
    sprite->setTextColor(sCol, bg);
    sprite->drawString(sub, col1X + btnW / 2, row0Y + 44, 2);
  }

  // ③ チップキック (左下 - タップ時に視覚フィードバック反転)
  {
    bool active = (state.chipFeedbackTime > 0);
    uint16_t bg = active ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_CARD_BG;
    uint16_t border = active ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_BORDER;
    uint16_t tCol = active ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MAIN;
    uint16_t sCol = active ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MUTED;
    const char* sub = active ? "FIRING!" : "Power 20%";

    drawCard(col0X, row1Y, btnW, btnH, bg, border);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(tCol, bg);
    sprite->drawString("Chip Kick", col0X + btnW / 2, row1Y + 20, 2);
    sprite->setTextColor(sCol, bg);
    sprite->drawString(sub, col0X + btnW / 2, row1Y + 44, 2);
  }

  // ④ モーター (右下 - 自動停止カウントダウン対応)
  {
    bool on = state.isMotorTesting;
    uint16_t bg = on ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_CARD_BG;
    uint16_t border = on ? UITheme::COLOR_DARK_BTN : UITheme::COLOR_BORDER;
    uint16_t tCol = on ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MAIN;
    uint16_t sCol = on ? UITheme::COLOR_TEXT_WHITE : UITheme::COLOR_TEXT_MUTED;

    drawCard(col1X, row1Y, btnW, btnH, bg, border);
    sprite->setTextDatum(MC_DATUM);
    sprite->setTextColor(tCol, bg);
    sprite->drawString("Motor", col1X + btnW / 2, row1Y + 20, 2);
    sprite->setTextColor(sCol, bg);

    if (on) {
      String sub = "Stop " + String(state.motorTestRemainingSec) + "s";
      sprite->drawString(sub, col1X + btnW / 2, row1Y + 44, 2);
    } else {
      sprite->drawString("3s Test", col1X + btnW / 2, row1Y + 44, 2);
    }
  }
}
