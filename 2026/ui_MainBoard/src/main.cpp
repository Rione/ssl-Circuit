#include <Arduino.h>
#include <TFT_eSPI.h>
#include "display.h"
#include "touchscreen.h"
#include "Media/MediaExecutor.hpp"

#include "Model/RobotState.hpp"
#include "View/UIRenderer.hpp"
#include "Controller/AppController.hpp"

// ハードウェアオブジェクト
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite sprite = TFT_eSprite(&tft);
DISPLAY_DEVICE displayDevice = DISPLAY_DEVICE(&tft, &sprite);

XPT2046_Touchscreen ts = XPT2046_Touchscreen(TOUCH_CS);
TOUCHSCREEN touch = TOUCHSCREEN(&ts, TOUCH_CS);

MediaExecutor media;

// MVC アーキテクチャオブジェクト
RobotState state;
UIRenderer renderer(&tft, &sprite);
AppController controller(&touch, &media);

void setup() {
  Serial.begin(115200);

  // ハードウェア初期化
  displayDevice.init();
  controller.init();
  renderer.init();
  media.init();

  // 起動ブザー
  media.playFuncBuzzer(playType::START);

  // 初回画面描画
  state.isDirty = true;
  renderer.render(state, true);
  state.isDirty = false;
}

void loop() {
  // ----------------------------------------------------
  // 【ステップ1: Input（入力の収集）】
  // ----------------------------------------------------
  controller.updateInput(state);
  controller.processSerial(state);

  // ----------------------------------------------------
  // 【ステップ2: Update（演算・状態更新のみ）】
  // ----------------------------------------------------
  controller.updateTimers(state);
  media.execute();

  // ----------------------------------------------------
  // 【ステップ3: Render（部分更新・描画）】
  // ※最大50fps (20ms間隔) に短縮し、瞬時レスポンスを実現
  // ----------------------------------------------------
  static uint32_t lastRenderTime = 0;
  if (state.isDirty && (millis() - lastRenderTime >= 20)) {
    lastRenderTime = millis();
    renderer.render(state);
  }
}
