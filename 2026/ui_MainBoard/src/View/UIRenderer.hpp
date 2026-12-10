#pragma once

#include <SPI.h>
#include <TFT_eSPI.h>
#include "Model/RobotState.hpp"
#include "View/Theme.hpp"

class UIRenderer {
public:
  UIRenderer(TFT_eSPI* tft, TFT_eSprite* sprite) : tft(tft), sprite(sprite) {}

  void init();
  void render(RobotState& state, bool forceFull = false);

private:
  TFT_eSPI* tft;
  TFT_eSprite* sprite;

  // 各画面パーツの描画
  void drawHeader(const RobotState& state);
  void drawSidebar(const RobotState& state);
  void drawSensorView(const RobotState& state);
  void drawTestView(const RobotState& state);

  // 補助描画関数
  void drawCard(int x, int y, int w, int h, uint16_t bg, uint16_t border);
  void drawButton(int x, int y, int w, int h, const char* title, const char* subtitle,
                  uint16_t bg, uint16_t border, uint16_t titleCol, uint16_t subCol);
};
