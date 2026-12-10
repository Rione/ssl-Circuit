#pragma once
#include <Arduino.h>

namespace UITheme {
  // RGB565 カラー定数 (Apple デザインフィロソフィー準拠)
  inline constexpr uint16_t COLOR_BG          = 0xF7BE; // #F5F5F7 Apple オフホワイト背景
  inline constexpr uint16_t COLOR_CARD_BG     = 0xFFFF; // #FFFFFF ピュアホワイトカード
  inline constexpr uint16_t COLOR_BORDER      = 0xCE79; // #CECED2 コントラストを最適化した境界線
  inline constexpr uint16_t COLOR_TEXT_MAIN   = 0x18E3; // #1D1D1F Apple Jet Black メイン文字
  inline constexpr uint16_t COLOR_TEXT_MUTED  = 0x8431; // #86868B Apple Muted サブ文字
  inline constexpr uint16_t COLOR_TEXT_WHITE  = 0xFFFF; // #FFFFFF 白文字
  
  inline constexpr uint16_t COLOR_ACCENT      = 0x039C; // #0071E3 Apple System Blue
  inline constexpr uint16_t COLOR_WARNING     = 0xFDA0; // #FF9500 Apple System Orange (TILT等)
  inline constexpr uint16_t COLOR_SUCCESS     = 0x3666; // #34C759 Apple System Green (LEVEL等)
  inline constexpr uint16_t COLOR_DANGER      = 0xF9C6; // #FF3B30 Apple System Red
  inline constexpr uint16_t COLOR_ESTOP_BG    = 0xF9C6; // #FF3B30 E-STOP背景（鮮やかで洗練されたレッド）
  inline constexpr uint16_t COLOR_DARK_BTN    = 0x18E3; // #1D1D1F アクティブ黒ボタン
  inline constexpr uint16_t COLOR_LOCKED_BG   = 0xF7BE; // #F5F5F7 ロック中背景
  inline constexpr uint16_t COLOR_LOCKED_TXT  = 0x8431; // #86868B ロック中文字

  // 角丸 (Apple Squircle風 大きめ角丸)
  inline constexpr int CARD_RADIUS = 10;

  // 画面レイアウト寸法
  inline constexpr int SCREEN_W = 320;
  inline constexpr int SCREEN_H = 240;

  // 右サイドバー寸法
  inline constexpr int SIDEBAR_X = 244;
  inline constexpr int SIDEBAR_W = 76;
  inline constexpr int BTN_SIDE_W = 68;
  inline constexpr int BTN_SIDE_X = 248;

  // メインエリア寸法
  inline constexpr int MAIN_X = 0;
  inline constexpr int MAIN_W = 244;
  inline constexpr int HEADER_H = 56;
}
