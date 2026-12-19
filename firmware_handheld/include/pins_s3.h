#pragma once
#include <cstdint>

constexpr int PIN_TFT_SCLK = 12;
constexpr int PIN_TFT_MOSI = 11;
constexpr int PIN_TFT_RST  = 13;
constexpr int PIN_TFT_DC   =  9;
constexpr int PIN_TFT_CS   = 10;
constexpr int PIN_TFT_BLK  =  8;

constexpr int PIN_ENC_A    =  4;
constexpr int PIN_ENC_B    =  5;
constexpr int PIN_ENC_PUSH =  6;
constexpr int PIN_KEY_K0   =  7;

// 板载 WS2812 RGB LED 直接使用 GPIO 48 + rgbLedWrite(48, r, g, b)
