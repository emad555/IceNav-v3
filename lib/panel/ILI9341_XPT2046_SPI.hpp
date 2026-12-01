/**
 * @file ILI9341_XPT2046_SPI.hpp
 * @author Jordi Gauchía (jgauchia@jgauchia.com)
 * @brief  LOVYANGFX TFT driver for ILI9341 SPI With XPT2046 Touch controller
 * @version 0.3.2
 * @date 2026-10
 */

#pragma once

#define TOUCH_INPUT

#define PANEL_TYPE            lgfx::Panel_ILI9341
#define PANEL_BUS_SPI
#define PANEL_FREQ_WRITE      40000000
#define PANEL_FREQ_READ       16000000
#define PANEL_WIDTH           240
#define PANEL_HEIGHT          320

#define TOUCH_XPT2046
#define TOUCH_SPI_HOST        -1
#define TOUCH_BUS_SHARED      false
#define TOUCH_X_MAX           239
#define TOUCH_Y_MAX           319

#include "lgfxCommon.hpp"
