/**
 * @file tft.cpp
 * @author Jordi Gauchía (jgauchia@jgauchia.com)
 * @brief TFT definition and functions
 * @version 0.3.2
 * @date 2026-10
 */

#include "tft.hpp"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>

static const char *TAG = "TFT";

TFT_eSPI tft = TFT_eSPI();
bool repeatCalib = false;
uint16_t TFT_WIDTH = 0;
uint16_t TFT_HEIGHT = 0;
bool waitScreenRefresh = false;
extern Storage storage;

/**
 * @brief Turn on TFT (Wake up Mode) for ILI9488
 */
void tftOn(uint8_t brightness)
{
    tft.writecommand(0x11);
    vTaskDelay(pdMS_TO_TICKS(120));
    tft.setBrightness(brightness);
}

/**
 * @brief Turn off TFT (Sleep Mode) for ILI9488
 */
void tftOff()
{
    tft.setBrightness(0);
    tft.writecommand(0x10);
}

/**
 * @brief Touch calibrate
 */
void touchCalibrate()
{
    uint16_t calData[8];
    uint8_t calDataOK = 0;

    // Touch calibration runs before initSD() creates the SD mutex. This file is
    // on LittleFS, so access it directly instead of going through Storage.
    FILE* f = fopen(calibrationFile, "rb");

    if (f != NULL)
    {
        if (repeatCalib)
            remove(calibrationFile);
        else
            if (fread(calData, 1, sizeof(calData), f) == sizeof(calData))
                calDataOK = 1;
        fclose(f);
    }
    else
        ESP_LOGE(TAG, "Touch calibration doesn't exists");

    if (calDataOK && !repeatCalib)
        tft.setTouchCalibrate(calData);
    else
    {
        static const lgfx::v1::GFXfont* fontSmall;
        static const lgfx::v1::GFXfont* fontLarge;

        #ifdef LARGE_SCREEN
            fontSmall = &fonts::DejaVu18;
            fontLarge = &fonts::DejaVu40;
        #else
            fontSmall = &fonts::DejaVu12;
            fontLarge = &fonts::DejaVu24;
        #endif

        TFT_eSprite touchSprite = TFT_eSprite(&tft);  
        touchSprite.createSprite(tft.width(), tft.height());  

        // A newly connected display may be tested before its touch wires are
        // installed. Continue booting after the prompt instead of waiting
        // forever inside calibrateTouch() with no controller to tap.
        if (!repeatCalib)
        {
            touchSprite.fillSprite(TFT_BLACK);
            touchSprite.drawCenterString("TAP TO CALIBRATE TOUCH", tft.width() >> 1, tft.height() >> 1, fontSmall);
            touchSprite.pushSprite(0, 0);
            uint16_t touchX = 0, touchY = 0;
            const uint32_t deadline = millis() + 15000;
            bool touched = false;
            while ((int32_t)(millis() - deadline) < 0)
            {
                if (tft.getTouch(&touchX, &touchY))
                {
                    touched = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (!touched)
            {
                touchSprite.deleteSprite();
                return;
            }
            while (tft.getTouch(&touchX, &touchY))
                vTaskDelay(pdMS_TO_TICKS(20));
        }

        touchSprite.drawCenterString("TOUCH THE ARROW MARKER.", tft.width() >> 1, tft.height() >> 1, fontSmall);
        touchSprite.pushSprite(0,0);

        tft.calibrateTouch(calData, TFT_WHITE, TFT_BLACK, std::max(tft.width(), tft.height()) >> 3);
        touchSprite.drawCenterString("DONE!", tft.width() >> 1, (tft.height() >> 1) + (tft.fontHeight(fontSmall) * 2), fontLarge);
        touchSprite.pushSprite(0,0);
        vTaskDelay(pdMS_TO_TICKS(500));
        touchSprite.drawCenterString("TOUCH TO CONTINUE.", tft.width() >> 1, (tft.height() >> 1) + (tft.fontHeight(fontLarge) * 2), fontSmall);
        touchSprite.pushSprite(0,0);

        FILE* f = fopen(calibrationFile, "wb");
        if (f)
        {
            ESP_LOGV(TAG, "Calibration saved");
            fwrite(calData, 1, sizeof(calData), f);
            fclose(f);
        }
        else
            ESP_LOGE(TAG, "Calibration not saved!");

        uint16_t touchX;
        uint16_t touchY;
        while (!tft.getTouch(&touchX, &touchY));

        touchSprite.deleteSprite();
    }
}

/**
 * @brief Init TFT display
 */
void initTFT()
{
    #ifdef ICENAV_BOARD
        Serial.println("BOOT: tft.init begin");
    #endif
    tft.init();
    #ifdef ICENAV_BOARD
        Serial.println("BOOT: tft.init done");
    #endif

    #ifdef T4_S3
    //   tft.enableFrameBuffer(false);
    #endif

    #ifdef TDECK_ESP32S3
        tft.setRotation(1);
    #endif

    #ifdef ILI9341_NOTOUCH_SPI
        tft.setRotation(3);
    #endif

    TFT_HEIGHT = tft.height();
    TFT_WIDTH = tft.width();

    tft.initDMA();
    tft.fillScreen(TFT_BLACK);

    // Capacitive touch controllers report already-calibrated coordinates,
    // so the resistive calibration flow only applies to XPT2046.
    #if defined(TOUCH_INPUT) && defined(TOUCH_RESISTIVE)
        #ifdef ICENAV_BOARD
            Serial.println("BOOT: touch calibration begin");
        #endif
        touchCalibrate();
        #ifdef ICENAV_BOARD
            Serial.println("BOOT: touch calibration done");
        #endif
    #endif
}
