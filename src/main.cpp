/**
 * @file main.cpp
 * @author Jordi Gauchía (jgauchia@jgauchia.com)
 * @brief  ICENAV - ESP32 GPS Navigator main code
 * @version 0.3.2
 * @date 2026-10
 */

#include <Arduino.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#include "hal.hpp"
#include "gps.hpp"
#include "storage.hpp"
#include "tft.hpp"
#include "connectivity.hpp"
#include "fileServer.hpp"
#include "battery.hpp"
#include "navContext.hpp"
#include "maps.hpp"
#include "diag.hpp"
#include "lvglSubjects.hpp"
#ifdef WAVESHARE_P4_35
    #include "axp2101.hpp"
    extern Axp2101 axp2101;
#endif
#ifdef BME280
    #include "bme.hpp"
    extern BME280_Driver bme;
#endif
#if defined(COMPASS_AUTO) || defined(IMU_MPU9250)
    #include "compass.hpp"
    extern Compass compass;
#endif
#ifdef MPU6050
    #include "imu.hpp"
    extern MPU6050_Driver mpu;
#endif

extern Storage storage;
extern Battery battery;
extern Maps mapView;

#include "timezone.c"
#include "settings.hpp"
#include "lvglSetup.hpp"
#include "mainScr.hpp"
#include "tasks.hpp"

/**
 * @brief Initialize the ESP32 GPS Navigator system
 */
void setup()
{
    #ifdef ICENAV_BOARD
        Serial.begin(115200);
        Serial.println("BOOT: setup entered");
    #endif
    #if defined(CONFIG_IDF_TARGET_ESP32P4) && !defined(WAVESHARE_P4_35)
        // Power-off wakeup: re-sleep until the power button is pressed.
        if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER)
        {
            gpio_set_direction((gpio_num_t)BOARD_BOOT_PIN, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)BOARD_BOOT_PIN, GPIO_PULLUP_ONLY);
            if (gpio_get_level((gpio_num_t)BOARD_BOOT_PIN) != 0)
            {
                esp_sleep_enable_timer_wakeup(POWEROFF_POLL_US);
                esp_deep_sleep_start();
            }
        }
    #endif

    gpsMutex          = xSemaphoreCreateMutex();
    navCtx.routeMutex = xSemaphoreCreateMutex();
    sensorMutex       = xSemaphoreCreateMutex();
    lutInit = initTrigLUT();
    initHAL();
    #ifdef ICENAV_BOARD
        Serial.println("BOOT: HAL ready");
    #endif
    bool sdOk = false;
    #ifdef ICENAV_BOARD
        // Hold the panel in reset so its SDO cannot clamp the shared MISO
        // line, then mount the card before LovyanGFX takes the bus.
        pinMode(TFT_SPI_RST, OUTPUT);
        digitalWrite(TFT_SPI_RST, LOW);
        Serial.println("BOOT: SD before display");
        sdOk = (storage.initSD() == ESP_OK);
        Serial.printf("BOOT: SD before display %s\r\n", sdOk ? "mounted" : "failed");
    #else
        sdOk = (storage.initSD() == ESP_OK);
    #endif
    bool spiffsOk = (storage.initSPIFFS() == ESP_OK);
    #ifdef ICENAV_BOARD
        Serial.printf("BOOT: LittleFS %s\r\n", spiffsOk ? "ready" : "failed");
    #endif
    if (!spiffsOk)
        ESP_LOGE("main", "SPIFFS init failed — assets unavailable");
    battery.initADC();
    initTFT();
    #ifdef ICENAV_BOARD
        Serial.printf("BOOT: TFT ready %ux%u\r\n", TFT_WIDTH, TFT_HEIGHT);
    #endif
    #ifdef ICENAV_BOARD
        if (!sdOk)
        {
            vTaskDelay(pdMS_TO_TICKS(200));
            sdOk = (storage.initSD() == ESP_OK);
        }
    #endif
    if (!sdOk)
        ESP_LOGE("main", "SD card init failed — map data unavailable");
    #ifdef ICENAV_BOARD
        Serial.printf("BOOT: SD %s\r\n", sdOk ? "mounted" : "missing");
    #endif
    diagBootReport();
    #ifdef WAVESHARE_P4_35
        // AXP2101 shares the touch I2C bus, already brought up by initTFT()
        // (LovyanGFX owns the port; see i2c_espidf's P4 guard).
        axp2101.begin(I2C_PORT);
    #endif
    #if defined(BME280) && defined(TOUCH_CAPACITIVE)
        // BME280 shares the same LovyanGFX-owned I2C bus as the touch
        // controller (and, on WAVESHARE_P4_35, the AXP2101 PMIC).
        bme.beginShared(I2C_PORT);
    #endif
    #if defined(COMPASS_AUTO) && defined(TOUCH_CAPACITIVE)
        // Compass shares the same LovyanGFX-owned I2C bus; chip (QMC5883L
        // or HMC5883L) is auto-detected at runtime.
        compass.initShared(I2C_PORT);
    #elif defined(IMU_MPU9250) && defined(TOUCH_CAPACITIVE)
        // Compass (MPU9250/AK8963) shares the same LovyanGFX-owned I2C bus.
        compass.init();
        vTaskDelay(pdMS_TO_TICKS(50));
    #endif
    #if defined(MPU6050) && defined(TOUCH_CAPACITIVE)
        // IMU shares the same LovyanGFX-owned I2C bus.
        mpu.beginShared(I2C_PORT);
    #endif
    createGpxFolders();
    loadPreferences();
    mapView.initMap(TFT_WIDTH, TFT_HEIGHT - statusBarHeight);
    gps.init();
    initLVGL();
    #if CONFIG_IDF_TARGET_ESP32P4
        // Warm up the LVGL flush/DMA path with a throwaway refresh before the
        // splash screen. Without this, the first real lv_refr_now (inside
        // lv_screen_load_anim) hangs forever in Bus_SPI::wait() — the SPI_USR
        // busy-wait never clears because the panel's DMA/flush state was never
        // armed by a prior transfer. Only reproduces with the SD card mounted.
        lv_obj_invalidate(lv_screen_active());
        lv_refr_now(display_drv);
    #endif
    #ifndef ICENAV_BOARD
        if (!sdOk)
        {
            showMsg(LV_SYMBOL_WARNING, "SD card not found\nMap data unavailable");
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    #endif
    gps.gpsData.latitude = gps.getLat();
    gps.gpsData.longitude = gps.getLon();
    gps.publishSnapshot();
    initGpsTask();
    initSensorTask();
    initGuiTask();
    initNavTask();
    connectivity().setPins();
    #ifndef DISABLE_CLI
        initCLI();
        initCLITask();
    #endif
    connectivity().begin();
    if (connectivity().isConnected() && enableWeb)
        fileServer().start();
    vTaskSuspend(guiTaskHandle);
    splashScreen();
    isSearchingSat = false;
    loadMainScreen();
    vTaskResume(guiTaskHandle);
    forceMapRedraw();
}

/**
 * @brief Main application loop
 */
void loop()
{
    #ifdef ICENAV_BOARD
        // The shared display/SD bus can become ready only after the UI starts.
        // Retry a few times here, then stop to avoid repeated display glitches.
        static uint8_t sdLateAttempts = 0;
        static uint32_t sdNextRetryMs = 0;
        if (!storage.getSdLoaded() && sdLateAttempts < 3)
        {
            const uint32_t now = millis();
            if (sdNextRetryMs == 0)
                sdNextRetryMs = now + 3000;
            if ((int32_t)(now - sdNextRetryMs) >= 0)
            {
                if (lvgl_mutex != nullptr && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(500)) == pdTRUE)
                {
                    ++sdLateAttempts;
                    const bool mounted = (storage.initSD() == ESP_OK);
                    Serial.printf("SD auto retry %u: %s\r\n", sdLateAttempts, mounted ? "mounted" : "failed");
                    if (mounted)
                    {
                        createGpxFolders();
                        mapView.updateMap();
                        forceMapRedraw();
                    }
                    xSemaphoreGive(lvgl_mutex);
                    sdNextRetryMs = millis() + 4000;
                }
                else
                {
                    sdNextRetryMs = now + 500;
                }
            }
        }
    #endif
    if (enableWeb)
        fileServer().process();

    vTaskDelay(pdMS_TO_TICKS(10));
}
