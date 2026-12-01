/**
 * @file tasks.cpp
 * @author Jordi Gauchía (jgauchia@jgauchia.com)
 * @brief  Core Tasks implementation for GPS and CLI management
 * @version 0.3.2
 * @date 2026-10
 * @details This file contains the implementation of FreeRTOS tasks for GPS data processing
 *          and CLI interface management. It handles thread-safe GPS data reading and
 *          command-line interface operations with proper mutex protection.
 */

#include "tasks.hpp"
#include "mainScr.hpp"
#include "../lvgl/src/lvglSubjects.hpp"
#include "logger.hpp"
#include "router.hpp"
#include "gpxParser.hpp"
#include <new>
#include "navContext.hpp"
#include "connectivity.hpp"
#include "sensors.hpp"
#include "storage.hpp"
#include "gpsMath.hpp"
#include "settings.hpp"
#include "preferences-keys.h"
#include <cstring>
#ifdef BUTTON_CURSOR
    #include "../../include/hal.hpp"
#endif
#include <dirent.h>
#include <sys/stat.h>
#include <cerrno>
#ifdef IMU_MPU9250
    #include "compass.hpp"
    extern MPU9250_Driver IMU;
#endif
#ifdef ENABLE_IMU
    #include "imu.hpp"
#endif

/**
 * @brief Selects the off-track sensitivity from the active routing profile.
 *
 * @details navSet.routeSpeed selects the ROUTE.bin graph (5=walk, 25=bike,
 *          above=car); the deviation thresholds follow the same profile:
 *          at walking pace the sustained-time condition dominates, car speeds
 *          need a tighter threshold and faster reaction, biking sits in
 *          between. Values are initial tuning references to be refined in
 *          field validation.
 *
 * @param config Navigation config to update (off-track threshold and reroute debounce).
 */
static void applyProfileNavParams(NavConfig &config)
{
    if (navSet.routeSpeed <= 5)         // WALK graph
    {
        config.offTrackThreshold = 75.0f;
        config.rerouteOffTimeMs  = 30000u;
        config.rerouteOffDistM   = 200.0f;
    }
    else if (navSet.routeSpeed <= 25)   // BIKE graph
    {
        config.offTrackThreshold = 65.0f;
        config.rerouteOffTimeMs  = 30000u;
        config.rerouteOffDistM   = 200.0f;
    }
    else                                // CAR graph
    {
        config.offTrackThreshold = 50.0f;
        config.rerouteOffTimeMs  = 15000u;
        config.rerouteOffDistM   = 200.0f;
    }
    config.rerouteCooldownMs = 60000u;
}

xSemaphoreHandle gpsMutex;
SemaphoreHandle_t sensorMutex = NULL;
TaskHandle_t gpsTaskHandle    = NULL;
TaskHandle_t guiTaskHandle    = NULL;
TaskHandle_t sensorTaskHandle = NULL;
TaskHandle_t navTaskHandle    = NULL;
#ifndef DISABLE_CLI
TaskHandle_t cliTaskHandle    = NULL;
#endif
extern Gps gps;
extern Maps mapView;
extern wayPoint loadWpt;
SensorData globalSensorData = {};

static constexpr float DUBAI_DEST_LAT = 25.197197f;
static constexpr float DUBAI_DEST_LON = 55.274376f;
static char dubaiDestName[] = "Dubai";
static constexpr const char *DUBAI_ROUTE_GPX = "/sdcard/TRK/fake_to_dubai.gpx";

static constexpr float ALAIN_DEST_LAT = 24.243317f;
static constexpr float ALAIN_DEST_LON = 55.726548f;
static char alainDestName[] = "Al Jimi Mall";

// Offline demo path from the indoor fake fix to Al Jimi Mall. Used when
// ROUTE.bin is unavailable so turn-by-turn can still be exercised.
static const float ALAIN_DEMO_TRACK[][2] = {
    {24.223389f, 55.693862f},
    {24.225200f, 55.697400f},
    {24.227100f, 55.701100f},
    {24.229000f, 55.704800f},
    {24.230900f, 55.708400f},
    {24.232800f, 55.711900f},
    {24.234700f, 55.715300f},
    {24.236600f, 55.718400f},
    {24.238500f, 55.721200f},
    {24.240200f, 55.723600f},
    {24.241700f, 55.725200f},
    {24.243317f, 55.726548f},
};

static bool loadEmbeddedAlainTrack()
{
    try
    {
        isTrackLoaded = false;
        navCtx.trackData.clear();
        navCtx.trackData.shrink_to_fit();
        navCtx.trackIndex.clear();
        navCtx.turnPoints.clear();
        navCtx.climbAnalyzer.clear();
        navCtx.navState = NavState{};
        resetNavigationUI();
        gps.resetSimulation();

        navCtx.trackData.reserve(sizeof(ALAIN_DEMO_TRACK) / sizeof(ALAIN_DEMO_TRACK[0]));
        float accum = 0.0f;
        for (size_t i = 0; i < sizeof(ALAIN_DEMO_TRACK) / sizeof(ALAIN_DEMO_TRACK[0]); ++i)
        {
            wayPoint pt = {};
            pt.lat = ALAIN_DEMO_TRACK[i][0];
            pt.lon = ALAIN_DEMO_TRACK[i][1];
            pt.ele = 280.0f;
            if (i > 0)
                accum += calcDist(ALAIN_DEMO_TRACK[i - 1][0], ALAIN_DEMO_TRACK[i - 1][1],
                                  pt.lat, pt.lon);
            pt.accumDist = accum;
            navCtx.trackData.push_back(pt);
        }
        buildTrackIndex(navCtx.trackData);
        navCtx.trackGpxStart = 0;
        {
            GPXParser gpx;
            navCtx.turnPoints = gpx.getTurnPointsSlidingWindow(12.0f, 40, 45.0f, 3, navCtx.trackData);
        }
        if (mapSet.showClimb)
            navCtx.climbAnalyzer.analyze(navCtx.trackData, 0);

        navCtx.wptNavActive.store(false);
        navCtx.trkNavActive.store(true);
        navCtx.rerouteRequested.store(false);
        isTrackLoaded = true;
        return true;
    }
    catch (const std::bad_alloc&)
    {
        navCtx.trackData.clear();
        navCtx.trackIndex.clear();
        navCtx.turnPoints.clear();
        navCtx.climbAnalyzer.clear();
        isTrackLoaded = false;
        return false;
    }
}

static void startAlainNavigationCb(void *userData)
{
    LV_UNUSED(userData);

    loadWpt = {};
    loadWpt.lat = ALAIN_DEST_LAT;
    loadWpt.lon = ALAIN_DEST_LON;
    loadWpt.ele = 0.0f;
    loadWpt.name = alainDestName;

    lv_obj_remove_flag(navTile, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(btnToggle3D, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(nameNav, alainDestName);
    lv_label_set_text_fmt(latNav, "%s", latFormatString(loadWpt.lat));
    lv_label_set_text_fmt(lonNav, "%s", lonFormatString(loadWpt.lon));

    if (zoom < 12 || zoom > 16)
        zoom = 15;
    mapView.setWaypoint(loadWpt.lat, loadWpt.lon);
    mapView.updateMap();

    navCtx.routeDstLat = loadWpt.lat;
    navCtx.routeDstLon = loadWpt.lon;

    navSet.simNavigation = true;
    cfg.saveBool(PKEYS::KSIM_NAV, true);
    gps.setFixedFakeGPS(true);

    const bool loaded = loadEmbeddedAlainTrack();
    if (loaded)
    {
        if (mapSet.vectorMap)
            lv_obj_remove_flag(btnToggle3D, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(turnByTurn, LV_OBJ_FLAG_HIDDEN);
        mapView.redrawTrack();
        mapView.updateMap();
        triggerMapRedraw();
        lv_obj_send_event(navTile, LV_EVENT_VALUE_CHANGED, NULL);
        lv_obj_send_event(mapTile, LV_EVENT_REFRESH, NULL);
        lv_obj_set_tile_id(tilesScreen, 1, 0, LV_ANIM_OFF);
        Serial.println("Al Jimi demo track loaded (sim)");
        return;
    }

    // Fallback: ask the street router if the SD graph is present.
    navCtx.trkNavActive.store(false);
    navCtx.wptNavActive.store(true);
    lv_subject_set_int(&subject_rerouting, 1);
    navCtx.rerouteRequested.store(true);
    lv_obj_send_event(navTile, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_send_event(mapTile, LV_EVENT_REFRESH, NULL);
    lv_obj_set_tile_id(tilesScreen, 1, 0, LV_ANIM_OFF);
}

static void startDubaiNavigationCb(void *userData)
{
    LV_UNUSED(userData);

    loadWpt = {};
    loadWpt.lat = DUBAI_DEST_LAT;
    loadWpt.lon = DUBAI_DEST_LON;
    loadWpt.ele = 0.0f;
    loadWpt.name = dubaiDestName;

    lv_obj_remove_flag(navTile, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(btnToggle3D, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(nameNav, dubaiDestName);
    lv_label_set_text_fmt(latNav, "%s", latFormatString(loadWpt.lat));
    lv_label_set_text_fmt(lonNav, "%s", lonFormatString(loadWpt.lon));

    mapView.setWaypoint(loadWpt.lat, loadWpt.lon);
    mapView.updateMap();

    navCtx.routeDstLat = loadWpt.lat;
    navCtx.routeDstLon = loadWpt.lon;

    bool loadedRoadRoute = false;
    if (storage.exists(DUBAI_ROUTE_GPX))
    {
        GPXParser gpx(DUBAI_ROUTE_GPX);
        try
        {
            isTrackLoaded = false;
            navCtx.trackData.clear();
            navCtx.trackData.shrink_to_fit();
            navCtx.trackIndex.clear();
            navCtx.turnPoints.clear();
            navCtx.climbAnalyzer.clear();
            navCtx.navState = NavState{};
            resetNavigationUI();
            gps.resetSimulation();

            if (gpx.loadTrack(navCtx.trackData) && !navCtx.trackData.empty())
            {
                buildTrackIndex(navCtx.trackData);
                navCtx.trackGpxStart = 0;
                navCtx.turnPoints = gpx.getTurnPointsSlidingWindow(18.0f, 10, 70.0f, 5, navCtx.trackData);
                if (mapSet.showClimb)
                    navCtx.climbAnalyzer.analyze(navCtx.trackData, 0);

                navCtx.wptNavActive.store(false);
                navCtx.trkNavActive.store(true);
                navCtx.rerouteRequested.store(false);
                isTrackLoaded = true;
                loadedRoadRoute = true;

                if (mapSet.vectorMap)
                    lv_obj_remove_flag(btnToggle3D, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(turnByTurn, LV_OBJ_FLAG_HIDDEN);
                mapView.redrawTrack();
                mapView.updateMap();
                triggerMapRedraw();
            }
        }
        catch (const std::bad_alloc&)
        {
            navCtx.trackData.clear();
            navCtx.trackIndex.clear();
            navCtx.turnPoints.clear();
            navCtx.climbAnalyzer.clear();
            isTrackLoaded = false;
            loadedRoadRoute = false;
            ESP_LOGW(TAG, "Not enough memory to load %s; using waypoint routing", DUBAI_ROUTE_GPX);
        }
    }

    if (loadedRoadRoute)
    {
        lv_obj_send_event(navTile, LV_EVENT_VALUE_CHANGED, NULL);
        lv_obj_send_event(mapTile, LV_EVENT_REFRESH, NULL);
        lv_obj_set_tile_id(tilesScreen, 1, 0, LV_ANIM_OFF);
        return;
    }

    navCtx.trkNavActive.store(false);
    navCtx.wptNavActive.store(true);
    lv_subject_set_int(&subject_rerouting, 1);
    navCtx.rerouteRequested.store(true);

    lv_obj_send_event(navTile, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_send_event(mapTile, LV_EVENT_REFRESH, NULL);
    lv_obj_set_tile_id(tilesScreen, 1, 0, LV_ANIM_OFF);
}

static void zoomInCb(void *userData)
{
    LV_UNUSED(userData);
    if (zoom < maxZoom)
    {
        zoom++;
        mapView.updateMap();
        lv_subject_set_int(&subject_map_offset_x, mapView.offsetX);
        lv_subject_set_int(&subject_map_offset_y, mapView.offsetY);
        lv_label_set_text_fmt(zoomLabel, "%2d", zoom);
        triggerMapRedraw();
    }
}

static void zoomOutCb(void *userData)
{
    LV_UNUSED(userData);
    if (zoom > minZoom)
    {
        zoom--;
        mapView.updateMap();
        lv_subject_set_int(&subject_map_offset_x, mapView.offsetX);
        lv_subject_set_int(&subject_map_offset_y, mapView.offsetY);
        lv_label_set_text_fmt(zoomLabel, "%2d", zoom);
        triggerMapRedraw();
    }
}

// Debug NMEA stats — written by gpsTask, read by GUI
uint32_t nmeaDebugOk     = 0;
uint32_t nmeaDebugErr    = 0;
uint32_t nmeaDebugCycles = 0;
uint32_t nmeaByteCount   = 0;
uint8_t  nmeaLastMsg     = 0;   // last GPS.nmeaMessage seen per cycle
portMUX_TYPE nmeaDebugMux = portMUX_INITIALIZER_UNLOCKED;

// Raw NMEA sentence ring buffer — written by gpsTask, read by debug tile
char    nmeaRawBuf[NMEA_RAW_LINES][NMEA_RAW_LEN] = {};
uint8_t nmeaRawHead = 0;

static constexpr TickType_t MUTEX_TIMEOUT_GPS  = pdMS_TO_TICKS(15);
static constexpr TickType_t MUTEX_TIMEOUT_SLOW = pdMS_TO_TICKS(10);
static constexpr uint32_t   REROUTE_MSG_MIN_MS = 2000u; /**< Minimum display time of the reroute progress message (ms) */

static const char* TAG = "TASK";

static void publishDecodedGpsFix(bool &satDataUpdated)
{
    fix = GPS.read();

    if (gpsMutex != NULL && xSemaphoreTake(gpsMutex, MUTEX_TIMEOUT_GPS) == pdTRUE)
    {
        gps.getGPSData();
        {
            LoggerGpsFix lgf;
            lgf.lat      = gps.gpsData.latitude;
            lgf.lon      = gps.gpsData.longitude;
            lgf.alt      = (int16_t)gps.gpsData.altitude;
            lgf.speedKmh = (float)gps.gpsData.speed;
            lgf.valid    = isGpsFixed && fix.valid.location;
            lgf.hasTime  = fix.valid.time && fix.valid.date;
            lgf.year     = (uint16_t)(2000 + fix.dateTime.year);
            lgf.month    = fix.dateTime.month;
            lgf.day      = fix.dateTime.date;
            lgf.hour     = fix.dateTime.hours;
            lgf.minute   = fix.dateTime.minutes;
            lgf.second   = fix.dateTime.seconds;
            if (storage.getSdLoaded())
                gpxLogger.update(lgf);
        }
        xSemaphoreGive(gpsMutex);
    }

    portENTER_CRITICAL(&nmeaDebugMux);
    nmeaDebugOk    = GPS.statistics.ok;
    nmeaDebugErr   = GPS.statistics.errors;
    nmeaLastMsg    = (uint8_t)GPS.nmeaMessage;
    nmeaDebugCycles++;
    portEXIT_CRITICAL(&nmeaDebugMux);

    if (GPS.sat_count > 0)
        satDataUpdated = true;
}

static struct
{
    time_t  lastTimeSent  = 0;
    uint8_t lastTempSent  = 255;
    bool    lastWifiState = false;
    int     lastSentValue = -1;
} sensorState;

/**
 * @brief GPS data processing task
 *
 * @details Continuously reads GPS data from the serial port, processes NMEA sentences,
 *          and updates the global GPS fix structure. Handles optional NMEA output to
 *          serial console and ensures thread-safe access using gpsMutex. The task runs
 *          on core 0 with high priority to ensure real-time GPS data processing.
 *
 * @param pvParameters Task parameters (unused in current implementation)
 */
void gpsTask(void *pvParameters)
{
    ESP_LOGV(TAG, "GPS Task - running on core %d", xPortGetCoreID());
    ESP_LOGV(TAG, "Stack size: %d", uxTaskGetStackHighWaterMark(NULL));
    char    lineBuf[NMEA_RAW_LEN] = {};
    uint8_t lineLen = 0;
    // Block-read scratch: sized to ~one NMEA sentence (NMEA_RAW_LEN = 88) with
    // margin. The drain loop below reads repeatedly, so this only bounds how many
    // bytes are handled per read() call, not how many can be processed per cycle;
    // any larger backlog (driver RX buffer is 2048 B) is consumed in later passes.
    uint8_t readBuf[128];
    while (1)
    {
        bool satDataUpdated = false;

        // Read the serial port and feed the parser WITHOUT holding gpsMutex.
        // Parsing and raw capture only touch the NMEA decoder and the debug ring
        // buffer; the published gps.gpsData snapshot is written under gpsMutex
        // only when a fix is actually decoded (below). This keeps the GUI from
        // ever waiting on the byte-level parsing loop.
        {
            // Keep a short diagnostic history without interrupting parsing.
            const bool captureRaw = true;
            if (!captureRaw)
                lineLen = 0;

            // Read in blocks and feed the parser byte by byte from the local
            // buffer (same bytes, same order a per-byte read() would yield).
            int n;
            while ((n = gpsPort.read(readBuf, sizeof(readBuf))) > 0)
            {
                portENTER_CRITICAL(&nmeaDebugMux);
                nmeaByteCount += (uint32_t)n;
                portEXIT_CRITICAL(&nmeaDebugMux);
                gps.noteReceivedBytes();
                if (nmea_output_enable && Serial.availableForWrite() >= n)
                    Serial.write(readBuf, n);

                for (int i = 0; i < n; i++)
                {
                    char c = (char)readBuf[i];

                    if (captureRaw)
                    {
                        if (c == '\n' || c == '\r')
                        {
                            if (lineLen > 0)
                            {
                                lineBuf[lineLen] = '\0';
                                portENTER_CRITICAL(&nmeaDebugMux);
                                strncpy(nmeaRawBuf[nmeaRawHead], lineBuf, NMEA_RAW_LEN - 1);
                                nmeaRawBuf[nmeaRawHead][NMEA_RAW_LEN - 1] = '\0';
                                nmeaRawHead = (nmeaRawHead + 1) % NMEA_RAW_LINES;
                                portEXIT_CRITICAL(&nmeaDebugMux);
                                lineLen = 0;
                            }
                        }
                        else if (lineLen < NMEA_RAW_LEN - 1)
                            lineBuf[lineLen++] = c;
                    }

                    GPS.handle((uint8_t)c);
                    while (GPS.available())
                    {
                        publishDecodedGpsFix(satDataUpdated);
                    }
                }
            }
        }

        portENTER_CRITICAL(&nmeaDebugMux);
        nmeaDebugOk = GPS.statistics.ok;
        nmeaDebugErr = GPS.statistics.errors;
        nmeaLastMsg = (uint8_t)GPS.nmeaMessage;
        portEXIT_CRITICAL(&nmeaDebugMux);
        gps.expireFix();

        vTaskDelay(1);
    }
}

/**
 * @brief Initialize GPS processing task
 *
 * @details Creates and starts the GPS task on core 0 with 4KB stack size and priority 2.
 *          Includes a 500ms delay after task creation to ensure proper initialization
 *          before other system components attempt to access GPS data.
 */
void initGpsTask()
{
    xTaskCreatePinnedToCore(gpsTask, PSTR("GPS Task"), 4096, NULL, 2, &gpsTaskHandle, 0);
    vTaskDelay(pdMS_TO_TICKS(500));
}

/**
 * @brief Command-line interface processing task
 *
 * @details Handles CLI operations including command parsing, execution, and response
 *          generation. Runs on core 1 with 11KB stack size. Peak usage measured
 *          at ~33KB with screenshot (scshot); 11KB provides 25% margin. The task
 *          processes commands at 60ms intervals to maintain responsive user interaction.
 *
 * @param param Task parameters (unused in current implementation)
 */
#ifndef DISABLE_CLI
#ifdef ICENAV_BOARD
static void gpxSmokeCb(void *)
{
    const bool oldWaypointOpt = isWaypointOpt;
    const bool oldTrackOpt = isTrackOpt;
    const bool oldGpxWaypoint = gpxWaypoint;
    const bool oldGpxTrack = gpxTrack;
    const bool oldMainScreen = isMainScreen;
    const uint8_t oldAction = gpxAction;

    isWaypointOpt = true;
    isTrackOpt = false;
    gpxAction = GPX_LOAD;
    updateGpxListScreen();
    const uint32_t rows = lv_table_get_row_count(listGPXScreen);
    Serial.printf("GPX smoke: rows=%lu\r\n", (unsigned long)rows);
    if (rows > 1)
    {
        const char *label = lv_table_get_cell_value(listGPXScreen, 1, 0);
        const char *file = lv_table_get_cell_value(listGPXScreen, 1, 1);
        Serial.printf("GPX smoke: first=%s file=%s\r\n", label ? label : "(null)", file ? file : "(null)");
        if (label && file && file[0])
        {
            const char *name = strlen(label) > 6 ? label + 6 : label;
            std::string path = std::string(wptFolder) + "/" + file;
            GPXParser parser(path.c_str());
            const wayPoint wp = parser.getWaypointInfo(name);
            Serial.printf("GPX smoke: lat=%.6f lon=%.6f name=%s\r\n", wp.lat, wp.lon,
                          wp.name ? wp.name : "(null)");
            free(wp.name);
            free(wp.time);
            free(wp.desc);
            free(wp.src);
            free(wp.sym);
            free(wp.type);
        }
    }
    isWaypointOpt = oldWaypointOpt;
    isTrackOpt = oldTrackOpt;
    gpxWaypoint = oldGpxWaypoint;
    gpxTrack = oldGpxTrack;
    isMainScreen = oldMainScreen;
    gpxAction = oldAction;
}

static void gpxUiSmokeCb(void *)
{
    isWaypointOpt = true;
    isTrackOpt = false;
    gpxAction = GPX_LOAD;
    updateGpxListScreen();
    lv_screen_load(listGPXScreen);
    isWaypointOpt = false;
    Serial.printf("GPX UI smoke: list opened, rows=%lu\r\n",
                  (unsigned long)lv_table_get_row_count(listGPXScreen));
}
#endif
void cliTask(void *param) 
{
    ESP_LOGV(TAG, "CLI Task - running on core %d", xPortGetCoreID());
    ESP_LOGV(TAG, "Stack size: %d", uxTaskGetStackHighWaterMark(NULL));
    static String serialCommand;
    while (1)
    {
        while (Serial.available() > 0)
        {
            char ch = (char)Serial.read();
            if (ch == '\r' || ch == '\n')
            {
                serialCommand.trim();
                serialCommand.toLowerCase();
                if (serialCommand == "fake")
                {
                    gps.setFixedFakeGPS(true);
                    auto snap = gps.getSnapshot();
                    Serial.println("GPS mode: FAKE");
                    Serial.printf("lat: %.8f\r\n", snap.latitude);
                    Serial.printf("lon: %.8f\r\n", snap.longitude);
                }
                else if (serialCommand == "real")
                {
                    navSet.simNavigation = false;
                    cfg.saveBool(PKEYS::KSIM_NAV, false);
                    gps.setFixedFakeGPS(false);
                    mapView.updateMap();
                    forceMapRedraw();
                    Serial.println("GPS mode: REAL");
                }
                else if (serialCommand == "navalain" || serialCommand == "navjimi")
                {
                    gps.setFixedFakeGPS(true);
                    lv_async_call(startAlainNavigationCb, NULL);
                    auto snap = gps.getSnapshot();
                    Serial.println("Navigation target: Al Jimi Mall");
                    Serial.printf("from lat: %.8f\r\n", snap.latitude);
                    Serial.printf("from lon: %.8f\r\n", snap.longitude);
                    Serial.printf("to lat: %.8f\r\n", ALAIN_DEST_LAT);
                    Serial.printf("to lon: %.8f\r\n", ALAIN_DEST_LON);
                }
                else if (serialCommand == "gps")
                {
                    uint32_t ok, err, cycles, bytes;
                    uint8_t lastMsg;
                    portENTER_CRITICAL(&nmeaDebugMux);
                    ok = nmeaDebugOk;
                    err = nmeaDebugErr;
                    cycles = nmeaDebugCycles;
                    bytes = nmeaByteCount;
                    lastMsg = nmeaLastMsg;
                    portEXIT_CRITICAL(&nmeaDebugMux);

                    Gps::GpsSnapshot snap = gps.getSnapshot();
                    Serial.printf("GPS mode: %s\r\n", snap.simulated ? "FAKE" : "REAL");
                    Serial.printf("GPS pins RX/TX: %u/%u\r\n", GPS_RX, GPS_TX);
                    Serial.printf("GPS baud: %ld\r\n", gpsBaudDetected);
                    Serial.printf("UART available: %d\r\n", gpsPort.available());
                    Serial.printf("Raw NMEA bytes: %lu\r\n", (unsigned long)bytes);
                    Serial.printf("Parsed OK: %lu\r\n", (unsigned long)ok);
                    Serial.printf("Parse errors: %lu\r\n", (unsigned long)err);
                    Serial.printf("Fix cycles: %lu\r\n", (unsigned long)cycles);
                    Serial.printf("Last NMEA msg: %u\r\n", lastMsg);
                    Serial.printf("fix.status: %d\r\n", (int)fix.status);
                    Serial.printf("location valid: %s\r\n", fix.valid.location ? "YES" : "NO");
                    Serial.printf("satellites: %u\r\n", gps.gpsData.satellites);
                    Serial.printf("lat: %.8f\r\n", snap.latitude);
                    Serial.printf("lon: %.8f\r\n", snap.longitude);
                    Serial.printf("heading: %u\r\n", snap.heading);
                    Serial.printf("speed: %u\r\n", snap.speed);
                    Serial.printf("Fix fresh: %s\r\n", snap.valid ? "YES" : "NO");
                    Serial.printf("RX age ms: %ld\r\n", snap.lastRxMs ? (long)(millisIDF() - snap.lastRxMs) : -1L);
                    Serial.printf("Fix age ms: %ld\r\n", snap.lastFixMs ? (long)(millisIDF() - snap.lastFixMs) : -1L);
                    Serial.printf("GPS UTC: %02u:%02u:%02u (time %s, date %s)\r\n",
                        fix.dateTime.hours, fix.dateTime.minutes, fix.dateTime.seconds,
                        fix.valid.time ? "valid" : "invalid", fix.valid.date ? "valid" : "invalid");
                    if (xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(100)) == pdTRUE)
                    {
                        Serial.printf("Display lat/lon: %.6f, %.6f\r\n",
                            lv_subject_get_int(&subject_lat) / 1000000.0,
                            lv_subject_get_int(&subject_lon) / 1000000.0);
                        Serial.printf("Display speed: %ld\r\n", (long)lv_subject_get_int(&subject_speed));
                        xSemaphoreGive(lvgl_mutex);
                    }
                }
                else if (serialCommand == "gpsraw")
                {
                    char lines[NMEA_RAW_LINES][NMEA_RAW_LEN];
                    uint8_t head;
                    portENTER_CRITICAL(&nmeaDebugMux);
                    memcpy(lines, nmeaRawBuf, sizeof(lines));
                    head = nmeaRawHead;
                    portEXIT_CRITICAL(&nmeaDebugMux);
                    for (unsigned i = 0; i < NMEA_RAW_LINES; ++i)
                        Serial.println(lines[(head + i) % NMEA_RAW_LINES]);
                }
                else if (serialCommand == "navdubai")
                {
#ifdef ICENAV_BOARD
                    Serial.println("navdubai disabled on ICENAV (real GPS only)");
#else
                    gps.setFixedFakeGPS(true);
                    lv_async_call(startDubaiNavigationCb, NULL);
                    auto snap = gps.getSnapshot();
                    Serial.println("Navigation target: Dubai");
                    Serial.printf("from lat: %.8f\r\n", snap.latitude);
                    Serial.printf("from lon: %.8f\r\n", snap.longitude);
                    Serial.printf("to lat: %.8f\r\n", DUBAI_DEST_LAT);
                    Serial.printf("to lon: %.8f\r\n", DUBAI_DEST_LON);
#endif
                }
                else if (serialCommand == "zin")
                {
                    lv_async_call(zoomInCb, NULL);
                    Serial.println("Zoom in");
                }
                else if (serialCommand == "zout")
                {
                    lv_async_call(zoomOutCb, NULL);
                    Serial.println("Zoom out");
                }
                else if (serialCommand == "sdstate")
                {
                    Serial.printf("SD mounted now: %s\r\n", storage.getSdLoaded() ? "YES" : "NO");
                }
                else if (serialCommand == "mapdiag")
                {
                    mapView.printDiagnostics(Serial);
                }
                else if (serialCommand == "packdiag")
                {
                    const uint8_t zoom = 15;
                    char path[64];
                    snprintf(path, sizeof(path), "/sdcard/NAVMAP/Z%u.nav", zoom);
                    struct stat st = {};
                    const int rc = stat(path, &st);
                    Serial.printf("file %s: %s size=%lu\r\n", path,
                                  rc == 0 ? "YES" : "NO",
                                  rc == 0 ? (unsigned long)st.st_size : 0UL);
                    FILE *raw = fopen(path, "rb");
                    if (!raw)
                        Serial.printf("fopen failed errno=%d\r\n", errno);
                    else
                    {
                        uint8_t hdr[23] = {};
                        const size_t n = fread(hdr, 1, sizeof(hdr), raw);
                        Serial.printf("fread hdr=%u magic=%c%c%c%c zoom=%u\r\n",
                                      (unsigned)n,
                                      n > 0 ? hdr[0] : '?', n > 1 ? hdr[1] : '?',
                                      n > 2 ? hdr[2] : '?', n > 3 ? hdr[3] : '?',
                                      n > 4 ? hdr[4] : 0);
                        if (n >= 21)
                        {
                            uint32_t tilesWide = 0, tilesHigh = 0, minX = 0, minY = 0;
                            memcpy(&tilesWide, hdr + 5, 4);
                            memcpy(&tilesHigh, hdr + 9, 4);
                            memcpy(&minX, hdr + 13, 4);
                            memcpy(&minY, hdr + 17, 4);
                            Serial.printf("grid %lu x %lu min=%lu/%lu max=%lu/%lu\r\n",
                                          (unsigned long)tilesWide, (unsigned long)tilesHigh,
                                          (unsigned long)minX, (unsigned long)minY,
                                          (unsigned long)(minX + (tilesWide ? tilesWide - 1 : 0)),
                                          (unsigned long)(minY + (tilesHigh ? tilesHigh - 1 : 0)));
                            const uint32_t tx = 21453, ty = 14110;
                            const bool inRange = tilesWide > 0 && tilesHigh > 0 &&
                                                 tx >= minX && ty >= minY &&
                                                 tx < minX + tilesWide &&
                                                 ty < minY + tilesHigh;
                            Serial.printf("Al Ain tile %lu/%lu: %s pack coverage\r\n",
                                          (unsigned long)tx, (unsigned long)ty,
                                          inRange ? "INSIDE" : "OUTSIDE");
                        }
                        fclose(raw);
                    }
                }
                else if (serialCommand == "maptype raster" || serialCommand == "maptype vector")
                {
                    mapSet.vectorMap = serialCommand.endsWith("vector");
                    cfg.saveBool(PKEYS::KMAP_VECTOR, mapSet.vectorMap);
                    mapView.updateMap();
                    forceMapRedraw();
                    Serial.printf("map type: %s (reboot recommended)\r\n",
                                  mapSet.vectorMap ? "VECTOR" : "RASTER");
                }
                #ifdef ICENAV_BOARD
                else if (serialCommand == "gpxsmoke")
                {
                    lv_async_call(gpxSmokeCb, NULL);
                    Serial.println("GPX smoke scheduled");
                }
                else if (serialCommand == "gpxuismoke")
                {
                    lv_async_call(gpxUiSmokeCb, NULL);
                    Serial.println("GPX UI smoke scheduled");
                }
                #endif
                else if (serialCommand == "sdprobe")
                {
                    Serial.printf("SD mounted: %s type=%u size=%llu\r\n",
                                  storage.getSdLoaded() ? "YES" : "NO",
                                  (unsigned)SD.cardType(), (unsigned long long)SD.cardSize());
                    for (const char *path : {"/sdcard", "/sdcard/NAVMAP", "/sdcard/NAVMAP/Z15.nav", "/sdcard/WPT", "/sdcard/WPT/waypoint.gpx"})
                    {
                        struct stat st = {};
                        errno = 0;
                        int rc = stat(path, &st);
                        Serial.printf("stat %s: rc=%d errno=%d size=%lu\r\n", path, rc, errno,
                                      rc == 0 ? (unsigned long)st.st_size : 0UL);
                    }
                    errno = 0;
                    FILE *waypoint = fopen("/sdcard/WPT/waypoint.gpx", "r");
                    Serial.printf("fopen waypoint: %s errno=%d\r\n", waypoint ? "YES" : "NO", errno);
                    if (waypoint)
                    {
                        char line[96] = {};
                        if (fgets(line, sizeof(line), waypoint))
                            Serial.printf("first line: %s", line);
                        fclose(waypoint);
                    }
                    errno = 0;
                    DIR *wpt = opendir("/sdcard/WPT");
                    Serial.printf("opendir WPT: %s errno=%d\r\n", wpt ? "YES" : "NO", errno);
                    if (wpt)
                    {
                        struct dirent *entry;
                        while ((entry = readdir(wpt)) != nullptr)
                            Serial.printf("WPT entry: %s type=%u\r\n", entry->d_name, (unsigned)entry->d_type);
                        Serial.printf("readdir end errno=%d\r\n", errno);
                        closedir(wpt);
                    }
                }
                else if (serialCommand == "sd")
                {
                    if (!storage.getSdLoaded())
                    {
                        if (lvgl_mutex != nullptr && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
                        {
                            storage.initSD();
                            xSemaphoreGive(lvgl_mutex);
                        }
                    }
                    Serial.printf("SD mounted: %s\r\n", storage.getSdLoaded() ? "YES" : "NO");
                    Serial.printf("Vector maps (NAVMAP/Z15.nav): %s\r\n",
                                  storage.exists("/sdcard/NAVMAP/Z15.nav") ? "YES" : "NO");
                    Serial.printf("Waypoints (WPT/waypoint.gpx): %s\r\n",
                                  storage.exists("/sdcard/WPT/waypoint.gpx") ? "YES" : "NO");
                }
                else if (serialCommand == "sdls")
                {
                    if (!storage.getSdLoaded())
                    {
                        if (lvgl_mutex != nullptr && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
                        {
                            storage.initSD();
                            xSemaphoreGive(lvgl_mutex);
                        }
                    }
                    Serial.printf("SD mounted: %s\r\n", storage.getSdLoaded() ? "YES" : "NO");
                    DIR *dir = opendir("/sdcard");
                    if (!dir)
                    {
                        Serial.println("Cannot open /sdcard");
                    }
                    else
                    {
                        Serial.println("/sdcard:");
                        struct dirent *entry = nullptr;
                        while ((entry = readdir(dir)) != nullptr)
                        {
                            char fullPath[160];
                            snprintf(fullPath, sizeof(fullPath), "/sdcard/%s", entry->d_name);
                            struct stat st = {};
                            if (stat(fullPath, &st) == 0)
                                Serial.printf("  %s %s %lu\r\n", S_ISDIR(st.st_mode) ? "DIR " : "FILE", entry->d_name, (unsigned long)st.st_size);
                            else
                                Serial.printf("  ???? %s\r\n", entry->d_name);
                        }
                        closedir(dir);
                    }
                }
                else if (serialCommand == "imu")
                {
                    #ifdef IMU_MPU9250
                    float ax = 0.0f;
                    float ay = 0.0f;
                    float az = 0.0f;
                    float gx = 0.0f;
                    float gy = 0.0f;
                    float gz = 0.0f;
                    float imuTemp = 0.0f;
                    IMU.readAll(ax, ay, az, gx, gy, gz, imuTemp);
                    Serial.println("IMU accel/gyro: YES");
                    Serial.printf("magnetometer: %s\r\n", IMU.hasMagnetometer() ? "YES" : "NO");
                    Serial.printf("heading: %d%s\r\n",
                                  sensors().heading(),
                                  IMU.hasMagnetometer() ? "" : " (gyro fallback)");
                    Serial.printf("accel: %.3f %.3f %.3f\r\n", ax, ay, az);
                    Serial.printf("gyro: %.3f %.3f %.3f\r\n", gx, gy, gz);
                    Serial.printf("temp: %.2f\r\n", imuTemp);
                    #else
                    Serial.printf("IMU/compass enabled: %s\r\n", sensors().hasCompass() ? "YES" : "NO");
                    Serial.printf("heading: %d\r\n", sensors().heading());
                    if (sensorMutex != NULL && xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(50)) == pdTRUE)
                    {
                        Serial.printf("accel: %.3f %.3f %.3f\r\n",
                                      globalSensorData.accelX,
                                      globalSensorData.accelY,
                                      globalSensorData.accelZ);
                        Serial.printf("gyro: %.3f %.3f %.3f\r\n",
                                      globalSensorData.gyroX,
                                      globalSensorData.gyroY,
                                      globalSensorData.gyroZ);
                        xSemaphoreGive(sensorMutex);
                    }
                    #endif
                }
                else if (serialCommand == "buttons")
                {
                    #ifdef BUTTON_CURSOR
                    pinMode(BUTTON_UP_PIN, INPUT_PULLUP);
                    pinMode(BUTTON_DOWN_PIN, INPUT_PULLUP);
                    pinMode(BUTTON_LEFT_PIN, INPUT_PULLUP);
                    pinMode(BUTTON_RIGHT_PIN, INPUT_PULLUP);
                    pinMode(BUTTON_SELECT_PIN, INPUT_PULLUP);
                    Serial.printf("UP GPIO%d: %s\r\n", BUTTON_UP_PIN, digitalRead(BUTTON_UP_PIN) ? "released" : "PRESSED");
                    Serial.printf("DOWN GPIO%d: %s\r\n", BUTTON_DOWN_PIN, digitalRead(BUTTON_DOWN_PIN) ? "released" : "PRESSED");
                    Serial.printf("LEFT GPIO%d: %s\r\n", BUTTON_LEFT_PIN, digitalRead(BUTTON_LEFT_PIN) ? "released" : "PRESSED");
                    Serial.printf("RIGHT GPIO%d: %s\r\n", BUTTON_RIGHT_PIN, digitalRead(BUTTON_RIGHT_PIN) ? "released" : "PRESSED");
                    Serial.printf("SELECT GPIO%d: %s\r\n", BUTTON_SELECT_PIN, digitalRead(BUTTON_SELECT_PIN) ? "released" : "PRESSED");
                    #else
                    Serial.println("BUTTON_CURSOR is not enabled");
                    #endif
                }
                serialCommand = "";
            }
            else if (serialCommand.length() < 32)
            {
                serialCommand += ch;
            }
        }
        wcli.loop();
        vTaskDelay(60 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}

/**
 * @brief Initialize CLI processing task
 *
 * @details Creates and starts the CLI task on core 1 with 11KB stack size and priority 1.
 *          Only compiled when CLI functionality is enabled (not DISABLE_CLI).
 */
void initCLITask() { xTaskCreatePinnedToCore(cliTask, "cliTask ", 11264, NULL, 1, &cliTaskHandle, 1); }

#endif


/**
 * @brief Converts a battery percentage to a 0-5 level indicator.
 *
 * @details Values above the charge sentinel map to level 5.
 *
 * @param v Battery percentage.
 * @return Level 0-5.
 */
static int getBatteryLevel(int v)
{
    if (v > BATT_CHARGE)
        return 5;
    if (v > BATT_HIGH)
        return 4;
    if (v > BATT_MED)
        return 3;
    if (v > BATT_LOW)
        return 2;
    if (v > BATT_CRITICAL)
        return 1;
    return 0;
}

/**
 * @brief Sensor data processing task
 *
 * @details Periodically reads data from non-GPS sensors (BME280, Compass, Battery)
 *          and updates the global globalSensorData structure.
 *          The compass is sampled at a high rate (50Hz) for UI fluidity, while
 *          the battery and BME are sampled slowly (~1.5s).
 *          Sensor readings are suspended during map scrolling to free up the I2C bus.
 *
 * @param pvParameters Task parameters (unused)
 */
void sensorTask(void *pvParameters)
{
    uint16_t slowCounter = 0;

    while (1)
    {
        if (isScrollingMap || canMoveWidget)
        {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (sensors().hasCompass())
        {
            int newHeading = sensors().heading();
            if (sensorMutex != NULL && xSemaphoreTake(sensorMutex, portMAX_DELAY) == pdTRUE)
            {
                globalSensorData.heading = newHeading;
                xSemaphoreGive(sensorMutex);
            }
        }

        if (slowCounter++ >= 25)
        {
            if (sensors().hasAmbient())
            {
                AmbientData ambient;
                sensors().readAmbient(ambient);
                if (sensorMutex != NULL && xSemaphoreTake(sensorMutex, portMAX_DELAY) == pdTRUE)
                {
                    globalSensorData.temperature = ambient.temperature;
                    globalSensorData.pressure    = ambient.pressure;
                    globalSensorData.humidity    = ambient.humidity;
                    globalSensorData.altitude    = (int16_t)ambient.altitude;
                    xSemaphoreGive(sensorMutex);
                }
            }

            float rawBattery = sensors().batteryLevel();
            // Boards without a real charging signal (S3, resistor-divider ADC)
            // infer "charging" from the over-voltage percentage overshoot.
            // Boards with a PMIC (P4, AXP2101) know it for a fact — force the
            // same charging-icon range (level > 110) so notifyBar.cpp/
            // sensorScr.cpp do not need a separate "charging" data path. Fixed
            // to a flat 150 (not rawBattery + 110) so a bogus/absent battery
            // reading while charging cannot fall outside that range.
            if (sensors().isCharging())
                rawBattery = 150.0f;
            if (sensorMutex != NULL && xSemaphoreTake(sensorMutex, portMAX_DELAY) == pdTRUE)
            {
                globalSensorData.batteryPercent = rawBattery;
                globalSensorData.batteryVoltage = sensors().batteryVoltage();
                xSemaphoreGive(sensorMutex);
            }

            #ifdef ENABLE_IMU
            {
                float ax = 0.0f;
                float ay = 0.0f;
                float az = 0.0f;
                float gx = 0.0f;
                float gy = 0.0f;
                float gz = 0.0f;
                float imuTemp = 0.0f;
                #ifdef IMU_MPU9250
                    IMU.readAll(ax, ay, az, gx, gy, gz, imuTemp);
                #else
                    mpu.readAll(ax, ay, az, gx, gy, gz, imuTemp);
                #endif
                if (sensorMutex != NULL && xSemaphoreTake(sensorMutex, portMAX_DELAY) == pdTRUE)
                {
                    globalSensorData.accelX = ax;
                    globalSensorData.accelY = ay;
                    globalSensorData.accelZ = az;
                    globalSensorData.gyroX  = gx;
                    globalSensorData.gyroY  = gy;
                    globalSensorData.gyroZ  = gz;
                    xSemaphoreGive(sensorMutex);
                }
            }
            #endif

            slowCounter = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/**
 * @brief Initialize sensor processing task
 *
 * @details Creates and starts the sensor task on core 0 with 3KB stack and priority 1.
 */
void initSensorTask()
{
    xTaskCreatePinnedToCore(sensorTask, "Sensor Task", 4096, NULL, 1, &sensorTaskHandle, 0);
}

/**
 * @brief GUI management task
 *
 * @details Handles the LVGL timer handler and UI refresh logic. It runs on core 1
 *          with high priority to ensure smooth user interaction. Includes adaptive
 *          sleep logic to save power when the UI is inactive or the device is stationary.
 *
 * @param pvParameters Task parameters (unused)
 */
void guiTask(void *pvParameters)
{
    while (1)
    {
        uint32_t wait_ms = 10;
        if (!waitScreenRefresh && lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, portMAX_DELAY) == pdTRUE)
        {
            wait_ms = lv_timer_handler();
            xSemaphoreGive(lvgl_mutex);
        }

        if (wait_ms > 100)
            wait_ms = 100;
        if (wait_ms < 5)
            wait_ms = 5;

        vTaskDelay(pdMS_TO_TICKS(wait_ms));
    }
}

/**
 * @brief Initialize GUI management task
 *
 * @details Creates and starts the GUI task on core 1 with 9.5KB stack and priority 3.
 *          This ensures that UI updates and touch events are processed with the
 *          highest application priority.
 */
static void refreshGpsUi(lv_timer_t *)
{
    if (!isMainScreen)
        return;
    const auto snap = gps.getSnapshot();
    lv_subject_set_int(&subject_speed, snap.speed);
    lv_subject_set_int(&subject_altitude, snap.altitude);
    lv_subject_set_int(&subject_lat, (int32_t)(snap.latitude * 1000000.0f));
    lv_subject_set_int(&subject_lon, (int32_t)(snap.longitude * 1000000.0f));
    lv_subject_set_int(&subject_sats, snap.satellites);
    lv_subject_set_int(&subject_pdop, (int32_t)(snap.pdop * 10.0f));
    lv_subject_set_int(&subject_hdop, (int32_t)(snap.hdop * 10.0f));
    lv_subject_set_int(&subject_vdop, (int32_t)(snap.vdop * 10.0f));
    lv_subject_set_int(&subject_fix_mode, snap.fixMode);
    lv_subject_set_int(&subject_is_fixed, snap.valid ? 1 : 0);
    if (!sensors().hasCompass())
        lv_subject_set_int(&subject_heading, snap.heading);

    // LVGL observers can change layout immediately. Publish sensor values only
    // here, on the GUI task, after copying the sensor task's latest snapshot.
    SensorData sensorSnap;
    if (sensorMutex != nullptr && xSemaphoreTake(sensorMutex, 0) == pdTRUE)
    {
        sensorSnap = globalSensorData;
        xSemaphoreGive(sensorMutex);

        if (!canMoveWidget && !isScrollingMap)
        {
            if (sensors().hasCompass())
            {
                lv_subject_set_int(&subject_compass_heading, sensorSnap.heading);
                lv_subject_set_int(&subject_heading, sensorSnap.heading);
            }

            const int battery = (int)sensorSnap.batteryPercent;
            const bool thresholdCrossed = getBatteryLevel(battery) != getBatteryLevel(sensorState.lastSentValue);
            const bool significantChange = abs(battery - sensorState.lastSentValue) >= 3;
            if (thresholdCrossed || significantChange)
            {
                lv_subject_set_int(&subject_battery, battery);
                sensorState.lastSentValue = battery;
            }
        }

        #ifdef ENABLE_TEMP
        const uint8_t temp = (uint8_t)(sensorSnap.temperature + tempOffset);
        if (temp != sensorState.lastTempSent)
        {
            lv_subject_set_int(&subject_temp, temp);
            sensorState.lastTempSent = temp;
        }
        #endif
    }

    const bool wifiConnected = connectivity().isConnected();
    if (wifiConnected != sensorState.lastWifiState)
    {
        lv_subject_set_int(&subject_wifi, wifiConnected ? 1 : 0);
        sensorState.lastWifiState = wifiConnected;
    }
    const time_t now = time(NULL);
    if (now != sensorState.lastTimeSent)
    {
        lv_subject_set_int(&subject_time, (int32_t)now);
        lv_subject_notify(&subject_sunrise);
        lv_subject_notify(&subject_sats_data_trigger);
        if (activeTile == DEBUG_NMEA)
            lv_subject_notify(&subject_nmea_debug_trigger);
        sensorState.lastTimeSent = now;
    }
}

void initGuiTask()
{
    // LVGL consumes the latest snapshot on its own thread; UART never waits for rendering.
    lv_timer_create(refreshGpsUi, 200, nullptr);
    xTaskCreatePinnedToCore(guiTask, "GUI Task", 12288, NULL, 3, &guiTaskHandle, 1);
}

extern Maps mapView;

/**
 * @brief Applies the post-reroute UI state on the GUI thread.
 *
 * @details Scheduled with lv_async_call from navTask once a route calculation
 *          finishes: clears the rerouting flag, refreshes the navigation tile,
 *          reveals the turn-by-turn widget and refreshes the map tile. Running
 *          on the GUI thread guarantees the update is applied even when the GUI
 *          task is busy rendering a map frame, where a short mutex timeout from
 *          a background task would silently drop it.
 *
 * @param userData Unused user data pointer required by lv_async_call.
 */
static void applyRerouteUiCb(void *userData)
{
    lv_subject_set_int(&subject_rerouting, 0);
    lv_obj_send_event(navTile, LV_EVENT_VALUE_CHANGED, NULL);
    if (isTrackLoaded)
        lv_obj_remove_flag(turnByTurn, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(turnByTurn, LV_OBJ_FLAG_HIDDEN);
    lv_obj_send_event(mapTile, LV_EVENT_REFRESH, NULL);
}

/**
 * @brief Navigation and routing task
 *
 * @details Handles route recalculation when rerouteRequested is set, then continuously
 *          runs turn-by-turn navigation updates at 10 Hz when a track is loaded and
 *          the vehicle is moving. Route calculation (A*) and navigation updates both
 *          run on core 1 alongside the GUI task; routeMutex protects shared track data.
 *
 * @param pvParameters Task parameters (unused)
 */
void navTask(void *pvParameters)
{
    ESP_LOGV(TAG, "Nav Task - running on core %d", xPortGetCoreID());

    static NavConfig navConfig;
    navConfig.searchWindow    = 150;
    navConfig.maxBackwardJump = 10;
    // Off-track threshold and reroute debounce come from the active routing
    // profile; refreshed on every navigation update (applyProfileNavParams).

    static unsigned long lastNavUpdate = 0;

    // Auto-reroute debounce state: time/dist accumulated while off-track and
    // the last auto-reroute instant (cooldown).
    static bool          wasOffTrack     = false;
    static unsigned long offTrackSince   = 0;
    static float         offTrackDist    = 0.0f;
    static float         prevNavLat      = 0.0f;
    static float         prevNavLon      = 0.0f;
    static bool          havePrevNav     = false;
    static unsigned long lastAutoReroute = 0;
    static bool          rerouteMsgOpen  = false;
    static unsigned long rerouteMsgAt    = 0;

    while (1)
    {
        // Close the reroute progress message once its minimum display time
        // has elapsed, even when the route calculation was very fast.
        if (rerouteMsgOpen && (unsigned long)millisIDF() - rerouteMsgAt >= REROUTE_MSG_MIN_MS)
        {
            if (lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                closeMsg();
                rerouteMsgOpen = false;
                xSemaphoreGive(lvgl_mutex);
            }
        }

        if (navCtx.rerouteRequested.exchange(false))
        {
            const Gps::GpsSnapshot routeGpsSnap = gps.getSnapshot();
            if (!routeGpsSnap.valid && !routeGpsSnap.simulated)
            {
                // Wait for a real position before searching the graph. Routing
                // from the uninitialised (0, 0) fix produces unrelated lines.
                // Do not open a modal here — a stuck msgbox blocks the whole UI.
                static uint32_t lastWaitLogMs = 0;
                const uint32_t nowWait = millisIDF();
                if (nowWait - lastWaitLogMs > 2000u)
                {
                    lastWaitLogMs = nowWait;
                    Serial.println("Route waiting for GPS fix...");
                }
                navCtx.rerouteRequested.store(true);
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }

            // Reroute destination: the waypoint target for routed navigation,
            // or the nearest point of the loaded GPX track when the deviation
            // happens during track navigation (rejoin).
            float  dstLat = navCtx.routeDstLat;
            float  dstLon = navCtx.routeDstLon;
            size_t rejoinIdx   = 0;
            bool   rejoinTrack = false;

            if (!navCtx.wptNavActive.load() &&
                xSemaphoreTake(navCtx.routeMutex, pdMS_TO_TICKS(500)) == pdTRUE)
            {
                int k = navCtx.navState.lastTrackIdx;
                if (k < navCtx.trackGpxStart)
                    k = navCtx.trackGpxStart;
                if (k >= 0 && k < (int)navCtx.trackData.size())
                {
                    dstLat      = navCtx.trackData[k].lat;
                    dstLon      = navCtx.trackData[k].lon;
                    rejoinIdx   = (size_t)k;
                    rejoinTrack = true;
                }
                xSemaphoreGive(navCtx.routeMutex);
            }

            // Prefer a non-blocking status line: full-screen msgboxes can leave
            // the UI unusable if closeMsg() is delayed by the LVGL mutex.
            Serial.printf("Calculating route (%.5f,%.5f)->(%.5f,%.5f)\r\n",
                          routeGpsSnap.latitude, routeGpsSnap.longitude, dstLat, dstLon);
            rerouteMsgOpen = false;
            if (lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(50)) == pdTRUE)
            {
                closeMsg();
                xSemaphoreGive(lvgl_mutex);
            }

            Gps::GpsSnapshot gpsSnap = routeGpsSnap;
            TrackVector newRoute;
            RouterResult res = RouterResult::NO_PATH;
            if (navCtx.wptNavActive.load() || rejoinTrack)
            {
                try
                {
                    res = router.route(gpsSnap.latitude, gpsSnap.longitude,
                                       dstLat, dstLon, newRoute);
                }
                catch (const std::bad_alloc&)
                {
                    ESP_LOGW(TAG, "Not enough PSRAM for the route; keeping the current one");
                }
            }

            if (res == RouterResult::OK)
            {
                if (rejoinTrack)
                {
                    // Rejoin during GPX track navigation: prepend the new
                    // approach route to the remaining track points and
                    // recompose distance, segment index, turn points and
                    // climb profile over the merged path.
                    int approachLen = (int)newRoute.size() - 1;

                    if (xSemaphoreTake(navCtx.routeMutex, pdMS_TO_TICKS(500)) == pdTRUE)
                    {
                        // Re-validate the rejoin point: the GUI may have loaded
                        // another track while the route was being calculated.
                        if (navCtx.trkNavActive.load() && rejoinIdx < navCtx.trackData.size() &&
                            navCtx.trackData[rejoinIdx].lat == dstLat &&
                            navCtx.trackData[rejoinIdx].lon == dstLon)
                        {
                            try
                            {
                                if (!newRoute.empty())
                                    newRoute.pop_back();
                                newRoute.insert(newRoute.end(),
                                                navCtx.trackData.begin() + rejoinIdx,
                                                navCtx.trackData.end());
                                navCtx.trackData = std::move(newRoute);

                                if (!navCtx.trackData.empty())
                                {
                                    navCtx.trackData[0].accumDist = 0.0f;
                                    for (size_t i = 1; i < navCtx.trackData.size(); ++i)
                                    {
                                        float d = calcDist(navCtx.trackData[i-1].lat, navCtx.trackData[i-1].lon,
                                                           navCtx.trackData[i].lat,   navCtx.trackData[i].lon);
                                        navCtx.trackData[i].accumDist = navCtx.trackData[i-1].accumDist + d;
                                    }
                                }

                                navCtx.trackGpxStart = approachLen;
                                buildTrackIndex(navCtx.trackData);

                                GPXParser gpxTmp;
                                navCtx.turnPoints = gpxTmp.getTurnPointsSlidingWindow(18.0f, 10, 70.0f, 5, navCtx.trackData);

                                navCtx.climbAnalyzer.clear();
                                if (mapSet.showClimb && navCtx.trackGpxStart < (int)navCtx.trackData.size())
                                {
                                    TrackVector gpxOnly(navCtx.trackData.begin() + navCtx.trackGpxStart,
                                                        navCtx.trackData.end());
                                    navCtx.climbAnalyzer.analyze(gpxOnly, navCtx.trackGpxStart);
                                }

                                navCtx.navState = NavState{};
                                gps.resetSimulation();
                                resetNavigationUI();
                                isTrackLoaded = !navCtx.trackData.empty();
                            }
                            catch (const std::bad_alloc&)
                            {
                                ESP_LOGW(TAG, "Not enough memory to rejoin the track; navigation aids cleared");
                                navCtx.trackIndex.clear();
                                navCtx.turnPoints.clear();
                                navCtx.climbAnalyzer.clear();
                            }
                        }
                        xSemaphoreGive(navCtx.routeMutex);
                    }
                }
                else
                {
                    try
                    {
                        isTrackLoaded = false;
                        navCtx.trackData.clear();
                        navCtx.trackData.shrink_to_fit();
                        navCtx.trackIndex.clear();
                    }
                    catch (const std::bad_alloc&)
                    {
                        ESP_LOGW(TAG, "Not enough memory while releasing the previous route");
                    }

                    if (xSemaphoreTake(navCtx.routeMutex, pdMS_TO_TICKS(500)) == pdTRUE)
                    {
                        try
                        {
                            navCtx.trackData = std::move(newRoute);

                            if (!navCtx.trackData.empty())
                            {
                                navCtx.trackData[0].accumDist = 0.0f;
                                for (size_t i = 1; i < navCtx.trackData.size(); ++i)
                                {
                                    float d = calcDist(navCtx.trackData[i-1].lat, navCtx.trackData[i-1].lon,
                                                       navCtx.trackData[i].lat,   navCtx.trackData[i].lon);
                                    navCtx.trackData[i].accumDist = navCtx.trackData[i-1].accumDist + d;
                                }
                            }

                            buildTrackIndex(navCtx.trackData);

                            GPXParser gpxTmp;
                            navCtx.turnPoints = gpxTmp.getTurnPointsSlidingWindow(10.0f, 5, 45.0f, 3, navCtx.trackData);
                            navCtx.navState   = NavState{};
                            gps.resetSimulation();
                            resetNavigationUI();
                            isTrackLoaded = !navCtx.trackData.empty();
                        }
                        catch (const std::bad_alloc&)
                        {
                            ESP_LOGW(TAG, "Not enough memory for the new route; navigation aids cleared");
                            navCtx.trackIndex.clear();
                            navCtx.turnPoints.clear();
                        }
                        xSemaphoreGive(navCtx.routeMutex);
                    }
                }

                // Queue a map render so the new route is drawn immediately.
                // redrawTrack()/updateMap() only set render flags; triggerMapRedraw()
                // is what wakes the GUI render pipeline (LV_EVENT_REFRESH sent later
                // has no wired handler on mapTile).
                mapView.redrawTrack();
                mapView.updateMap();
                triggerMapRedraw();
            }
            else if (navCtx.wptNavActive.load())
            {
                if (xSemaphoreTake(navCtx.routeMutex, pdMS_TO_TICKS(500)) == pdTRUE)
                {
                    try
                    {
                        navCtx.trackData.clear();
                        navCtx.trackIndex.clear();
                        navCtx.turnPoints.clear();
                        navCtx.climbAnalyzer.clear();

                        bool loadedPlannedRoute = false;
                        const bool isDubaiDestination =
                            calcDist(dstLat, dstLon, DUBAI_DEST_LAT, DUBAI_DEST_LON) < 200.0f;

                        if (isDubaiDestination && storage.exists(DUBAI_ROUTE_GPX))
                        {
                            GPXParser gpx(DUBAI_ROUTE_GPX);
                            if (gpx.loadTrack(navCtx.trackData) && !navCtx.trackData.empty())
                            {
                                buildTrackIndex(navCtx.trackData);
                                navCtx.trackGpxStart = 0;
                                navCtx.turnPoints = gpx.getTurnPointsSlidingWindow(18.0f, 10, 70.0f, 5, navCtx.trackData);
                                if (mapSet.showClimb)
                                    navCtx.climbAnalyzer.analyze(navCtx.trackData, 0);

                                navCtx.navState = NavState{};
                                gps.resetSimulation();
                                resetNavigationUI();
                                navCtx.wptNavActive.store(false);
                                navCtx.trkNavActive.store(true);
                                isTrackLoaded = true;
                                loadedPlannedRoute = true;
                            }
                        }

                        if (!loadedPlannedRoute)
                        {
                            navCtx.trackData.clear();
                            navCtx.trackIndex.clear();
                            navCtx.turnPoints.clear();
                            navCtx.climbAnalyzer.clear();
                            navCtx.trkNavActive.store(false);
                            navCtx.navState = NavState{};
                            resetNavigationUI();
                            isTrackLoaded = false;
                            ESP_LOGW(TAG, "No street route to waypoint (result %d)", (int)res);
                            Serial.printf("No street route (result %d). Check ROUTE.bin covers this area.\r\n", (int)res);
                        }
                    }
                    catch (const std::bad_alloc&)
                    {
                        ESP_LOGW(TAG, "Not enough memory to load waypoint guidance");
                        navCtx.trackData.clear();
                        navCtx.trackIndex.clear();
                        navCtx.turnPoints.clear();
                        isTrackLoaded = false;
                    }
                    xSemaphoreGive(navCtx.routeMutex);
                }

                mapView.redrawTrack();
                mapView.updateMap();
                triggerMapRedraw();
            }

            if (lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(500)) == pdTRUE)
            {
                lv_async_call(applyRerouteUiCb, NULL);
                xSemaphoreGive(lvgl_mutex);
            }
        }

        if (isTrackLoaded)
        {
            if (navSet.simNavigation)
            {
                float oldLat = gps.getSnapshot().latitude;
                gps.simFakeGPS(navCtx.trackData, 40, 500);
                Gps::GpsSnapshot gpsSnap = gps.getSnapshot();
                if (gpsSnap.latitude != oldLat && lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(100)) == pdTRUE)
                {
                    lv_subject_set_int(&subject_lat,     (int32_t)(gpsSnap.latitude  * 1000000.0f));
                    lv_subject_set_int(&subject_lon,     (int32_t)(gpsSnap.longitude * 1000000.0f));
                    lv_subject_set_int(&subject_heading, (int32_t)gpsSnap.heading);
                    lv_subject_set_int(&subject_speed,   (int32_t)gpsSnap.speed);
                    xSemaphoreGive(lvgl_mutex);
                }
            }

            Gps::GpsSnapshot navSnap = gps.getSnapshot();
            if (navSnap.speed != 0 || navSet.simNavigation)
            {
                unsigned long now = (unsigned long)millisIDF();
                if (now - lastNavUpdate > 100)
                {
                    lastNavUpdate = now;
                    if (lvgl_mutex != NULL && xSemaphoreTake(lvgl_mutex, pdMS_TO_TICKS(50)) == pdTRUE)
                    {
                        applyProfileNavParams(navConfig);
                        updateNavigation(navSnap.latitude, navSnap.longitude,
                                         navSnap.heading,  navSnap.speed,
                                         navCtx.trackData, navCtx.turnPoints, navCtx.navState,
                                         20, 200, navConfig);
                        xSemaphoreGive(lvgl_mutex);

                        // Auto-reroute on sustained off-track: travelled distance
                        // off-route or time off-route, whichever comes first, with
                        // a cooldown to avoid re-routing loops (the first auto-reroute
                        // after boot is exempt from the cooldown). Applies to routed
                        // waypoint navigation and to GPX track navigation, where the
                        // reroute rejoins the nearest point of the track.
                        if (navCtx.navState.isOffTrack)
                        {
                            if (!wasOffTrack)
                            {
                                wasOffTrack   = true;
                                offTrackSince = now;
                                offTrackDist  = 0.0f;
                            }
                            else if (havePrevNav)
                            {
                                offTrackDist += calcDist(prevNavLat, prevNavLon,
                                                         navSnap.latitude, navSnap.longitude);
                            }

                            bool offTime   = (now - offTrackSince) > navConfig.rerouteOffTimeMs;
                            bool offDist   = offTrackDist > navConfig.rerouteOffDistM;
                            bool cooldown  = lastAutoReroute == 0 ||
                                             (now - lastAutoReroute) > navConfig.rerouteCooldownMs;
                            if ((navCtx.wptNavActive.load() || navCtx.trkNavActive.load()) &&
                                cooldown && (offTime || offDist))
                            {
                                lastAutoReroute = now;
                                navCtx.rerouteRequested.store(true);
                            }
                        }
                        else
                        {
                            wasOffTrack   = false;
                            offTrackSince = 0;
                            offTrackDist  = 0.0f;
                        }
                        prevNavLat  = navSnap.latitude;
                        prevNavLon  = navSnap.longitude;
                        havePrevNav = true;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief Initialize navigation task
 *
 * @details Creates and starts the nav task on core 1 with 3KB stack and priority 1.
 */
void initNavTask()
{
    xTaskCreatePinnedToCore(navTask, "Nav Task", 6144, NULL, 2, &navTaskHandle, 1);
}

/**
 * @brief Suspends all FreeRTOS tasks before entering light sleep.
 *
 * @details Suspends GPS, sensor, navigation and map render tasks in dependency
 *          order to avoid inconsistent state during device suspend.
 */
void suspendAllTasks()
{
    if (gpsTaskHandle != NULL)
        vTaskSuspend(gpsTaskHandle);
    if (sensorTaskHandle != NULL)
        vTaskSuspend(sensorTaskHandle);
    if (navTaskHandle != NULL)
        vTaskSuspend(navTaskHandle);
    TaskHandle_t renderHandle = mapView.renderTaskHandle();
    if (renderHandle != NULL)
        vTaskSuspend(renderHandle);
}

/**
 * @brief Resumes all FreeRTOS tasks after returning from light sleep.
 *
 * @details Resumes tasks in reverse suspension order.
 */
void resumeAllTasks()
{
    TaskHandle_t renderHandle = mapView.renderTaskHandle();
    if (renderHandle != NULL)
        vTaskResume(renderHandle);
    if (navTaskHandle != NULL)
        vTaskResume(navTaskHandle);
    if (sensorTaskHandle != NULL)
        vTaskResume(sensorTaskHandle);
    if (gpsTaskHandle != NULL)
        vTaskResume(gpsTaskHandle);
}
