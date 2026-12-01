/**
 * Offline map for the IceNav board.
 *
 * Display and SD share SCK/MOSI. The display data-out wire stays off MISO,
 * and a tile is copied into PSRAM before it is drawn, so the two devices
 * never use the bus at the same time.
 *
 * Pins: TFT CS10 DC9 RST6 BL46 SCK42 MOSI2, SD CS1 MISO41, GPS RX18 TX17.
 * Tiles on the card: /MAP/{zoom}/{x}/{y}.png
 */

#include <Arduino.h>
#include <SPI.h>
#include <SdFat.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include <esp_heap_caps.h>
#include <LovyanGFX.hpp>

static constexpr int PIN_SCK = 42;
static constexpr int PIN_MOSI = 2;
static constexpr int PIN_MISO = 41;
static constexpr int PIN_SD_CS = 1;
static constexpr int PIN_TFT_CS = 10;
static constexpr int PIN_TFT_DC = 9;
static constexpr int PIN_TFT_RST = 6;
static constexpr int PIN_TFT_BL = 46;
static constexpr int PIN_GPS_RX = 18;
static constexpr int PIN_GPS_TX = 17;
static constexpr int PIN_T_SCK = 5;
static constexpr int PIN_T_MOSI = 7;
static constexpr int PIN_T_MISO = 4;
static constexpr int PIN_T_CS = 40;

static constexpr int TILE = 256;
static constexpr double ALAIN_LAT = 24.243317;
static constexpr double ALAIN_LON = 55.726548;

class LGFX : public lgfx::LGFX_Device
{
    lgfx::Bus_SPI bus;
    lgfx::Panel_ILI9341 panel;
    lgfx::Light_PWM light;

public:
    LGFX()
    {
        auto busCfg = bus.config();
        busCfg.spi_host = SPI2_HOST;
        busCfg.spi_mode = 0;
        busCfg.freq_write = 40000000;
        busCfg.freq_read = 16000000;
        busCfg.spi_3wire = false;
        busCfg.use_lock = false;
        busCfg.dma_channel = SPI_DMA_CH_AUTO;
        busCfg.pin_sclk = PIN_SCK;
        busCfg.pin_mosi = PIN_MOSI;
        busCfg.pin_miso = PIN_MISO;
        busCfg.pin_dc = PIN_TFT_DC;
        bus.config(busCfg);

        panel.setBus(&bus);
        auto panelCfg = panel.config();
        panelCfg.pin_cs = PIN_TFT_CS;
        panelCfg.pin_rst = PIN_TFT_RST;
        panelCfg.pin_busy = -1;
        panelCfg.memory_width = 240;
        panelCfg.memory_height = 320;
        panelCfg.panel_width = 240;
        panelCfg.panel_height = 320;
        panelCfg.offset_rotation = 0;
        panelCfg.readable = false;
        panelCfg.invert = false;
        panelCfg.rgb_order = false;
        panelCfg.dlen_16bit = false;
        panelCfg.bus_shared = true;
        panel.config(panelCfg);

        auto lightCfg = light.config();
        lightCfg.pin_bl = PIN_TFT_BL;
        lightCfg.invert = false;
        lightCfg.freq = 44100;
        lightCfg.pwm_channel = 1;
        light.config(lightCfg);
        panel.setLight(&light);
        setPanel(&panel);
    }
};

static LGFX tft;
static SdFat sd;
static SPIClass touchSpi(HSPI);
static HardwareSerial gpsPort(1);
static TinyGPSPlus gps;

struct TileBuf
{
    int x = -1;
    int y = -1;
    uint8_t *data = nullptr;
    size_t len = 0;
};

static TileBuf cache[9];
static int zoomLevel = 15;
static int viewTileX = -1;
static int viewTileY = -1;
static bool sdOk = false;
static char sdNote[48] = "SD ?";
static uint32_t lastTouchMs = 0;

static void releaseBus();

static void sdCommandRaw(const uint8_t *packet)
{
    digitalWrite(PIN_SD_CS, LOW);
    for (int i = 0; i < 6; ++i)
        SPI.transfer(packet[i]);
    for (int i = 0; i < 8; ++i)
    {
        if ((SPI.transfer(0xFF) & 0x80) == 0)
            break;
    }
    digitalWrite(PIN_SD_CS, HIGH);
    SPI.transfer(0xFF);
}

// The previous firmware turned card CRC on. That sticks until power is removed,
// and later init commands are then rejected. Turn CRC back off before mounting.
static void prepareCard()
{
    releaseBus();
    SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
    for (int i = 0; i < 10; ++i)
        SPI.transfer(0xFF);
    const uint8_t cmd0[6] = {0x40, 0, 0, 0, 0, 0x95};
    const uint8_t cmd59[6] = {0x7B, 0, 0, 0, 0, 0x91};
    sdCommandRaw(cmd0);
    sdCommandRaw(cmd59);
    SPI.endTransaction();
    releaseBus();
}

static void releaseBus()
{
    digitalWrite(PIN_TFT_CS, HIGH);
    digitalWrite(PIN_SD_CS, HIGH);
    digitalWrite(PIN_T_CS, HIGH);
}

static void latLonToTile(double lat, double lon, int zoom, int &tx, int &ty, double &fracX, double &fracY)
{
    const double n = double(1 << zoom);
    const double xf = (lon + 180.0) / 360.0 * n;
    const double latRad = lat * DEG_TO_RAD;
    const double yf = (1.0 - asinh(tan(latRad)) / PI) / 2.0 * n;
    tx = (int)floor(xf);
    ty = (int)floor(yf);
    fracX = xf - tx;
    fracY = yf - ty;
}

static void freeCache()
{
    for (auto &tile : cache)
    {
        if (tile.data)
            heap_caps_free(tile.data);
        tile = {};
    }
}

static bool loadTile(int tx, int ty, TileBuf &slot)
{
    char path[40];
    snprintf(path, sizeof(path), "/MAP/%d/%d/%d.png", zoomLevel, tx, ty);
    releaseBus();
    FsFile file = sd.open(path, O_RDONLY);
    if (!file)
    {
        snprintf(path, sizeof(path), "MAP/%d/%d/%d.png", zoomLevel, tx, ty);
        file = sd.open(path, O_RDONLY);
    }
    if (!file)
        return false;

    const size_t len = file.size();
    if (len < 32 || len > 120000)
    {
        file.close();
        return false;
    }
    uint8_t *data = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!data)
        data = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_8BIT);
    if (!data)
    {
        file.close();
        return false;
    }
    const size_t got = file.read(data, len);
    file.close();
    releaseBus();
    if (got != len)
    {
        heap_caps_free(data);
        return false;
    }
    slot.x = tx;
    slot.y = ty;
    slot.data = data;
    slot.len = len;
    return true;
}

static int ensureTiles(int centerX, int centerY)
{
    if (centerX == viewTileX && centerY == viewTileY)
    {
        int ready = 0;
        for (auto &tile : cache)
            if (tile.data)
                ++ready;
        return ready;
    }

    freeCache();
    viewTileX = centerX;
    viewTileY = centerY;
    int loaded = 0;
    int slot = 0;
    for (int dy = -1; dy <= 1; ++dy)
    {
        for (int dx = -1; dx <= 1; ++dx)
        {
            if (loadTile(centerX + dx, centerY + dy, cache[slot]))
                ++loaded;
            ++slot;
        }
    }
    return loaded;
}

static void drawArrow(int cx, int cy, float courseDeg)
{
    const float rad = courseDeg * DEG_TO_RAD;
    const float c = cosf(rad);
    const float s = sinf(rad);
    auto rx = [&](float x, float y) { return (int)lroundf(cx + x * s + y * c); };
    auto ry = [&](float x, float y) { return (int)lroundf(cy - x * c + y * s); };
    tft.fillTriangle(rx(0, -14), ry(0, -14), rx(-7, 10), ry(-7, 10), rx(7, 10), ry(7, 10), TFT_BLUE);
    tft.drawTriangle(rx(0, -14), ry(0, -14), rx(-7, 10), ry(-7, 10), rx(7, 10), ry(7, 10), TFT_WHITE);
}

static bool touchPressed(bool &leftSide)
{
    releaseBus();
    digitalWrite(PIN_T_CS, LOW);
    touchSpi.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    touchSpi.transfer(0xB1);
    const uint16_t z1 = touchSpi.transfer16(0) >> 3;
    touchSpi.transfer(0xD0);
    const uint16_t rawX = touchSpi.transfer16(0) >> 3;
    touchSpi.endTransaction();
    digitalWrite(PIN_T_CS, HIGH);
    if (z1 < 200 || rawX < 150 || rawX > 3900)
        return false;
    leftSide = rawX < 2000;
    return true;
}

static void drawStatus(bool fix, int sats, double speedKmh, int tiles)
{
    char line[64];
    if (!sdOk)
        snprintf(line, sizeof(line), "SD FAIL  %s", sdNote);
    else if (!fix)
        snprintf(line, sizeof(line), "NO FIX  SAT %d  z%d  tiles %d", sats, zoomLevel, tiles);
    else
        snprintf(line, sizeof(line), "FIX SAT %d  %d km/h  z%d", sats, (int)lround(speedKmh), zoomLevel);

    const int sw = tft.width();
    const int sh = tft.height();
    tft.fillRect(0, sh - 28, sw, 28, TFT_BLACK);
    tft.setTextColor(sdOk ? TFT_WHITE : TFT_RED, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(4, sh - 18);
    tft.print(line);
}

static void showMessage(const char *line1, const char *line2)
{
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(8, 40);
    tft.print(line1);
    tft.setTextSize(1);
    tft.setCursor(8, 80);
    tft.print(line2);
}

void setup()
{
    Serial.begin(115200);
    Serial.setDebugOutput(true);
    pinMode(PIN_TFT_CS, OUTPUT);
    pinMode(PIN_TFT_RST, OUTPUT);
    pinMode(PIN_SD_CS, OUTPUT);
    pinMode(PIN_T_CS, OUTPUT);
    releaseBus();
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);
    prepareCard();
    sdOk = sd.begin(SdSpiConfig(PIN_SD_CS, SHARED_SPI, SD_SCK_MHZ(1), &SPI));
    if (!sdOk)
        sd.initErrorPrint(&Serial);
    Serial.printf("SD before display: %s\n", sdOk ? "OK" : "FAIL");

    tft.init();
    tft.setRotation(3);
    tft.setBrightness(200);
    releaseBus();
    if (!sdOk)
    {
        SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);
        prepareCard();
        sdOk = sd.begin(SdSpiConfig(PIN_SD_CS, SHARED_SPI, SD_SCK_MHZ(1), &SPI));
        if (!sdOk)
            sd.initErrorPrint(&Serial);
        Serial.printf("SD after display: %s\n", sdOk ? "OK" : "FAIL");
    }
    snprintf(sdNote, sizeof(sdNote), "%s", sdOk ? "OK" : "not mounted");
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(8, 20);
    tft.print("IceNav map");

    if (sdOk)
    {
        releaseBus();
        FsFile root = sd.open("/");
        if (root)
        {
            FsFile entry = root.openNextFile();
            if (entry)
            {
                char name[32];
                entry.getName(name, sizeof(name));
                snprintf(sdNote, sizeof(sdNote), "/%s", name);
                entry.close();
            }
            root.close();
        }
    }

    touchSpi.begin(PIN_T_SCK, PIN_T_MISO, PIN_T_MOSI, PIN_T_CS);
    gpsPort.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    showMessage(sdOk ? "SD OK" : "SD FAIL", sdOk ? "Waiting for map" : "Put the card in");
    delay(600);
}

void loop()
{
    while (gpsPort.available() > 0)
        gps.encode(gpsPort.read());

    bool left = false;
    if (touchPressed(left) && millis() - lastTouchMs > 400)
    {
        lastTouchMs = millis();
        const int next = zoomLevel + (left ? -1 : 1);
        if (next >= 12 && next <= 16)
        {
            zoomLevel = next;
            viewTileX = -1;
        }
    }

    const bool fix = gps.location.isValid() && gps.location.age() < 5000;
    const double lat = fix ? gps.location.lat() : ALAIN_LAT;
    const double lon = fix ? gps.location.lng() : ALAIN_LON;
    const int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    const double speed = gps.speed.isValid() ? gps.speed.kmph() : 0.0;
    const float course = (fix && speed > 2.0 && gps.course.isValid()) ? gps.course.deg() : 0.0f;

    if (!sdOk)
    {
        showMessage("SD FAIL", "Card not mounted");
        delay(500);
        return;
    }

    int tx = 0, ty = 0;
    double fracX = 0, fracY = 0;
    latLonToTile(lat, lon, zoomLevel, tx, ty, fracX, fracY);
    const int tiles = ensureTiles(tx, ty);

    const int sw = tft.width();
    const int sh = tft.height();
    const int originX = sw / 2 - (int)lround(fracX * TILE);
    const int originY = (sh - 28) / 2 - (int)lround(fracY * TILE);

    releaseBus();
    tft.startWrite();
    tft.fillScreen(TFT_NAVY);
    for (int i = 0; i < 9; ++i)
    {
        if (!cache[i].data)
            continue;
        const int dx = cache[i].x - tx;
        const int dy = cache[i].y - ty;
        const int px = originX + dx * TILE;
        const int py = originY + dy * TILE;
        if (px > sw || py > sh - 28 || px + TILE < 0 || py + TILE < 0)
            continue;
        tft.drawPng(cache[i].data, cache[i].len, px, py);
    }
    drawArrow(sw / 2, (sh - 28) / 2, course);
    drawStatus(fix, sats, speed, tiles);
    tft.endWrite();
    releaseBus();
    delay(200);
}
