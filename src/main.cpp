#include <M5Unified.h>
#include <Wire.h>
#include <Adafruit_BME680.h>

#define PAHUB_ADDR   0x70
#define GROVE_SDA    2
#define GROVE_SCL    1
#define SCROLL_ADDR  0x40
#define BME688_ADDR  0x77

Adafruit_BME680 bme(&Wire);
bool bmeReady = false;

struct SensorData {
    float temperature = 0.0f;
    float humidity = 0.0f;
    float pressure = 0.0f;
    int16_t scrollCounter = 0;
    bool scrollPressed = false;
} liveData;

int8_t scrollPort = -1;
int8_t envPort = -1;

void selectPaHubChannel(uint8_t channel) {
    Wire.beginTransmission(PAHUB_ADDR);
    Wire.write(channel < 6 ? (1 << channel) : 0x00);
    Wire.endTransmission();
}

bool probeAddress(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

void readScrollUnit(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);

    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x10);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)2);
        if (Wire.available() >= 2) {
            uint8_t low = Wire.read();
            uint8_t high = Wire.read();
            liveData.scrollCounter = (int16_t)((high << 8) | low);
        }
    }

    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x20);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)1);
        if (Wire.available() >= 1) {
            liveData.scrollPressed = (Wire.read() == 0x01);
        }
    }
}

void scanPorts() {
    scrollPort = -1;
    envPort = -1;
    for (uint8_t ch = 0; ch < 6; ch++) {
        selectPaHubChannel(ch);
        delayMicroseconds(30);
        if (probeAddress(SCROLL_ADDR)) scrollPort = ch;
        if (probeAddress(BME688_ADDR)) {
            envPort = ch;
            if (!bmeReady) {
                if (bme.begin(BME688_ADDR)) {
                    bme.setTemperatureOversampling(BME680_OS_8X);
                    bme.setHumidityOversampling(BME680_OS_2X);
                    bme.setPressureOversampling(BME680_OS_4X);
                    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
                    bmeReady = true;
                }
            }
        }
    }
    selectPaHubChannel(0xFF);
}

void readENV(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);
    if (bmeReady && bme.performReading()) {
        liveData.temperature = bme.temperature;
        liveData.humidity    = bme.humidity;
        liveData.pressure    = bme.pressure / 100.0F; // Convert Pa to hPa
    }
}

void renderStaticUI() {
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    M5.Display.drawString("Cardputer Sensor Hub", 8, 6);
    M5.Display.drawFastHLine(0, 18, 240, TFT_DARKGREY);
    M5.Display.drawFastHLine(0, 115, 240, TFT_DARKGREY);
}

void renderUI() {
    M5.Display.setTextSize(1);

    // Scroll Unit Status
    M5.Display.setCursor(8, 26);
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    if (scrollPort != -1) {
        M5.Display.printf("Scroll [CH%d]: %-5d | Btn: %-7s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        M5.Display.drawString("Scroll Unit: [Disconnected]       ", 8, 26);
    }

    // ENV Pro Status
    M5.Display.setCursor(8, 46);
    if (envPort != -1) {
        M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
        M5.Display.printf("ENV Pro [CH%d]: Active       ", envPort);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.setCursor(18, 62);
        M5.Display.printf("Temp:     %5.2f C    ", liveData.temperature);
        M5.Display.setCursor(18, 78);
        M5.Display.printf("Humidity: %5.1f %%    ", liveData.humidity);
        M5.Display.setCursor(18, 94);
        M5.Display.printf("Pressure: %6.1f hPa  ", liveData.pressure);
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("ENV Pro: [Disconnected]       ", 8, 46);
        M5.Display.drawString("                              ", 18, 62);
        M5.Display.drawString("                              ", 18, 78);
        M5.Display.drawString("                              ", 18, 94);
    }

    // Battery / Status Footer
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setCursor(8, 122);
    int bat = (int)M5.Power.getBatteryLevel();
    if (bat < 0) bat = 0;
    M5.Display.printf("Bat: %3d%% | Hot-plug active     ", bat);
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_spk = false;
    M5.begin(cfg);

    // Rotation 2 sets upright 240x135 Landscape (keyboard at bottom)
    M5.Display.setRotation(2);
    M5.Display.setBrightness(160);
    renderStaticUI();

    Wire.begin(GROVE_SDA, GROVE_SCL, 400000UL);
    scanPorts();
    renderUI();
}

unsigned long lastPoll = 0;
unsigned long lastScan = 0;

void loop() {
    M5.update();

    if (millis() - lastScan > 3500) {
        scanPorts();
        lastScan = millis();
    }

    if (millis() - lastPoll > 300) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (envPort != -1) readENV(envPort);
        selectPaHubChannel(0xFF);
        renderUI();
        lastPoll = millis();
    }

    delay(10);
}