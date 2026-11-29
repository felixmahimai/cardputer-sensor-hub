#include <M5Unified.h>
#include <Wire.h>
#include <Adafruit_BME680.h>
#include <math.h>

#define PAHUB_ADDR   0x70
#define GROVE_SDA    2
#define GROVE_SCL    1
#define SCROLL_ADDR  0x40
#define BME688_ADDR  0x77
#define IMU_ADDR     0x68
#define BAT_ADC_PIN  10
#define BTN_G0_PIN   0

Adafruit_BME680 bme(&Wire);
bool bmeReady = false;

struct SensorData {
    float temperature = 0.0f;
    float humidity = 0.0f;
    float pressure = 0.0f;
    float gasResistanceKOhms = 0.0f;
    int16_t scrollCounter = 0;
    bool scrollPressed = false;
    int16_t ax = 0, ay = 0, az = 0;
    float pitch = 0.0f;
    float roll = 0.0f;
    float pitchOffset = 0.0f;
    float rollOffset = 0.0f;
    int batMv = 0;
    int batPct = 0;
} liveData;

int8_t scrollPort = -1;
int8_t envPort = -1;
int8_t imuPort = -1;

uint8_t brightnessLevels[] = {60, 150, 240};
uint8_t brightnessIndex = 1;

void selectPaHubChannel(uint8_t channel) {
    Wire.beginTransmission(PAHUB_ADDR);
    Wire.write(channel < 6 ? (1 << channel) : 0x00);
    Wire.endTransmission();
}

bool probeAddress(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

void setScrollRGB(uint8_t channel, uint8_t r, uint8_t g, uint8_t b) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x30);
    Wire.write(r);
    Wire.write(g);
    Wire.write(b);
    Wire.endTransmission();
}

void readScrollUnit(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);

    // Encoder Counter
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

    // Encoder Button: Active LOW
    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x20);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)1);
        if (Wire.available() >= 1) {
            bool pressed = (Wire.read() == 0x00);
            if (!liveData.scrollPressed && pressed) {
                // Button click resets encoder count to 0
                Wire.beginTransmission(SCROLL_ADDR);
                Wire.write(0x10);
                Wire.write(0x00);
                Wire.write(0x00);
                Wire.endTransmission();
                liveData.scrollCounter = 0;
            }
            liveData.scrollPressed = pressed;
        }
    }

    if (liveData.scrollPressed) {
        setScrollRGB(channel, 255, 0, 80);
    } else {
        uint8_t hue = (uint8_t)(abs(liveData.scrollCounter) * 12);
        setScrollRGB(channel, 0, 160 - (hue % 100), 40 + (hue % 160));
    }
}

void initIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x6B); // Wake MPU6886
    Wire.write(0x00);
    Wire.endTransmission();
}

void readIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)6);
        if (Wire.available() >= 6) {
            liveData.ax = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.ay = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.az = (int16_t)((Wire.read() << 8) | Wire.read());

            float ax = (float)liveData.ax;
            float ay = (float)liveData.ay;
            float az = (float)liveData.az;

            liveData.pitch = (atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / M_PI) - liveData.pitchOffset;
            liveData.roll  = (atan2(ay, az) * 180.0f / M_PI) - liveData.rollOffset;
        }
    }
}

void scanPorts() {
    scrollPort = -1;
    envPort = -1;
    imuPort = -1;

    for (uint8_t ch = 0; ch < 6; ch++) {
        selectPaHubChannel(ch);
        delayMicroseconds(30);

        if (probeAddress(SCROLL_ADDR)) scrollPort = ch;
        if (probeAddress(IMU_ADDR)) {
            imuPort = ch;
            initIMU(ch);
        }
        if (probeAddress(BME688_ADDR)) {
            envPort = ch;
            if (!bmeReady) {
                if (bme.begin(BME688_ADDR)) {
                    bme.setTemperatureOversampling(BME680_OS_4X);
                    bme.setHumidityOversampling(BME680_OS_2X);
                    bme.setPressureOversampling(BME680_OS_4X);
                    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
                    bme.setGasHeater(320, 150);
                    bmeReady = true;
                }
            }
        }
    }
    selectPaHubChannel(0xFF);
}

void readENV(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    if (bmeReady && bme.performReading()) {
        liveData.temperature = bme.temperature;
        liveData.humidity    = bme.humidity;
        liveData.pressure    = bme.pressure / 100.0F;
        liveData.gasResistanceKOhms = bme.gas_resistance / 1000.0F;
    }
}

void updateBattery() {
    uint32_t mv = analogReadMilliVolts(BAT_ADC_PIN) * 2;
    if (mv < 2500) mv = 0;
    liveData.batMv = mv;

    if (mv >= 4150) liveData.batPct = 100;
    else if (mv <= 3300) liveData.batPct = 0;
    else liveData.batPct = (int)((mv - 3300) * 100 / 850);
}

void renderStaticUI() {
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    M5.Display.drawString("Cardputer Sensor Hub", 6, 4);
    M5.Display.drawFastHLine(0, 16, 240, TFT_DARKGREY);
    M5.Display.drawFastHLine(0, 118, 240, TFT_DARKGREY);
}

void renderUI() {
    M5.Display.setTextSize(1);

    // 1. Scroll Unit
    M5.Display.setCursor(6, 22);
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    if (scrollPort != -1) {
        M5.Display.printf("Scroll [CH%d]: %-5d | Btn: %-7s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        M5.Display.drawString("Scroll: [Disconnected]           ", 6, 22);
    }

    // 2. ENV Pro
    M5.Display.setCursor(6, 38);
    if (envPort != -1) {
        M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
        M5.Display.printf("ENV [CH%d]: %4.1fC | %4.1f%% | %5.0fhPa", 
            envPort, liveData.temperature, liveData.humidity, liveData.pressure);

        M5.Display.setCursor(14, 52);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        const char* airState = liveData.gasResistanceKOhms > 120.0f ? "CLEAN" : 
                              (liveData.gasResistanceKOhms > 40.0f ? "NORMAL" : "ALERT");
        uint16_t airColor = liveData.gasResistanceKOhms > 120.0f ? TFT_GREEN : 
                           (liveData.gasResistanceKOhms > 40.0f ? TFT_YELLOW : TFT_RED);
        M5.Display.printf("Gas/VOC: %5.1f kOhm [", liveData.gasResistanceKOhms);
        M5.Display.setTextColor(airColor, TFT_BLACK);
        M5.Display.printf("%-6s", airState);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.print("]  ");
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("ENV Pro: [Disconnected]          ", 6, 38);
        M5.Display.drawString("                                 ", 14, 52);
    }

    // 3. IMU
    M5.Display.setCursor(6, 68);
    if (imuPort != -1) {
        M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
        M5.Display.printf("IMU [CH%d]: Active               ", imuPort);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.setCursor(14, 82);
        M5.Display.printf("Pitch: %+5.1f deg | Roll: %+5.1f deg  ", liveData.pitch, liveData.roll);
        M5.Display.setCursor(14, 96);
        M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
        M5.Display.printf("Tilt: [X:%-4d Y:%-4d Z:%-4d]   ", 
            liveData.ax / 100, liveData.ay / 100, liveData.az / 100);
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("IMU: [Disconnected]              ", 6, 68);
        M5.Display.drawString("                                 ", 14, 82);
        M5.Display.drawString("                                 ", 14, 96);
    }

    // Footer
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setCursor(6, 122);
    if (liveData.batMv > 3000) {
        M5.Display.printf("Bat: %3d%% (%1.2fV) | G0: Dim/Zero", 
            liveData.batPct, liveData.batMv / 1000.0f);
    } else {
        M5.Display.printf("USB Powered | G0: Dim/Zero         ");
    }
}

// Direct GPIO 0 Hardware Button Handling (Short press = Dim, Long press = Zero IMU)
static unsigned long g0PressTime = 0;
static bool g0Held = false;

void handleG0Button() {
    bool pressed = (digitalRead(BTN_G0_PIN) == LOW);

    if (pressed && !g0Held) {
        g0PressTime = millis();
        g0Held = true;
    } else if (!pressed && g0Held) {
        unsigned long duration = millis() - g0PressTime;
        if (duration > 1200) {
            // Long Press: Tare / Zero IMU Angles
            liveData.pitchOffset += liveData.pitch;
            liveData.rollOffset  += liveData.roll;
        } else if (duration > 50) {
            // Short Click: Cycle Backlight Brightness
            brightnessIndex = (brightnessIndex + 1) % 3;
            M5.Display.setBrightness(brightnessLevels[brightnessIndex]);
        }
        g0Held = false;
    }
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_spk = false;
    M5.begin(cfg);

    pinMode(BAT_ADC_PIN, INPUT);
    pinMode(BTN_G0_PIN, INPUT_PULLUP);

    M5.Display.setRotation(0);
    M5.Display.setBrightness(brightnessLevels[brightnessIndex]);
    renderStaticUI();

    Wire.begin(GROVE_SDA, GROVE_SCL, 400000UL);
    scanPorts();
    updateBattery();
    renderUI();
}

unsigned long lastFastPoll = 0;
unsigned long lastEnvPoll  = 0;
unsigned long lastScan     = 0;

void loop() {
    M5.update();
    handleG0Button();

    // Fast polling: Scroll Unit & IMU (every 60ms)
    if (millis() - lastFastPoll > 60) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (imuPort != -1) readIMU(imuPort);
        selectPaHubChannel(0xFF);
        renderUI();
        lastFastPoll = millis();
    }

    // Slow polling: ENV Pro & Battery (every 1800ms)
    if (millis() - lastEnvPoll > 1800) {
        if (envPort != -1) readENV(envPort);
        updateBattery();
        selectPaHubChannel(0xFF);
        lastEnvPoll = millis();
    }

    // Bus maintenance: Port scanning every 4 seconds
    if (millis() - lastScan > 4000) {
        scanPorts();
        lastScan = millis();
    }

    delay(10);
}