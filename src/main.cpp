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

Adafruit_BME680 bme(&Wire);
bool bmeReady = false;

struct SensorData {
    // ENV Pro
    float temperature = 0.0f;
    float humidity = 0.0f;
    float pressure = 0.0f;
    float gasResistanceKOhms = 0.0f;
    // Scroll Unit
    int16_t scrollCounter = 0;
    bool scrollPressed = false;
    // External IMU
    int16_t ax = 0, ay = 0, az = 0;
    float pitch = 0.0f;
    float roll = 0.0f;
} liveData;

int8_t scrollPort = -1;
int8_t envPort = -1;
int8_t imuPort = -1;

uint8_t brightnessLevels[] = {80, 160, 240};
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

// Write RGB LED color to Scroll Unit register 0x30 (r, g, b)
void setScrollRGB(uint8_t channel, uint8_t r, uint8_t g, uint8_t b) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);

    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x30);
    Wire.write(r);
    Wire.write(g);
    Wire.write(b);
    Wire.endTransmission();
}

void readScrollUnit(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);

    // Read 16-bit encoder counter (Register 0x10)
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

    // Read momentary push button state (Register 0x20)
    // Active LOW: 0x00 = PRESSED, 0x01 = IDLE
    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x20);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)1);
        if (Wire.available() >= 1) {
            liveData.scrollPressed = (Wire.read() == 0x00);
        }
    }

    // Core Update 2: Dynamic RGB LED Feedback on Scroll Unit
    if (liveData.scrollPressed) {
        setScrollRGB(channel, 255, 0, 80); // Bright Magenta-Red when clicked
    } else {
        // Shift hue softly based on rotary dial position
        uint8_t hueShift = (uint8_t)(abs(liveData.scrollCounter) * 16);
        setScrollRGB(channel, 0, 180 - (hueShift % 120), 40 + (hueShift % 180));
    }
}

void initIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);

    // Wake up MPU6886 / standard 6-axis power register
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();
}

void readIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(30);

    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)6);
        if (Wire.available() >= 6) {
            liveData.ax = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.ay = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.az = (int16_t)((Wire.read() << 8) | Wire.read());

            // Core Update 4: Convert Accel to Pitch & Roll Angles
            float axF = (float)liveData.ax;
            float ayF = (float)liveData.ay;
            float azF = (float)liveData.az;

            liveData.pitch = atan2(ayF, sqrt(axF * axF + azF * azF)) * 180.0f / M_PI;
            liveData.roll  = atan2(-axF, azF) * 180.0f / M_PI;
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
                    bme.setTemperatureOversampling(BME680_OS_8X);
                    bme.setHumidityOversampling(BME680_OS_2X);
                    bme.setPressureOversampling(BME680_OS_4X);
                    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
                    // Core Update 3: Enable heater plate for VOC gas reading
                    bme.setGasHeater(320, 150); // 320°C for 150 ms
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
        liveData.pressure    = bme.pressure / 100.0F;
        liveData.gasResistanceKOhms = bme.gas_resistance / 1000.0F; // Convert Ohms to kOhms
    }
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

    // 1. Scroll Unit Status
    M5.Display.setCursor(6, 22);
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    if (scrollPort != -1) {
        M5.Display.printf("Scroll [CH%d]: %-5d | Btn: %-7s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        M5.Display.drawString("Scroll: [Disconnected]           ", 6, 22);
    }

    // 2. ENV Pro Status (Temp, Hum, Pressure, Gas Resistance)
    M5.Display.setCursor(6, 38);
    if (envPort != -1) {
        M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
        M5.Display.printf("ENV [CH%d]: %4.1fC | %4.1f%% | %5.0fhPa", 
            envPort, liveData.temperature, liveData.humidity, liveData.pressure);
        M5.Display.setCursor(14, 52);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.printf("Gas/VOC: %5.1f kOhm             ", liveData.gasResistanceKOhms);
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("ENV Pro: [Disconnected]          ", 6, 38);
        M5.Display.drawString("                                 ", 14, 52);
    }

    // 3. IMU Status (Pitch & Roll in Degrees)
    M5.Display.setCursor(6, 68);
    if (imuPort != -1) {
        M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
        M5.Display.printf("IMU [CH%d]: Active               ", imuPort);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.setCursor(14, 82);
        M5.Display.printf("Pitch: %+5.1f deg | Roll: %+5.1f deg  ", liveData.pitch, liveData.roll);
        M5.Display.setCursor(14, 96);
        M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
        M5.Display.printf("Raw mG: X:%-4d Y:%-4d Z:%-4d", 
            liveData.ax / 16, liveData.ay / 16, liveData.az / 16);
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("IMU: [Disconnected]              ", 6, 68);
        M5.Display.drawString("                                 ", 14, 82);
        M5.Display.drawString("                                 ", 14, 96);
    }

    // Core Update 5: Battery Status / Voltage Sanitization
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setCursor(6, 122);
    int batPercent = (int)M5.Power.getBatteryLevel();
    int batMv = M5.Power.getBatteryVoltage();
    bool isCharging = M5.Power.isCharging();

    if (batMv > 0) {
        M5.Display.printf("Bat: %3d%% (%1.2fV)%s | Keys: R,S,B", 
            batPercent < 0 ? 0 : (batPercent > 100 ? 100 : batPercent),
            batMv / 1000.0f,
            isCharging ? " [CHG]" : "      ");
    } else {
        M5.Display.printf("USB Powered | Keys: R,S,B       ");
    }
}

// Core Update 6: Handle Cardputer Keyboard Hotkeys
void handleKeyboard() {
    if (M5.Keyboard.isChange() && M5.Keyboard.isPressed()) {
        auto key = M5.Keyboard.getKeysState();
        if (key.word.size() > 0) {
            char pressedChar = key.word[0];

            // 'R' / 'r' -> Reset encoder counter to 0
            if (pressedChar == 'r' || pressedChar == 'R') {
                liveData.scrollCounter = 0;
                if (scrollPort != -1) {
                    selectPaHubChannel(scrollPort);
                    Wire.beginTransmission(SCROLL_ADDR);
                    Wire.write(0x10);
                    Wire.write(0x00);
                    Wire.write(0x00);
                    Wire.endTransmission();
                }
            }

            // 'S' / 's' -> Trigger manual I2C rescan
            if (pressedChar == 's' || pressedChar == 'S') {
                scanPorts();
                renderStaticUI();
            }

            // 'B' / 'b' -> Cycle backlight brightness (Low -> Med -> High)
            if (pressedChar == 'b' || pressedChar == 'B') {
                brightnessIndex = (brightnessIndex + 1) % 3;
                M5.Display.setBrightness(brightnessLevels[brightnessIndex]);
            }
        }
    }
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_spk = false;
    M5.begin(cfg);

    M5.Display.setRotation(0);
    M5.Display.setBrightness(brightnessLevels[brightnessIndex]);
    renderStaticUI();

    Wire.begin(GROVE_SDA, GROVE_SCL, 400000UL);
    scanPorts();
    renderUI();
}

unsigned long lastPoll = 0;
unsigned long lastScan = 0;

void loop() {
    M5.update();
    handleKeyboard();

    if (millis() - lastScan > 3500) {
        scanPorts();
        lastScan = millis();
    }

    if (millis() - lastPoll > 180) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (envPort != -1) readENV(envPort);
        if (imuPort != -1) readIMU(imuPort);
        selectPaHubChannel(0xFF);
        renderUI();
        lastPoll = millis();
    }

    delay(10);
}