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

// Double-buffer canvas sprite (240x135)
M5Canvas canvas(&M5.Display);

enum AppScreen {
    APP_DASHBOARD = 0,
    APP_IMU_BALL,
    APP_IMU_3D,
    APP_ENV,
    APP_SCROLL,
    APP_SETTINGS,
    SCREEN_COUNT
};

AppScreen currentScreen = APP_DASHBOARD;
int previousEncoder = 0;

struct SensorData {
    // ENV Pro
    float temperature = 0.0f;
    float humidity = 0.0f;
    float pressure = 0.0f;
    float gasResistanceKOhms = 0.0f;
    
    // Scroll Unit
    int16_t scrollCounter = 0;
    bool scrollPressed = false;
    
    // External 6-Axis IMU
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    float pitch = 0.0f;
    float roll = 0.0f;
    float pitchOffset = 0.0f;
    float rollOffset = 0.0f;
    
    // Ball physics state
    float ballX = 120.0f;
    float ballY = 67.0f;
    float ballVx = 0.0f;
    float ballVy = 0.0f;
    
    // Battery
    int batMv = 0;
    int batPct = 0;
} liveData;

int8_t scrollPort = -1;
int8_t envPort = -1;
int8_t imuPort = -1;

// Settings
uint8_t brightnessLevels[] = {60, 150, 240};
uint8_t brightnessIndex = 1;
bool bmeHeaterEnabled = true;
uint8_t scrollLedMode = 0; // 0=Hue shift, 1=Level-reactive, 2=Off

// 3D Wireframe Constants
struct Point3D { float x, y, z; };
struct Point2D { int x, y; };

Point3D cubeVertices[8] = {
    {-24, -24, -24}, { 24, -24, -24}, { 24,  24, -24}, {-24,  24, -24},
    {-24, -24,  24}, { 24, -24,  24}, { 24,  24,  24}, {-24,  24,  24}
};

int cubeEdges[12][2] = {
    {0,1}, {1,2}, {2,3}, {3,0},
    {4,5}, {5,6}, {6,7}, {7,4},
    {0,4}, {1,5}, {2,6}, {3,7}
};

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
    if (channel >= 6) return;
    selectPaHubChannel(channel);
    delayMicroseconds(20);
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

    // Read counter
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

    // Read button (Active LOW)
    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x20);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)1);
        if (Wire.available() >= 1) {
            liveData.scrollPressed = (Wire.read() == 0x00);
        }
    }

    // Handle LED Feedback
    if (liveData.scrollPressed) {
        setScrollRGB(channel, 255, 0, 70);
    } else if (scrollLedMode == 0) {
        uint8_t hue = (uint8_t)(abs(liveData.scrollCounter) * 14);
        setScrollRGB(channel, 0, 160 - (hue % 100), 40 + (hue % 160));
    } else if (scrollLedMode == 1) {
        float tiltErr = sqrt(liveData.pitch * liveData.pitch + liveData.roll * liveData.roll);
        if (tiltErr < 3.0f) setScrollRGB(channel, 0, 255, 0);       // Level: Green
        else if (tiltErr < 12.0f) setScrollRGB(channel, 255, 180, 0); // Mild: Yellow
        else setScrollRGB(channel, 255, 0, 0);                      // Tilted: Red
    } else {
        setScrollRGB(channel, 0, 0, 0);
    }
}

void initIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x6B); // Wake MPU6886 / 6-axis
    Wire.write(0x00);
    Wire.endTransmission();
}

void readIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    
    // Read Accel (0x3B) + Temp + Gyro (total 14 bytes)
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)14);
        if (Wire.available() >= 14) {
            liveData.ax = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.ay = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.az = (int16_t)((Wire.read() << 8) | Wire.read());
            Wire.read(); Wire.read(); // Skip internal temp
            liveData.gx = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.gy = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.gz = (int16_t)((Wire.read() << 8) | Wire.read());

            float ax = (float)liveData.ax;
            float ay = (float)liveData.ay;
            float az = (float)liveData.az;

            liveData.pitch = (atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / M_PI) - liveData.pitchOffset;
            liveData.roll  = (atan2(ay, az) * 180.0f / M_PI) - liveData.rollOffset;
        }
    }

    // Update 2D Damped Physics Ball
    float targetAx = liveData.roll * 0.45f;
    float targetAy = -liveData.pitch * 0.45f;

    liveData.ballVx = (liveData.ballVx + targetAx) * 0.82f;
    liveData.ballVy = (liveData.ballVy + targetAy) * 0.82f;

    liveData.ballX += liveData.ballVx;
    liveData.ballY += liveData.ballVy;

    // Constrain inside circular radius of 52px from screen center (120, 67)
    float dx = liveData.ballX - 120.0f;
    float dy = liveData.ballY - 67.0f;
    float dist = sqrt(dx * dx + dy * dy);
    if (dist > 48.0f) {
        liveData.ballX = 120.0f + (dx / dist) * 48.0f;
        liveData.ballY = 67.0f + (dy / dist) * 48.0f;
        liveData.ballVx = 0;
        liveData.ballVy = 0;
    }
}

void configureBME() {
    if (bme.begin(BME688_ADDR)) {
        bme.setTemperatureOversampling(BME680_OS_4X);
        bme.setHumidityOversampling(BME680_OS_2X);
        bme.setPressureOversampling(BME680_OS_4X);
        bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
        if (bmeHeaterEnabled) {
            bme.setGasHeater(320, 150);
        } else {
            bme.setGasHeater(0, 0);
        }
        bmeReady = true;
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
            if (!bmeReady) configureBME();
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
        liveData.gasResistanceKOhms = bmeHeaterEnabled ? (bme.gas_resistance / 1000.0F) : 0.0f;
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

// -------------------------------------------------------------
// UI Screen Renderers (Off-screen DMA Sprite)
// -------------------------------------------------------------

void renderHeader(const char* title) {
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_CYAN, TFT_BLACK);
    canvas.drawString(title, 6, 4);
    canvas.setTextColor(TFT_DARKGREY, TFT_BLACK);
    canvas.drawString("CARDPUTER OS", 162, 4);
    canvas.drawFastHLine(0, 16, 240, TFT_DARKGREY);
}

void renderFooter() {
    canvas.drawFastHLine(0, 118, 240, TFT_DARKGREY);
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    
    // Page indicator dots
    for (int i = 0; i < SCREEN_COUNT; i++) {
        if (i == (int)currentScreen) {
            canvas.fillCircle(18 + (i * 12), 126, 3, TFT_CYAN);
        } else {
            canvas.drawCircle(18 + (i * 12), 126, 2, TFT_DARKGREY);
        }
    }

    if (liveData.batMv > 3000) {
        canvas.setCursor(115, 122);
        canvas.printf("%3d%% %1.2fV", liveData.batPct, liveData.batMv / 1000.0f);
    } else {
        canvas.drawString("USB Pwr", 115, 122);
    }
    
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.drawString("G0:Home", 192, 122);
}

void drawScreenDashboard() {
    renderHeader("Overview Dashboard");

    // Scroll Unit
    canvas.setTextColor(TFT_ORANGE, TFT_BLACK);
    canvas.setCursor(6, 22);
    if (scrollPort != -1) {
        canvas.printf("Scroll [CH%d]: %-5d | Btn: %s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        canvas.drawString("Scroll: [Disconnected]", 6, 22);
    }

    // ENV Pro
    canvas.setTextColor(TFT_GREEN, TFT_BLACK);
    canvas.setCursor(6, 38);
    if (envPort != -1) {
        canvas.printf("ENV [CH%d]: %4.1fC | %4.1f%% | %5.0fhPa", 
            envPort, liveData.temperature, liveData.humidity, liveData.pressure);
        canvas.setCursor(14, 52);
        canvas.setTextColor(TFT_WHITE, TFT_BLACK);
        canvas.printf("Gas/VOC: %5.1f kOhm", liveData.gasResistanceKOhms);
    } else {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("ENV Pro: [Disconnected]", 6, 38);
    }

    // IMU
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.setCursor(6, 68);
    if (imuPort != -1) {
        canvas.printf("IMU [CH%d]: Active", imuPort);
        canvas.setCursor(14, 82);
        canvas.setTextColor(TFT_WHITE, TFT_BLACK);
        canvas.printf("Pitch: %+5.1f deg | Roll: %+5.1f deg", liveData.pitch, liveData.roll);
        canvas.setCursor(14, 96);
        canvas.setTextColor(TFT_DARKGREY, TFT_BLACK);
        canvas.printf("mG: X:%-4d Y:%-4d Z:%-4d", liveData.ax/100, liveData.ay/100, liveData.az/100);
    } else {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("IMU: [Disconnected]", 6, 68);
    }

    renderFooter();
}

void drawScreenBallLevel() {
    renderHeader("IMU 2D Bubble Balance");

    const int cx = 120;
    const int cy = 67;

    // Tolerance circles
    canvas.drawCircle(cx, cy, 14, TFT_DARKGREY);
    canvas.drawCircle(cx, cy, 32, TFT_DARKGREY);
    canvas.drawCircle(cx, cy, 48, TFT_DARKGREY);
    canvas.drawFastHLine(cx - 52, cy, 104, TFT_DARKGREY);
    canvas.drawFastVLine(cx, cy - 50, 100, TFT_DARKGREY);

    // Dynamic Ball Color based on level accuracy
    float tiltError = sqrt(liveData.pitch * liveData.pitch + liveData.roll * liveData.roll);
    uint16_t ballColor = TFT_RED;
    if (tiltError < 2.5f) ballColor = TFT_GREEN;       // Perfect center
    else if (tiltError < 8.0f) ballColor = TFT_YELLOW;  // Moderate

    // Draw Rolling Ball + Cross
    canvas.fillCircle((int)liveData.ballX, (int)liveData.ballY, 7, ballColor);
    canvas.drawCircle((int)liveData.ballX, (int)liveData.ballY, 7, TFT_WHITE);

    // Telemetry Sidebars
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(1);
    canvas.setCursor(6, 24);
    canvas.printf("P: %+4.1f", liveData.pitch);
    canvas.setCursor(6, 36);
    canvas.printf("R: %+4.1f", liveData.roll);

    canvas.setCursor(182, 24);
    if (tiltError < 2.5f) {
        canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        canvas.drawString("LEVEL", 192, 24);
    } else {
        canvas.setTextColor(TFT_ORANGE, TFT_BLACK);
        canvas.drawString("TILTED", 188, 24);
    }
    
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Press: Tare", 170, 102);

    renderFooter();
}

void drawScreen3D() {
    renderHeader("6-Axis IMU 3D Matrix");

    // Convert Pitch and Roll to Radians for Matrix Projection
    float radPitch = liveData.pitch * M_PI / 180.0f;
    float radRoll  = liveData.roll  * M_PI / 180.0f;

    float cosP = cos(radPitch), sinP = sin(radPitch);
    float cosR = cos(radRoll),  sinR = sin(radRoll);

    Point2D projected[8];
    const int originX = 120;
    const int originY = 67;

    for (int i = 0; i < 8; i++) {
        // Rotate Roll (Z/X)
        float x1 = cubeVertices[i].x * cosR - cubeVertices[i].y * sinR;
        float y1 = cubeVertices[i].x * sinR + cubeVertices[i].y * cosR;
        float z1 = cubeVertices[i].z;

        // Rotate Pitch (Y/Z)
        float x2 = x1;
        float y2 = y1 * cosP - z1 * sinP;
        float z2 = y1 * sinP + z1 * cosP;

        // Perspective Projection
        float fov = 160.0f;
        float distance = 120.0f + z2;
        projected[i].x = originX + (int)((x2 * fov) / distance);
        projected[i].y = originY + (int)((y2 * fov) / distance);
    }

    // Draw Wireframe Edges
    for (int i = 0; i < 12; i++) {
        int v0 = cubeEdges[i][0];
        int v1 = cubeEdges[i][1];
        canvas.drawLine(projected[v0].x, projected[v0].y, projected[v1].x, projected[v1].y, TFT_CYAN);
    }

    // Angular Velocity (Gyro) Vectors (Pseudo-4D Dynamic Trail)
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setCursor(6, 22);
    canvas.printf("Gx: %-5d", liveData.gx / 10);
    canvas.setCursor(6, 34);
    canvas.printf("Gy: %-5d", liveData.gy / 10);
    canvas.setCursor(6, 46);
    canvas.printf("Gz: %-5d", liveData.gz / 10);

    canvas.setCursor(170, 22);
    canvas.printf("Ax: %-4d", liveData.ax / 100);
    canvas.setCursor(170, 34);
    canvas.printf("Ay: %-4d", liveData.ay / 100);
    canvas.setCursor(170, 46);
    canvas.printf("Az: %-4d", liveData.az / 100);

    renderFooter();
}

void drawScreenENV() {
    renderHeader("ENV Pro BME688 Detail");

    if (envPort == -1) {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("Sensor Disconnected on PaHUB", 35, 55);
        renderFooter();
        return;
    }

    // Large Temperature Readout
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(2);
    canvas.setCursor(12, 28);
    canvas.printf("%.2f C", liveData.temperature);

    canvas.setTextSize(1);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Ambient Temp", 12, 48);

    // Humidity & Pressure
    canvas.setTextColor(TFT_GREEN, TFT_BLACK);
    canvas.setCursor(125, 28);
    canvas.printf("Hum:  %.1f %%", liveData.humidity);
    canvas.setCursor(125, 42);
    canvas.printf("Pres: %.1f hPa", liveData.pressure);

    // Gas & VOC Bar
    canvas.drawFastHLine(10, 64, 220, TFT_DARKGREY);
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.setCursor(12, 72);
    canvas.printf("Gas Resistance: %5.1f kOhm", liveData.gasResistanceKOhms);

    // Visual Meter Bar
    int barWidth = (int)(liveData.gasResistanceKOhms * 0.7f);
    if (barWidth > 200) barWidth = 200;
    if (barWidth < 4) barWidth = 4;
    canvas.drawRect(12, 88, 204, 10, TFT_WHITE);
    canvas.fillRect(14, 90, barWidth, 6, liveData.gasResistanceKOhms > 100.0f ? TFT_GREEN : (liveData.gasResistanceKOhms > 40.0f ? TFT_YELLOW : TFT_RED));

    canvas.setCursor(12, 104);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.printf("Heater Status: %s", bmeHeaterEnabled ? "ACTIVE (320C)" : "STANDBY (OFF)");

    renderFooter();
}

void drawScreenScroll() {
    renderHeader("Scroll Unit Diagnostics");

    if (scrollPort == -1) {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("Scroll Unit Disconnected", 45, 55);
        renderFooter();
        return;
    }

    canvas.setTextSize(2);
    canvas.setTextColor(TFT_ORANGE, TFT_BLACK);
    canvas.setCursor(16, 30);
    canvas.printf("Count: %-6d", liveData.scrollCounter);

    canvas.setTextSize(1);
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setCursor(16, 56);
    canvas.printf("Encoder Button: ");
    if (liveData.scrollPressed) {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("PRESSED", 110, 56);
    } else {
        canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        canvas.drawString("IDLE", 110, 56);
    }

    // LED Mode Selector
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("RGB Mode: [Click dial to cycle]", 16, 76);
    canvas.setTextColor(TFT_CYAN, TFT_BLACK);
    const char* modes[] = {"Rainbow Rotation", "Level-Reactive", "Off"};
    canvas.drawString(modes[scrollLedMode], 26, 92);

    renderFooter();
}

void drawScreenSettings() {
    renderHeader("Firmware Settings");

    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(1);
    
    // Brightness Setting
    canvas.setCursor(12, 28);
    canvas.printf("1. Screen Brightness: %d%%", (brightnessIndex + 1) * 33);

    // BME Heater Toggle
    canvas.setCursor(12, 46);
    canvas.printf("2. BME Heater Plate:   %s", bmeHeaterEnabled ? "ON (VOC)" : "OFF (Cool)");

    // IMU Zero Offset
    canvas.setCursor(12, 64);
    canvas.printf("3. IMU Tare Offsets:   P:%+.1f R:%+.1f", liveData.pitchOffset, liveData.rollOffset);

    // Hotkey Guide
    canvas.drawFastHLine(10, 82, 220, TFT_DARKGREY);
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.drawString("Controls:", 12, 90);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Scroll: Navigate | Press: Select/Tare | G0: Home", 12, 104);

    renderFooter();
}

void renderCurrentScreen() {
    canvas.fillScreen(TFT_BLACK);

    switch (currentScreen) {
        case APP_DASHBOARD: drawScreenDashboard(); break;
        case APP_IMU_BALL:  drawScreenBallLevel(); break;
        case APP_IMU_3D:    drawScreen3D();        break;
        case APP_ENV:       drawScreenENV();       break;
        case APP_SCROLL:    drawScreenScroll();    break;
        case APP_SETTINGS:  drawScreenSettings();  break;
        default: break;
    }

    // Push off-screen sprite buffer to display in one DMA frame
    canvas.pushSprite(0, 0);
}

// -------------------------------------------------------------
// Input & State Machine Handling
// -------------------------------------------------------------

void handleNavigation() {
    // 1. Rotary Encoder Navigation
    int delta = liveData.scrollCounter - previousEncoder;
    if (abs(delta) >= 1) {
        if (delta > 0) {
            currentScreen = (AppScreen)((currentScreen + 1) % SCREEN_COUNT);
        } else {
            currentScreen = (AppScreen)((currentScreen - 1 + SCREEN_COUNT) % SCREEN_COUNT);
        }
        previousEncoder = liveData.scrollCounter;
    }

    // 2. Scroll Button Click Handler
    static bool lastBtn = false;
    if (!lastBtn && liveData.scrollPressed) {
        if (currentScreen == APP_IMU_BALL) {
            // Tare IMU
            liveData.pitchOffset += liveData.pitch;
            liveData.rollOffset  += liveData.roll;
        } else if (currentScreen == APP_SCROLL) {
            // Cycle LED Mode
            scrollLedMode = (scrollLedMode + 1) % 3;
        } else if (currentScreen == APP_SETTINGS) {
            // Toggle Heater in Settings
            bmeHeaterEnabled = !bmeHeaterEnabled;
            if (envPort != -1) configureBME();
        }
    }
    lastBtn = liveData.scrollPressed;

    // 3. Hardware Button G0 (Home to Dashboard / Brightness)
    static unsigned long g0Time = 0;
    static bool g0Active = false;
    bool g0Pressed = (digitalRead(BTN_G0_PIN) == LOW);

    if (g0Pressed && !g0Active) {
        g0Time = millis();
        g0Active = true;
    } else if (!g0Pressed && g0Active) {
        unsigned long dur = millis() - g0Time;
        if (dur > 600) {
            // Long Press: Jump to Settings
            currentScreen = APP_SETTINGS;
        } else if (dur > 50) {
            // Short Click: Back to Dashboard
            if (currentScreen != APP_DASHBOARD) {
                currentScreen = APP_DASHBOARD;
            } else {
                // If already at Dashboard, cycle screen brightness
                brightnessIndex = (brightnessIndex + 1) % 3;
                M5.Display.setBrightness(brightnessLevels[brightnessIndex]);
            }
        }
        g0Active = false;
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

    // Initialize 240x135 16-bit double-buffer sprite
    canvas.setColorDepth(16);
    canvas.createSprite(240, 135);

    Wire.begin(GROVE_SDA, GROVE_SCL, 400000UL);
    scanPorts();
    updateBattery();
    renderCurrentScreen();
}

unsigned long lastFastPoll = 0;
unsigned long lastEnvPoll  = 0;
unsigned long lastScan     = 0;

void loop() {
    M5.update();
    handleNavigation();

    // Fast polling: Scroll Unit & IMU (every 35ms) for 30 FPS dynamic graphics
    if (millis() - lastFastPoll > 35) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (imuPort != -1) readIMU(imuPort);
        selectPaHubChannel(0xFF);
        renderCurrentScreen();
        lastFastPoll = millis();
    }

    // Slow polling: ENV Pro & Battery (every 1800ms)
    if (millis() - lastEnvPoll > 1800) {
        if (envPort != -1) readENV(envPort);
        updateBattery();
        selectPaHubChannel(0xFF);
        lastEnvPoll = millis();
    }

    // Bus maintenance: Port scanning every 4.5 seconds
    if (millis() - lastScan > 4500) {
        scanPorts();
        lastScan = millis();
    }

    delay(5);
}