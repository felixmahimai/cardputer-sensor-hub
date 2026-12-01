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

// Cardputer ADV Keyboard Matrix Pins
#define KB_ROW0 8
#define KB_ROW1 9
#define KB_ROW2 11
#define KB_COL0 13
#define KB_COL1 15
#define KB_COL2 3
#define KB_COL3 4
#define KB_COL4 5
#define KB_COL5 6
#define KB_COL6 7

Adafruit_BME680 bme(&Wire);
bool bmeReady = false;

M5Canvas canvas(&M5.Display);

enum AppScreen {
    APP_DASHBOARD = 0,
    APP_IMU_BALL,
    APP_IMU_4D,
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
    float pitchSmooth = 0.0f;
    float rollSmooth = 0.0f;
    float pitchOffset = 0.0f;
    float rollOffset = 0.0f;
    
    // Liquid Ball physics state
    float ballX = 120.0f;
    float ballY = 67.0f;
    float ballVx = 0.0f;
    float ballVy = 0.0f;
    
    // 4D Rotation Phase
    float angle4D = 0.0f;
    
    // Battery
    int batMv = 0;
    int batPct = 0;
} liveData;

int8_t scrollPort = -1;
int8_t envPort = -1;
int8_t imuPort = -1;

uint8_t brightnessLevels[] = {60, 150, 240};
uint8_t brightnessIndex = 1;
bool bmeHeaterEnabled = true;
uint8_t scrollLedMode = 0;

// -------------------------------------------------------------
// 4D Tesseract (Hypercube) Geometry: 16 Vertices, 32 Edges
// -------------------------------------------------------------
struct Point4D { float x, y, z, w; };
struct Point2D { int x, y; };

Point4D tesseractVertices[16];
int tesseractEdges[32][2];

void initTesseractGeometry() {
    int idx = 0;
    for (int x = -1; x <= 1; x += 2) {
        for (int y = -1; y <= 1; y += 2) {
            for (int z = -1; z <= 1; z += 2) {
                for (int w = -1; w <= 1; w += 2) {
                    tesseractVertices[idx++] = {(float)x, (float)y, (float)z, (float)w};
                }
            }
        }
    }

    int edgeIdx = 0;
    for (int i = 0; i < 16; i++) {
        for (int j = i + 1; j < 16; j++) {
            int diff = 0;
            if (tesseractVertices[i].x != tesseractVertices[j].x) diff++;
            if (tesseractVertices[i].y != tesseractVertices[j].y) diff++;
            if (tesseractVertices[i].z != tesseractVertices[j].z) diff++;
            if (tesseractVertices[i].w != tesseractVertices[j].w) diff++;
            if (diff == 1) {
                tesseractEdges[edgeIdx][0] = i;
                tesseractEdges[edgeIdx][1] = j;
                edgeIdx++;
            }
        }
    }
}

// -------------------------------------------------------------
// Cardputer Keyboard Matrix Scanner (Arrows + Hotkeys)
// -------------------------------------------------------------
const uint8_t rowPins[3] = {KB_ROW0, KB_ROW1, KB_ROW2};
const uint8_t colPins[7] = {KB_COL0, KB_COL1, KB_COL2, KB_COL3, KB_COL4, KB_COL5, KB_COL6};

void initCardputerKeyboard() {
    for (int i = 0; i < 3; i++) {
        pinMode(rowPins[i], OUTPUT);
        digitalWrite(rowPins[i], HIGH);
    }
    for (int j = 0; j < 7; j++) {
        pinMode(colPins[j], INPUT_PULLUP);
    }
}

int scanCardputerArrows() {
    // 0 = None, 1 = Left (','), 2 = Right ('/'), 3 = Up (';'), 4 = Down ('.'), 5 = Enter
    // Fast scan of arrow cluster rows
    digitalWrite(KB_ROW0, LOW);
    digitalWrite(KB_ROW1, HIGH);
    digitalWrite(KB_ROW2, HIGH);
    delayMicroseconds(5);

    if (digitalRead(KB_COL5) == LOW) { digitalWrite(KB_ROW0, HIGH); return 1; } // Left
    if (digitalRead(KB_COL6) == LOW) { digitalWrite(KB_ROW0, HIGH); return 2; } // Right

    digitalWrite(KB_ROW0, HIGH);
    digitalWrite(KB_ROW1, LOW);
    delayMicroseconds(5);
    if (digitalRead(KB_COL6) == LOW) { digitalWrite(KB_ROW1, HIGH); return 3; } // Up

    digitalWrite(KB_ROW1, HIGH);
    digitalWrite(KB_ROW2, LOW);
    delayMicroseconds(5);
    if (digitalRead(KB_COL6) == LOW) { digitalWrite(KB_ROW2, HIGH); return 4; } // Down
    if (digitalRead(KB_COL5) == LOW) { digitalWrite(KB_ROW2, HIGH); return 5; } // Enter

    digitalWrite(KB_ROW2, HIGH);
    return 0;
}

// -------------------------------------------------------------
// Hardware Communication & I2C
// -------------------------------------------------------------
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
    delayMicroseconds(20);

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
            liveData.scrollPressed = (Wire.read() == 0x00);
        }
    }

    if (liveData.scrollPressed) {
        setScrollRGB(channel, 255, 0, 70);
    } else if (scrollLedMode == 0) {
        uint8_t hue = (uint8_t)(abs(liveData.scrollCounter) * 14);
        setScrollRGB(channel, 0, 160 - (hue % 100), 40 + (hue % 160));
    } else if (scrollLedMode == 1) {
        float tiltErr = sqrt(liveData.pitchSmooth * liveData.pitchSmooth + liveData.rollSmooth * liveData.rollSmooth);
        if (tiltErr < 2.5f) setScrollRGB(channel, 0, 255, 0);
        else if (tiltErr < 10.0f) setScrollRGB(channel, 255, 180, 0);
        else setScrollRGB(channel, 255, 0, 0);
    } else {
        setScrollRGB(channel, 0, 0, 0);
    }
}

void initIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(20);
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x6B);
    Wire.write(0x00);
    Wire.endTransmission();
}

void readIMU(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(20);
    
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)14);
        if (Wire.available() >= 14) {
            liveData.ax = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.ay = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.az = (int16_t)((Wire.read() << 8) | Wire.read());
            Wire.read(); Wire.read();
            liveData.gx = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.gy = (int16_t)((Wire.read() << 8) | Wire.read());
            liveData.gz = (int16_t)((Wire.read() << 8) | Wire.read());

            float ax = (float)liveData.ax;
            float ay = (float)liveData.ay;
            float az = (float)liveData.az;

            liveData.pitch = (atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / M_PI) - liveData.pitchOffset;
            liveData.roll  = (atan2(ay, az) * 180.0f / M_PI) - liveData.rollOffset;

            // Liquid Smoothing (EMA Filter)
            liveData.pitchSmooth += (liveData.pitch - liveData.pitchSmooth) * 0.22f;
            liveData.rollSmooth  += (liveData.roll  - liveData.rollSmooth) * 0.22f;

            // 4D Rotation driven by Gyro Z rate
            liveData.angle4D += (liveData.gz / 1000.0f) * 0.05f + 0.015f;
        }
    }

    // Liquid Verlet Physics for 2D Ball
    float targetAx = liveData.rollSmooth * 0.38f;
    float targetAy = -liveData.pitchSmooth * 0.38f;

    liveData.ballVx = (liveData.ballVx + targetAx) * 0.88f; // Viscous liquid drag
    liveData.ballVy = (liveData.ballVy + targetAy) * 0.88f;

    liveData.ballX += liveData.ballVx;
    liveData.ballY += liveData.ballVy;

    // Smooth circular boundary clamp (Radius = 45px)
    float dx = liveData.ballX - 120.0f;
    float dy = liveData.ballY - 67.0f;
    float dist = sqrt(dx * dx + dy * dy);
    if (dist > 44.0f) {
        liveData.ballX = 120.0f + (dx / dist) * 44.0f;
        liveData.ballY = 67.0f + (dy / dist) * 44.0f;
        liveData.ballVx *= 0.4f;
        liveData.ballVy *= 0.4f;
    }
}

void configureBME() {
    if (bme.begin(BME688_ADDR)) {
        bme.setTemperatureOversampling(BME680_OS_4X);
        bme.setHumidityOversampling(BME680_OS_2X);
        bme.setPressureOversampling(BME680_OS_4X);
        bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
        if (bmeHeaterEnabled) bme.setGasHeater(320, 150);
        else bme.setGasHeater(0, 0);
        bmeReady = true;
    }
}

void scanPorts() {
    scrollPort = -1;
    envPort = -1;
    imuPort = -1;

    for (uint8_t ch = 0; ch < 6; ch++) {
        selectPaHubChannel(ch);
        delayMicroseconds(25);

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
    delayMicroseconds(20);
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
// UI Screen Renderers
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
    
    for (int i = 0; i < SCREEN_COUNT; i++) {
        if (i == (int)currentScreen) canvas.fillCircle(18 + (i * 12), 126, 3, TFT_CYAN);
        else canvas.drawCircle(18 + (i * 12), 126, 2, TFT_DARKGREY);
    }

    if (liveData.batMv > 3000) {
        canvas.setCursor(105, 122);
        canvas.printf("%3d%% %1.2fV", liveData.batPct, liveData.batMv / 1000.0f);
    } else {
        canvas.drawString("USB Pwr", 105, 122);
    }
    
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.drawString("Arrows/Scroll", 162, 122);
}

void drawScreenDashboard() {
    renderHeader("Overview Dashboard");

    canvas.setTextColor(TFT_ORANGE, TFT_BLACK);
    canvas.setCursor(6, 22);
    if (scrollPort != -1) {
        canvas.printf("Scroll [CH%d]: %-5d | Btn: %s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        canvas.drawString("Scroll: [Disconnected]", 6, 22);
    }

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

    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.setCursor(6, 68);
    if (imuPort != -1) {
        canvas.printf("IMU [CH%d]: Active", imuPort);
        canvas.setCursor(14, 82);
        canvas.setTextColor(TFT_WHITE, TFT_BLACK);
        canvas.printf("Pitch: %+5.1f deg | Roll: %+5.1f deg", liveData.pitchSmooth, liveData.rollSmooth);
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
    renderHeader("Liquid 2D Bubble Balance");

    const int cx = 120;
    const int cy = 67;

    canvas.drawCircle(cx, cy, 12, TFT_DARKGREY);
    canvas.drawCircle(cx, cy, 28, TFT_DARKGREY);
    canvas.drawCircle(cx, cy, 44, TFT_DARKGREY);
    canvas.drawFastHLine(cx - 48, cy, 96, TFT_DARKGREY);
    canvas.drawFastVLine(cx, cy - 46, 92, TFT_DARKGREY);

    float tiltError = sqrt(liveData.pitchSmooth * liveData.pitchSmooth + liveData.rollSmooth * liveData.rollSmooth);
    uint16_t ballColor = (tiltError < 2.0f) ? TFT_GREEN : ((tiltError < 7.0f) ? TFT_YELLOW : TFT_RED);

    // Liquid Glass Highlight & Outer Halo
    canvas.fillCircle((int)liveData.ballX, (int)liveData.ballY, 7, ballColor);
    canvas.drawCircle((int)liveData.ballX, (int)liveData.ballY, 7, TFT_WHITE);
    canvas.drawPixel((int)liveData.ballX - 2, (int)liveData.ballY - 2, TFT_WHITE); // Specular gleam

    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setCursor(6, 22);
    canvas.printf("P: %+4.1f", liveData.pitchSmooth);
    canvas.setCursor(6, 34);
    canvas.printf("R: %+4.1f", liveData.rollSmooth);

    canvas.setCursor(184, 22);
    if (tiltError < 2.0f) {
        canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        canvas.drawString("LEVEL", 192, 22);
    } else {
        canvas.setTextColor(TFT_ORANGE, TFT_BLACK);
        canvas.drawString("TILT", 196, 22);
    }
    
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Click: Tare", 170, 104);

    renderFooter();
}

void drawScreen4D() {
    renderHeader("4D Hypercube (Tesseract)");

    // Convert Pitch/Roll to Radians
    float radPitch = liveData.pitchSmooth * M_PI / 180.0f;
    float radRoll  = liveData.rollSmooth  * M_PI / 180.0f;

    float cosP = cos(radPitch), sinP = sin(radPitch);
    float cosR = cos(radRoll),  sinR = sin(radRoll);
    float cos4D = cos(liveData.angle4D), sin4D = sin(liveData.angle4D);

    Point2D projected[16];
    const int originX = 120;
    const int originY = 67;
    const float scale = 22.0f; // Sized compact to prevent overlap with header/footer

    for (int i = 0; i < 16; i++) {
        Point4D p = tesseractVertices[i];

        // 4D Rotation in XW-Plane (Folding into 4th Dimension)
        float x_rot = p.x * cos4D - p.w * sin4D;
        float w_rot = p.x * sin4D + p.w * cos4D;
        float y_rot = p.y;
        float z_rot = p.z;

        // 4D to 3D Stereographic Projection
        float dist4D = 2.4f;
        float w_inv = 1.0f / (dist4D - w_rot);
        float x3 = x_rot * w_inv * scale;
        float y3 = y_rot * w_inv * scale;
        float z3 = z_rot * w_inv * scale;

        // 3D Spatial Rotation (Roll + Pitch)
        float x_roll = x3 * cosR - y3 * sinR;
        float y_roll = x3 * sinR + y3 * cosR;

        float x_final = x_roll;
        float y_final = y_roll * cosP - z3 * sinP;
        float z_final = y_roll * sinP + z3 * cosP;

        // 3D to 2D Perspective Projection
        float dist3D = 90.0f;
        float z_inv = 1.0f / (dist3D + z_final);
        projected[i].x = originX + (int)(x_final * dist3D * z_inv);
        projected[i].y = originY + (int)(y_final * dist3D * z_inv);
    }

    // Draw 32 Tesseract Edges
    for (int i = 0; i < 32; i++) {
        int v0 = tesseractEdges[i][0];
        int v1 = tesseractEdges[i][1];
        // Inner and outer hypercube edges differentiated by color
        uint16_t edgeColor = (tesseractVertices[v0].w == tesseractVertices[v1].w) ? TFT_CYAN : TFT_MAGENTA;
        canvas.drawLine(projected[v0].x, projected[v0].y, projected[v1].x, projected[v1].y, edgeColor);
    }

    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.setCursor(6, 22);
    canvas.printf("W-Rot: %3.0f", fmod(liveData.angle4D * 57.3f, 360.0f));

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

    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(2);
    canvas.setCursor(12, 26);
    canvas.printf("%.2f C", liveData.temperature);

    canvas.setTextSize(1);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Ambient Temp", 12, 46);

    canvas.setTextColor(TFT_GREEN, TFT_BLACK);
    canvas.setCursor(125, 26);
    canvas.printf("Hum:  %.1f %%", liveData.humidity);
    canvas.setCursor(125, 40);
    canvas.printf("Pres: %.1f hPa", liveData.pressure);

    canvas.drawFastHLine(10, 62, 220, TFT_DARKGREY);
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.setCursor(12, 70);
    canvas.printf("Gas Resistance: %5.1f kOhm", liveData.gasResistanceKOhms);

    int barWidth = (int)(liveData.gasResistanceKOhms * 0.7f);
    if (barWidth > 200) barWidth = 200;
    if (barWidth < 4) barWidth = 4;
    canvas.drawRect(12, 86, 204, 10, TFT_WHITE);
    canvas.fillRect(14, 88, barWidth, 6, liveData.gasResistanceKOhms > 100.0f ? TFT_GREEN : (liveData.gasResistanceKOhms > 40.0f ? TFT_YELLOW : TFT_RED));

    canvas.setCursor(12, 102);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.printf("Heater: %s", bmeHeaterEnabled ? "ACTIVE (320C)" : "STANDBY (OFF)");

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
    canvas.setCursor(16, 28);
    canvas.printf("Count: %-6d", liveData.scrollCounter);

    canvas.setTextSize(1);
    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setCursor(16, 54);
    canvas.printf("Encoder Button: ");
    if (liveData.scrollPressed) {
        canvas.setTextColor(TFT_RED, TFT_BLACK);
        canvas.drawString("PRESSED", 110, 54);
    } else {
        canvas.setTextColor(TFT_GREEN, TFT_BLACK);
        canvas.drawString("IDLE", 110, 54);
    }

    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("RGB Mode: [Click dial to cycle]", 16, 74);
    canvas.setTextColor(TFT_CYAN, TFT_BLACK);
    const char* modes[] = {"Rainbow Rotation", "Level-Reactive", "Off"};
    canvas.drawString(modes[scrollLedMode], 26, 90);

    renderFooter();
}

void drawScreenSettings() {
    renderHeader("Firmware Settings");

    canvas.setTextColor(TFT_WHITE, TFT_BLACK);
    canvas.setTextSize(1);
    
    canvas.setCursor(12, 28);
    canvas.printf("1. Brightness: %d%%", (brightnessIndex + 1) * 33);

    canvas.setCursor(12, 44);
    canvas.printf("2. BME Heater:  %s", bmeHeaterEnabled ? "ON (VOC)" : "OFF (Cool)");

    canvas.setCursor(12, 60);
    canvas.printf("3. IMU Offsets: P:%+.1f R:%+.1f", liveData.pitchOffset, liveData.rollOffset);

    canvas.drawFastHLine(10, 78, 220, TFT_DARKGREY);
    canvas.setTextColor(TFT_YELLOW, TFT_BLACK);
    canvas.drawString("Controls:", 12, 86);
    canvas.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    canvas.drawString("Arrows/Scroll: Move | Enter/Click: Select | G0: Home", 12, 100);

    renderFooter();
}

void renderCurrentScreen() {
    canvas.fillScreen(TFT_BLACK);

    switch (currentScreen) {
        case APP_DASHBOARD: drawScreenDashboard(); break;
        case APP_IMU_BALL:  drawScreenBallLevel(); break;
        case APP_IMU_4D:    drawScreen4D();        break;
        case APP_ENV:       drawScreenENV();       break;
        case APP_SCROLL:    drawScreenScroll();    break;
        case APP_SETTINGS:  drawScreenSettings();  break;
        default: break;
    }

    canvas.pushSprite(0, 0);
}

// -------------------------------------------------------------
// Unified Navigation (Keyboard Arrows + Rotary Dial + G0)
// -------------------------------------------------------------
void handleNavigation() {
    // 1. Keyboard Arrows Check
    static unsigned long lastKeyScan = 0;
    if (millis() - lastKeyScan > 120) {
        int keyAction = scanCardputerArrows();
        if (keyAction == 1 || keyAction == 3) { // Left or Up
            currentScreen = (AppScreen)((currentScreen - 1 + SCREEN_COUNT) % SCREEN_COUNT);
        } else if (keyAction == 2 || keyAction == 4) { // Right or Down
            currentScreen = (AppScreen)((currentScreen + 1) % SCREEN_COUNT);
        } else if (keyAction == 5) { // Enter Key
            if (currentScreen == APP_IMU_BALL) {
                liveData.pitchOffset += liveData.pitchSmooth;
                liveData.rollOffset  += liveData.rollSmooth;
            }
        }
        lastKeyScan = millis();
    }

    // 2. Rotary Encoder
    int delta = liveData.scrollCounter - previousEncoder;
    if (abs(delta) >= 1) {
        if (delta > 0) currentScreen = (AppScreen)((currentScreen + 1) % SCREEN_COUNT);
        else currentScreen = (AppScreen)((currentScreen - 1 + SCREEN_COUNT) % SCREEN_COUNT);
        previousEncoder = liveData.scrollCounter;
    }

    // 3. Scroll Button
    static bool lastBtn = false;
    if (!lastBtn && liveData.scrollPressed) {
        if (currentScreen == APP_IMU_BALL) {
            liveData.pitchOffset += liveData.pitchSmooth;
            liveData.rollOffset  += liveData.rollSmooth;
        } else if (currentScreen == APP_SCROLL) {
            scrollLedMode = (scrollLedMode + 1) % 3;
        } else if (currentScreen == APP_SETTINGS) {
            bmeHeaterEnabled = !bmeHeaterEnabled;
            if (envPort != -1) configureBME();
        }
    }
    lastBtn = liveData.scrollPressed;

    // 4. G0 Tactile Switch
    static unsigned long g0Time = 0;
    static bool g0Active = false;
    bool g0Pressed = (digitalRead(BTN_G0_PIN) == LOW);

    if (g0Pressed && !g0Active) {
        g0Time = millis();
        g0Active = true;
    } else if (!g0Pressed && g0Active) {
        unsigned long dur = millis() - g0Time;
        if (dur > 600) {
            currentScreen = APP_SETTINGS;
        } else if (dur > 50) {
            if (currentScreen != APP_DASHBOARD) {
                currentScreen = APP_DASHBOARD;
            } else {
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
    initCardputerKeyboard();
    initTesseractGeometry();

    M5.Display.setRotation(0);
    M5.Display.setBrightness(brightnessLevels[brightnessIndex]);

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

    // 50 FPS fast poll for liquid ball and 4D projection
    if (millis() - lastFastPoll > 20) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (imuPort != -1) readIMU(imuPort);
        selectPaHubChannel(0xFF);
        renderCurrentScreen();
        lastFastPoll = millis();
    }

    // 1800ms slow poll for BME688 & battery
    if (millis() - lastEnvPoll > 1800) {
        if (envPort != -1) readENV(envPort);
        updateBattery();
        selectPaHubChannel(0xFF);
        lastEnvPoll = millis();
    }

    // Periodic port scan
    if (millis() - lastScan > 4500) {
        scanPorts();
        lastScan = millis();
    }

    delay(2);
}