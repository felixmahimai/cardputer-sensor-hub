#include <M5Unified.h>
#include <Wire.h>

#define PAHUB_ADDR 0x70
#define GROVE_SDA  2
#define GROVE_SCL  1
#define SCROLL_ADDR  0x40
#define BME688_ADDR  0x77

#define BME68X_REG_CHIP_ID     0xD0
#define BME68X_REG_CTRL_HUM    0x72
#define BME68X_REG_CTRL_MEAS   0x74
#define BME68X_REG_DATA        0x1D

// Calibration parameters for Bosch BME688
struct BME688_Calib {
    uint16_t par_t1; int16_t par_t2; int8_t par_t3;
    uint16_t par_p1; int16_t par_p2; int8_t par_p3; int16_t par_p4;
    int16_t par_p5; int8_t par_p7; int8_t par_p6; int16_t par_p8;
    int16_t par_p9; uint8_t par_p10;
    uint16_t par_h1; uint16_t par_h2; int8_t par_h3;
    int8_t par_h4; int8_t par_h5; uint8_t par_h6; int8_t par_h7;
    int32_t t_fine;
} bmeCal;

bool bmeInitialized = false;

struct SensorData {
    float temperature = 0.0f;
    float humidity = 0.0f;
    float pressure = 0.0f;
    int16_t scrollCounter = 0;
    bool scrollPressed = false;
} liveData;

// Switch active PaHUB sub-channel (0-5), or 0xFF to disconnect all
void selectPaHubChannel(uint8_t channel) {
    Wire.beginTransmission(PAHUB_ADDR);
    Wire.write(channel < 6 ? (1 << channel) : 0x00);
    Wire.endTransmission();
}

// Probe whether an I2C device is attached on the active bus
bool probeAddress(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

// Read rotary encoder and button state from Scroll Unit
void readScrollUnit(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);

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
    Wire.beginTransmission(SCROLL_ADDR);
    Wire.write(0x20);
    if (Wire.endTransmission() == 0) {
        Wire.requestFrom((uint8_t)SCROLL_ADDR, (uint8_t)1);
        if (Wire.available() >= 1) {
            liveData.scrollPressed = (Wire.read() == 0x01);
        }
    }
}

// Fetch trimming coefficients for Bosch BME688 integer compensation
void readBME688Calibration() {
    uint8_t coeff1[24], coeff2[14];

    Wire.beginTransmission(BME688_ADDR);
    Wire.write(0x8A);
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)BME688_ADDR, (uint8_t)24);
    for (int i = 0; i < 24 && Wire.available(); i++) coeff1[i] = Wire.read();

    Wire.beginTransmission(BME688_ADDR);
    Wire.write(0xE1);
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)BME688_ADDR, (uint8_t)14);
    for (int i = 0; i < 14 && Wire.available(); i++) coeff2[i] = Wire.read();

    bmeCal.par_t1 = (uint16_t)((coeff2[9] << 8) | coeff2[8]);
    bmeCal.par_t2 = (int16_t)((coeff1[1] << 8) | coeff1[0]);
    bmeCal.par_t3 = (int8_t)coeff1[2];

    bmeCal.par_p1 = (uint16_t)((coeff1[6] << 8) | coeff1[5]);
    bmeCal.par_p2 = (int16_t)((coeff1[8] << 8) | coeff1[7]);
    bmeCal.par_p3 = (int8_t)coeff1[9];
    bmeCal.par_p4 = (int16_t)((coeff1[12] << 8) | coeff1[11]);
    bmeCal.par_p5 = (int16_t)((coeff1[14] << 8) | coeff1[13]);
    bmeCal.par_p6 = (int8_t)coeff1[16];
    bmeCal.par_p7 = (int8_t)coeff1[15];
    bmeCal.par_p8 = (int16_t)((coeff1[20] << 8) | coeff1[19]);
    bmeCal.par_p9 = (int16_t)((coeff1[22] << 8) | coeff1[21]);
    bmeCal.par_p10 = (uint8_t)coeff1[23];

    bmeCal.par_h1 = (uint16_t)((coeff2[2] << 4) | (coeff2[1] & 0x0F));
    bmeCal.par_h2 = (uint16_t)((coeff2[0] << 4) | (coeff2[1] >> 4));
    bmeCal.par_h3 = (int8_t)coeff2[3];
    bmeCal.par_h4 = (int8_t)coeff2[4];
    bmeCal.par_h5 = (int8_t)coeff2[5];
    bmeCal.par_h6 = (uint8_t)coeff2[6];
    bmeCal.par_h7 = (int8_t)coeff2[7];

    bmeInitialized = true;
}

// Trigger single measurement and calculate temperature, humidity, pressure
void triggerAndReadBME688(uint8_t channel) {
    selectPaHubChannel(channel);
    delayMicroseconds(25);
    if (!bmeInitialized) readBME688Calibration();

    // Humidity oversampling x1 (ctrl_hum: 0x72)
    Wire.beginTransmission(BME688_ADDR);
    Wire.write(BME68X_REG_CTRL_HUM);
    Wire.write(0x01);
    Wire.endTransmission();

    // Forced mode: Temp x2, Press x16, Mode 01 (ctrl_meas: 0x74)
    Wire.beginTransmission(BME688_ADDR);
    Wire.write(BME68X_REG_CTRL_MEAS);
    Wire.write((0x02 << 5) | (0x05 << 2) | 0x01);
    Wire.endTransmission();

    delay(30); // Conversion delay

    // Burst read raw sensor data (0x1D - 0x24)
    Wire.beginTransmission(BME688_ADDR);
    Wire.write(BME68X_REG_DATA);
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)BME688_ADDR, (uint8_t)8);

    if (Wire.available() >= 8) {
        uint32_t press_msb = Wire.read(), press_lsb = Wire.read(), press_xlsb = Wire.read();
        uint32_t raw_pressure = (press_msb << 12) | (press_lsb << 4) | (press_xlsb >> 4);

        uint32_t temp_msb = Wire.read(), temp_lsb = Wire.read(), temp_xlsb = Wire.read();
        uint32_t raw_temp = (temp_msb << 12) | (temp_lsb << 4) | (temp_xlsb >> 4);

        uint32_t hum_msb = Wire.read(), hum_lsb = Wire.read();
        uint32_t raw_humidity = (hum_msb << 8) | hum_lsb;

        // Temperature compensation
        int64_t v1 = ((int64_t)raw_temp >> 3) - ((int64_t)bmeCal.par_t1 << 1);
        int64_t v2 = (v1 * (int64_t)bmeCal.par_t2) >> 11;
        int64_t v3 = ((((v1 >> 1) * (v1 >> 1)) >> 12) * ((int64_t)bmeCal.par_t3 << 4)) >> 14;
        bmeCal.t_fine = (int32_t)(v2 + v3);
        liveData.temperature = ((bmeCal.t_fine * 5 + 128) >> 8) / 100.0f;

        // Pressure compensation
        int64_t pv1 = ((int64_t)bmeCal.t_fine >> 1) - 64000;
        int64_t pv2 = ((((pv1 >> 2) * (pv1 >> 2)) >> 11) * (int64_t)bmeCal.par_p6) >> 2;
        pv2 += ((pv1 * (int64_t)bmeCal.par_p5) << 1);
        pv2 = (pv2 >> 2) + ((int64_t)bmeCal.par_p4 << 16);
        pv1 = (((((pv1 >> 2) * (pv1 >> 2)) >> 13) * ((int64_t)bmeCal.par_p3 << 5)) >> 3) + (((int64_t)bmeCal.par_p2 * pv1) >> 1);
        pv1 >>= 18;
        pv1 = ((((32768 + pv1)) * (int64_t)bmeCal.par_p1) >> 15);
        if (pv1 != 0) {
            uint32_t p = (uint32_t)((1048576 - raw_pressure) - (pv2 >> 12)) * 3125;
            p = (p >= (1UL << 30)) ? ((p / (uint32_t)pv1) << 1) : ((p << 1) / (uint32_t)pv1);
            int64_t pv3 = ((int64_t)bmeCal.par_p9 * (int64_t)(((p >> 3) * (p >> 3)) >> 13)) >> 12;
            int64_t pv4 = ((int64_t)(p >> 2) * (int64_t)bmeCal.par_p8) >> 13;
            liveData.pressure = (p + ((pv3 + pv4 + ((int64_t)bmeCal.par_p7 << 7)) >> 4)) / 100.0f;
        }

        // Humidity compensation
        int32_t ht = (((int32_t)raw_temp * 5 + 128) >> 8);
        int32_t hv1 = (int32_t)(raw_humidity - ((int32_t)((int32_t)bmeCal.par_h1 << 4))) - 
                      (((ht * (int32_t)bmeCal.par_h3) / 100) >> 1);
        int32_t hv2 = ((int32_t)bmeCal.par_h2 * 
                      (((ht * (int32_t)bmeCal.par_h4) / 100) + 
                       (((ht * ((ht * (int32_t)bmeCal.par_h5) / 100)) >> 6) / 100) + (1 << 14))) >> 10;
        int32_t hv3 = hv1 * hv2;
        int32_t hv4 = ((((int32_t)bmeCal.par_h6) << 7) + ((ht * (int32_t)bmeCal.par_h7) / 100)) >> 4;
        int32_t hv5 = ((hv3 >> 14) * (hv3 >> 14)) >> 10;
        int32_t hv6 = (hv4 * hv5) >> 1;
        liveData.humidity = (((hv3 + hv6) >> 10) * 1000) / 1024000.0f;
        if (liveData.humidity > 100.0f) liveData.humidity = 100.0f;
        if (liveData.humidity < 0.0f) liveData.humidity = 0.0f;
    }
}

int8_t scrollPort = -1;
int8_t envPort = -1;

// Sweep all 6 channels of the PaHUB for attached units
void scanPorts() {
    scrollPort = -1;
    envPort = -1;
    for (uint8_t ch = 0; ch < 6; ch++) {
        selectPaHubChannel(ch);
        delayMicroseconds(30);
        if (probeAddress(SCROLL_ADDR)) scrollPort = ch;
        if (probeAddress(BME688_ADDR)) envPort = ch;
    }
    selectPaHubChannel(0xFF);
}

// Draw dashboard on Cardputer LCD
void renderStaticUI() {
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    M5.Display.drawString("Cardputer Sensor Hub", 5, 5);
    M5.Display.drawFastHLine(0, 18, 240, TFT_DARKGREY);
    M5.Display.drawFastHLine(0, 115, 240, TFT_DARKGREY);
}

void renderUI() {
    M5.Display.setTextSize(1);

    // Scroll Unit Status
    M5.Display.setCursor(5, 25);
    M5.Display.setTextColor(TFT_ORANGE, TFT_BLACK);
    if (scrollPort != -1) {
        M5.Display.printf("Scroll [CH%d]: %-5d | Btn: %-7s", 
            scrollPort, liveData.scrollCounter, liveData.scrollPressed ? "PRESSED" : "IDLE   ");
    } else {
        M5.Display.drawString("Scroll Unit: [Disconnected]       ", 5, 25);
    }

    // ENV Pro Status
    M5.Display.setCursor(5, 45);
    if (envPort != -1) {
        M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
        M5.Display.printf("ENV Pro [CH%d]: Active       ", envPort);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        M5.Display.setCursor(15, 62);
        M5.Display.printf("Temp:     %.2f C    ", liveData.temperature);
        M5.Display.setCursor(15, 78);
        M5.Display.printf("Humidity: %.1f %%    ", liveData.humidity);
        M5.Display.setCursor(15, 94);
        M5.Display.printf("Pressure: %.1f hPa  ", liveData.pressure);
    } else {
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.drawString("ENV Pro: [Disconnected]       ", 5, 45);
        M5.Display.drawString("                            ", 15, 62);
        M5.Display.drawString("                            ", 15, 78);
        M5.Display.drawString("                            ", 15, 94);
    }

    // Battery / Status Footer
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setCursor(5, 122);
    M5.Display.printf("Bat: %3d%% | Hot-plug active     ", (int)M5.Power.getBatteryLevel());
}

void renderStaticUI() {
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    M5.Display.drawString("Cardputer Sensor Hub", 5, 5);
    M5.Display.drawFastHLine(0, 18, 240, TFT_DARKGREY);
    M5.Display.drawFastHLine(0, 115, 240, TFT_DARKGREY);
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_spk = false;
    M5.begin(cfg);

    // Cardputer ADV 240x135 Landscape (Keyboard at bottom)
    M5.Display.setRotation(1);       // Use 1 for standard landscape; if upside down, use 3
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

    if (millis() - lastScan > 3000) {
        scanPorts();
        lastScan = millis();
    }

    if (millis() - lastPoll > 200) {
        if (scrollPort != -1) readScrollUnit(scrollPort);
        if (envPort != -1) triggerAndReadBME688(envPort);
        selectPaHubChannel(0xFF);
        renderUI();
        lastPoll = millis();
    }

    delay(10);
}