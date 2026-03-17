#ifndef LCD_H
#define LCD_H

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

// OLED CONFIGURATION
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define OLED_ADDR      0x3C  

// BMP280 CONFIGURATION
static uint8_t actual_bmp_addr = 0x76;

// Calibration variables
static uint16_t dig_T1; static int16_t  dig_T2; static int16_t  dig_T3;
static uint16_t dig_P1; static int16_t  dig_P2; static int16_t  dig_P3;
static int16_t  dig_P4; static int16_t  dig_P5; static int16_t  dig_P6;
static int16_t  dig_P7; static int16_t  dig_P8; static int16_t  dig_P9;
static int32_t  t_fine;

extern volatile float shared_roll;
extern volatile float shared_pitch;
extern volatile float shared_yaw;

float actual_pressure = 0;
float ground_pressure = 1013.25; 

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, -1);

// forward declaration
void readBMP280(float &temp, float &altitude, float &pressure);

void initDisplay() {
    Wire1.setSDA(6);
    Wire1.setSCL(7);
    Wire1.begin();
    if (!display.begin(OLED_ADDR, true)) {
        Serial.println("SH1106 OLED not found!");
        while (true);
    }
    display.clearDisplay();
    display.display();
    Serial.println("SH1106 OLED initialized.");
}

void initBMP280() {
    uint8_t addrs[] = {0x76, 0x77};
    bool found = false;
    Serial.println("--- BMP280 DISCOVERY ---");
    for (uint8_t a : addrs) {
        Wire.beginTransmission(a);
        Wire.write(0xD0);
        if (Wire.endTransmission() == 0) {
            Wire.requestFrom(a, (uint8_t)1);
            uint8_t id = Wire.read();
            if (id == 0x58 || id == 0x60) {
                actual_bmp_addr = a;
                found = true;
                Serial.print("BMP280 matched at 0x"); Serial.println(a, HEX);
                break;
            }
        }
    }
    if (!found) return;

    Wire.beginTransmission(actual_bmp_addr);
    Wire.write(0xF4); Wire.write(0x27); Wire.endTransmission();
    Wire.beginTransmission(actual_bmp_addr);
    Wire.write(0xF5); Wire.write(0x10); Wire.endTransmission();

    for (int i = 0; i < 24; i++) {
        Wire.beginTransmission(actual_bmp_addr);
        Wire.write(0x88 + i);
        Wire.endTransmission();
        Wire.requestFrom(actual_bmp_addr, (uint8_t)1);
        uint8_t byteVal = Wire.read();
        if (i == 0)  dig_T1 = byteVal;
        if (i == 1)  dig_T1 |= (byteVal << 8);
        if (i == 2)  dig_T2 = byteVal;
        if (i == 3)  dig_T2 |= (byteVal << 8);
        if (i == 4)  dig_T3 = byteVal;
        if (i == 5)  dig_T3 |= (byteVal << 8);
        if (i == 6)  dig_P1 = byteVal;
        if (i == 7)  dig_P1 |= (byteVal << 8);
        if (i == 8)  dig_P2 = byteVal;
        if (i == 9)  dig_P2 |= (byteVal << 8);
        if (i == 10) dig_P3 = byteVal;
        if (i == 11) dig_P3 |= (byteVal << 8);
        if (i == 12) dig_P4 = byteVal;
        if (i == 13) dig_P4 |= (byteVal << 8);
        if (i == 14) dig_P5 = byteVal;
        if (i == 15) dig_P5 |= (byteVal << 8);
        if (i == 16) dig_P6 = byteVal;
        if (i == 17) dig_P6 |= (byteVal << 8);
        if (i == 18) dig_P7 = byteVal;
        if (i == 19) dig_P7 |= (byteVal << 8);
        if (i == 20) dig_P8 = byteVal;
        if (i == 21) dig_P8 |= (byteVal << 8);
        if (i == 22) dig_P9 = byteVal;
        if (i == 23) dig_P9 |= (byteVal << 8);
    }
    
    Serial.println("Calibrating Ground Pressure...");
    float sum_p = 0; int samples = 15;
    for(int i=0; i<samples; i++) {
        float t, a, p;
        readBMP280(t, a, p);
        if (p > 500) sum_p += p; 
        else i--; 
        delay(50);
    }
    ground_pressure = sum_p / (float)samples;
    Serial.print("Ground Pressure Set: "); Serial.println(ground_pressure);
}

void readBMP280(float &temp, float &altitude, float &pressure) {
    if (actual_bmp_addr == 0) return;
    Wire.beginTransmission(actual_bmp_addr);
    Wire.write(0xF7);
    if (Wire.endTransmission() != 0) return;
    Wire.requestFrom(actual_bmp_addr, (uint8_t)6);
    if (Wire.available() < 6) return;
    uint32_t val1 = Wire.read(), val2 = Wire.read(), val3 = Wire.read();
    uint32_t val4 = Wire.read(), val5 = Wire.read(), val6 = Wire.read();
    int32_t adc_P = (val1 << 12) | (val2 << 4) | (val3 >> 4);
    int32_t adc_T = (val4 << 12) | (val5 << 4) | (val6 >> 4);
    if (adc_P == 0 || adc_P == 0xFFFFF) return;

    int32_t v1 = (((adc_T >> 3) - ((int32_t)dig_T1 << 1)) * ((int32_t)dig_T2)) >> 11;
    int32_t v2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = v1 + v2;
    temp = ((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t p;
    int64_t var1 = ((int64_t)t_fine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)dig_P6;
    var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
    var2 = var2 + (((int64_t)dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8) + ((var1 * (int64_t)dig_P2) << 12);
    if (var1 != 0) {
        var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dig_P1) >> 33;
        p = 1048576 - adc_P;
        p = (((p << 31) - var2) * 3125) / var1;
        var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        var2 = (((int64_t)dig_P8) * p) >> 19;
        p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7) << 4);
        pressure = (float)p / 256.0f / 100.0f; 
        actual_pressure = pressure;
    }
    altitude = 44330.0f * (1.0f - pow(pressure / ground_pressure, 0.1903f));
}

void updateDisplay(float altitude, float pressure) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(0, 0);
    display.print("R:"); display.print(shared_roll, 1);
    display.print(" P:"); display.print(shared_pitch, 1);
    display.print(" Y:"); display.print(shared_yaw, 1);
    display.setCursor(0, 16);
    display.print("Alt: "); display.print(altitude, 2); display.print("m");
    display.setCursor(0, 32);
    display.print("Pres: "); display.print(pressure, 1); display.print(" hPa");
    display.setCursor(0, 48);
    display.print("BAT: -- ");
    display.display();
}
#endif
