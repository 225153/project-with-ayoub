#ifndef LCD_H
#define LCD_H

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

// ============================================================
// OLED CONFIGURATION
// 128x64 SSD1306 on I2C1
// SDA = GP6 (Pin 9), SCL = GP7 (Pin 10)
// ============================================================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64
#define OLED_ADDR      0x3C  // Try 0x3C or 0x3D

// Create SH1106 display object for 1.3" displays
Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, -1);

// ============================================================
// FUNCTION: initDisplay
// Call this from setup1() on Core 1.
// Initializes I2C1 bus and the OLED screen.
// ============================================================
void initDisplay() {
    // Initialize I2C1 on GP6/GP7
    Wire1.setSDA(6);
    Wire1.setSCL(7);
    Wire1.begin();

    // SH1106G requires different initialization
    if (!display.begin(OLED_ADDR, true)) {
        // If display not found, print to Serial and halt Core 1
        // Core 0 will keep running normally
        Serial.println("SH1106 OLED not found! Check wiring and address.");
        while (true);
    }

    // Clear any garbage on screen
    display.clearDisplay();
    display.display();

    Serial.println("SH1106 OLED initialized on Core 1.");
}

// ============================================================
// FUNCTION: displayHelloWorld
// Simple test function — prints Hello World on the screen.
// Call this from loop1() to verify the display works.
// ============================================================
void displayHelloWorld() {
    display.clearDisplay();

    // Line 1: large text
    display.setTextSize(2);           // Size 2 = bigger text
    display.setTextColor(SH110X_WHITE);
    display.setCursor(30, 15);        // Centered for 128x64
    display.println("Hello");

    // Line 2: normal text
    display.setTextSize(1);           // Size 1 = normal text
    display.setCursor(45, 40);        // Lower down for 128x64
    display.println("World!");

    display.display();                // Push to screen
}

#endif