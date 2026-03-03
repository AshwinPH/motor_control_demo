/**
 * Mechatronics Motor Controller — LilyGo T-Display (ESP32)
 * Using external libraries for PID control and encoder handling
 *
 * Hardware:
 *   - LilyGo T-Display (ESP32 + ST7789 135x240 display)
 *   - DRV8833 dual DC motor driver
 *   - 2x Quadrature encoders (for velocity control)
 *   - 2x ZMCT103C current sensors (for torque control)
 *   - 2x Potentiometers (setpoint input)
 *   - 1x Push button (mode select, uses T-Display onboard button GPIO0)
 *
 * Pin Map:
 *   Motor A (DRV8833):   AIN1=25, AIN2=26
 *   Motor B (DRV8833):   BIN1=27, BIN2=32
 *   Encoder A:           ChA=34, ChB=35
 *   Encoder B:           ChA=36, ChB=39
 *   Current Sensor A:    ADC=33
 *   Current Sensor B:    ADC=12  (safer than GPIO2)
 *   Pot A:               ADC=13
 *   Pot B:               ADC=15
 *   Mode Button:         GPIO0  (onboard left button)
 *   TFT:                 Managed by TFT_eSPI library
 */

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <SPI.h>
#include <PID_v1.h>
#include <Encoder.h>

// ─────────────────────────────────────────────
// Pin Definitions
// ─────────────────────────────────────────────
#define MOTOR_A_IN1   25
#define MOTOR_A_IN2   26
#define MOTOR_B_IN1   27
#define MOTOR_B_IN2   32

#define ENC_A_CH_A    37
#define ENC_A_CH_B    38
#define ENC_B_CH_A    36
#define ENC_B_CH_B    39

#define CURRENT_A_PIN 33
#define CURRENT_B_PIN 12  // Changed from GPIO2 (boot-strapping pin) to GPIO12

#define POT_A_PIN     13
#define POT_B_PIN     15

#define MODE_BTN_PIN  0   // Onboard left button (active LOW)

// ─────────────────────────────────────────────
// PWM Config
// ─────────────────────────────────────────────
#define PWM_FREQ      20000   // 20 kHz – above audible range
#define PWM_RES       8       // 8-bit: 0–255
#define PWM_CH_A1     0
#define PWM_CH_A2     1
#define PWM_CH_B1     2
#define PWM_CH_B2     3

// ─────────────────────────────────────────────
// Control Modes
// ─────────────────────────────────────────────
enum ControlMode {
    MODE_VELOCITY = 0,
    MODE_TORQUE   = 1,
    MODE_MANUAL   = 2,
    MODE_COUNT    = 3
};

const char* modeNames[] = { "VELOCITY", "TORQUE", "MANUAL" };

// ─────────────────────────────────────────────
// Encoder instances (Encoder library)
// Declared as pointers and initialized in setup()
// ─────────────────────────────────────────────
Encoder* encA = nullptr;
Encoder* encB = nullptr;

// ─────────────────────────────────────────────
// PID Variables and Instances (PID v1 library)
// ─────────────────────────────────────────────
// Velocity mode: RPM setpoint/measured → PWM output
double setpointVelA = 0, measuredVelA = 0, outputVelA = 0;
double setpointVelB = 0, measuredVelB = 0, outputVelB = 0;

// PID tuning constants (Kp, Ki, Kd) — adjust per your motors
PID pidVelA(&measuredVelA, &outputVelA, &setpointVelA, 2.0, 0.5, 0.05, DIRECT);
PID pidVelB(&measuredVelB, &outputVelB, &setpointVelB, 2.0, 0.5, 0.05, DIRECT);

// Torque mode: Current setpoint/measured → PWM output
double setpointTorA = 0, measuredTorA = 0, outputTorA = 0;
double setpointTorB = 0, measuredTorB = 0, outputTorB = 0;

PID pidTorA(&measuredTorA, &outputTorA, &setpointTorA, 50.0, 10.0, 1.0, DIRECT);
PID pidTorB(&measuredTorB, &outputTorB, &setpointTorB, 50.0, 10.0, 1.0, DIRECT);

// ─────────────────────────────────────────────
// ADC & Current Sensing
// ─────────────────────────────────────────────
#define CURRENT_SCALE  1.0f         // Calibrate per your burden resistor
#define ADC_MIDPOINT   2048         // 12-bit ADC centre (DC bias)
#define ADC_VREF       3.3f
#define ADC_MAX        4095.0f

float readCurrentA() {
    int raw = analogRead(CURRENT_A_PIN);
    float v = (raw - ADC_MIDPOINT) * (ADC_VREF / ADC_MAX);
    return v * CURRENT_SCALE; // Amps (approximate)
}

float readCurrentB() {
    int raw = analogRead(CURRENT_B_PIN);
    float v = (raw - ADC_MIDPOINT) * (ADC_VREF / ADC_MAX);
    return v * CURRENT_SCALE;
}

// ─────────────────────────────────────────────
// Motor Driver
// ─────────────────────────────────────────────
void setMotorA(int output) {
    output = constrain(output, -255, 255);
    if (output >= 0) {
        ledcWrite(PWM_CH_A1, output);
        ledcWrite(PWM_CH_A2, 0);
    } else {
        ledcWrite(PWM_CH_A1, 0);
        ledcWrite(PWM_CH_A2, -output);
    }
}

void setMotorB(int output) {
    output = constrain(output, -255, 255);
    if (output >= 0) {
        ledcWrite(PWM_CH_B1, output);
        ledcWrite(PWM_CH_B2, 0);
    } else {
        ledcWrite(PWM_CH_B1, 0);
        ledcWrite(PWM_CH_B2, -output);
    }
}

void brakeMotors() {
    ledcWrite(PWM_CH_A1, 255);
    ledcWrite(PWM_CH_A2, 255);
    ledcWrite(PWM_CH_B1, 255);
    ledcWrite(PWM_CH_B2, 255);
}

// ─────────────────────────────────────────────
// Globals
// ─────────────────────────────────────────────
TFT_eSPI tft = TFT_eSPI();

ControlMode currentMode = MODE_VELOCITY;

// Encoder counts and velocity calculation
int32_t prevEncA = 0, prevEncB = 0;
float velA_rpm = 0, velB_rpm = 0;

// Current/output values for display
int outputA = 0, outputB = 0;
float displayCurrentA = 0, displayCurrentB = 0;

// Button debounce
uint32_t lastBtnTime  = 0;
bool     lastBtnState = HIGH;

// Timing
uint32_t lastControlTime  = 0;
uint32_t lastDisplayTime  = 0;
#define CONTROL_INTERVAL_MS  10    // 100 Hz control loop
#define DISPLAY_INTERVAL_MS  250   // 4 Hz display refresh (reduced flicker)

#define ENC_PPR  1000.0f            // Pulses per revolution

// ─────────────────────────────────────────────
// Display Helpers
// ─────────────────────────────────────────────
// T-Display is 135 wide x 240 tall (portrait). We'll use landscape = 240 wide x 135 tall.
void drawDisplay() {
    tft.setTextFont(1);  // Ensure consistent font rendering

    // ── Header bar ──────────────────────────────
    tft.fillRect(0, 0, 240, 22, (currentMode == MODE_VELOCITY) ? TFT_BLUE : TFT_DARKGREEN);
    tft.setTextColor(TFT_WHITE, (currentMode == MODE_VELOCITY) ? TFT_BLUE : TFT_DARKGREEN);
    tft.setTextDatum(MC_DATUM);
    tft.setTextSize(2);
    tft.drawString(modeNames[currentMode], 120, 11);

    // ── Labels ──────────────────────────────────
    tft.setTextSize(1);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setTextDatum(ML_DATUM);

    // Motor A column (left half)
    tft.drawString("MOTOR A", 4, 32);

    const char* unit = (currentMode == MODE_VELOCITY) ? "RPM" : (currentMode == MODE_TORQUE) ? "A  " : "%  ";

    char buf[32];
    // Setpoint A
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("SET:", 4, 48);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    if (currentMode == MODE_VELOCITY) {
        snprintf(buf, sizeof(buf), "%+6.1f %s", setpointVelA, unit);
        tft.drawString(buf, 36, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", measuredVelA, unit);
    } else if (currentMode == MODE_TORQUE) {
        snprintf(buf, sizeof(buf), "%+6.1f %s", setpointTorA, unit);
        tft.drawString(buf, 36, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", measuredTorA, unit);
    } else { // MODE_MANUAL
        snprintf(buf, sizeof(buf), "%+6.1f %s", (float)outputA, unit);
        tft.drawString(buf, 36, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", displayCurrentA, unit);
    }

    // Measured A
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ACT:", 4, 62);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(buf, 36, 62);

    // Error A or RPM for manual mode
    float errA = (currentMode == MODE_VELOCITY) ? (setpointVelA - measuredVelA) : 
                 (currentMode == MODE_TORQUE) ? (setpointTorA - measuredTorA) : 
                 velA_rpm;  // Show RPM in manual mode
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ERR:", 4, 76);
    tft.setTextColor((currentMode == MODE_MANUAL) ? TFT_CYAN : ((abs(errA) > 5.0f) ? TFT_RED : TFT_GREEN), TFT_BLACK);
    if (currentMode == MODE_MANUAL) {
        snprintf(buf, sizeof(buf), "%+6.1f RPM", velA_rpm);
    } else {
        snprintf(buf, sizeof(buf), "%+6.1f %s", errA, unit);
    }
    tft.drawString(buf, 36, 76);

    // PWM bar A
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("PWM:", 4, 90);
    int barW = map(abs(outputA), 0, 255, 0, 100);
    uint16_t barCol = (outputA >= 0) ? TFT_GREEN : TFT_RED;
    tft.fillRect(36, 86, 100, 9, TFT_DARKGREY);
    tft.fillRect(36, 86, barW, 9, barCol);

    // ── Divider ─────────────────────────────────
    tft.drawFastVLine(120, 26, 109, TFT_DARKGREY);

    // Motor B column (right half)
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawString("MOTOR B", 124, 32);

    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("SET:", 124, 48);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    if (currentMode == MODE_VELOCITY) {
        snprintf(buf, sizeof(buf), "%+6.1f %s", setpointVelB, unit);
        tft.drawString(buf, 156, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", measuredVelB, unit);
    } else if (currentMode == MODE_TORQUE) {
        snprintf(buf, sizeof(buf), "%+6.1f %s", setpointTorB, unit);
        tft.drawString(buf, 156, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", measuredTorB, unit);
    } else { // MODE_MANUAL
        snprintf(buf, sizeof(buf), "%+6.1f %s", (float)outputB, unit);
        tft.drawString(buf, 156, 48);
        snprintf(buf, sizeof(buf), "%+6.1f %s", displayCurrentB, unit);
    }

    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ACT:", 124, 62);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(buf, 156, 62);

    float errB = (currentMode == MODE_VELOCITY) ? (setpointVelB - measuredVelB) : 
                 (currentMode == MODE_TORQUE) ? (setpointTorB - measuredTorB) : 
                 velB_rpm;  // Show RPM in manual mode
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ERR:", 124, 76);
    tft.setTextColor((currentMode == MODE_MANUAL) ? TFT_CYAN : ((abs(errB) > 5.0f) ? TFT_RED : TFT_GREEN), TFT_BLACK);
    if (currentMode == MODE_MANUAL) {
        snprintf(buf, sizeof(buf), "%+6.1f RPM", velB_rpm);
    } else {
        snprintf(buf, sizeof(buf), "%+6.1f %s", errB, unit);
    }
    tft.drawString(buf, 156, 76);

    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("PWM:", 124, 90);
    int barWB = map(abs(outputB), 0, 255, 0, 100);
    uint16_t barColB = (outputB >= 0) ? TFT_GREEN : TFT_RED;
    tft.fillRect(156, 86, 100, 9, TFT_DARKGREY);
    tft.fillRect(156, 86, barWB, 9, barColB);

    // ── Footer: hint ─────────────────────────────
    tft.fillRect(0, 120, 240, 15, TFT_NAVY);
    tft.setTextColor(TFT_LIGHTGREY, TFT_NAVY);
    tft.setTextDatum(MC_DATUM);
    tft.setTextSize(1);
    tft.drawString("Press B0 to switch mode", 120, 128);
}

// ─────────────────────────────────────────────
// Setup
// ─────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(100);  // Let serial stabilize

    // ── Backlight GPIO ──────────────────────────
    // LilyGo T-Display backlight on GPIO4, active HIGH
    pinMode(4, OUTPUT);
    digitalWrite(4, LOW);   // Start with backlight off
    delay(50);

    // ── TFT Initialization ───────────────────────
    tft.init();
    delay(200);  // Wait for display to stabilize
    
    // Enable backlight after init
    digitalWrite(4, HIGH);
    delay(100);
    
    tft.setRotation(1);   // landscape (240 wide x 135 tall)
    tft.fillScreen(TFT_BLACK);
    delay(50);
    
    tft.setTextFont(1);
    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Motor Ctrl", 120, 50);
    tft.setTextSize(1);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawString("Initialising...", 120, 85);
    delay(100);

    // ── ADC resolution ───────────────────────────
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db); // 0–3.3 V range

    // ── PWM channels ────────────────────────────
    ledcSetup(PWM_CH_A1, PWM_FREQ, PWM_RES);
    ledcSetup(PWM_CH_A2, PWM_FREQ, PWM_RES);
    ledcSetup(PWM_CH_B1, PWM_FREQ, PWM_RES);
    ledcSetup(PWM_CH_B2, PWM_FREQ, PWM_RES);
    ledcAttachPin(MOTOR_A_IN1, PWM_CH_A1);
    ledcAttachPin(MOTOR_A_IN2, PWM_CH_A2);
    ledcAttachPin(MOTOR_B_IN1, PWM_CH_B1);
    ledcAttachPin(MOTOR_B_IN2, PWM_CH_B2);

    // ── Button ───────────────────────────────────
    pinMode(MODE_BTN_PIN, INPUT_PULLUP);

    // ── Encoder initialization (after GPIO setup) ──
    // Initialize encoder library instances with error handling
    delay(50);  // Wait for GPIO ISR service to stabilize
    encA = new Encoder(ENC_A_CH_A, ENC_A_CH_B);
    encB = new Encoder(ENC_B_CH_A, ENC_B_CH_B);
    delay(50);

    // ── Configure PID controllers ───────────────
    // Set PID output limits to motor PWM range
    pidVelA.SetOutputLimits(-255, 255);
    pidVelB.SetOutputLimits(-255, 255);
    pidTorA.SetOutputLimits(-255, 255);
    pidTorB.SetOutputLimits(-255, 255);

    // Enable PID controllers
    pidVelA.SetMode(AUTOMATIC);
    pidVelB.SetMode(AUTOMATIC);
    pidTorA.SetMode(AUTOMATIC);
    pidTorB.SetMode(AUTOMATIC);

    // ── Initial brake ────────────────────────────
    brakeMotors();

    // ── Clear display once at startup ───────────
    tft.fillScreen(TFT_BLACK);
    delay(100);
    
    drawDisplay();

    Serial.println("[SETUP] Motor controller initialized");
    Serial.printf("[MODE] Starting in %s mode\n", modeNames[currentMode]);
}

// ─────────────────────────────────────────────
// Loop
// ─────────────────────────────────────────────
void loop() {
    uint32_t now = millis();

    // ── Mode button (debounced, active LOW) ──────
    bool btnState = digitalRead(MODE_BTN_PIN);
    if (btnState == LOW && lastBtnState == HIGH && (now - lastBtnTime) > 300) {
        lastBtnTime = now;
        currentMode = (ControlMode)((currentMode + 1) % MODE_COUNT);

        // Disable PIDs and reset encoders on mode switch
        pidVelA.SetMode(MANUAL);
        pidVelB.SetMode(MANUAL);
        pidTorA.SetMode(MANUAL);
        pidTorB.SetMode(MANUAL);
        outputVelA = outputVelB = 0;
        outputTorA = outputTorB = 0;

        if (encA) encA->write(0);
        if (encB) encB->write(0);
        prevEncA = prevEncB = 0;
        velA_rpm = velB_rpm = 0;

        brakeMotors();
        Serial.printf("[MODE] Switched to %s\n", modeNames[currentMode]);
    }
    lastBtnState = btnState;

    // ── Control loop (100 Hz) ────────────────────
    if ((now - lastControlTime) >= CONTROL_INTERVAL_MS) {
        float dt = (now - lastControlTime) * 0.001f; // seconds
        lastControlTime = now;

        // Read potentiometers → setpoints
        int rawPotA = analogRead(POT_A_PIN);
        int rawPotB = analogRead(POT_B_PIN);

        if (currentMode == MODE_VELOCITY) {
            // Velocity control mode
            pidVelA.SetMode(AUTOMATIC);
            pidVelB.SetMode(AUTOMATIC);
            pidTorA.SetMode(MANUAL);
            pidTorB.SetMode(MANUAL);

            // Map pot 0–4095 → -500 to +500 RPM
            setpointVelA = map(rawPotA, 0, 4095, -7000, 7000);
            setpointVelB = map(rawPotB, 0, 4095, -7000, 7000);

            // Read encoder counts and compute velocity
            int32_t cntA = (encA) ? encA->read() : 0;
            int32_t cntB = (encB) ? encB->read() : 0;

            int32_t deltaA = cntA - prevEncA;
            int32_t deltaB = cntB - prevEncB;
            prevEncA = cntA;
            prevEncB = cntB;

            // RPM = (pulses / PPR) / dt * 60
            if (dt > 0) {
                velA_rpm = (deltaA / ENC_PPR) / dt * 60.0f;
                velB_rpm = (deltaB / ENC_PPR) / dt * 60.0f;
            }

            measuredVelA = velA_rpm;
            measuredVelB = velB_rpm;

            // Compute PID outputs
            pidVelA.Compute();
            pidVelB.Compute();

            outputA = (int)outputVelA;
            outputB = (int)outputVelB;

        } else if (currentMode == MODE_TORQUE) {
            // Torque control mode (current feedback)
            pidVelA.SetMode(MANUAL);
            pidVelB.SetMode(MANUAL);
            pidTorA.SetMode(AUTOMATIC);
            pidTorB.SetMode(AUTOMATIC);

            // Map pot → -2.0 to +2.0 A torque setpoint
            setpointTorA = (rawPotA / 4095.0f) * 4.0f - 2.0f;
            setpointTorB = (rawPotB / 4095.0f) * 4.0f - 2.0f;

            measuredTorA = readCurrentA();
            measuredTorB = readCurrentB();

            // Compute PID outputs
            pidTorA.Compute();
            pidTorB.Compute();

            outputA = (int)outputTorA;
            outputB = (int)outputTorB;

        } else { // MODE_MANUAL
            // Manual open-loop PWM control
            pidVelA.SetMode(MANUAL);
            pidVelB.SetMode(MANUAL);
            pidTorA.SetMode(MANUAL);
            pidTorB.SetMode(MANUAL);

            // Map pot 0–4095 → -255 to +255 PWM duty cycle
            outputA = map(rawPotA, 0, 4095, -255, 255);
            outputB = map(rawPotB, 0, 4095, -255, 255);

            // Read encoder counts and compute velocity
            int32_t cntA = (encA) ? encA->read() : 0;
            int32_t cntB = (encB) ? encB->read() : 0;

            int32_t deltaA = cntA - prevEncA;
            int32_t deltaB = cntB - prevEncB;
            prevEncA = cntA;
            prevEncB = cntB;

            // RPM = (pulses / PPR) / dt * 60
            if (dt > 0) {
                velA_rpm = (deltaA / ENC_PPR) / dt * 60.0f;
                velB_rpm = (deltaB / ENC_PPR) / dt * 60.0f;
            }

            // Read currents for display
            displayCurrentA = readCurrentA();
            displayCurrentB = readCurrentB();
        }

        setMotorA(outputA);
        setMotorB(outputB);
    }

    // ── Display update (10 Hz) ───────────────────
    if ((now - lastDisplayTime) >= DISPLAY_INTERVAL_MS) {
        lastDisplayTime = now;
        drawDisplay();
    }
}