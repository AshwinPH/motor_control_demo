/**
 * Mechatronics Motor Controller — LilyGo T-Display (ESP32)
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
 *   Encoder A:           A=34, B=35
 *   Encoder B:           A=36, B=39
 *   Current Sensor A:    ADC=33
 *   Current Sensor B:    ADC=2   (use with caution – boot strapping pin)
 *   Pot A:               ADC=13
 *   Pot B:               ADC=15
 *   Mode Button:         GPIO0  (onboard left button)
 *   TFT:                 Managed by TFT_eSPI library (configured via User_Setup.h)
 */

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <SPI.h>

// ─────────────────────────────────────────────
// Pin Definitions
// ─────────────────────────────────────────────
#define MOTOR_A_IN1   25
#define MOTOR_A_IN2   26
#define MOTOR_B_IN1   27
#define MOTOR_B_IN2   32

#define ENC_A_CH_A    34
#define ENC_A_CH_B    35
#define ENC_B_CH_A    36
#define ENC_B_CH_B    39

#define CURRENT_A_PIN 33
#define CURRENT_B_PIN 2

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
    MODE_COUNT    = 2
};

const char* modeNames[] = { "VELOCITY", "TORQUE" };

// ─────────────────────────────────────────────
// PID Controller
// ─────────────────────────────────────────────
struct PID {
    float kp, ki, kd;
    float integral    = 0.0f;
    float prevError   = 0.0f;
    float outputMin   = -255.0f;
    float outputMax   =  255.0f;

    float update(float setpoint, float measured, float dt) {
        float error = setpoint - measured;
        integral   += error * dt;
        integral    = constrain(integral, outputMin / ki, outputMax / ki);
        float deriv = (dt > 0) ? (error - prevError) / dt : 0.0f;
        prevError   = error;
        float out   = kp * error + ki * integral + kd * deriv;
        return constrain(out, outputMin, outputMax);
    }

    void reset() { integral = 0; prevError = 0; }
};

// ─────────────────────────────────────────────
// Encoder State (ISR-safe, volatile)
// ─────────────────────────────────────────────
volatile int32_t encCountA = 0;
volatile int32_t encCountB = 0;

// Encoder A ISR
void IRAM_ATTR encA_ISR() {
    bool a = digitalRead(ENC_A_CH_A);
    bool b = digitalRead(ENC_A_CH_B);
    encCountA += (a == b) ? 1 : -1;
}

// Encoder B ISR
void IRAM_ATTR encB_ISR() {
    bool a = digitalRead(ENC_B_CH_A);
    bool b = digitalRead(ENC_B_CH_B);
    encCountB += (a == b) ? 1 : -1;
}

// ─────────────────────────────────────────────
// Motor Driver
// ─────────────────────────────────────────────
// output in range [-255, 255]. Positive = forward, negative = reverse.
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
// Current / Torque Sensing
// ─────────────────────────────────────────────
// ZMCT103C: ADC reads a burden resistor voltage. 
// Adjust CURRENT_SCALE to match your burden resistor and turns ratio.
#define CURRENT_SCALE  0.0f + 1.0f  // placeholder — calibrate per your circuit
#define ADC_MIDPOINT   2048          // 12-bit ADC centre (DC bias on sensor)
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
// Globals
// ─────────────────────────────────────────────
TFT_eSPI tft = TFT_eSPI();

ControlMode currentMode = MODE_VELOCITY;

// Velocity PIDs (tune kp/ki/kd for your motors)
PID pidVelA = {2.0f, 0.5f, 0.05f};
PID pidVelB = {2.0f, 0.5f, 0.05f};

// Torque PIDs
PID pidTorA = {50.0f, 10.0f, 1.0f};
PID pidTorB = {50.0f, 10.0f, 1.0f};

// Encoder snapshot for velocity calculation
int32_t prevEncA = 0, prevEncB = 0;
float   velA_rpm = 0, velB_rpm = 0;

// Setpoints (mapped from pots)
float setpointA = 0.0f;
float setpointB = 0.0f;

// Measured values
float measuredA = 0.0f;
float measuredB = 0.0f;

// Motor outputs
int outputA = 0, outputB = 0;

// Button debounce
uint32_t lastBtnTime  = 0;
bool     lastBtnState = HIGH;

// Control loop timing
uint32_t lastControlTime  = 0;
uint32_t lastDisplayTime  = 0;
#define CONTROL_INTERVAL_MS  10    // 100 Hz control loop
#define DISPLAY_INTERVAL_MS  100   // 10 Hz display refresh

// Encoder pulses per revolution (change for your encoder)
#define ENC_PPR  1000.0f

// ─────────────────────────────────────────────
// Display Helpers
// ─────────────────────────────────────────────
// T-Display is 135 wide x 240 tall (portrait). We'll use landscape = 240 wide x 135 tall.
void drawDisplay() {
    tft.fillScreen(TFT_BLACK);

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
    tft.setTextColor(TFT_WHITE, TFT_BLACK);

    const char* unit = (currentMode == MODE_VELOCITY) ? "RPM" : "A  ";

    char buf[32];
    // Setpoint A
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("SET:", 4, 48);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%+6.1f %s", setpointA, unit);
    tft.drawString(buf, 36, 48);

    // Measured A
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ACT:", 4, 62);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%+6.1f %s", measuredA, unit);
    tft.drawString(buf, 36, 62);

    // Error A
    float errA = setpointA - measuredA;
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ERR:", 4, 76);
    tft.setTextColor((abs(errA) > 5.0f) ? TFT_RED : TFT_GREEN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%+6.1f %s", errA, unit);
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
    snprintf(buf, sizeof(buf), "%+6.1f %s", setpointB, unit);
    tft.drawString(buf, 156, 48);

    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ACT:", 124, 62);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%+6.1f %s", measuredB, unit);
    tft.drawString(buf, 156, 62);

    float errB = setpointB - measuredB;
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("ERR:", 124, 76);
    tft.setTextColor((abs(errB) > 5.0f) ? TFT_RED : TFT_GREEN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%+6.1f %s", errB, unit);
    tft.drawString(buf, 156, 76);

    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("PWM:", 124, 90);
    int barWB = map(abs(outputB), 0, 255, 0, 100);
    uint16_t barColB = (outputB >= 0) ? TFT_GREEN : TFT_RED;
    tft.fillRect(156, 86, 100, 9, TFT_DARKGREY);
    tft.fillRect(156, 86, barWB, 9, barColB);

    // ── Footer: hint ─────────────────────────────
    tft.fillRect(0, 125, 240, 10, TFT_NAVY);
    tft.setTextColor(TFT_LIGHTGREY, TFT_NAVY);
    tft.setTextDatum(MC_DATUM);
    tft.setTextSize(1);
    tft.drawString("BTN0: switch mode  |  POTs: setpoint", 120, 130);
}

// ─────────────────────────────────────────────
// Setup
// ─────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    // ── TFT ─────────────────────────────────────
    tft.init();
    tft.setRotation(1);   // landscape
    tft.fillScreen(TFT_BLACK);
    tft.setTextFont(1);
    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Motor Ctrl", 120, 50);
    tft.setTextSize(1);
    tft.drawString("Initialising...", 120, 80);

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

    // ── Encoders ─────────────────────────────────
    pinMode(ENC_A_CH_A, INPUT_PULLUP);
    pinMode(ENC_A_CH_B, INPUT_PULLUP);
    pinMode(ENC_B_CH_A, INPUT_PULLUP);
    pinMode(ENC_B_CH_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_A_CH_A), encA_ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_B_CH_A), encB_ISR, CHANGE);

    // ── Button ───────────────────────────────────
    pinMode(MODE_BTN_PIN, INPUT_PULLUP);

    // ── Initial brake ────────────────────────────
    brakeMotors();

    delay(800);
    drawDisplay();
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
        // Reset PIDs and encoder counts on mode switch
        pidVelA.reset(); pidVelB.reset();
        pidTorA.reset(); pidTorB.reset();
        noInterrupts();
        encCountA = 0; encCountB = 0;
        interrupts();
        prevEncA = 0; prevEncB = 0;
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
            // Map pot 0–4095 → -500 to +500 RPM
            setpointA = map(rawPotA, 0, 4095, -500, 500);
            setpointB = map(rawPotB, 0, 4095, -500, 500);

            // Compute velocity from encoder
            noInterrupts();
            int32_t cntA = encCountA;
            int32_t cntB = encCountB;
            interrupts();

            int32_t deltaA = cntA - prevEncA;
            int32_t deltaB = cntB - prevEncB;
            prevEncA = cntA;
            prevEncB = cntB;

            // RPM = (pulses / PPR) / dt * 60
            velA_rpm = (deltaA / ENC_PPR) / dt * 60.0f;
            velB_rpm = (deltaB / ENC_PPR) / dt * 60.0f;

            measuredA = velA_rpm;
            measuredB = velB_rpm;

            outputA = (int)pidVelA.update(setpointA, measuredA, dt);
            outputB = (int)pidVelB.update(setpointB, measuredB, dt);

        } else { // MODE_TORQUE
            // Map pot → -2.0 to +2.0 A torque setpoint
            setpointA = (rawPotA / 4095.0f) * 4.0f - 2.0f;
            setpointB = (rawPotB / 4095.0f) * 4.0f - 2.0f;

            measuredA = readCurrentA();
            measuredB = readCurrentB();

            outputA = (int)pidTorA.update(setpointA, measuredA, dt);
            outputB = (int)pidTorB.update(setpointB, measuredB, dt);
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