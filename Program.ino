#include <Arduino.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <stdio.h>

// =====================================================
// 1. Bluetooth and LCD
// =====================================================

SoftwareSerial bluetooth(2, A0);
hd44780_I2Cexp lcd;

bool lcdReady = false;
char activeCommand = '\0';

// =====================================================
// 2. Pin Definitions
// =====================================================

constexpr byte latchPin = 12;
constexpr byte clockPin = 4;
constexpr byte dataPin = 8;
constexpr byte outputEnablePin = 7;

// HC-SR04
constexpr byte triggerPin = A1;
constexpr byte echoPin = A2;

// Reverse LED
constexpr byte reverseLedPin = A3;

// Buzzer
constexpr byte buzzerPin = 9;

// =====================================================
// 3. Ultrasonic Sensor Parameters
// =====================================================

constexpr unsigned long rangeIntervalMs = 60;
constexpr unsigned long echoTimeoutUs = 4000;

constexpr unsigned long alarmThresholdCm = 15;

constexpr unsigned long alarmMaxEchoUs =
    alarmThresholdCm * 20000UL / 343UL;

unsigned long lastRangeMs = 0;

bool alarmActive = false;

// =====================================================
// 4. Buzzer Control
// =====================================================

void setAlarm(bool enabled) {

    if (enabled == alarmActive) return;

    alarmActive = enabled;

    if (enabled) {

        // Configure Timer1 in CTC mode to generate a 2 kHz square wave

        TCCR1B = 0;
        TCCR1A = 0;
        TCNT1 = 0;

        OCR1A = F_CPU / (2UL * 8UL * 2000UL) - 1;

        TCCR1A = _BV(COM1A0);
        TCCR1B = _BV(WGM12) | _BV(CS11);

    } else {

        TCCR1B = 0;
        TCCR1A = 0;

        digitalWrite(buzzerPin, LOW);
    }
}

// =====================================================
// 5. Ultrasonic Distance Measurement
// =====================================================

void updateProximityAlarm() {

    const unsigned long now = millis();

    // Perform distance measurement at a fixed interval

    if (now - lastRangeMs < rangeIntervalMs) {
        return;
    }

    lastRangeMs = now;

    // Send the TRIG signal

    digitalWrite(triggerPin, LOW);
    delayMicroseconds(2);

    digitalWrite(triggerPin, HIGH);
    delayMicroseconds(10);

    digitalWrite(triggerPin, LOW);

    // Receive the ECHO signal

    const unsigned long echoUs =
        pulseIn(echoPin, HIGH, echoTimeoutUs);

    // Check whether an obstacle is detected

    const bool obstacleDetected =
        echoUs > 0 &&
        echoUs <= alarmMaxEchoUs;

    // Control the buzzer

    setAlarm(obstacleDetected);
}

// =====================================================
// 6. Base PWM Values
// =====================================================

constexpr byte slowPwm = 100;
constexpr byte fastPwm = 200;

// =====================================================
// 7. Independent Compensation Factors for the Four Wheels
// =====================================================

struct Compensation {

    float m1;
    float m2;
    float m3;
    float m4;
};

// Forward compensation

constexpr Compensation forwardComp = {

    0.95f,
    0.95f,
    1.00f,
    1.00f
};

// Backward compensation

constexpr Compensation backwardComp = {

    0.95f,
    0.95f,
    1.00f,
    1.00f
};

// Left-turn compensation

constexpr Compensation leftComp = {

    1.00f,
    1.00f,
    1.00f,
    1.00f
};

// Right-turn compensation

constexpr Compensation rightComp = {

    1.00f,
    1.00f,
    1.00f,
    1.00f
};

// =====================================================
// 8. Motor Mapping
// =====================================================

struct Motor {

    byte pwmPin;
    byte directionBitA;
    byte directionBitB;
    bool isLeft;
    bool reversed;
};

// M1: Rear-right wheel
// M2: Front-right wheel
// M3: Front-left wheel
// M4: Rear-left wheel

constexpr Motor motors[] = {

    {11, 2, 3, false, true},

    {3, 1, 4, false, false},

    {5, 5, 7, true, false},

    {6, 0, 6, true, true}
};

// =====================================================
// 9. PWM Compensation Function
// =====================================================

byte compensatePWM(byte pwm, float factor) {

    factor = constrain(factor, 0.0f, 1.0f);

    int result = static_cast<int>(pwm * factor);

    return static_cast<byte>(
        constrain(result, 0, 255)
    );
}

// =====================================================
// 10. Independent Motor Output for the Four Wheels
// =====================================================

void setMotorOutputs(
    byte m1Pwm,
    byte m2Pwm,
    byte m3Pwm,
    byte m4Pwm,
    bool backward
) {

    byte pwmValues[] = {

        m1Pwm,
        m2Pwm,
        m3Pwm,
        m4Pwm
    };

    byte directionBits = 0;

    // Disable PWM on all motors first

    for (byte i = 0; i < 4; i++) {

        const Motor &motor = motors[i];

        analogWrite(motor.pwmPin, 0);

        if (pwmValues[i] != 0) {

            const bool reverseOutput =
                backward != motor.reversed;

            const byte bit = reverseOutput
                ? motor.directionBitB
                : motor.directionBitA;

            bitSet(directionBits, bit);
        }
    }

    // Update motor directions

    digitalWrite(outputEnablePin, HIGH);

    digitalWrite(latchPin, LOW);

    shiftOut(
        dataPin,
        clockPin,
        MSBFIRST,
        directionBits
    );

    digitalWrite(latchPin, HIGH);

    digitalWrite(outputEnablePin, LOW);

    // Set PWM values for the four wheels

    for (byte i = 0; i < 4; i++) {

        analogWrite(
            motors[i].pwmPin,
            pwmValues[i]
        );
    }
}

// =====================================================
// 11. Motion Control
//
// 1 = Forward
// 2 = Backward
// 3 = Turn Left
// 4 = Turn Right
// 5 = Stop
// =====================================================

void applyCommand(char command) {

    byte baseLeft = 0;
    byte baseRight = 0;

    bool backward = false;

    const char *motion = "STOP";

    // Compensation factors for the current motion state

    const Compensation *comp = nullptr;

    // -----------------------------------------------
    // Forward
    // -----------------------------------------------

    if (command == '1') {

        motion = "FORWARD";

        baseLeft = fastPwm;
        baseRight = fastPwm;

        comp = &forwardComp;
    }

    // -----------------------------------------------
    // Backward
    // -----------------------------------------------

    else if (command == '2') {

        motion = "BACKWARD";

        baseLeft = fastPwm;
        baseRight = fastPwm;

        backward = true;

        comp = &backwardComp;
    }

    // -----------------------------------------------
    // Turn Left
    // -----------------------------------------------

    else if (command == '3') {

        motion = "LEFT";

        baseLeft = slowPwm;
        baseRight = fastPwm;

        comp = &leftComp;
    }

    // -----------------------------------------------
    // Turn Right
    // -----------------------------------------------

    else if (command == '4') {

        motion = "RIGHT";

        baseLeft = fastPwm;
        baseRight = slowPwm;

        comp = &rightComp;
    }

    // -----------------------------------------------
    // Stop
    // -----------------------------------------------

    else if (command == '5') {

        motion = "STOP";

        baseLeft = 0;
        baseRight = 0;
    }

    // =================================================
    // 12. Get Compensation Factors for the Four Wheels
    // =================================================

    float m1Factor = 1.0f;
    float m2Factor = 1.0f;
    float m3Factor = 1.0f;
    float m4Factor = 1.0f;

    if (comp != nullptr) {

        m1Factor = comp->m1;
        m2Factor = comp->m2;
        m3Factor = comp->m3;
        m4Factor = comp->m4;
    }

    // =================================================
    // 13. Calculate the Final PWM Values for the Four Wheels
    // =================================================

    byte m1Pwm = compensatePWM(
        baseRight,
        m1Factor
    );

    byte m2Pwm = compensatePWM(
        baseRight,
        m2Factor
    );

    byte m3Pwm = compensatePWM(
        baseLeft,
        m3Factor
    );

    byte m4Pwm = compensatePWM(
        baseLeft,
        m4Factor
    );

    // =================================================
    // 14. Update Motor Outputs and Vehicle State
    // =================================================

    const bool changed = command != activeCommand;

    if (changed) {

        // Update motor outputs

        setMotorOutputs(
            m1Pwm,
            m2Pwm,
            m3Pwm,
            m4Pwm,
            backward
        );

        // Update the reverse LED

        digitalWrite(
            reverseLedPin,
            backward ? HIGH : LOW
        );

        activeCommand = command;

        // =================================================
        // 15. LCD Display
        // =================================================

        if (lcdReady) {

            char line[17];

            snprintf(
                line,
                sizeof(line),
                "%-16s",
                motion
            );

            lcd.setCursor(0, 0);
            lcd.print(line);

            lcd.setCursor(0, 1);
            lcd.print(F("                "));
        }

        // =================================================
        // 16. Serial Monitor Status Display
        // =================================================

        Serial.println();

        Serial.println(F("========== VEHICLE STATUS =========="));

        // Running time

        Serial.print(F("Running Time     : "));
        Serial.print(millis() / 1000.0, 1);
        Serial.println(F(" s"));

        // Bluetooth command

        Serial.print(F("Command          : "));
        Serial.println(command);

        // Motion state

        Serial.print(F("Motion           : "));
        Serial.println(motion);

        // Base PWM values

        Serial.println(F("------------------------------------"));

        Serial.print(F("Base Left PWM    : "));
        Serial.println(baseLeft);

        Serial.print(F("Base Right PWM   : "));
        Serial.println(baseRight);

        // Compensation factors

        Serial.println(F("------------------------------------"));

        Serial.println(F("[COMPENSATION FACTORS]"));

        Serial.print(F("M1 Factor        : "));
        Serial.println(m1Factor, 2);

        Serial.print(F("M2 Factor        : "));
        Serial.println(m2Factor, 2);

        Serial.print(F("M3 Factor        : "));
        Serial.println(m3Factor, 2);

        Serial.print(F("M4 Factor        : "));
        Serial.println(m4Factor, 2);

        // Final motor PWM values

        Serial.println(F("------------------------------------"));

        Serial.println(F("[MOTOR OUTPUT]"));

        Serial.print(F("M1 PWM           : "));
        Serial.println(m1Pwm);

        Serial.print(F("M2 PWM           : "));
        Serial.println(m2Pwm);

        Serial.print(F("M3 PWM           : "));
        Serial.println(m3Pwm);

        Serial.print(F("M4 PWM           : "));
        Serial.println(m4Pwm);

        // Reverse LED

        Serial.println(F("------------------------------------"));

        Serial.print(F("Reverse LED      : "));
        Serial.println(backward ? F("ON") : F("OFF"));

        Serial.println(F("===================================="));
    }
}

// =====================================================
// 17. Initialization
// =====================================================

void setup() {

    digitalWrite(outputEnablePin, HIGH);

    pinMode(outputEnablePin, OUTPUT);
    pinMode(latchPin, OUTPUT);
    pinMode(clockPin, OUTPUT);
    pinMode(dataPin, OUTPUT);

    // Initialize the four motors

    for (const Motor &motor : motors) {

        pinMode(motor.pwmPin, OUTPUT);

        analogWrite(motor.pwmPin, 0);
    }

    // Initialize the ultrasonic sensor

    pinMode(triggerPin, OUTPUT);
    digitalWrite(triggerPin, LOW);

    pinMode(echoPin, INPUT);

    // Initialize the LED

    pinMode(reverseLedPin, OUTPUT);
    digitalWrite(reverseLedPin, LOW);

    // Initialize the buzzer

    pinMode(buzzerPin, OUTPUT);
    digitalWrite(buzzerPin, LOW);

    // UNO R3 Timer2 Fast PWM

    TCCR2A |= _BV(WGM21) | _BV(WGM20);
    TCCR2B &= ~_BV(WGM22);

    // Initialize serial communication

    Serial.begin(115200);

    // Initialize I2C communication

    Wire.begin();

#if defined(WIRE_HAS_TIMEOUT)
    Wire.setWireTimeout(25000, true);
#endif

    // Initialize the LCD

    const int lcdStatus = lcd.begin(16, 2);

    lcdReady = lcdStatus == 0;

    if (lcdReady) {
        lcd.backlight();
    }

    // Initialize the vehicle in the stopped state

    applyCommand('5');

    // Initialize Bluetooth communication

    bluetooth.begin(9600);
}

// =====================================================
// 18. Main Loop
// =====================================================

void loop() {

    // Receive Bluetooth commands

    while (bluetooth.available() > 0) {

        const int incoming = bluetooth.read();

        if (incoming < 0 ||
            incoming == '\r' ||
            incoming == '\n') {

            continue;
        }

        if (incoming >= '1' && incoming <= '5') {

            applyCommand(static_cast<char>(incoming));

        } else {

            // Invalid command: stop the vehicle

            applyCommand('5');
        }
    }

    // Continuously monitor the area with the ultrasonic sensor
    // Detection is performed regardless of the current motion state

    updateProximityAlarm();
}