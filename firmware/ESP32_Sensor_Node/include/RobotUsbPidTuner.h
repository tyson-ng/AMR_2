#pragma once
#include <Arduino.h>
#include <math.h>
#include "RobotConfig.h"
#include "RobotEncoder.h"
#include "RobotPID.h"

// Cong cu do dap ung dong co & tu dong tinh PID qua USB Type-C (115200 baud)
// Khong dung Wi-Fi, khong dung micro-ROS, khong ghi de thong so goc trong main.cpp
class RobotUsbPidTuner {
private:
    enum RunMode { MODE_IDLE = 0, MODE_OPEN_STEP = 1, MODE_CLOSED_VERIFY = 2 };
    RunMode run_mode = MODE_IDLE;

    bool invert_left = false;
    bool invert_right = true;     // Hai dong co lap doi xung tren khung xe vi sai
    float step_pwm = 140.0f;      // PWM ho mach (-255..255)
    float target_sp = 0.12f;      // Van toc dat kiem chung (m/s)
    float duration_sec = 2.0f;    // Thoi gian phat xung (giay)
    unsigned long start_ms = 0;

    void applyMotorPwm(int pinPwm, int pinIn1, int pinIn2, float pwmVal, bool invertDir) {
        if (invertDir) pwmVal = -pwmVal;
        pwmVal = constrain(pwmVal, -255.0f, 255.0f);
        int duty = (int)fabsf(pwmVal);
        if (pwmVal > 1.0f) {
            digitalWrite(pinIn1, HIGH);
            digitalWrite(pinIn2, LOW);
        } else if (pwmVal < -1.0f) {
            digitalWrite(pinIn1, LOW);
            digitalWrite(pinIn2, HIGH);
        } else {
            digitalWrite(pinIn1, LOW);
            digitalWrite(pinIn2, LOW);
            duty = 0;
        }
        analogWrite(pinPwm, duty);
    }

    void stopMotors() {
        applyMotorPwm(MOTOR_PWMA, MOTOR_AIN1, MOTOR_AIN2, 0.0f, false);
        applyMotorPwm(MOTOR_PWMB, MOTOR_BIN1, MOTOR_BIN2, 0.0f, false);
    }

    void parseSerialCommand(String cmd, RobotPID &pidL, RobotPID &pidR) {
        cmd.trim();
        if (cmd.length() == 0) return;

        // 1. Phat xung bac thang ho mach de nhan dang dong co: STEP,<pwm>,<duration_sec>
        if (cmd.startsWith("STEP,")) {
            int c1 = cmd.indexOf(',', 5);
            if (c1 > 0) {
                step_pwm = constrain(cmd.substring(5, c1).toFloat(), -240.0f, 240.0f);
                duration_sec = constrain(cmd.substring(c1 + 1).toFloat(), 0.8f, 6.0f);
                start_ms = millis();
                run_mode = MODE_OPEN_STEP;
                Serial.printf("ACK_STEP,%.1f,%.2f\n", step_pwm, duration_sec);
            }
        }
        // 2. Chay thu vong kin voi bo PID vua tinh: TEST,<kp>,<ki>,<kd>,<sp_mps>,<duration_sec>
        else if (cmd.startsWith("TEST,")) {
            float v[5];
            int idx = 0, from = 5;
            while (idx < 5) {
                int comma = cmd.indexOf(',', from);
                if (comma < 0) {
                    v[idx++] = cmd.substring(from).toFloat();
                    break;
                }
                v[idx++] = cmd.substring(from, comma).toFloat();
                from = comma + 1;
            }
            if (idx >= 5) {
                pidL.setTunings(v[0], v[1], v[2]);
                pidR.setTunings(v[0], v[1], v[2]);
                pidL.reset();
                pidR.reset();
                target_sp = constrain(v[3], -0.35f, 0.35f);
                duration_sec = constrain(v[4], 1.0f, 8.0f);
                start_ms = millis();
                run_mode = MODE_CLOSED_VERIFY;
                Serial.printf("ACK_TEST,%.2f,%.2f,%.2f,%.3f\n", v[0], v[1], v[2], target_sp);
            }
        }
        else if (cmd == "STOP") {
            run_mode = MODE_IDLE;
            pidL.reset();
            pidR.reset();
            stopMotors();
            Serial.println("ACK_STOP");
        }
    }

public:
    void begin(bool invLeft = false, bool invRight = true) {
        invert_left = invLeft;
        invert_right = invRight;
        pinMode(MOTOR_PWMA, OUTPUT);
        pinMode(MOTOR_AIN1, OUTPUT);
        pinMode(MOTOR_AIN2, OUTPUT);
        pinMode(MOTOR_PWMB, OUTPUT);
        pinMode(MOTOR_BIN1, OUTPUT);
        pinMode(MOTOR_BIN2, OUTPUT);
        stopMotors();
    }

    // Goi dinh ky 50Hz (dt = 0.02s) trong TaskLogicControl khi APP_MODE == 4
    void update(RobotEncoder &encL, RobotEncoder &encR, RobotPID &pidL, RobotPID &pidR) {
        while (Serial.available()) {
            String line = Serial.readStringUntil('\n');
            parseSerialCommand(line, pidL, pidR);
        }

        const float dt = 0.02f;
        float pvL = encL.getVelocity(dt);
        float pvR = encR.getVelocity(dt);

        if (run_mode == MODE_IDLE) {
            stopMotors();
            return;
        }

        float tSec = (millis() - start_ms) / 1000.0f;

        if (run_mode == MODE_OPEN_STEP) {
            if (tSec <= duration_sec) {
                applyMotorPwm(MOTOR_PWMA, MOTOR_AIN1, MOTOR_AIN2, step_pwm, invert_left);
                applyMotorPwm(MOTOR_PWMB, MOTOR_BIN1, MOTOR_BIN2, step_pwm, invert_right);
                // D,OPEN,t,u_pwm,pvL,pvR
                Serial.printf("D,OPEN,%.3f,%.1f,%.4f,%.4f\n", tSec, step_pwm, pvL, pvR);
            } else {
                stopMotors();
                run_mode = MODE_IDLE;
                Serial.println("DONE_STEP");
            }
        }
        else if (run_mode == MODE_CLOSED_VERIFY) {
            if (tSec <= duration_sec + 0.6f) {
                float sp = (tSec <= duration_sec) ? target_sp : 0.0f;
                float pwmL = pidL.compute(sp, pvL, dt);
                float pwmR = pidR.compute(sp, pvR, dt);
                applyMotorPwm(MOTOR_PWMA, MOTOR_AIN1, MOTOR_AIN2, pwmL, invert_left);
                applyMotorPwm(MOTOR_PWMB, MOTOR_BIN1, MOTOR_BIN2, pwmR, invert_right);
                // D,TEST,t,sp,pvL,pvR
                Serial.printf("D,TEST,%.3f,%.4f,%.4f,%.4f\n", tSec, sp, pvL, pvR);
            } else {
                stopMotors();
                run_mode = MODE_IDLE;
                Serial.println("DONE_TEST");
            }
        }
    }
};