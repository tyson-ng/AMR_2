#pragma once
#include <Arduino.h>
#include "RobotConfig.h"
#include "RobotEncoder.h"
#include "RobotImu.h"
#include "RobotMotors.h"
#include "RobotPID.h"
#include "RobotMicroROS.h"

#if APP_MODE == 2
#include "RobotBluetooth.h"
#endif

class RobotTester {
private:
    float base_velocity = 0.0f;     // Vận tốc dài đặt (m/s)
    float angular_velocity = 0.0f;  // Vận tốc góc đặt (rad/s)
    float smooth_vx = 0.0f;         // Vận tốc dài đã làm mượt gia tốc
    float smooth_wz = 0.0f;         // Vận tốc góc đã làm mượt gia tốc
    unsigned long last_time_us = 0;

    float computeDt() {
        unsigned long now_us = micros();
        if (last_time_us == 0) {
            last_time_us = now_us;
            return 0.02f;
        }
        float dt = (now_us - last_time_us) / 1000000.0f;
        last_time_us = now_us;
        if (dt <= 0.0001f || dt > 0.2f) dt = 0.02f;
        return dt;
    }

    // Hàm giới hạn độ dốc vận tốc (Slew-rate limiter) chống trượt bánh
    static float rampValue(float current, float target, float max_rate, float dt) {
        float step = max_rate * dt;
        if (target > current + step) return current + step;
        if (target < current - step) return current - step;
        return target;
    }

public:
    #if APP_MODE == 2
    void updateBluetooth(RobotBluetooth &bt,
                         RobotEncoder &leftEnc,
                         RobotEncoder &rightEnc,
                         RobotImu &imu,
                         RobotMotors &motors,
                         RobotPID &pidLeft,
                         RobotPID &pidRight) {
        float dt = computeDt();
        imu.update();

        if (bt.hasData()) {
            String cmd = bt.readStringUntil('\n');
            cmd.trim();
            if (cmd.startsWith("V") || cmd.startsWith("v")) {
                base_velocity = cmd.substring(1).toFloat();
                bt.print("Set Linear V: ");
                bt.println(base_velocity, 3);
            } else if (cmd.startsWith("W") || cmd.startsWith("w")) {
                angular_velocity = cmd.substring(1).toFloat();
                bt.print("Set Angular W: ");
                bt.println(angular_velocity, 3);
            } else if (cmd.startsWith("S") || cmd.startsWith("s")) {
                base_velocity = 0.0f;
                angular_velocity = 0.0f;
                pidLeft.reset();
                pidRight.reset();
                motors.stop();
                bt.println("STOPPED");
            } else if (cmd.startsWith("R") || cmd.startsWith("r")) {
                base_velocity = 0.0f;
                angular_velocity = 0.0f;
                leftEnc.reset();
                rightEnc.reset();
                imu.reset();
                pidLeft.reset();
                pidRight.reset();
                motors.stop();
                bt.println("RESET OK");
            }
        }

        float v_L = leftEnc.getVelocity(dt);
        float v_R = rightEnc.getVelocity(dt);

        if (fabsf(base_velocity) < 0.001f && fabsf(angular_velocity) < 0.001f) {
            pidLeft.reset();
            pidRight.reset();
            motors.stop();
        } else {
            float v_target_L = base_velocity - (angular_velocity * WHEEL_BASE_M * 0.5f);
            float v_target_R = base_velocity + (angular_velocity * WHEEL_BASE_M * 0.5f);

            int pwm_L = (int)pidLeft.compute(v_target_L, v_L, dt);
            int pwm_R = (int)pidRight.compute(v_target_R, v_R, dt);
            motors.setSpeeds(pwm_L, pwm_R);
        }

        static int print_div = 0;
        if (++print_div >= 10) {
            print_div = 0;
            bt.print("Yaw:"); bt.print(imu.getYaw(), 1);
            bt.print(" | vL:"); bt.print(v_L, 2);
            bt.print(" | vR:"); bt.println(v_R, 2);
        }
    }
    #endif

    void updateROS(RobotEncoder &leftEnc,
                   RobotEncoder &rightEnc,
                   RobotImu &imu,
                   RobotMotors &motors,
                   RobotPID &pidLeft,
                   RobotPID &pidRight,
                   RobotMicroROS &ros_node) {
        float dt = computeDt();

        // 1. Cập nhật IMU & nhận gói tin /cmd_vel từ ROS 2 Agent
        imu.update();
        ros_node.spinSome();

        // 2. Đo vận tốc thực tế, góc bánh xe và tính động học thuận
        float v_L = leftEnc.getVelocity(dt);
        float v_R = rightEnc.getVelocity(dt);
        float pos_L_rad = leftEnc.getPositionRad();
        float pos_R_rad = rightEnc.getPositionRad();
        float vel_L_rad = v_L / WHEEL_RADIUS_M;
        float vel_R_rad = v_R / WHEEL_RADIUS_M;

        float v_x_measured = (v_R + v_L) * 0.5f;
        float v_theta_measured = (v_R - v_L) / WHEEL_BASE_M;

        // 3. Lấy vận tốc mục tiêu từ ROS 2 (/cmd_vel) và làm mượt gia tốc
        float cmd_vx = 0.0f, cmd_wz = 0.0f;
        ros_node.getCmdVel(cmd_vx, cmd_wz);

        // Gia tốc tối đa: 0.8 m/s^2 (tịnh tiến) và 3.5 rad/s^2 (xoay) giúp xe khởi hành/ôm cua êm
        smooth_vx = rampValue(smooth_vx, cmd_vx, 0.8f, dt);
        smooth_wz = rampValue(smooth_wz, cmd_wz, 3.5f, dt);

        if (fabsf(cmd_vx) < 0.001f && fabsf(cmd_wz) < 0.001f &&
            fabsf(smooth_vx) < 0.005f && fabsf(smooth_wz) < 0.01f) {
            smooth_vx = 0.0f;
            smooth_wz = 0.0f;
            pidLeft.reset();
            pidRight.reset();
            motors.stop();
        } else {
            float v_target_L = smooth_vx - (smooth_wz * WHEEL_BASE_M * 0.5f);
            float v_target_R = smooth_vx + (smooth_wz * WHEEL_BASE_M * 0.5f);

            int pwm_L = (int)pidLeft.compute(v_target_L, v_L, dt);
            int pwm_R = (int)pidRight.compute(v_target_R, v_R, dt);
            motors.setSpeeds(pwm_L, pwm_R);
        }

        // 4. Xuất bản /telemetry (KaiaaiTelemetry2) & /imu/data ở tần số chuẩn 50Hz
        ros_node.publishData(
            v_x_measured,
            v_theta_measured,
            imu.getYaw(),
            imu.getGyroZ(),
            pos_L_rad,
            pos_R_rad,
            vel_L_rad,
            vel_R_rad,
            dt);
    }
};