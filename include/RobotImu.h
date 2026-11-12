#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "RobotConfig.h"

class RobotImu {
private:
    float yawAngle;
    float current_gyro_z;
    unsigned long lastImuTime;
    float gyroZ_offset;
    bool ready;

public:
    RobotImu() {
        yawAngle = 0.0f;
        current_gyro_z = 0.0f;
        gyroZ_offset = 0.0f; 
        lastImuTime = 0;
        ready = false;
    }

    void begin() {
        Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
        Wire.setClock(400000); 
        Wire.setTimeOut(20);

        Wire.beginTransmission(MPU_ADDR);
        Wire.write(0x6B); 
        Wire.write(0x00);    
        
        if (Wire.endTransmission() == 0) {
            delay(100);
            ready = true;
            
            // Cấu hình bộ lọc thông thấp phần cứng (DLPF = 20Hz) triệt tiêu rung động cơ khí khi xe chạy
            Wire.beginTransmission(MPU_ADDR);
            Wire.write(0x1A);
            Wire.write(0x04);
            Wire.endTransmission();

            // Cấu hình thang đo Gyro ±500 deg/s (65.5 LSB/deg/s)
            Wire.beginTransmission(MPU_ADDR);
            Wire.write(0x1B);
            Wire.write(0x08);
            Wire.endTransmission();
            
            Serial.println("IMU: Dang hieu chuan Gyro... Vui long giu xe DUNG IM!");
            
            for (int i = 0; i < 100; i++) {
                Wire.beginTransmission(MPU_ADDR);
                Wire.write(0x47); 
                Wire.endTransmission(); 
                Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2);
                if (Wire.available() >= 2) {
                    Wire.read(); Wire.read();
                }
                delay(2);
            }

            long total_raw = 0;
            int samples = 500;
            for (int i = 0; i < samples; i++) {
                Wire.beginTransmission(MPU_ADDR);
                Wire.write(0x47); 
                Wire.endTransmission();
                Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2);
                
                if (Wire.available() >= 2) {
                    int16_t raw = (Wire.read() << 8) | Wire.read();
                    total_raw += raw;
                }
                delay(2);
            }
            
            gyroZ_offset = ((float)total_raw / samples) / 65.5f;
            
            Serial.print("IMU: Hieu chuan xong! Sai so bu tru = ");
            Serial.println(gyroZ_offset, 4);

            lastImuTime = micros(); 
        } else {
            ready = false;
            Serial.println("IMU: LOI I2C! Kiem tra lai day dien.");
        }
    }

    void update() {
        if (!ready) return;
        
        Wire.beginTransmission(MPU_ADDR);
        Wire.write(0x47); 
        Wire.endTransmission(); 
        Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2);
        
        if (Wire.available() >= 2) {
            int16_t gyroZ_raw = (Wire.read() << 8) | Wire.read();
            float gyroZ_deg = ((float)gyroZ_raw / 65.5f) - gyroZ_offset;
            
            unsigned long currentTime = micros();
            float dt = (currentTime - lastImuTime) / 1000000.0f; 
            lastImuTime = currentTime;

            // Chống vọt dt ở chu kỳ đầu tiên sau khi chờ kết nối Wi-Fi / micro-ROS
            if (dt <= 0.0001f || dt > 0.2f) {
                dt = 0.02f;
            }

            // Bộ lọc vi rung: Bỏ qua các tín hiệu nhiễu dưới 0.15 độ/s
            if (fabsf(gyroZ_deg) < 0.15f) {
                gyroZ_deg = 0.0f;
            }

            current_gyro_z = gyroZ_deg; 
            yawAngle += gyroZ_deg * dt; 
        }
    }

    float getYaw() { return yawAngle; }
    float getGyroZ() { return current_gyro_z; }
    bool isReady() { return ready; }
    
    void reset() { 
        yawAngle = 0.0f; 
        current_gyro_z = 0.0f; 
        lastImuTime = micros();
    }
};