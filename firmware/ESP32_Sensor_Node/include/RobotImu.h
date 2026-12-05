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
        Wire.setClock(100000); // 100kHz chống nhiễu EMI từ động cơ DC tốt hơn 400kHz
        Wire.setTimeOut(20);

        // Dùng PLL theo trục X Gyro (0x01) để giảm trôi góc
        Wire.beginTransmission(MPU_ADDR);
        Wire.write(0x6B); 
        Wire.write(0x01);    
        
        if (Wire.endTransmission() == 0) {
            delay(100);
            ready = true;
            
            // Bộ lọc thông thấp phần cứng DLPF = 20Hz triệt tiêu rung động cơ khí
            Wire.beginTransmission(MPU_ADDR);
            Wire.write(0x1A);
            Wire.write(0x04);
            Wire.endTransmission();

            // Thang đo Gyro ±500 deg/s (65.5 LSB/deg/s)
            Wire.beginTransmission(MPU_ADDR);
            Wire.write(0x1B);
            Wire.write(0x08);
            Wire.endTransmission();
            
            Serial.println("IMU: Dang hieu chuan Gyro... Vui long giu xe DUNG IM!");
            
            for (int i = 0; i < 100; i++) {
                Wire.beginTransmission(MPU_ADDR);
                Wire.write(0x47); 
                if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2) == 2) {
                    Wire.read(); Wire.read();
                }
                delay(2);
            }

            long total_raw = 0;
            int valid_samples = 0;
            const int target_samples = 500;
            for (int i = 0; i < target_samples; i++) {
                Wire.beginTransmission(MPU_ADDR);
                Wire.write(0x47); 
                if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2) == 2) {
                    int16_t raw = (Wire.read() << 8) | Wire.read();
                    if (raw != -1 && raw != 32767 && raw != -32768) {
                        total_raw += raw;
                        valid_samples++;
                    }
                }
                delay(2);
            }
            
            if (valid_samples > 0) {
                gyroZ_offset = ((float)total_raw / valid_samples) / 65.5f;
            }
            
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
        if (Wire.endTransmission(false) != 0) {
            return; // Bỏ qua nhịp I2C lỗi thay vì đọc byte rác
        }
        
        if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2) == 2) {
            int16_t gyroZ_raw = (Wire.read() << 8) | Wire.read();

            unsigned long currentTime = micros();
            float dt = (currentTime - lastImuTime) / 1000000.0f; 
            lastImuTime = currentTime;

            if (dt <= 0.0001f || dt > 0.2f) {
                dt = 0.02f;
            }

            // Chặn giá trị bão hòa / gai nhiễu I2C bất thường
            if (gyroZ_raw == 32767 || gyroZ_raw == -32768) {
                return;
            }

            float gyroZ_deg = ((float)gyroZ_raw / 65.5f) - gyroZ_offset;
            if (fabsf(gyroZ_deg) > 200.0f) {
                return;
            }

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