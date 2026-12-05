#define APP_MODE 4 // 1: Test Lidar | 2: Test Bluetooth | 3: Full System micro-ROS | 4: USB PID Auto-Tune

#include <Arduino.h>
#include "RobotConfig.h"
#include "RobotEncoder.h"
#include "RobotImu.h"
#include "RobotMotors.h"
#include "RobotPID.h"
#include "RobotMicroROS.h" 
#include "RobotTester.h"
#include "RobotLidar.h"

#if APP_MODE == 2
#include "RobotBluetooth.h"  
RobotBluetooth bt;
#endif

#if APP_MODE == 4
#include "RobotUsbPidTuner.h"
RobotUsbPidTuner usbTuner;
#endif

RobotEncoder leftMotor;
RobotEncoder rightMotor;
RobotImu imu;
RobotMotors motors;
RobotTester tester;
RobotLidar robotLidar;
RobotMicroROS ros_node; 

// PID vòng trong (Velocity) - Giữ nguyên thông số gốc của bạn
RobotPID pidLeft(470.15, 8286.83, 0.0, -255.0, 255.0);
RobotPID pidRight(470.15, 8286.83, 0.0, -255.0, 255.0);

void TaskLidar(void *pvParameters) {
  for (;;) {
    #if APP_MODE == 3
      RobotLidar::drainSerial();
      vTaskDelay(pdMS_TO_TICKS(2));
    #elif APP_MODE == 1
      robotLidar.update();
      vTaskDelay(pdMS_TO_TICKS(1));
    #else
      vTaskDelay(pdMS_TO_TICKS(1000));
    #endif
  }
}

void TaskLogicControl(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(20); // Chu kỳ chuẩn 50Hz (dt = 0.02s)

  for (;;) {
    #if APP_MODE == 2
      tester.updateBluetooth(bt, leftMotor, rightMotor, imu, motors, pidLeft, pidRight);
      vTaskDelayUntil(&xLastWakeTime, xFrequency);
    #elif APP_MODE == 3
      tester.updateROS(leftMotor, rightMotor, imu, motors, pidLeft, pidRight, ros_node);
      vTaskDelayUntil(&xLastWakeTime, xFrequency);
    #elif APP_MODE == 4
      usbTuner.update(leftMotor, rightMotor, pidLeft, pidRight);
      vTaskDelayUntil(&xLastWakeTime, xFrequency);
    #else
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      xLastWakeTime = xTaskGetTickCount();
    #endif
  }
}

void setup() {
  Serial.begin(115200); 
  Serial.setTimeout(5);
  
  #if APP_MODE == 2 || APP_MODE == 3 || APP_MODE == 4
    leftMotor.begin(ENCA_A, ENCA_B, false);
    rightMotor.begin(ENCB_A, ENCB_B, true);
  #endif

  #if APP_MODE == 2 || APP_MODE == 3
    imu.begin();
    motors.begin();
  #endif

  #if APP_MODE == 2
    bt.begin("ESP32_Robot_Test");
    Serial.println(">> MODE 2: BLUETOOTH TEST MODE <<");
  #endif

  // Kết nối Wi-Fi và micro-ROS TRƯỚC khi bật LiDAR để tránh tràn bộ đệm UART2 trong lúc chờ mạng
  #if APP_MODE == 3
    ros_node.begin(); 
    Serial.println(">> MODE 3: FULL SYSTEM MICRO-ROS (BT DISABLED) <<");
  #endif

  #if APP_MODE == 4
    usbTuner.begin();
    Serial.println(">> MODE 4: USB TYPE-C PID AUTO-TUNER (ROS/WIFI DISABLED) <<");
  #endif

  #if APP_MODE == 1 || APP_MODE == 3
    robotLidar.begin(); 
  #endif

  #if APP_MODE == 2 || APP_MODE == 3
    // Chốt lại mốc góc 0 và thời gian IMU sạch ngay trước khi chạy vòng lặp 50Hz
    imu.reset();
  #endif

  xTaskCreatePinnedToCore(TaskLidar, "LidarTask", 8192, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(TaskLogicControl, "LogicTask", 8192, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL); 
}