#include "lotus.h"

void setup() {
  
  init_robot();
  tone(18, 660, 100);
  init_mpu6050();
  show4lines("init complete", "", "", "", "", "", "", "");
  wait_SW1();
}

void loop() {

  MPU_data result = readMPU();
  show4lines(String(result.acel_x), String(result.acel_y), String(result.acel_z), String(result.gyro_x), String(result.gyro_y), String(result.gyro_z), String(result.temp), "");
}
