#include "lotus.h"

void setup() {
  // put your setup code here, to run once:
   init_robot();
   init_mpu6050();
}

void loop() {
  // put your main code here, to run repeatedly:
  MPU_data result = readMPU();
  //show4lines("AA", "BB", "", "", "", "", "", "");
  show4lines(String(result.acel_x), String(result.acel_y), String(result.acel_z), String(result.gyro_x), String(result.gyro_y), String(result.gyro_z), String(result.temp), "");
}
