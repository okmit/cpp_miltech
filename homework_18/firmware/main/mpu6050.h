#pragma once

bool mpu6050_init();
bool mpu6050_read(float* ax, float* ay, float* az);
