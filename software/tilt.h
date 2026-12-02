#ifndef IMU_TILT_H
#define IMU_TILT_H
void Tilt_Reset(void);
void Tilt_ResetBias(void);
/* Native axes, gyro in degrees/s, accelerometer in g. q rotates body to world. */
int Tilt_Update(const float gyro[3], const float accel[3], float dt, int clipped, float q[4]);
void Tilt_Euler(const float q[4], float degrees[3]);
#endif
