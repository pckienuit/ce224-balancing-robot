#ifndef IMU_H
#define IMU_H

#include <stdint.h>

typedef struct {
    int16_t ax, ay, az;   /* raw accel counts, +-2g */
    int16_t gx, gy, gz;   /* raw gyro counts, +-500 dps */
    uint8_t ok;           /* 1 if last read succeeded */
} imu_raw_t;

void    imu_init(void);
uint8_t imu_present(void);
uint8_t imu_read_raw(imu_raw_t *out);
void    imu_i2c_scan(void);
void    imu_tick_isr(void);
uint8_t imu_take_tick(void);

#endif
