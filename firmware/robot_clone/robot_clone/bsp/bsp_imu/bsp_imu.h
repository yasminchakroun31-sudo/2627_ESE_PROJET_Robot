#ifndef BSP_IMU_H
#define BSP_IMU_H

#include <stdint.h>

/* MPU-6050 soude sur la carte PAC-Man
 *  - bus I2C3, adresse 0x68 (AD0 a la masse)
 *  - INT = PA0 (EXTI0) : impulsion a chaque nouvelle mesure (100 Hz)
 *  - gyro +/-500 deg/s, accelero +/-2 g, filtre passe-bas 44 Hz */

typedef struct {
  int16_t ax, ay, az;     /* brut, 16384 LSB/g      */
  int16_t gx, gy, gz;     /* brut, 65.5 LSB/(deg/s) */
} bsp_imu_raw_t;

#define BSP_IMU_GYRO_LSB_PER_DPS  65.5f

/* 0 = OK, -1 = pas de reponse, -2 = mauvais WHO_AM_I */
int bsp_imu_init(void);
int bsp_imu_read(bsp_imu_raw_t *d);   /* 0 = OK */

#endif /* BSP_IMU_H */
