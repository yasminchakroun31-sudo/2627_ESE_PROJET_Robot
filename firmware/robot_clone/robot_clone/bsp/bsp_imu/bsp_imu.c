/* =====================================================================
 * bsp_imu.c : BSP de l'IMU MPU-6050 (carte PAC-Man, bus I2C3)
 * ===================================================================== */
#include "bsp_imu.h"
#include "bsp_i2c.h"
#include "main.h"          /* HAL_Delay */

#define IMU_ADDR          0x68
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_INT_PIN_CFG   0x37
#define REG_INT_ENABLE    0x38
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

static int wr(uint8_t reg, uint8_t v) { return bsp_i2c3_write(IMU_ADDR, reg, &v, 1); }

int bsp_imu_init(void)
{
  uint8_t id = 0;
  if (bsp_i2c3_read(IMU_ADDR, REG_WHO_AM_I, &id, 1) != 0) return -1;
  if (id != 0x68) return -2;

  if (wr(REG_PWR_MGMT_1, 0x80)) return -1;     /* reset                          */
  HAL_Delay(100);
  if (wr(REG_PWR_MGMT_1, 0x01)) return -1;     /* reveil, horloge = PLL gyro X   */
  if (wr(REG_CONFIG,      0x03)) return -1;    /* DLPF 44 Hz -> base 1 kHz       */
  if (wr(REG_SMPLRT_DIV,  9))    return -1;    /* 1 kHz / (1 + 9) = 100 Hz       */
  if (wr(REG_GYRO_CONFIG, 0x08)) return -1;    /* +/-500 deg/s                   */
  if (wr(REG_ACCEL_CONFIG,0x00)) return -1;    /* +/-2 g                         */
  if (wr(REG_INT_PIN_CFG, 0x10)) return -1;    /* INT actif haut, efface a la lecture */
  if (wr(REG_INT_ENABLE,  0x01)) return -1;    /* INT a chaque nouvelle mesure   */
  HAL_Delay(20);
  return 0;
}

int bsp_imu_read(bsp_imu_raw_t *d)
{
  uint8_t b[14];
  if (bsp_i2c3_read(IMU_ADDR, REG_ACCEL_XOUT_H, b, 14) != 0) return -1;
  d->ax = (int16_t)((b[0]  << 8) | b[1]);
  d->ay = (int16_t)((b[2]  << 8) | b[3]);
  d->az = (int16_t)((b[4]  << 8) | b[5]);
  /* b[6..7] = temperature, non utilisee */
  d->gx = (int16_t)((b[8]  << 8) | b[9]);
  d->gy = (int16_t)((b[10] << 8) | b[11]);
  d->gz = (int16_t)((b[12] << 8) | b[13]);
  return 0;
}
