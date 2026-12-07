/* bsp_i2c.c : accès au bus I2C3 de la carte PAC-Man */
#include "bsp_i2c.h"
#include "main.h"
#include "i2c.h"          /* hi2c3 */

#define I2C_TIMEOUT_MS  100

void bsp_i2c3_init(void)
{
  /* Pull-ups internes : les résistances R2/R13 de la carte ne sont pas effectives */
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_AF_OD;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF8_I2C3;
  HAL_GPIO_Init(GPIOC, &g);
}

int bsp_i2c3_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
  return (HAL_I2C_Mem_Read(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                           data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

int bsp_i2c3_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len)
{
  return (HAL_I2C_Mem_Write(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            (uint8_t *)data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}
