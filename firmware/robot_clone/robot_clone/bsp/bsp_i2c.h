#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

/* Bus I2C3 de la carte PAC-Man (PC8 = SCL, PC9 = SDA), partagé par
   les 3 ToF VL53L0X et l'APDS-9960.
   Plus tard (FreeRTOS) : c'est ici qu'on ajoutera le mutex du bus. */

void bsp_i2c3_init (void);   /* active les pull-ups internes sur PC8/PC9 */
int  bsp_i2c3_read (uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len);        /* 0 = OK */
int  bsp_i2c3_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len);  /* 0 = OK */

#endif /* BSP_I2C_H */
