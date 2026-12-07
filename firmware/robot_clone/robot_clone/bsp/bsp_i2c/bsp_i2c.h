#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

/* =====================================================================
 * Bus I2C de la carte PAC-Man
 *   I2C3 (PC8 = SCL, PC9 = SDA) : 3 ToF VL53L0X, APDS-9960, MPU-6050
 *   I2C2 (PC4 = SCL, PA8 = SDA) : chargeur BQ25896, jauge BQ27220
 *
 * Un seul utilisateur par bus : la tache BSP (bsp.c). Pas de mutex.
 * I2C3 : transfert en DMA, la tache dort sur un semaphore jusqu'a la fin
 *        (avant le demarrage de FreeRTOS : transfert bloquant classique).
 * I2C2 : transfert bloquant (quelques octets par seconde).
 *
 * Toutes les fonctions renvoient 0 si OK, -1 si erreur.
 * ===================================================================== */

void bsp_i2c_init(void);     /* a appeler une fois, avant vTaskStartScheduler() */

int  bsp_i2c3_read (uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len);
int  bsp_i2c3_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len);

int  bsp_i2c2_read (uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len);
int  bsp_i2c2_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len);

#endif /* BSP_I2C_H */
