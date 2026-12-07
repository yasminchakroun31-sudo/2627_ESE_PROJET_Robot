#ifndef BSP_TOF_H
#define BSP_TOF_H

#include <stdint.h>

#define BSP_TOF_NB      3
#define BSP_TOF_ERROR   0xFFFF      /* capteur absent ou mesure impossible */

/* Allume les 3 ToF un par un, leur donne les adresses 0x30 / 0x31 / 0x32
   et les initialise complètement (réglages d'usine + calibrations).
   Renvoie le nombre de ToF prêts (0 à 3). */
uint8_t  bsp_tof_init(void);

/* 1 si le ToF n° id (0, 1 ou 2) est prêt, 0 sinon. */
uint8_t  bsp_tof_is_ready(uint8_t id);

/* Mesure la distance du ToF n° id, en mm (BSP_TOF_ERROR si erreur). */
uint16_t bsp_tof_read_mm(uint8_t id);

#endif /* BSP_TOF_H */
