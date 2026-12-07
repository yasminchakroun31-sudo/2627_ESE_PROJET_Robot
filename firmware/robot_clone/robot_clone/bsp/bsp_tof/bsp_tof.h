#ifndef BSP_TOF_H
#define BSP_TOF_H

#include <stdint.h>

#define BSP_TOF_NB      3
#define BSP_TOF_ERROR   0xFFFF      /* capteur absent ou mesure impossible */
#define BSP_TOF_MAX_MM  2000        /* au-dela : considere comme "rien devant" */
#define BSP_TOF_FAR     BSP_TOF_MAX_MM

/* Allume les 3 ToF un par un, leur donne les adresses 0x30 / 0x31 / 0x32
   et les initialise complètement (réglages d'usine + calibrations),
   puis les lance en mesure continue.
   Renvoie le nombre de ToF prêts (0 à 3). */
uint8_t  bsp_tof_init(void);

/* 1 si le ToF n° id (0, 1 ou 2) est prêt, 0 sinon. */
uint8_t  bsp_tof_is_ready(uint8_t id);

/* Non bloquant (a utiliser dans les taches) : renvoie 1 et ecrit la distance
   en mm si une nouvelle mesure est prete, 0 sinon. BSP_TOF_FAR = rien devant. */
uint8_t  bsp_tof_poll(uint8_t id, uint16_t *mm);

/* Bloquant (tests) : attend la prochaine mesure, BSP_TOF_ERROR si echec. */
uint16_t bsp_tof_read_mm(uint8_t id);

#endif /* BSP_TOF_H */
