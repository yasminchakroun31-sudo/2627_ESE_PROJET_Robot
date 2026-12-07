#ifndef BSP_GAUGE_H
#define BSP_GAUGE_H

#include <stdint.h>

/* Jauge de batterie BQ27220 : bus I2C2, adresse 0x55 */

typedef struct {
  uint16_t voltage_mv;    /* tension batterie                 */
  int16_t  current_ma;    /* > 0 en charge, < 0 en decharge    */
  uint8_t  soc_pct;       /* etat de charge 0..100 %          */
  int16_t  temp_dc;       /* temperature en dixiemes de degre */
} bsp_gauge_t;

int bsp_gauge_read(bsp_gauge_t *g);   /* 0 = OK, -1 = pas de reponse */

#endif /* BSP_GAUGE_H */
