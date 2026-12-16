#ifndef BSP_NEOPIXEL_H
#define BSP_NEOPIXEL_H

#include <stdint.h>

/* LEDs WS2812 ("NeoPixel") : PB9 = TIM4_CH4 + DMA1_Channel1
 * TIM4 a 800 kHz (periode 213 ticks = 1.25 us), un bit WS2812 par periode.
 * Le buffer est envoye par DMA : le CPU ne fait rien pendant l'envoi. */

#define NEOPIXEL_COUNT  12     /* <-- nombre de LEDs sur ta barrette */

void bsp_neopixel_init(void);
void bsp_neopixel_set(uint16_t i, uint8_t r, uint8_t g, uint8_t b);
void bsp_neopixel_fill(uint8_t r, uint8_t g, uint8_t b);
int  bsp_neopixel_show(void);   /* 0 = envoi lance, -1 = envoi precedent pas fini */

#endif /* BSP_NEOPIXEL_H */
