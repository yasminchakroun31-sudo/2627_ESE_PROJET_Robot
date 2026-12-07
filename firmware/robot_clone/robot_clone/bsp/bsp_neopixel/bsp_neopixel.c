/* bsp_neopixel.c : LEDs WS2812 sur TIM4_CH4 (PB9) en DMA */
#include "bsp_neopixel.h"
#include "main.h"
#include "tim.h"          /* htim4 */

#define RESET_SLOTS  50                       /* 50 x 1.25 us = 62 us a l'etat bas */
#define BUF_LEN      (NEOPIXEL_COUNT * 24 + RESET_SLOTS)

static uint8_t           rgb[NEOPIXEL_COUNT][3];
static uint16_t          pwm_buf[BUF_LEN];      /* DMA en demi-mots (cf. CubeMX) */
static volatile uint8_t  busy = 0;
static uint16_t          t0h, t1h;              /* largeur haute d'un bit 0 / 1  */

void bsp_neopixel_init(void)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1;   /* 213 ticks = 1.25 us */
  t0h = (uint16_t)(period * 32 / 100);                      /* ~0.40 us */
  t1h = (uint16_t)(period * 64 / 100);                      /* ~0.80 us */
  bsp_neopixel_fill(0, 0, 0);
  bsp_neopixel_show();
}

void bsp_neopixel_set(uint16_t i, uint8_t r, uint8_t g, uint8_t b)
{
  if (i >= NEOPIXEL_COUNT) return;
  rgb[i][0] = r; rgb[i][1] = g; rgb[i][2] = b;
}

void bsp_neopixel_fill(uint8_t r, uint8_t g, uint8_t b)
{
  for (uint16_t i = 0; i < NEOPIXEL_COUNT; i++) bsp_neopixel_set(i, r, g, b);
}

int bsp_neopixel_show(void)
{
  if (busy) return -1;

  uint16_t k = 0;
  for (uint16_t i = 0; i < NEOPIXEL_COUNT; i++)
  {
    uint32_t grb = ((uint32_t)rgb[i][1] << 16) | ((uint32_t)rgb[i][0] << 8) | rgb[i][2];
    for (int8_t bit = 23; bit >= 0; bit--)
      pwm_buf[k++] = (grb & (1UL << bit)) ? t1h : t0h;
  }
  while (k < BUF_LEN) pwm_buf[k++] = 0;        /* reset : ligne a 0 */

  busy = 1;
  if (HAL_TIM_PWM_Start_DMA(&htim4, TIM_CHANNEL_4, (uint32_t *)pwm_buf, BUF_LEN) != HAL_OK)
  {
    busy = 0;
    return -1;
  }
  return 0;
}

/* Fin du DMA : on arrete le timer (la sortie reste a 0 grace aux slots de reset) */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    HAL_TIM_PWM_Stop_DMA(htim, TIM_CHANNEL_4);
    busy = 0;
  }
}
