/* bsp_servo.c : servo de la pince sur TIM15_CH1 (PB14) */
#include "bsp_servo.h"
#include "main.h"
#include "tim.h"          /* htim15 */

#define SERVO_MIN_US  500
#define SERVO_MAX_US  2500

void bsp_servo_set_us(uint16_t us)
{
  if (us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, us);
}

void bsp_servo_set_angle(uint8_t deg)
{
  if (deg > 180) deg = 180;
  bsp_servo_set_us(SERVO_MIN_US + (uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US) / 180);
}

void bsp_servo_init(void)
{
  bsp_servo_set_us(1500);
  HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1);
}
