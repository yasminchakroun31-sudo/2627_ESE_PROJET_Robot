/* =====================================================================
 * bsp_motors.c : BSP des 2 moteurs (DRV8833) et de leurs encodeurs
 * Carte PAC-Man :
 *   Moteur A (M2) : IN1 = PB4 (TIM3_CH1), IN2 = PB5 (TIM3_CH2)
 *                   encodeur PA15 / PB3 (TIM2, mode encodeur, 32 bits)
 *   Moteur B (M1) : IN1 = PC1 (TIM1_CH2), IN2 = PC0 (TIM1_CH1)
 *                   encodeur PC6 / PC7 (TIM8, mode encodeur, 16 bits)
 *   MOTOR_SLEEP = PA6 (1 = actif), MOTOR_FAULT = PC5 (0 = défaut)
 *
 * DRV8833 : IN1 = PWM, IN2 = 0 -> avant ; IN1 = 0, IN2 = PWM -> arrière
 *           IN1 = IN2 = 1 -> frein ; IN1 = IN2 = 0 -> roue libre
 * ===================================================================== */
#include "bsp_motors.h"
#include "main.h"
#include "tim.h"        /* htim1, htim2, htim3, htim8 */

typedef struct {
  TIM_HandleTypeDef *htim;
  uint32_t ch_in1;
  uint32_t ch_in2;
} pwm_pair_t;

static const pwm_pair_t pwm[2] = {
  [MOTOR_A] = { &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2 },
  [MOTOR_B] = { &htim1, TIM_CHANNEL_2, TIM_CHANNEL_1 },
};

/* Encodeur B : TIM8 n'a que 16 bits -> on accumule les variations */
static int32_t  enc_b_total = 0;
static uint16_t enc_b_last  = 0;

void bsp_motors_enable(uint8_t on)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint8_t bsp_motors_fault(void)
{
  return HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_5) == GPIO_PIN_RESET;
}

void bsp_motors_init(void)
{
  for (int m = 0; m < 2; m++)
  {
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in1, 0);
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in2, 0);
    HAL_TIM_PWM_Start(pwm[m].htim, pwm[m].ch_in1);
    HAL_TIM_PWM_Start(pwm[m].htim, pwm[m].ch_in2);
  }

  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim8, 0);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
  enc_b_total = 0;
  enc_b_last  = 0;

  bsp_motors_enable(1);
}

void bsp_motors_set(bsp_motor_id_t m, int8_t speed)
{
  if (m > MOTOR_B) return;
  if (speed >  100) speed =  100;
  if (speed < -100) speed = -100;

  /* Zone morte : sous ce % la roue ne demarre pas (5 V). Une valeur par moteur. */
  static const uint8_t deadband[2] = { [MOTOR_A] = 40, [MOTOR_B] = 40 };

  /* ARR lu dans le timer : marche quelle que soit la fréquence PWM choisie */
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(pwm[m].htim);
  int32_t  mag = (speed >= 0) ? speed : -speed;
  if (mag > 0) mag = deadband[m] + mag * (100 - deadband[m]) / 100;
  uint32_t duty = (uint32_t)(mag * (arr + 1) / 100);

  if (speed >= 0) {                                   /* avant (ou arrêt)  */
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in2, 0);
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in1, duty);
  } else {                                            /* arrière           */
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in1, 0);
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in2, duty);
  }
}

void bsp_motors_brake(void)
{
  for (int m = 0; m < 2; m++)
  {
    uint32_t full = __HAL_TIM_GET_AUTORELOAD(pwm[m].htim) + 1;   /* 100 % */
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in1, full);
    __HAL_TIM_SET_COMPARE(pwm[m].htim, pwm[m].ch_in2, full);
  }
}

int32_t bsp_encoder_get(bsp_motor_id_t m)
{
  if (m == MOTOR_A)
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim2);        /* 32 bits signé */

  uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  enc_b_total += (int16_t)(now - enc_b_last);             /* gère le débordement */
  enc_b_last = now;
  return enc_b_total;
}
