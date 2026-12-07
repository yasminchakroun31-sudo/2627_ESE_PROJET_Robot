#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>

/* Servo de la pince (MG996R) : PB14 = TIM15_CH1
 * TIM15 : prescaler 169 -> 1 tick = 1 us, periode 20000 us (50 Hz) */

void bsp_servo_init(void);                 /* demarre la PWM, position 90 deg */
void bsp_servo_set_us(uint16_t us);        /* largeur d'impulsion 500..2500 us */
void bsp_servo_set_angle(uint8_t deg);     /* 0..180 deg                       */

#endif /* BSP_SERVO_H */
