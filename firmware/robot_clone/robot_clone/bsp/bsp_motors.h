#ifndef BSP_MOTORS_H
#define BSP_MOTORS_H

#include <stdint.h>

/* Moteur A = connecteur M2, moteur B = connecteur M1 (carte PAC-Man).
   Gauche / droite : à définir une fois les moteurs montés sur le robot. */
typedef enum { MOTOR_A = 0, MOTOR_B = 1 } bsp_motor_id_t;

void    bsp_motors_init(void);                          /* PWM + encodeurs + DRV8833 réveillé */
void    bsp_motors_set(bsp_motor_id_t m, int8_t speed); /* -100..+100 % (signe = sens)       */
void    bsp_motors_brake(void);                         /* frein des 2 moteurs               */
void    bsp_motors_enable(uint8_t on);                  /* 1 = DRV8833 actif, 0 = veille      */
uint8_t bsp_motors_fault(void);                         /* 1 = défaut (surintensité, chaleur) */

/* Nombre de ticks d'encodeur depuis bsp_motors_init() (signé). */
int32_t bsp_encoder_get(bsp_motor_id_t m);

#endif /* BSP_MOTORS_H */
