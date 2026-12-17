/*
 * events.h : evenements recus par l'app (objet actif).
 * Postes par la BSP (taches BSP et MOTION, ISR USART1) et par app_timers.
 */

#ifndef APP_EVENTS_H_
#define APP_EVENTS_H_

#include <stdint.h>

typedef enum {
    EVT_BSP_READY,       /* capteurs initialises, gyro calibre                   */
    EVT_CAN_SEEN,        /* data : distance (mm) vue par le ToF du milieu        */
    EVT_CAN_LOST,
    EVT_CAN_CLOSE,       /* data : distance (mm) : canette a l'entree de la pince */        /* data : distance (mm)                                  */
    EVT_OBSTACLE,        /* data : ToF le plus proche (bsp_tof_pos_t)             */
    EVT_CAN_IN_GRIPPER,  /* data : proximite APDS                                 */
    EVT_COLOR,           /* data : couleur confirmee (bsp_color_t)                */
    EVT_MOTION_DONE,     /* data : numero de l'ordre de mouvement termine         */
    EVT_MOTOR_FAULT,
    EVT_STALL,           /* roues bloquees (encodeurs immobiles) : bordure basse  */
    EVT_GRIPPER_EMPTY,   /* pince fermee mais plus de canette devant l'APDS       */     /* defaut du DRV8833                                     */
    EVT_BATTERY_LOW,     /* data : tension (mV)                                   */
    EVT_TIMER,           /* data : timer id                                       */
    EVT_VCP_RX,          /* data : caractere recu sur la console (USART1)         */
} app_event_type_t;

typedef struct {
    app_event_type_t type;
    int32_t data;
} app_event_t;

#endif /* APP_EVENTS_H_ */
