#ifndef ROBOT_MSGS_H
#define ROBOT_MSGS_H

#include <stdint.h>

/* Commande envoyée à la tâche moteurs */
typedef struct {
    int16_t speed_left;    /* -100..100 % */
    int16_t speed_right;   /* -100..100 % */
} MotorCmd_t;

/* Trame reçue de l'ESP32 */
typedef struct {
    uint8_t len;
    uint8_t data[32];
} EspFrame_t;

#endif /* ROBOT_MSGS_H */