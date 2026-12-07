#ifndef BSP_ESP32_H
#define BSP_ESP32_H

#include <stdint.h>

/* Liaison ESP32 : USART3 (PB10 = TX vers l'ESP32, PB11 = RX), 115200 8N1.
 * Pas encore utilisee par le robot : seulement l'envoi, pour les tests.
 * La reception (DMA + IDLE) sera ajoutee quand le role de l'ESP32 sera fixe. */

int bsp_esp32_send(const char *text);   /* 0 = OK, -1 = erreur */

#endif /* BSP_ESP32_H */
