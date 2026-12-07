/*
 * app.h : l'app du robot PAC-Man, un objet actif (comme dans le TD).
 */

#ifndef APP_APP_H_
#define APP_APP_H_

#include <stdbool.h>

#include "events.h"

/* Fonction a appeler dans le main, avant vTaskStartScheduler() et APRES
 * bsp_init() / bsp_init_motion(). L'app cree sa file d'evenements et sa
 * propre tache. La priorite est choisie par le main. */
void app_init(unsigned int task_priority);

/* Seul point d'entree vers la file (privee) de l'app. Ne bloque jamais
 * (timeout 0) : renvoie false si la file est pleine.
 * - app_post_event          : depuis une tache (BSP, MOTION, timers)
 * - app_post_event_from_isr : depuis une interruption (USART1) */
bool app_post_event(app_event_t evt);
bool app_post_event_from_isr(app_event_t evt);

#endif /* APP_APP_H_ */
