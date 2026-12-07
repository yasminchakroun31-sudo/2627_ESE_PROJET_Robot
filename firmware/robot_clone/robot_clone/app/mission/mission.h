#ifndef APP_MISSION_H_
#define APP_MISSION_H_

#include <stdbool.h>
#include <stdint.h>

#include "bsp.h"
#include "events.h"
#include "app_timers.h"

/*
 * MISSION -- collecte et tri des canettes, une a la fois (meme principe
 * que time_bomb_t du TD : init / enter / handle_event / draw).
 *
 *   SEARCH --(EVT_CAN_SEEN)--> APPROACH --(EVT_CAN_IN_GRIPPER)--> IDENTIFY
 *      ^                                                             |
 *      |                                                       (EVT_COLOR)
 *      |                                                             v
 *   BACK_OFF <--(timer)-- DROP <--(EVT_MOTION_DONE)-- GO_TO_ZONE <-- GRAB
 *
 *   AVOID : sortie de secours (obstacle, objet sans couleur) -> SEARCH
 *
 * Aucune attente bloquante : chaque attente arme un timer (EVT_TIMER) ou un
 * ordre de mouvement (EVT_MOTION_DONE).
 */

typedef enum {
    MISSION_SEARCH,
    MISSION_APPROACH,
    MISSION_IDENTIFY,
    MISSION_GRAB,
    MISSION_GO_TO_ZONE,
    MISSION_DROP,
    MISSION_BACK_OFF,
    MISSION_AVOID,
} mission_state_t;

typedef struct {
    mission_state_t state;
    uint8_t step;           /* sous-etape dans l'etat (rotation puis avance...)   */
    uint8_t motion_id;      /* ordre de mouvement dont on attend la fin          */
    int8_t  avoid_dir;      /* +1 : tourner a gauche pour eviter, -1 : a droite  */
    bsp_color_t can_color;  /* couleur de la canette transportee                 */
    uint16_t cans_sorted;

    app_timers_t *timers;
    int timer_id;           /* delais max de chaque etat */
    int grip_timer_id;      /* fermeture / ouverture de la pince */
} mission_t;

void mission_init(mission_t *m, app_timers_t *timers, int timer_id, int grip_timer_id);

/* (Re)demarre la collecte : pince ouverte, etat SEARCH. */
void mission_enter(mission_t *m, uint32_t now_ms);

/* Renvoie true si la mission doit rendre la main (pas utilise pour l'instant :
 * c'est l'app qui l'arrete, commande x ou securite). */
bool mission_handle_event(mission_t *m, const app_event_t *evt, uint32_t now_ms);

/* Couleur des NeoPixel selon l'etat. */
void mission_draw(const mission_t *m);

const char *mission_state_name(mission_state_t s);

#endif /* APP_MISSION_H_ */
