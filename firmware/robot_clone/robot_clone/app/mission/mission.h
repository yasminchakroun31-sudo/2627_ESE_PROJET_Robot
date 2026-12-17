#ifndef APP_MISSION_H_
#define APP_MISSION_H_

#include <stdbool.h>
#include <stdint.h>

#include "bsp.h"
#include "events.h"
#include "app_timers.h"

/*
 * MISSION v5 -- collecte et tri des canettes, une a la fois.
 *
 *  CALIBRATE : verifie le sens des encodeurs (le robot avance de ~3 cm).
 *  SCAN      : 1 tour sur place (2 au maximum si rien n'est vu) ; la BSP note
 *              la position de chaque canette sur le terrain -> liste `targets`.
 *  GOTO      : va vers la canette connue la plus proche (s'oriente, avance).
 *  ACQUIRE   : petit balayage gauche/droite pour la retrouver avec le ToF.
 *  APPROACH  : avance droit dessus jusqu'a "canette a l'entree de la pince".
 *  FINAL     : avance lente, pince ouverte, jusqu'a ce que l'APDS la voie.
 *              Si l'APDS ne la voit pas : on NE FERME PAS, on recule, on reessaie.
 *  GRAB      : fermeture LENTE de la pince, puis verification (APDS).
 *              Pince vide -> RELEASE : on rouvre tout de suite et on continue.
 *  IDENTIFY  : couleur (souvent deja lue pendant FINAL).
 *  GO_TO_ZONE, DROP, BACK_OFF : depot puis canette suivante de la liste.
 *  PATROL    : plus de canette connue -> lignes droites a travers le terrain
 *              (le ToF continue de chercher), un seul tour de scan de temps en temps.
 *  AVOID     : obstacle ou roues bloquees -> recule, tourne, reprend.
 */

typedef enum {
    MISSION_CALIBRATE,
    MISSION_SCAN,
    MISSION_GOTO,
    MISSION_ACQUIRE,
    MISSION_APPROACH,
    MISSION_FINAL,
    MISSION_GRAB,
    MISSION_IDENTIFY,
    MISSION_GO_TO_ZONE,
    MISSION_DROP,
    MISSION_BACK_OFF,
    MISSION_PATROL,
    MISSION_AVOID,
    MISSION_RELEASE,
} mission_state_t;

#define MISSION_MAX_TARGETS  10

typedef struct {
    float x_mm, y_mm;
} mission_target_t;

typedef struct {
    mission_state_t state;
    uint8_t step;              /* sous-etape dans l'etat                             */
    uint8_t motion_id;         /* ordre de mouvement dont on attend la fin          */
    int8_t  avoid_dir;         /* +1 : tourner a gauche pour eviter, -1 : a droite  */
    bool    holding;           /* une canette est dans la pince                     */
    bool    forget_on_release; /* RELEASE : oublier la canette (couleur inconnue)   */
    uint8_t tries;             /* essais sur la canette en cours                    */
    uint8_t scans;             /* tours de scan faits sans rien trouver             */
    uint8_t patrol_legs;       /* lignes droites de patrouille                      */
    bsp_color_t can_color;     /* couleur de la canette transportee                 */
    uint16_t cans_sorted;

    mission_target_t targets[MISSION_MAX_TARGETS];   /* canettes connues (terrain) */
    uint8_t n_targets;
    int8_t  cur;               /* indice de la canette visee, -1 = aucune           */

    app_timers_t *timers;
    int timer_id;              /* delais de chaque etat */
    int grip_timer_id;         /* fermeture / ouverture de la pince */
} mission_t;

void mission_init(mission_t *m, app_timers_t *timers, int timer_id, int grip_timer_id);
void mission_enter(mission_t *m, uint32_t now_ms);
void mission_exit(mission_t *m);
bool mission_handle_event(mission_t *m, const app_event_t *evt, uint32_t now_ms);
void mission_draw(const mission_t *m);
const char *mission_state_name(mission_state_t s);

#endif /* APP_MISSION_H_ */
