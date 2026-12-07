#ifndef APP_MANUAL_H_
#define APP_MANUAL_H_

#include <stdbool.h>
#include <stdint.h>

#include "events.h"
#include "app_timers.h"

/*
 * MANUAL -- pilotage de test depuis le shell (commandes d, a, t).
 * Securite : en mode "drive", les moteurs s'arretent si aucune nouvelle
 * commande n'arrive pendant MANUAL_TIMEOUT_MS.
 */
typedef struct {
    app_timers_t *timers;
    int timer_id;
    uint8_t motion_id;
} manual_t;

void manual_init(manual_t *mn, app_timers_t *timers, int timer_id);
void manual_enter(manual_t *mn);

void manual_drive(manual_t *mn, int8_t left_pct, int8_t right_pct, uint32_t now_ms);
void manual_move(manual_t *mn, int16_t mm);
void manual_turn(manual_t *mn, float deg);

bool manual_handle_event(manual_t *mn, const app_event_t *evt, uint32_t now_ms);
void manual_draw(const manual_t *mn);

#endif /* APP_MANUAL_H_ */
