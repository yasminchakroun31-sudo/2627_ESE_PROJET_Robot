/* manual.c : pilotage de test depuis le shell */
#include "manual.h"

#include <stdio.h>

#include "bsp.h"
#include "robot_config.h"

void manual_init(manual_t *mn, app_timers_t *timers, int timer_id)
{
    mn->timers = timers;
    mn->timer_id = timer_id;
    mn->motion_id = 0;
}

void manual_enter(manual_t *mn)
{
    app_timer_stop(mn->timers, mn->timer_id);
    bsp_motion_stop();
}

void manual_drive(manual_t *mn, int8_t left_pct, int8_t right_pct, uint32_t now_ms)
{
    bsp_motion_drive(left_pct, right_pct);
    app_timer_start(mn->timers, mn->timer_id, now_ms + MANUAL_TIMEOUT_MS);   /* chien de garde */
}

void manual_move(manual_t *mn, int16_t mm)
{
    app_timer_stop(mn->timers, mn->timer_id);
    mn->motion_id = bsp_motion_move(mm, TRANSPORT_PCT);
}

void manual_turn(manual_t *mn, float deg)
{
    app_timer_stop(mn->timers, mn->timer_id);
    mn->motion_id = bsp_motion_turn(deg, TURN_PCT);
}

bool manual_handle_event(manual_t *mn, const app_event_t *evt, uint32_t now_ms)
{
    (void)now_ms;
    if (evt->type == EVT_TIMER && evt->data == mn->timer_id) {
        bsp_motion_stop();
        printf("[MANUAL] plus de commande : arret\r\n");
    } else if (evt->type == EVT_MOTION_DONE && (uint8_t)evt->data == mn->motion_id) {
        bsp_pose_t p = bsp_get_pose();
        printf("[MANUAL] mouvement termine : x=%d y=%d cap=%d\r\n",
               (int)p.x_mm, (int)p.y_mm, (int)p.theta_deg);
    }
    return false;
}

void manual_draw(const manual_t *mn)
{
    (void)mn;
    bsp_leds_set(LED_MAX / 2, LED_MAX / 2, LED_MAX / 2);     /* blanc */
}
