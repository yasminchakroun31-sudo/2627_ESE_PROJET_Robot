/*
 * mission.c : machine a etats de collecte des canettes.
 * Tous les reglages sont dans robot_config.h.
 */

#include "mission.h"

#include <stdio.h>
#include <math.h>

#include "robot_config.h"

#define DEG2RAD(d)  ((d) * (float)M_PI / 180.0f)
#define RAD2DEG(r)  ((r) * 180.0f / (float)M_PI)

static void go(mission_t *m, mission_state_t s, uint32_t now);

const char *mission_state_name(mission_state_t s)
{
    static const char *const names[] = {
        "SEARCH", "APPROACH", "IDENTIFY", "GRAB",
        "GO_TO_ZONE", "DROP", "BACK_OFF", "AVOID",
    };
    return (s <= MISSION_AVOID) ? names[s] : "?";
}

/* ---------------------------------------------------------------- Terrain */

static void zone_of(bsp_color_t c, float *x, float *y)
{
    switch (c) {
    case BSP_COLOR_RED:   *x = ZONE_RED_X_MM;   *y = ZONE_RED_Y_MM;   break;
    case BSP_COLOR_GREEN: *x = ZONE_GREEN_X_MM; *y = ZONE_GREEN_Y_MM; break;
    default:              *x = ZONE_BLUE_X_MM;  *y = ZONE_BLUE_Y_MM;  break;
    }
}

static bool in_zone(float x, float y, float zx, float zy)
{
    return fabsf(x - zx) < ZONE_HALF_MM && fabsf(y - zy) < ZONE_HALF_MM;
}

/* La canette vue a `dist` mm devant est-elle a ramasser ?
 * Non si elle est deja dans une zone de depot, ou si c'est en fait le mur. */
static bool can_is_valid(uint16_t dist)
{
    bsp_pose_t p = bsp_get_pose();
    float d  = dist + ROBOT_FRONT_MM;
    float cx = p.x_mm + d * cosf(DEG2RAD(p.theta_deg));
    float cy = p.y_mm + d * sinf(DEG2RAD(p.theta_deg));

    if (cx < WALL_MARGIN_MM || cx > ARENA_W_MM - WALL_MARGIN_MM ||
        cy < WALL_MARGIN_MM || cy > ARENA_H_MM - WALL_MARGIN_MM)
        return false;
    if (in_zone(cx, cy, ZONE_RED_X_MM,   ZONE_RED_Y_MM)   ||
        in_zone(cx, cy, ZONE_GREEN_X_MM, ZONE_GREEN_Y_MM) ||
        in_zone(cx, cy, ZONE_BLUE_X_MM,  ZONE_BLUE_Y_MM))
        return false;
    return true;
}

static float heading_to(float x, float y)
{
    bsp_pose_t p = bsp_get_pose();
    return RAD2DEG(atan2f(y - p.y_mm, x - p.x_mm));
}

static float distance_to(float x, float y)
{
    bsp_pose_t p = bsp_get_pose();
    return hypotf(x - p.x_mm, y - p.y_mm);
}

/* ---------------------------------------------------------------- Etats */

void mission_init(mission_t *m, app_timers_t *timers, int timer_id, int grip_timer_id)
{
    m->timers = timers;
    m->timer_id = timer_id;
    m->grip_timer_id = grip_timer_id;
    m->cans_sorted = 0;
    m->state = MISSION_SEARCH;
    m->step = 0;
    m->motion_id = 0;
    m->avoid_dir = 1;
    m->can_color = BSP_COLOR_NONE;
}

void mission_enter(mission_t *m, uint32_t now_ms)
{
    bsp_gripper_set_angle(GRIP_OPEN_DEG);
    go(m, MISSION_SEARCH, now_ms);
}

static bool motion_done(const mission_t *m, const app_event_t *evt)
{
    return evt->type == EVT_MOTION_DONE && (uint8_t)evt->data == m->motion_id;
}

static bool timer_fired(const app_event_t *evt, int id)
{
    return evt->type == EVT_TIMER && evt->data == id;
}

/* SEARCH, sous-etape 0 : tourner sur place un moment */
static void search_rotate(mission_t *m, uint32_t now)
{
    m->step = 0;
    bsp_motion_drive(-SEARCH_TURN_PCT, SEARCH_TURN_PCT);       /* tourne a gauche */
    app_timer_start(m->timers, m->timer_id, now + SEARCH_TURN_MS);
}

/* Actions d'entree de chaque etat */
static void go(mission_t *m, mission_state_t s, uint32_t now)
{
    m->state = s;
    m->step = 0;
    app_timer_stop(m->timers, m->timer_id);
    app_timer_stop(m->timers, m->grip_timer_id);
    printf("[MISSION] -> %s\r\n", mission_state_name(s));

    switch (s) {
    case MISSION_SEARCH:
        bsp_sensors_rearm();                    /* re-signale une canette deja en vue */
        search_rotate(m, now);
        break;

    case MISSION_APPROACH:
        bsp_motion_drive(APPROACH_PCT, APPROACH_PCT);
        app_timer_start(m->timers, m->timer_id, now + APPROACH_TIMEOUT_MS);
        break;

    case MISSION_IDENTIFY: {
        bsp_motion_stop();
        bsp_color_t c = bsp_get_color();        /* deja connue pendant l'approche ? */
        if (c == BSP_COLOR_RED || c == BSP_COLOR_GREEN || c == BSP_COLOR_BLUE) {
            m->can_color = c;
            go(m, MISSION_GRAB, now);
            return;
        }
        app_timer_start(m->timers, m->timer_id, now + IDENTIFY_TIMEOUT_MS);
        break;
    }

    case MISSION_GRAB:
        printf("[MISSION] canette %s\r\n", bsp_color_name(m->can_color));
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_CLOSED_DEG);
        app_timer_start(m->timers, m->grip_timer_id, now + GRAB_MS);
        break;

    case MISSION_GO_TO_ZONE: {
        float zx, zy;
        zone_of(m->can_color, &zx, &zy);
        m->motion_id = bsp_motion_turn_to(heading_to(zx, zy), TURN_PCT);   /* 1. s'orienter */
        app_timer_start(m->timers, m->timer_id, now + TRANSPORT_TIMEOUT_MS);
        break;
    }

    case MISSION_DROP:
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_OPEN_DEG);
        app_timer_start(m->timers, m->grip_timer_id, now + DROP_MS);
        break;

    case MISSION_BACK_OFF:
        m->motion_id = bsp_motion_move(-BACKOFF_MM, TRANSPORT_PCT);         /* 1. reculer */
        break;

    case MISSION_AVOID:
        m->motion_id = bsp_motion_move(-AVOID_BACK_MM, TRANSPORT_PCT);      /* 1. reculer */
        break;
    }
}

bool mission_handle_event(mission_t *m, const app_event_t *evt, uint32_t now)
{
    switch (m->state) {

    case MISSION_SEARCH:
        if (evt->type == EVT_CAN_SEEN) {
            if (can_is_valid((uint16_t)evt->data)) go(m, MISSION_APPROACH, now);
            else printf("[MISSION] objet ignore (zone ou mur)\r\n");
        } else if (m->step == 0 && timer_fired(evt, m->timer_id)) {
            /* assez tourne : avancer un peu, ou tourner d'un quart si un mur est devant */
            if (bsp_get_distance(BSP_TOF_FRONT) < WANDER_MM + OBSTACLE_MM) {
                m->step = 2;
                m->motion_id = bsp_motion_turn(90.0f, TURN_PCT);
            } else {
                m->step = 1;
                m->motion_id = bsp_motion_move(WANDER_MM, WANDER_PCT);
            }
        } else if (m->step != 0 && motion_done(m, evt)) {
            search_rotate(m, now);
        } else if (m->step == 1 && evt->type == EVT_OBSTACLE) {
            m->avoid_dir = (evt->data == BSP_TOF_LEFT) ? -1 : 1;
            go(m, MISSION_AVOID, now);
        }
        break;

    case MISSION_APPROACH:
        if (evt->type == EVT_CAN_IN_GRIPPER) {
            go(m, MISSION_IDENTIFY, now);
        } else if (m->step == 0 && evt->type == EVT_CAN_LOST) {
            /* la canette sort du champ du ToF en arrivant tout pres : on finit a l'aveugle */
            m->step = 1;
            m->motion_id = bsp_motion_move(BLIND_MM, APPROACH_PCT);
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_SEARCH, now);                 /* rien dans la pince */
        } else if (timer_fired(evt, m->timer_id)) {
            go(m, MISSION_SEARCH, now);
        }
        break;

    case MISSION_IDENTIFY:
        if (evt->type == EVT_COLOR &&
            (evt->data == BSP_COLOR_RED || evt->data == BSP_COLOR_GREEN || evt->data == BSP_COLOR_BLUE)) {
            m->can_color = (bsp_color_t)evt->data;
            go(m, MISSION_GRAB, now);
        } else if (timer_fired(evt, m->timer_id)) {
            printf("[MISSION] couleur non reconnue\r\n");
            m->avoid_dir = 1;
            go(m, MISSION_AVOID, now);
        }
        break;

    case MISSION_GRAB:
        if (timer_fired(evt, m->grip_timer_id)) go(m, MISSION_GO_TO_ZONE, now);
        break;

    case MISSION_GO_TO_ZONE:
        if (m->step == 0 && motion_done(m, evt)) {
            float zx, zy;
            zone_of(m->can_color, &zx, &zy);
            float d = distance_to(zx, zy) - CAN_HOLD_MM;   /* la canette arrive au centre */
            if (d < 10.0f) { go(m, MISSION_DROP, now); break; }
            m->step = 1;
            m->motion_id = bsp_motion_move((int16_t)d, TRANSPORT_PCT);      /* 2. avancer */
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_DROP, now);
        } else if (timer_fired(evt, m->timer_id)) {
            go(m, MISSION_DROP, now);
        }
        break;

    case MISSION_DROP:
        if (timer_fired(evt, m->grip_timer_id)) {
            m->cans_sorted++;
            printf("[MISSION] canette %s deposee (%u au total)\r\n",
                   bsp_color_name(m->can_color), m->cans_sorted);
            m->can_color = BSP_COLOR_NONE;
            go(m, MISSION_BACK_OFF, now);
        }
        break;

    case MISSION_BACK_OFF:
        if (m->step == 0 && motion_done(m, evt)) {
            m->step = 1;                                                    /* 2. vers le centre */
            m->motion_id = bsp_motion_turn_to(heading_to(ARENA_W_MM / 2.0f, ARENA_H_MM / 2.0f), TURN_PCT);
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_SEARCH, now);
        }
        break;

    case MISSION_AVOID:
        if (m->step == 0 && motion_done(m, evt)) {
            m->step = 1;                                                    /* 2. tourner */
            m->motion_id = bsp_motion_turn(m->avoid_dir * AVOID_TURN_DEG, TURN_PCT);
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_SEARCH, now);
        }
        break;
    }
    return false;
}

void mission_draw(const mission_t *m)
{
    const uint8_t B = LED_MAX;

    switch (m->state) {
    case MISSION_SEARCH:   bsp_leds_set(B / 3, B / 3, B / 3); break;   /* blanc  */
    case MISSION_APPROACH: bsp_leds_set(B, B, 0);             break;   /* jaune  */
    case MISSION_BACK_OFF: bsp_leds_set(0, B / 2, B / 2);     break;   /* cyan   */
    case MISSION_AVOID:    bsp_leds_set(B, 0, B);             break;   /* violet */
    default:                                                           /* couleur de la canette */
        switch (m->can_color) {
        case BSP_COLOR_RED:   bsp_leds_set(B, 0, 0); break;
        case BSP_COLOR_GREEN: bsp_leds_set(0, B, 0); break;
        case BSP_COLOR_BLUE:  bsp_leds_set(0, 0, B); break;
        default:              bsp_leds_set(B / 4, B / 4, B / 4); break;
        }
        break;
    }
}
