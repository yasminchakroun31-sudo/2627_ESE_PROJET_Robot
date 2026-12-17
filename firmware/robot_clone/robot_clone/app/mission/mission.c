/*
 * mission.c : machine a etats de collecte des canettes (v5).
 * Tous les reglages sont dans robot_config.h.
 *
 * Idee generale :
 *  - au depart, le robot fait UN tour sur place (deux au maximum) et note la
 *    position de chaque canette vue sur le terrain ;
 *  - il va ensuite de canette en canette, la plus proche d'abord, sans
 *    retourner sur lui-meme ;
 *  - la pince ne se ferme que si l'APDS voit la canette au fond de la pince,
 *    elle se ferme lentement, et se rouvre tout de suite si elle est vide.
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
        "CALIBRATE", "SCAN", "GOTO", "ACQUIRE", "APPROACH", "FINAL", "GRAB",
        "IDENTIFY", "GO_TO_ZONE", "DROP", "BACK_OFF", "PATROL", "AVOID", "RELEASE",
    };
    return (s <= MISSION_RELEASE) ? names[s] : "?";
}

/* ======================================================================== */
/*                                  Terrain                                  */
/* ======================================================================== */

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

/* Une canette a (x, y) est-elle a ramasser ? (filtre seulement si ARENA_FILTER) */
static bool target_is_valid(float x, float y)
{
#if ARENA_FILTER
    if (x < WALL_MARGIN_MM || x > ARENA_W_MM - WALL_MARGIN_MM ||
        y < WALL_MARGIN_MM || y > ARENA_H_MM - WALL_MARGIN_MM)
        return false;
    if (in_zone(x, y, ZONE_RED_X_MM,   ZONE_RED_Y_MM)   ||
        in_zone(x, y, ZONE_GREEN_X_MM, ZONE_GREEN_Y_MM) ||
        in_zone(x, y, ZONE_BLUE_X_MM,  ZONE_BLUE_Y_MM))
        return false;
#else
    (void)x; (void)y; (void)in_zone;
#endif
    return true;
}

/* Canette vue a `dist` mm devant maintenant */
static bool seen_is_valid(uint16_t dist)
{
    bsp_pose_t p = bsp_get_pose();
    float d = dist + ROBOT_FRONT_MM;
    return target_is_valid(p.x_mm + d * cosf(DEG2RAD(p.theta_deg)),
                           p.y_mm + d * sinf(DEG2RAD(p.theta_deg)));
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

/* Distance libre devant le robot selon `heading` avant d'approcher un bord */
static float free_distance(float heading)
{
    bsp_pose_t p = bsp_get_pose();
    float c = cosf(DEG2RAD(heading)), s = sinf(DEG2RAD(heading));
    float d = 0.0f;
    while (d < PATROL_MM) {
        float x = p.x_mm + (d + 50.0f) * c, y = p.y_mm + (d + 50.0f) * s;
        if (x < FENCE_MM || x > ARENA_W_MM - FENCE_MM || y < FENCE_MM || y > ARENA_H_MM - FENCE_MM)
            break;
        d += 50.0f;
    }
    return d;
}

/* ======================================================================== */
/*                         Liste des canettes connues                        */
/* ======================================================================== */

static void forget_current(mission_t *m)
{
    if (m->cur < 0 || m->cur >= m->n_targets) { m->cur = -1; return; }
    m->targets[m->cur] = m->targets[m->n_targets - 1];
    m->n_targets--;
    m->cur = -1;
}

static void add_target(mission_t *m, float x, float y)
{
    /* jamais en dehors de la table (pieds de chaise, mur de la salle...) */
    if (x < 60.0f || x > ARENA_W_MM - 60.0f || y < 60.0f || y > ARENA_H_MM - 60.0f) return;
    if (!target_is_valid(x, y)) return;
    for (uint8_t i = 0; i < m->n_targets; i++)          /* deja connue ? */
        if (hypotf(x - m->targets[i].x_mm, y - m->targets[i].y_mm) < 200.0f) return;
    if (m->n_targets < MISSION_MAX_TARGETS) {
        m->targets[m->n_targets].x_mm = x;
        m->targets[m->n_targets].y_mm = y;
        m->n_targets++;
    }
}

/* Aller a la canette connue la plus proche, sinon patrouiller */
static void next_target(mission_t *m, uint32_t now)
{
    m->cur = -1;
    float best = 1e9f;
    for (uint8_t i = 0; i < m->n_targets; i++) {
        float d = distance_to(m->targets[i].x_mm, m->targets[i].y_mm);
        if (d < best) { best = d; m->cur = (int8_t)i; }
    }
    m->tries = 0;
    if (m->cur >= 0) {
        printf("[MISSION] canette suivante : x=%d y=%d (%d mm)\r\n",
               (int)m->targets[m->cur].x_mm, (int)m->targets[m->cur].y_mm, (int)best);
        go(m, MISSION_GOTO, now);
    } else {
        go(m, MISSION_PATROL, now);
    }
}

/* Un essai de plus sur la canette visee ; trop d'essais -> la suivante */
static bool give_up(mission_t *m)
{
    if (++m->tries <= MAX_TRIES) return false;
    printf("[MISSION] abandon de cette canette\r\n");
    forget_current(m);
    return true;
}

/* ======================================================================== */
/*                                  Outils                                   */
/* ======================================================================== */

static bool motion_done(const mission_t *m, const app_event_t *evt)
{
    return evt->type == EVT_MOTION_DONE && (uint8_t)evt->data == m->motion_id;
}

static bool timer_fired(const app_event_t *evt, int id)
{
    return evt->type == EVT_TIMER && evt->data == id;
}

static void set_holding(mission_t *m, bool holding)
{
    m->holding = holding;
    bsp_sensors_set_holding(holding);   /* la BSP ignore alors le ToF du milieu */
}

static int8_t dir_away_from(int32_t side, int8_t fallback)
{
    if (side == BSP_TOF_LEFT)  return -1;    /* obstacle a gauche : tourner a droite */
    if (side == BSP_TOF_RIGHT) return +1;
    return fallback;
}

static bool valid_color(bsp_color_t c)
{
    return c == BSP_COLOR_RED || c == BSP_COLOR_GREEN || c == BSP_COLOR_BLUE;
}

/* ======================================================================== */
/*                                   Init                                    */
/* ======================================================================== */

void mission_init(mission_t *m, app_timers_t *timers, int timer_id, int grip_timer_id)
{
    m->timers = timers;
    m->timer_id = timer_id;
    m->grip_timer_id = grip_timer_id;
    m->cans_sorted = 0;
    m->state = MISSION_CALIBRATE;
    m->step = 0;
    m->motion_id = 0;
    m->avoid_dir = 1;
    m->holding = false;
    m->forget_on_release = false;
    m->tries = 0;
    m->scans = 0;
    m->patrol_legs = 0;
    m->can_color = BSP_COLOR_NONE;
    m->n_targets = 0;
    m->cur = -1;
}

void mission_enter(mission_t *m, uint32_t now_ms)
{
    static bool calibrated = false;

    bsp_gripper_set_angle(GRIP_OPEN_DEG);
    set_holding(m, false);
    m->n_targets = 0;
    m->cur = -1;
    m->scans = 0;
    if (!calibrated) {
        calibrated = true;
        go(m, MISSION_CALIBRATE, now_ms);       /* une seule fois apres le reset */
    } else {
        go(m, MISSION_SCAN, now_ms);
    }
}

void mission_exit(mission_t *m)
{
    app_timer_stop(m->timers, m->timer_id);
    app_timer_stop(m->timers, m->grip_timer_id);
    set_holding(m, false);
    m->can_color = BSP_COLOR_NONE;
}

/* ======================================================================== */
/*                           Entree dans un etat                             */
/* ======================================================================== */

static void go(mission_t *m, mission_state_t s, uint32_t now)
{
    m->state = s;
    m->step = 0;
    app_timer_stop(m->timers, m->timer_id);
    app_timer_stop(m->timers, m->grip_timer_id);
    printf("[MISSION] -> %s\r\n", mission_state_name(s));

    switch (s) {
    case MISSION_CALIBRATE:
        m->motion_id = bsp_motion_calibrate();
        break;

    case MISSION_SCAN:
        bsp_scan_start();
        m->motion_id = bsp_motion_spin(360.0f, SCAN_PCT);
        break;

    case MISSION_GOTO: {
        mission_target_t *t = &m->targets[m->cur];
        m->motion_id = bsp_motion_turn_to(heading_to(t->x_mm, t->y_mm), TURN_PCT);  /* 1. s'orienter */
        app_timer_start(m->timers, m->timer_id, now + GOTO_TIMEOUT_MS);
        break;
    }

    case MISSION_ACQUIRE:
        if (bsp_can_in_view()) { go(m, MISSION_APPROACH, now); return; }
        bsp_sensors_rearm();                                   /* re-signale une canette en vue */
        m->motion_id = bsp_motion_turn(ACQUIRE_DEG, SCAN_PCT); /* 1. un peu a gauche */
        break;

    case MISSION_APPROACH: {
        uint16_t d = bsp_get_distance(BSP_TOF_FRONT);
        if (d > CAN_DETECT_MM) d = CAN_DETECT_MM;
        m->motion_id = bsp_motion_move((int16_t)(d + 40), APPROACH_PCT);
        app_timer_start(m->timers, m->timer_id, now + APPROACH_TIMEOUT_MS);
        break;
    }

    case MISSION_FINAL:
        bsp_gripper_set_angle(GRIP_OPEN_DEG);
        m->motion_id = bsp_motion_move(FINAL_MM, FINAL_PCT);
        app_timer_start(m->timers, m->timer_id, now + 3000);
        break;

    case MISSION_GRAB: {
        bsp_motion_stop();
        bsp_color_t c = bsp_get_color();            /* souvent deja lue pendant FINAL */
        m->can_color = valid_color(c) ? c : BSP_COLOR_NONE;
        bsp_gripper_move(GRIP_CLOSED_DEG, GRIP_CLOSE_MS);       /* fermeture LENTE */
        app_timer_start(m->timers, m->grip_timer_id, now + GRIP_CLOSE_MS + GRIP_SETTLE_MS);
        break;
    }

    case MISSION_IDENTIFY: {
        bsp_color_t c = bsp_get_color();
        if (valid_color(c)) {
            m->can_color = c;
            printf("[MISSION] canette %s\r\n", bsp_color_name(c));
            go(m, MISSION_GO_TO_ZONE, now);
            return;
        }
        app_timer_start(m->timers, m->timer_id, now + IDENTIFY_TIMEOUT_MS);
        break;
    }

    case MISSION_GO_TO_ZONE: {
        float zx, zy;
        zone_of(m->can_color, &zx, &zy);
        if (distance_to(zx, zy) < ZONE_HALF_MM) { go(m, MISSION_DROP, now); return; }
        m->motion_id = bsp_motion_turn_to(heading_to(zx, zy), TURN_PCT);   /* 1. s'orienter */
        app_timer_start(m->timers, m->timer_id, now + TRANSPORT_TIMEOUT_MS);
        break;
    }

    case MISSION_DROP:
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_OPEN_DEG);
        set_holding(m, false);
        app_timer_start(m->timers, m->grip_timer_id, now + DROP_MS);
        break;

    case MISSION_BACK_OFF:
        m->motion_id = bsp_motion_move(-BACKOFF_MM, TRANSPORT_PCT);
        break;

    case MISSION_PATROL: {
        /* direction : vers le centre du terrain, decalee a chaque ligne */
        static const float offsets[] = { 0.0f, 100.0f, -100.0f, 160.0f };
        float h = heading_to(ARENA_W_MM / 2.0f, ARENA_H_MM / 2.0f);
        for (int k = 0; k < 4; k++) {
            float hh = h + offsets[(m->patrol_legs + k) % 4];
            if (free_distance(hh) >= 200.0f) { h = hh; break; }
        }
        m->motion_id = bsp_motion_turn_to(h, TURN_PCT);                    /* 1. s'orienter */
        break;
    }

    case MISSION_AVOID:
        m->motion_id = bsp_motion_move(-AVOID_BACK_MM, TRANSPORT_PCT);     /* 1. reculer */
        break;

    case MISSION_RELEASE:
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_OPEN_DEG);       /* ouverture IMMEDIATE */
        set_holding(m, false);
        m->can_color = BSP_COLOR_NONE;
        app_timer_start(m->timers, m->grip_timer_id, now + RELEASE_MS);
        break;
    }
}

/* ======================================================================== */
/*                               Evenements                                  */
/* ======================================================================== */

bool mission_handle_event(mission_t *m, const app_event_t *evt, uint32_t now)
{
    switch (m->state) {

    case MISSION_CALIBRATE:
        if (motion_done(m, evt)) {
            bsp_set_pose(START_X_MM, START_Y_MM, START_THETA_DEG);
            go(m, MISSION_SCAN, now);
        }
        break;

    case MISSION_SCAN:
        if (motion_done(m, evt)) {
            bsp_target_t found[MISSION_MAX_TARGETS];
            uint8_t n = bsp_scan_stop(found, MISSION_MAX_TARGETS);
            for (uint8_t i = 0; i < n; i++) {
                printf("[MISSION] scan : canette en x=%d y=%d (vue %u fois)\r\n",
                       (int)found[i].x_mm, (int)found[i].y_mm, found[i].hits);
                add_target(m, found[i].x_mm, found[i].y_mm);
            }
            printf("[MISSION] scan termine : %u canette(s) connue(s)\r\n", m->n_targets);
            if (m->n_targets > 0) {
                m->scans = 0;
                next_target(m, now);
            } else if (++m->scans < SCAN_TURNS_MAX) {
                go(m, MISSION_SCAN, now);           /* 2e tour au maximum */
            } else {
                m->scans = 0;
                go(m, MISSION_PATROL, now);
            }
        }
        break;

    case MISSION_GOTO:
        if (m->step == 0 && motion_done(m, evt)) {
            if (bsp_can_in_view()) { go(m, MISSION_APPROACH, now); break; }
            mission_target_t *t = &m->targets[m->cur];
            float d = distance_to(t->x_mm, t->y_mm) - ROBOT_FRONT_MM - GOTO_STOP_MM;
            if (d < 50.0f) { go(m, MISSION_ACQUIRE, now); break; }
            m->step = 1;
            bsp_sensors_rearm();
            m->motion_id = bsp_motion_move((int16_t)d, GOTO_PCT);             /* 2. avancer */
        } else if (evt->type == EVT_CAN_SEEN && seen_is_valid((uint16_t)evt->data)) {
            go(m, MISSION_APPROACH, now);           /* le ToF la voit : on y va droit */
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_ACQUIRE, now);
        } else if ((m->step == 1 && evt->type == EVT_OBSTACLE) || evt->type == EVT_STALL) {
            if (evt->type == EVT_OBSTACLE) m->avoid_dir = dir_away_from(evt->data, m->avoid_dir);
            if (give_up(m)) m->cur = -1;
            go(m, MISSION_AVOID, now);
        } else if (timer_fired(evt, m->timer_id)) {
            go(m, MISSION_ACQUIRE, now);
        }
        break;

    case MISSION_ACQUIRE:
        if (evt->type == EVT_CAN_SEEN && seen_is_valid((uint16_t)evt->data)) {
            go(m, MISSION_APPROACH, now);
        } else if (motion_done(m, evt)) {
            if (m->step == 0) {
                m->step = 1;
                m->motion_id = bsp_motion_turn(-2.0f * ACQUIRE_DEG, SCAN_PCT); /* 2. a droite */
            } else if (m->step == 1) {
                m->step = 2;
                m->motion_id = bsp_motion_turn(ACQUIRE_DEG, SCAN_PCT);         /* 3. au centre */
            } else {
                printf("[MISSION] canette introuvable ici\r\n");
                forget_current(m);
                next_target(m, now);
            }
        }
        break;

    case MISSION_APPROACH:
        /* L'APDS est ignore ici : la pince ne peut pas se fermer avant que le ToF
         * ait confirme que la canette est a l'entree de la pince. */
        if (evt->type == EVT_CAN_CLOSE) {
            printf("[MISSION] canette a l'entree de la pince (%ld mm)\r\n", (long)evt->data);
            go(m, MISSION_FINAL, now);
        } else if (evt->type == EVT_OBSTACLE || evt->type == EVT_STALL) {
            /* objet large ou blocage : ce n'est pas une canette seule */
            if (evt->type == EVT_OBSTACLE) m->avoid_dir = dir_away_from(evt->data, m->avoid_dir);
            forget_current(m);
            go(m, MISSION_AVOID, now);
        } else if (evt->type == EVT_CAN_LOST) {
            printf("[MISSION] canette perdue\r\n");
            if (give_up(m)) next_target(m, now);
            else            go(m, MISSION_ACQUIRE, now);
        } else if (motion_done(m, evt)) {
            go(m, MISSION_FINAL, now);
        } else if (timer_fired(evt, m->timer_id)) {
            go(m, MISSION_ACQUIRE, now);
        }
        break;

    case MISSION_FINAL:
        if (m->step == 0 && evt->type == EVT_CAN_IN_GRIPPER) {
            go(m, MISSION_GRAB, now);
        } else if (m->step == 0 && (motion_done(m, evt) || evt->type == EVT_STALL ||
                                    timer_fired(evt, m->timer_id))) {
            /* l'APDS ne voit pas de canette : on NE FERME PAS la pince */
            printf("[MISSION] pas de canette au fond de la pince (prox %u < %u) : on recule\r\n",
                   bsp_get_proximity(), GRAB_PROX);
            m->step = 1;
            m->motion_id = bsp_motion_move(-RELEASE_BACK_MM, APPROACH_PCT);
        } else if (m->step == 1 && (motion_done(m, evt) || evt->type == EVT_STALL)) {
            if (give_up(m)) next_target(m, now);
            else            go(m, MISSION_ACQUIRE, now);
        }
        break;

    case MISSION_GRAB:
        if (timer_fired(evt, m->grip_timer_id)) {
            uint8_t prox = bsp_get_proximity();
            if (prox >= HOLD_PROX) {
                printf("[MISSION] canette tenue (proximite %u)\r\n", prox);
                set_holding(m, true);
                if (valid_color(m->can_color)) {
                    printf("[MISSION] canette %s\r\n", bsp_color_name(m->can_color));
                    go(m, MISSION_GO_TO_ZONE, now);
                } else {
                    go(m, MISSION_IDENTIFY, now);
                }
            } else {
                printf("[MISSION] pince vide (proximite %u < %u) : on rouvre\r\n", prox, HOLD_PROX);
                m->forget_on_release = false;
                go(m, MISSION_RELEASE, now);
            }
        }
        break;

    case MISSION_IDENTIFY:
        if (evt->type == EVT_COLOR && valid_color((bsp_color_t)evt->data)) {
            m->can_color = (bsp_color_t)evt->data;
            printf("[MISSION] canette %s\r\n", bsp_color_name(m->can_color));
            go(m, MISSION_GO_TO_ZONE, now);
        } else if (evt->type == EVT_GRIPPER_EMPTY) {
            m->forget_on_release = false;
            go(m, MISSION_RELEASE, now);
        } else if (timer_fired(evt, m->timer_id)) {
            printf("[MISSION] couleur non reconnue : on la laisse\r\n");
            m->forget_on_release = true;
            go(m, MISSION_RELEASE, now);
        }
        break;

    case MISSION_GO_TO_ZONE: {
        float zx, zy;
        zone_of(m->can_color, &zx, &zy);
        if (evt->type == EVT_GRIPPER_EMPTY) {
            printf("[MISSION] canette tombee pendant le transport\r\n");
            m->forget_on_release = false;
            go(m, MISSION_RELEASE, now);
        } else if (m->step == 0 && motion_done(m, evt)) {
            float d = distance_to(zx, zy) - CAN_HOLD_MM;   /* la canette arrive au centre */
            if (d < 10.0f) { go(m, MISSION_DROP, now); break; }
            m->step = 1;
            m->motion_id = bsp_motion_move((int16_t)d, TRANSPORT_PCT);      /* 2. avancer */
        } else if (m->step == 1 && motion_done(m, evt)) {
            go(m, MISSION_DROP, now);
        } else if (evt->type == EVT_STALL || (m->step == 1 && evt->type == EVT_OBSTACLE)) {
            if (distance_to(zx, zy) < ZONE_HALF_MM + 200) {
                go(m, MISSION_DROP, now);               /* bordure du coin : on est arrive */
            } else {
                if (evt->type == EVT_OBSTACLE) m->avoid_dir = dir_away_from(evt->data, m->avoid_dir);
                go(m, MISSION_AVOID, now);              /* on garde la canette */
            }
        } else if (timer_fired(evt, m->timer_id)) {
            go(m, MISSION_DROP, now);
        }
        break;
    }

    case MISSION_DROP:
        if (timer_fired(evt, m->grip_timer_id)) {
            m->cans_sorted++;
            printf("[MISSION] canette %s deposee (%u au total)\r\n",
                   bsp_color_name(m->can_color), m->cans_sorted);
            m->can_color = BSP_COLOR_NONE;
            forget_current(m);
            go(m, MISSION_BACK_OFF, now);
        }
        break;

    case MISSION_BACK_OFF:
        if (motion_done(m, evt) || evt->type == EVT_STALL) {
            next_target(m, now);
        }
        break;

    case MISSION_PATROL:
        if ((evt->type == EVT_CAN_SEEN) && seen_is_valid((uint16_t)evt->data)) {
            printf("[MISSION] canette vue en patrouille (%ld mm)\r\n", (long)evt->data);
            m->cur = -1;
            m->tries = 0;
            go(m, MISSION_APPROACH, now);
        } else if (m->step == 0 && motion_done(m, evt)) {
            m->step = 1;
            bsp_sensors_rearm();
            float d = free_distance(bsp_get_pose().theta_deg);
            if (d < 100.0f) d = 100.0f;
            m->motion_id = bsp_motion_move((int16_t)d, PATROL_PCT);         /* 2. avancer */
        } else if (m->step == 1 && (evt->type == EVT_OBSTACLE || evt->type == EVT_STALL)) {
            if (evt->type == EVT_OBSTACLE) m->avoid_dir = dir_away_from(evt->data, m->avoid_dir);
            m->patrol_legs++;
            go(m, MISSION_AVOID, now);
        } else if (m->step == 1 && motion_done(m, evt)) {
            m->patrol_legs++;
            if (m->patrol_legs % PATROL_LEGS_PER_SCAN == 0) {
                m->scans = SCAN_TURNS_MAX - 1;      /* un seul tour */
                go(m, MISSION_SCAN, now);
            } else {
                go(m, MISSION_PATROL, now);
            }
        }
        break;

    case MISSION_AVOID:
        if (m->step == 0 && (motion_done(m, evt) || evt->type == EVT_STALL)) {
            m->step = 1;
            m->motion_id = bsp_motion_turn(m->avoid_dir * AVOID_TURN_DEG, TURN_PCT);
        } else if (m->step == 1 && motion_done(m, evt)) {
            if (m->holding)     go(m, MISSION_GO_TO_ZONE, now);
            else if (m->cur >= 0) go(m, MISSION_GOTO, now);
            else                next_target(m, now);
        }
        break;

    case MISSION_RELEASE:
        if (m->step == 0 && timer_fired(evt, m->grip_timer_id)) {
            m->step = 1;
            m->motion_id = bsp_motion_move(-RELEASE_BACK_MM, APPROACH_PCT);
        } else if (m->step == 1 && (motion_done(m, evt) || evt->type == EVT_STALL)) {
            if (m->forget_on_release) {
                forget_current(m);
                m->step = 2;
                m->motion_id = bsp_motion_turn(RELEASE_TURN_DEG, TURN_PCT);
            } else if (give_up(m)) {
                next_target(m, now);
            } else {
                go(m, MISSION_ACQUIRE, now);        /* la canette est juste devant */
            }
        } else if (m->step == 2 && motion_done(m, evt)) {
            next_target(m, now);
        }
        break;
    }
    return false;
}

/* ======================================================================== */
/*                                   LEDs                                    */
/* ======================================================================== */

void mission_draw(const mission_t *m)
{
    const uint8_t B = LED_MAX;

    switch (m->state) {
    case MISSION_CALIBRATE:
    case MISSION_SCAN:
    case MISSION_PATROL:   bsp_leds_set(B / 3, B / 3, B / 3); break;   /* blanc  */
    case MISSION_GOTO:
    case MISSION_ACQUIRE:
    case MISSION_APPROACH:
    case MISSION_FINAL:    bsp_leds_set(B, B, 0);             break;   /* jaune  */
    case MISSION_BACK_OFF: bsp_leds_set(0, B / 2, B / 2);     break;   /* cyan   */
    case MISSION_AVOID:
    case MISSION_RELEASE:  bsp_leds_set(B, 0, B);             break;   /* violet */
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
