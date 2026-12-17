/*
 * app.c : objet actif du robot PAC-Man.
 *
 * - une file d'evenements privee et une tache qui ne bloque QUE dessus ;
 * - chaque evenement est traite jusqu'au bout (run-to-completion) ;
 * - un mode au sommet (IDLE / MISSION / MANUAL / FAULT) choisit qui le traite ;
 * - le shell (USART1) est nourri par EVT_VCP_RX, comme au TD6.
 */

#include "app.h"

#include <stdio.h>
#include <stdlib.h>         /* atoi */

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "bsp.h"
#include "app_mode.h"
#include "app_timers.h"
#include "robot_config.h"
#include "mission.h"
#include "manual.h"
#include "shell.h"
#include "stats.h"

#define APP_TASK_STACK_DEPTH   512    /* en mots de 32 bits (printf du shell) */
#define APP_EVENT_QUEUE_LENGTH 16

/* Identifiants des timers (APP_TIMER_COUNT = 5 dans app_timers.h) */
#define TIMER_START    0
#define TIMER_MISSION  1
#define TIMER_GRIPPER  2
#define TIMER_BLINK    3
#define TIMER_MANUAL   4

typedef struct {
    TaskHandle_t task;
    QueueHandle_t events;       /* file privee de l'objet actif */
    app_timers_t timers;

    app_mode_t mode;
    bool sensors_ready;
    bool blink_on;

    mission_t mission;
    manual_t manual;
    shell_t shell;
} app_t;

/* Singleton */
static app_t app;

static void app_task(void *unused);
static void app_handle_event(app_event_t *evt);
static void app_set_mode(app_mode_t mode, uint32_t now);
static void app_draw(void);

static int sh_go(int argc, char **argv);
static int sh_stop(int argc, char **argv);
static int sh_drive(int argc, char **argv);
static int sh_move(int argc, char **argv);
static int sh_turn(int argc, char **argv);
static int sh_gripper(int argc, char **argv);
static int sh_sensors(int argc, char **argv);
static int sh_stats(int argc, char **argv);
static int sh_verbose(int argc, char **argv);

void app_init(unsigned int task_priority)
{
    app_timers_init(&app.timers);
    mission_init(&app.mission, &app.timers, TIMER_MISSION, TIMER_GRIPPER);
    manual_init(&app.manual, &app.timers, TIMER_MANUAL);
    app.mode = APP_MODE_IDLE;

    /* Les seuils de detection viennent de robot_config.h */
    bsp_sensors_configure(&(bsp_sensors_cfg_t){
        .can_detect_mm      = CAN_DETECT_MM,
        .can_side_margin_mm = CAN_SIDE_MARGIN_MM,
        .can_close_mm       = CAN_CLOSE_MM,
        .obstacle_mm        = OBSTACLE_MM,
        .side_obstacle_mm   = SIDE_OBSTACLE_MM,
        .side_min_valid_mm  = SIDE_MIN_VALID_MM,
        .confirm_ms         = CAN_CONFIRM_MS,
        .hold_prox          = HOLD_PROX,
        .front_offset_mm    = ROBOT_FRONT_MM,
        .scan_detect_mm     = SCAN_DETECT_MM,
        .lost_ms            = CAN_LOST_MS,
        .grab_prox          = GRAB_PROX,
        .battery_low_mv     = BATTERY_LOW_MV,
    });
    bsp_set_pose(START_X_MM, START_Y_MM, START_THETA_DEG);
    bsp_gripper_set_angle(GRIP_OPEN_DEG);
    app_draw();

    /* Objet actif : la file et la tache sont creees par l'objet lui-meme */
    app.events = xQueueCreate(APP_EVENT_QUEUE_LENGTH, sizeof(app_event_t));
    configASSERT(app.events != NULL);

    BaseType_t ok = xTaskCreate(app_task, "APP", APP_TASK_STACK_DEPTH,
                                NULL, task_priority, &app.task);
    configASSERT(ok == pdPASS);

    shell_init(&app.shell);
    shell_add('g', sh_go,      "Go : lance la mission");
    shell_add('x', sh_stop,    "Stop : arrete tout (mode IDLE)");
    shell_add('d', sh_drive,   "Drive : d <gauche%> <droite%>  (manuel)");
    shell_add('a', sh_move,    "Avance : a <mm>  (negatif = recule)");
    shell_add('t', sh_turn,    "Tourne : t <degres>  (positif = gauche)");
    shell_add('p', sh_gripper, "Pince : p o (ouverte) | p f (fermee) | p <angle>");
    shell_add('c', sh_sensors, "Capteurs : distances, couleur, position, batterie");
    shell_add('s', sh_stats,   "Stats FreeRTOS : s on | s off");
    shell_add('v', sh_verbose, "Capteurs en continu : v on | v off");
    bsp_vcp_receive();
}

/* Timeout 0 : on ne bloque jamais (les taches BSP et MOTION, et la tache
 * timer de FreeRTOS, ne doivent pas attendre l'app). */
bool app_post_event(app_event_t evt)
{
    return xQueueSend(app.events, &evt, 0) == pdPASS;
}

bool app_post_event_from_isr(app_event_t evt)
{
    BaseType_t woken = pdFALSE;
    BaseType_t ok = xQueueSendFromISR(app.events, &evt, &woken);
    portYIELD_FROM_ISR(woken);
    return ok == pdPASS;
}

/* Boucle de l'objet actif : le seul point de blocage est xQueueReceive */
static void app_task(void *unused)
{
    (void)unused;
    app_event_t evt;

    for (;;) {
        xQueueReceive(app.events, &evt, portMAX_DELAY);
        app_handle_event(&evt);
    }
}

static const char *mode_name(app_mode_t m)
{
    switch (m) {
    case APP_MODE_IDLE:    return "IDLE";
    case APP_MODE_MISSION: return "MISSION";
    case APP_MODE_MANUAL:  return "MANUAL";
    default:               return "FAULT";
    }
}

static void app_set_mode(app_mode_t mode, uint32_t now)
{
    app.mode = mode;
    printf("[APP] mode %s\r\n", mode_name(mode));

    switch (mode) {
    case APP_MODE_IDLE:
        mission_exit(&app.mission);
        app_timer_stop(&app.timers, TIMER_START);
        app_timer_stop(&app.timers, TIMER_MISSION);
        app_timer_stop(&app.timers, TIMER_GRIPPER);
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_OPEN_DEG);
        break;
    case APP_MODE_MISSION:
        mission_enter(&app.mission, now);
        break;
    case APP_MODE_MANUAL:
        manual_enter(&app.manual);
        break;
    case APP_MODE_FAULT:
        mission_exit(&app.mission);
        bsp_motion_stop();
        bsp_gripper_set_angle(GRIP_OPEN_DEG);
        app.blink_on = true;
        app_timer_start(&app.timers, TIMER_BLINK, now + BLINK_MS);
        break;
    }
}

/* Run-to-completion : un handler va jusqu'au bout et ne bloque jamais */
static void app_handle_event(app_event_t *evt)
{
    uint32_t now = bsp_get_tick_ms();

    /* Console : traitee dans tous les modes */
    if (evt->type == EVT_VCP_RX) {
        shell_process_char(&app.shell, (char)evt->data);
        bsp_vcp_receive();
        app_draw();
        return;
    }

    /* Securite : depuis n'importe quel mode */
    if ((evt->type == EVT_BATTERY_LOW || evt->type == EVT_MOTOR_FAULT) && app.mode != APP_MODE_FAULT) {
        if (evt->type == EVT_BATTERY_LOW) printf("[APP] BATTERIE FAIBLE (%ld mV)\r\n", (long)evt->data);
        else                              printf("[APP] DEFAUT MOTEUR (DRV8833)\r\n");
        app_set_mode(APP_MODE_FAULT, now);
        app_draw();
        return;
    }

    switch (app.mode) {
    case APP_MODE_IDLE:
        if (evt->type == EVT_BSP_READY) {
            app.sensors_ready = true;
#if AUTO_START
            printf("[APP] capteurs prets, depart dans %d s (x pour annuler)\r\n", START_DELAY_MS / 1000);
            app_timer_start(&app.timers, TIMER_START, now + START_DELAY_MS);
#else
            printf("[APP] capteurs prets, tapez g pour partir\r\n");
#endif
        } else if (evt->type == EVT_TIMER && evt->data == TIMER_START) {
            app_set_mode(APP_MODE_MISSION, now);
        }
        break;

    case APP_MODE_MISSION:
        if (mission_handle_event(&app.mission, evt, now)) app_set_mode(APP_MODE_IDLE, now);
        break;

    case APP_MODE_MANUAL:
        if (manual_handle_event(&app.manual, evt, now)) app_set_mode(APP_MODE_IDLE, now);
        break;

    case APP_MODE_FAULT:
        if (evt->type == EVT_TIMER && evt->data == TIMER_BLINK) {
            app.blink_on = !app.blink_on;
            app_timer_start(&app.timers, TIMER_BLINK, now + BLINK_MS);
        }
        break;
    }

    app_draw();
}

/* Les NeoPixel montrent le mode (et l'etat de la mission) */
static void app_draw(void)
{
    switch (app.mode) {
    case APP_MODE_IDLE:    bsp_leds_set(0, 0, app.sensors_ready ? LED_MAX : LED_MAX / 4); break;
    case APP_MODE_MISSION: mission_draw(&app.mission); break;
    case APP_MODE_MANUAL:  manual_draw(&app.manual);   break;
    case APP_MODE_FAULT:   bsp_leds_set(app.blink_on ? LED_MAX : 0, 0, 0); break;
    }
}

/* ======================================================================== */
/*                       Commandes du shell (USART1)                         */
/* Elles s'executent dans la tache de l'app (depuis app_handle_event).       */
/* ======================================================================== */

static bool can_move(void)
{
    if (app.mode == APP_MODE_FAULT) { printf("Mode FAULT : moteurs bloques (reset)\r\n"); return false; }
    return true;
}

static void enter_manual(void)
{
    if (app.mode != APP_MODE_MANUAL) app_set_mode(APP_MODE_MANUAL, bsp_get_tick_ms());
}

static int sh_go(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (!can_move()) return -1;
    if (!app.sensors_ready) { printf("Capteurs pas encore prets\r\n"); return -1; }
    app_set_mode(APP_MODE_MISSION, bsp_get_tick_ms());
    return 0;
}

static int sh_stop(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (app.mode != APP_MODE_FAULT) app_set_mode(APP_MODE_IDLE, bsp_get_tick_ms());
    return 0;
}

static int sh_drive(int argc, char **argv)
{
    if (argc != 3) { printf("Usage : d <gauche%%> <droite%%>  (-100..100)\r\n"); return -1; }
    if (!can_move()) return -1;
    enter_manual();
    manual_drive(&app.manual, (int8_t)atoi(argv[1]), (int8_t)atoi(argv[2]), bsp_get_tick_ms());
    return 0;
}

static int sh_move(int argc, char **argv)
{
    if (argc != 2) { printf("Usage : a <mm>\r\n"); return -1; }
    if (!can_move()) return -1;
    enter_manual();
    manual_move(&app.manual, (int16_t)atoi(argv[1]));
    return 0;
}

static int sh_turn(int argc, char **argv)
{
    if (argc != 2) { printf("Usage : t <degres>\r\n"); return -1; }
    if (!can_move()) return -1;
    enter_manual();
    manual_turn(&app.manual, (float)atoi(argv[1]));
    return 0;
}

static int sh_gripper(int argc, char **argv)
{
    if (argc != 2) { printf("Usage : p o | p f | p <angle>\r\n"); return -1; }
    if (argv[1][0] == 'o')      bsp_gripper_set_angle(GRIP_OPEN_DEG);
    else if (argv[1][0] == 'f') bsp_gripper_set_angle(GRIP_CLOSED_DEG);
    else                        bsp_gripper_set_angle((uint8_t)atoi(argv[1]));
    return 0;
}

static int sh_sensors(int argc, char **argv)
{
    (void)argc; (void)argv;
    bsp_pose_t p = bsp_get_pose();
    printf("ToF G/M/D : %u / %u / %u mm\r\n", bsp_get_distance(BSP_TOF_LEFT),
           bsp_get_distance(BSP_TOF_FRONT), bsp_get_distance(BSP_TOF_RIGHT));
    printf("Couleur   : %s (proximite %u)\r\n", bsp_color_name(bsp_get_color()), bsp_get_proximity());
    printf("Position  : x=%d y=%d cap=%d deg\r\n", (int)p.x_mm, (int)p.y_mm, (int)p.theta_deg);
    printf("Batterie  : %u mV, %u %%\r\n", bsp_get_battery_mv(), bsp_get_battery_soc());
    printf("Mode      : %s", mode_name(app.mode));
    if (app.mode == APP_MODE_MISSION)
        printf(" / %s, %u canette(s) triee(s)", mission_state_name(app.mission.state), app.mission.cans_sorted);
    printf("\r\n");
    return 0;
}

static int sh_stats(int argc, char **argv)
{
    if (argc != 2) { printf("Usage : s on | s off\r\n"); return -1; }
    stats_enable(argv[1][1] == 'n');
    return 0;
}

static int sh_verbose(int argc, char **argv)
{
    if (argc != 2) { printf("Usage : v on | v off\r\n"); return -1; }
    bsp_set_verbose(argv[1][1] == 'n');
    return 0;
}
