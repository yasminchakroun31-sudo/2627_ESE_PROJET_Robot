/*
 * bsp.c : la "colle" de la carte PAC-Man.
 *
 * - Tache BSP (scrutation 10 ms) : seule utilisatrice de l'I2C3 et de l'I2C2.
 *   Lit l'IMU, les 3 ToF, l'APDS (10 Hz) et la jauge (1 Hz), puis poste un
 *   evenement a l'app quand un seuil est franchi (front montant), comme la
 *   BSP du TD poste EVT_SW1_CLICK quand un bouton est appuye.
 * - Tache MOTION (10 ms) : odometrie + execution des ordres de mouvement,
 *   EVT_MOTION_DONE a la fin de chaque ordre.
 * - Sorties simples (pince, LEDs), console USART1 (shell + printf).
 *
 * Les pilotes bsp_xxx/ ne sont appeles QUE depuis ce fichier.
 */

#include "bsp.h"

#include <stdio.h>
#include <math.h>

#include "main.h"
#include "usart.h"          /* huart1 */

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "app.h"            /* app_post_event : la BSP parle a l'app par evenements */

#include "bsp_i2c.h"
#include "bsp_tof.h"
#include "bsp_apds.h"
#include "bsp_imu.h"
#include "bsp_gauge.h"
#include "bsp_motors.h"
#include "bsp_servo.h"
#include "bsp_neopixel.h"

/* ============================ Mecanique du robot : A MESURER ============ */
#define WHEEL_DIAMETER_MM   43.0f    /* diametre des roues                          */
#define TICKS_PER_REV       1400.0f  /* ticks d'encodeur pour 1 tour de roue        */
#define TRACK_MM            140.0f   /* entraxe des roues (sert si l'IMU est absente) */
#define MOTOR_LEFT          MOTOR_B  /* connecteur M1                               */
#define MOTOR_RIGHT         MOTOR_A  /* connecteur M2                               */
#define LEFT_SIGN           (+1)     /* -1 si la roue gauche tourne a l'envers      */
#define RIGHT_SIGN          (+1)
#define IMU_YAW_SIGN        (+1.0f)  /* -1 si le cap augmente quand on tourne a droite */

/* Position des ToF : numero du ToF (0 = TOF1, 1 = TOF2, 2 = TOF3) pour chaque
 * emplacement. D'apres les connecteurs du PCB : TOF2 a gauche, TOF1 au milieu,
 * TOF3 a droite. A verifier une fois montes. */
static const uint8_t TOF_ID[3] = {
    [BSP_TOF_LEFT]  = 1,
    [BSP_TOF_FRONT] = 0,
    [BSP_TOF_RIGHT] = 2,
};

/* ============================ Taches ==================================== */
#define BSP_STACK_DEPTH      512     /* en mots de 32 bits (init des ToF + printf) */
#define BSP_PERIOD_MS        10
#define GYRO_CAL_SAMPLES     200     /* 200 x 10 ms = 2 s, robot IMMOBILE */
#define GYRO_DEADBAND_DPS    0.3f
#define HYST_MM              60      /* hysteresis des evenements de distance */
#define BAT_LOW_COUNT        5       /* 5 mesures a 1 Hz sous le seuil */

#define MOTION_STACK_DEPTH   256
#define MOTION_PERIOD_MS     10
#define MOTION_QUEUE_LEN     4
#define RAMP_STEP_PCT        5       /* variation max par periode (0 -> 100 % en 200 ms) */
#define KP_HEADING           1.5f    /* % de correction par degre d'ecart (tout droit) */
#define KP_TURN              0.8f    /* % par degre restant (rotation)                  */
#define MIN_MOVE_PCT         45      /* en dessous, le robot ne bouge plus              */
#define MIN_TURN_PCT         45

#define SLOWDOWN_MM          80      /* ralentit sur les 80 derniers mm                 */
#define MOVE_TOL_MM          5
#define TURN_TOL_DEG         3.0f
#define TURN_TIMEOUT_MS      4000

#define MM_PER_TICK  ((float)M_PI * WHEEL_DIAMETER_MM / TICKS_PER_REV)
#define DEG2RAD(d)   ((d) * (float)M_PI / 180.0f)
#define RAD2DEG(r)   ((r) * 180.0f / (float)M_PI)

/* ============================ Contexte ================================== */
typedef struct {
    TaskHandle_t task;
    bsp_sensors_cfg_t cfg;

    volatile bool ready;
    volatile bool imu_ok, apds_ok, gauge_ok;

    volatile uint16_t dist[3];          /* par emplacement (gauche / milieu / droite) */
    volatile uint8_t  prox;
    volatile bsp_color_t color;         /* confirmee */
    volatile float    imu_heading;      /* degres integres depuis le demarrage */
    volatile uint16_t bat_mv;
    volatile uint8_t  bat_soc;

    /* Etats deja signales a l'app (on ne poste qu'au changement) */
    volatile bool rearm;
    bool can_seen, obstacle, in_gripper, bat_low;
    bsp_color_t color_posted;
} sensors_ctx_t;

typedef enum { ORD_STOP, ORD_DRIVE, ORD_MOVE, ORD_TURN_TO } order_type_t;

typedef struct {
    order_type_t type;
    uint8_t id;
    int16_t a, b;           /* drive : % gauche / droite ; move : distance en mm */
    float   angle;          /* turn_to : cap vise */
    uint8_t speed;          /* % */
} motion_order_t;

typedef struct {
    TaskHandle_t  task;
    QueueHandle_t orders;
    bsp_pose_t    pose;         /* protegee par section critique */
    float         theta_offset; /* cap terrain = cap IMU + offset */
    uint8_t       next_id;
} motion_ctx_t;

static sensors_ctx_t sens;
static motion_ctx_t  mot;
static float         gyro_bias;         /* LSB, mesure au demarrage */
static uint8_t       vcp_chr;

static void bsp_task(void *unused);
static void motion_task(void *unused);

/* ======================================================================== */
/*                                  Utilitaires                              */
/* ======================================================================== */

float bsp_angle_diff(float a, float b)
{
    float d = a - b;
    while (d >  180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

static float wrap180(float a) { return bsp_angle_diff(a, 0.0f); }

static void post(app_event_type_t type, int32_t data)
{
    app_post_event((app_event_t){ .type = type, .data = data });   /* timeout 0 */
}

uint32_t bsp_get_tick_ms(void)
{
    return HAL_GetTick();
}

const char *bsp_color_name(bsp_color_t c)
{
    switch (c) {
    case BSP_COLOR_NONE:  return "rien";
    case BSP_COLOR_RED:   return "ROUGE";
    case BSP_COLOR_GREEN: return "VERT";
    case BSP_COLOR_BLUE:  return "BLEU";
    default:              return "?";
    }
}

/* ======================================================================== */
/*                                 Tache BSP                                 */
/* ======================================================================== */

void bsp_init(unsigned int task_priority)
{
    /* Valeurs par defaut, l'app les remplace avec bsp_sensors_configure() */
    sens.cfg = (bsp_sensors_cfg_t){
        .can_detect_mm = 400, .can_side_margin_mm = 50, .obstacle_mm = 120,
        .grab_prox = 120, .battery_low_mv = 3400,
    };
    for (int i = 0; i < 3; i++) sens.dist[i] = BSP_DIST_FAR;

    bsp_i2c_init();
    bsp_servo_init();
    bsp_neopixel_init();

    BaseType_t ok = xTaskCreate(bsp_task, "BSP", BSP_STACK_DEPTH,
                                NULL, task_priority, &sens.task);
    configASSERT(ok == pdPASS);
}

void bsp_sensors_configure(const bsp_sensors_cfg_t *cfg)
{
    taskENTER_CRITICAL();
    sens.cfg = *cfg;
    taskEXIT_CRITICAL();
}

void bsp_sensors_rearm(void)      { sens.rearm = true; }
bool bsp_sensors_ready(void)      { return sens.ready; }
bsp_color_t bsp_get_color(void)   { return sens.color; }
uint8_t bsp_get_proximity(void)   { return sens.prox; }
uint16_t bsp_get_battery_mv(void) { return sens.bat_mv; }
uint8_t bsp_get_battery_soc(void) { return sens.bat_soc; }

uint16_t bsp_get_distance(bsp_tof_pos_t pos)
{
    return (pos <= BSP_TOF_RIGHT) ? sens.dist[pos] : BSP_DIST_FAR;
}

static bsp_color_t from_apds(bsp_apds_color_t c)
{
    switch (c) {
    case APDS_RIEN:  return BSP_COLOR_NONE;
    case APDS_ROUGE: return BSP_COLOR_RED;
    case APDS_VERT:  return BSP_COLOR_GREEN;
    case APDS_BLEU:  return BSP_COLOR_BLUE;
    default:         return BSP_COLOR_UNKNOWN;
    }
}


/* Init des capteurs + calibration du gyro (robot immobile ~2 s) */
static void sensors_start(void)
{
    uint8_t n = bsp_tof_init();
    printf("ToF     : %u/3 prets (TOF1=%s TOF2=%s TOF3=%s)\r\n", n,
           bsp_tof_is_ready(0) ? "ok" : "--", bsp_tof_is_ready(1) ? "ok" : "--",
           bsp_tof_is_ready(2) ? "ok" : "--");

    sens.apds_ok = (bsp_apds_init() == 0);
    printf("APDS    : %s\r\n", sens.apds_ok ? "OK" : "ERREUR");

    bool imu = (bsp_imu_init() == 0);
    printf("MPU6050 : %s\r\n", imu ? "OK" : "ERREUR");

    bsp_gauge_t g;
    sens.gauge_ok = (bsp_gauge_read(&g) == 0);
    printf("Jauge   : %s\r\n", sens.gauge_ok ? "OK" : "ERREUR");

    if (imu) {
        printf("Calibration du gyro : ne pas bouger le robot (2 s)...\r\n");
        int32_t sum = 0;
        int cnt = 0;
        TickType_t last = xTaskGetTickCount();
        for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
            bsp_imu_raw_t d;
            if (bsp_imu_read(&d) == 0) { sum += d.gz; cnt++; }
            vTaskDelayUntil(&last, pdMS_TO_TICKS(BSP_PERIOD_MS));
        }
        gyro_bias = (cnt > 0) ? (float)sum / cnt : 0.0f;
        imu = (cnt > GYRO_CAL_SAMPLES / 2);
        printf("Gyro    : biais = %d LSB\r\n", (int)gyro_bias);
    }
    sens.imu_ok = imu;          /* MOTION utilise le gyro a partir de maintenant */
}

/* Gyro -> cap integre (100 Hz) */
static void imu_update(float dt_s)
{
    if (!sens.imu_ok) return;
    bsp_imu_raw_t d;
    if (bsp_imu_read(&d) != 0) return;

    float gz = IMU_YAW_SIGN * ((float)d.gz - gyro_bias) / BSP_IMU_GYRO_LSB_PER_DPS;
    if (gz > -GYRO_DEADBAND_DPS && gz < GYRO_DEADBAND_DPS) gz = 0.0f;
    sens.imu_heading = wrap180(sens.imu_heading + gz * dt_s);
}

/* ToF : on ne lit que ceux qui ont une nouvelle mesure (mode continu) */
static void tof_update(void)
{
    for (int pos = BSP_TOF_LEFT; pos <= BSP_TOF_RIGHT; pos++) {
        uint8_t id = TOF_ID[pos];
        uint16_t mm;
        if (!bsp_tof_is_ready(id)) { sens.dist[pos] = BSP_DIST_FAR; continue; }
        if (bsp_tof_poll(id, &mm)) sens.dist[pos] = (mm >= BSP_DIST_FAR) ? BSP_DIST_FAR : mm;
    }
}

/* APDS : couleur confirmee apres 3 mesures identiques (10 Hz) */
static void color_update(void)
{
    static bsp_color_t last = BSP_COLOR_NONE;
    static uint8_t same = 0;

    if (!sens.apds_ok) return;
    bsp_apds_rgbc_t col;
    uint8_t prox;
    if (bsp_apds_read_rgbc(&col) != 0 || bsp_apds_read_proximity(&prox) != 0) return;

    sens.prox = prox;
    bsp_color_t c = from_apds(bsp_apds_classify(&col, prox));
    same = (c == last) ? (same < 255 ? same + 1 : same) : 1;
    last = c;
    if (same >= 3) sens.color = c;
}

/* Jauge (1 Hz) */
static void battery_update(void)
{
    bsp_gauge_t g;
    if (bsp_gauge_read(&g) != 0) return;
    sens.bat_mv  = g.voltage_mv;
    sens.bat_soc = g.soc_pct;
}

/* Compare les mesures aux seuils et poste les evenements (au changement) */
static void detect_events(void)
{
    static uint8_t low_cnt = 0;
    bsp_sensors_cfg_t cfg = sens.cfg;

    if (sens.rearm) {           /* l'app redemande les etats en cours */
        sens.rearm = false;
        sens.can_seen = sens.obstacle = sens.in_gripper = false;
        sens.color_posted = BSP_COLOR_NONE;
    }

    uint16_t l = sens.dist[BSP_TOF_LEFT], f = sens.dist[BSP_TOF_FRONT], r = sens.dist[BSP_TOF_RIGHT];

    /* Canette = objet etroit : le ToF du milieu la voit, ceux des cotes voient plus loin.
     * Un mur est vu a peu pres a la meme distance par les trois. */
    bool can = (f < cfg.can_detect_mm) &&
               (l > f + cfg.can_side_margin_mm) && (r > f + cfg.can_side_margin_mm);
    if (can && !sens.can_seen) {
        sens.can_seen = true;
        post(EVT_CAN_SEEN, f);
    } else if (!can && sens.can_seen && f > cfg.can_detect_mm + HYST_MM) {
        sens.can_seen = false;
        post(EVT_CAN_LOST, f);
    }

    /* Obstacle : le plus proche des trois, si ce n'est pas une canette */
    int side = BSP_TOF_LEFT;
    uint16_t m = l;
    if (f < m) { m = f; side = BSP_TOF_FRONT; }
    if (r < m) { m = r; side = BSP_TOF_RIGHT; }
    if (m < cfg.obstacle_mm && !can && !sens.obstacle) {
        sens.obstacle = true;
        post(EVT_OBSTACLE, side);
    } else if (m > cfg.obstacle_mm + HYST_MM) {
        sens.obstacle = false;
    }

    /* Canette dans la pince */
    if (sens.prox >= cfg.grab_prox && !sens.in_gripper) {
        sens.in_gripper = true;
        post(EVT_CAN_IN_GRIPPER, sens.prox);
    } else if (sens.prox + 20 < cfg.grab_prox) {
        sens.in_gripper = false;
    }

    /* Couleur confirmee */
    bsp_color_t c = sens.color;
    if (c != sens.color_posted) {
        sens.color_posted = c;
        if (c == BSP_COLOR_RED || c == BSP_COLOR_GREEN || c == BSP_COLOR_BLUE)
            post(EVT_COLOR, c);
    }

    /* Batterie faible : une seule fois */
    if (sens.bat_mv > 1000 && sens.bat_mv < cfg.battery_low_mv) {
        if (low_cnt < BAT_LOW_COUNT) low_cnt++;
    } else {
        low_cnt = 0;
    }
    if (low_cnt == BAT_LOW_COUNT && !sens.bat_low) {
        sens.bat_low = true;
        post(EVT_BATTERY_LOW, sens.bat_mv);
    }
}

static void bsp_task(void *unused)
{
    (void)unused;

    sensors_start();
    sens.ready = true;
    post(EVT_BSP_READY, 0);

    TickType_t last = xTaskGetTickCount();
    uint32_t n = 0;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(BSP_PERIOD_MS));   /* periode fixe, sans derive */
        n++;

        imu_update(BSP_PERIOD_MS / 1000.0f);
        tof_update();
        if (n % 10 == 0)  color_update();      /* 10 Hz : l'APDS integre ~200 ms */
        if (n % 100 == 0) battery_update();    /* 1 Hz */
        detect_events();

        /* DEBUG : distances + couleur toutes les 500 ms (a retirer ensuite) */
        if (n % 50 == 0)
            printf("ToF G/M/D : %4u / %4u / %4u mm | prox %3u | %s\r\n",
                   sens.dist[BSP_TOF_LEFT], sens.dist[BSP_TOF_FRONT],
                   sens.dist[BSP_TOF_RIGHT], sens.prox, bsp_color_name(sens.color));
    }
}

/* ======================================================================== */
/*                                Tache MOTION                               */
/* ======================================================================== */

void bsp_init_motion(unsigned int task_priority)
{
    bsp_motors_init();
    bsp_motors_set(MOTOR_A, 0);
    bsp_motors_set(MOTOR_B, 0);

    mot.orders = xQueueCreate(MOTION_QUEUE_LEN, sizeof(motion_order_t));
    configASSERT(mot.orders != NULL);

    BaseType_t ok = xTaskCreate(motion_task, "MOTION", MOTION_STACK_DEPTH,
                                NULL, task_priority, &mot.task);
    configASSERT(ok == pdPASS);
}

bsp_pose_t bsp_get_pose(void)
{
    taskENTER_CRITICAL();
    bsp_pose_t p = mot.pose;
    taskEXIT_CRITICAL();
    return p;
}

void bsp_set_pose(float x_mm, float y_mm, float theta_deg)
{
    taskENTER_CRITICAL();
    mot.pose = (bsp_pose_t){ x_mm, y_mm, wrap180(theta_deg) };
    mot.theta_offset = theta_deg - sens.imu_heading;
    taskEXIT_CRITICAL();
}

static uint8_t send_order(motion_order_t o)
{
    if (++mot.next_id == 0) mot.next_id = 1;     /* 0 reserve */
    o.id = mot.next_id;
    if (xQueueSend(mot.orders, &o, 0) != pdPASS) {   /* jamais bloquant */
        xQueueReset(mot.orders);                     /* file pleine : le plus recent gagne */
        xQueueSend(mot.orders, &o, 0);
    }
    return o.id;
}

uint8_t bsp_motion_drive(int8_t left_pct, int8_t right_pct)
{
    return send_order((motion_order_t){ .type = ORD_DRIVE, .a = left_pct, .b = right_pct });
}

uint8_t bsp_motion_move(int16_t mm, uint8_t speed_pct)
{
    return send_order((motion_order_t){ .type = ORD_MOVE, .a = mm, .speed = speed_pct });
}

uint8_t bsp_motion_turn_to(float heading_deg, uint8_t speed_pct)
{
    return send_order((motion_order_t){ .type = ORD_TURN_TO, .angle = wrap180(heading_deg),
                                        .speed = speed_pct });
}

uint8_t bsp_motion_turn(float delta_deg, uint8_t speed_pct)
{
    return bsp_motion_turn_to(bsp_get_pose().theta_deg + delta_deg, speed_pct);
}

void bsp_motion_stop(void)
{
    send_order((motion_order_t){ .type = ORD_STOP });
}

static int16_t ramp(int16_t cur, int16_t target)
{
    if (target == 0) return 0;                          /* arret immediat */
    if (target > cur + RAMP_STEP_PCT) return cur + RAMP_STEP_PCT;
    if (target < cur - RAMP_STEP_PCT) return cur - RAMP_STEP_PCT;
    return target;
}

static int16_t clamp_pct(float v)
{
    if (v >  100.0f) return  100;
    if (v < -100.0f) return -100;
    return (int16_t)v;
}

static void motion_task(void *unused)
{
    (void)unused;

    motion_order_t cur = { .type = ORD_STOP };
    float    done_mm = 0.0f, hold_deg = 0.0f;
    uint32_t t_order = 0;
    int16_t  out_l = 0, out_r = 0;
    bool     fault_posted = false, imu_used = false;
    int32_t  prev_l = LEFT_SIGN  * bsp_encoder_get(MOTOR_LEFT);
    int32_t  prev_r = RIGHT_SIGN * bsp_encoder_get(MOTOR_RIGHT);

    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(MOTION_PERIOD_MS));
        uint32_t now = bsp_get_tick_ms();

        /* 1. Odometrie */
        int32_t el = LEFT_SIGN  * bsp_encoder_get(MOTOR_LEFT);
        int32_t er = RIGHT_SIGN * bsp_encoder_get(MOTOR_RIGHT);
        float dl = (el - prev_l) * MM_PER_TICK;
        float dr = (er - prev_r) * MM_PER_TICK;
        prev_l = el;
        prev_r = er;
        float d = (dl + dr) / 2.0f;

        taskENTER_CRITICAL();
        if (sens.imu_ok && !imu_used) {             /* le gyro devient dispo : on garde le cap actuel */
            mot.theta_offset = mot.pose.theta_deg - sens.imu_heading;
            imu_used = true;
        }
        float theta = imu_used ? wrap180(sens.imu_heading + mot.theta_offset)
                               : wrap180(mot.pose.theta_deg + RAD2DEG((dr - dl) / TRACK_MM));
        mot.pose.theta_deg = theta;
        mot.pose.x_mm += d * cosf(DEG2RAD(theta));
        mot.pose.y_mm += d * sinf(DEG2RAD(theta));
        taskEXIT_CRITICAL();

        /* 2. Nouvel ordre ? (le plus recent remplace l'ordre en cours) */
        motion_order_t o;
        while (xQueueReceive(mot.orders, &o, 0) == pdTRUE) {
            cur = o;
            done_mm = 0.0f;
            hold_deg = theta;
            t_order = now;
        }

        /* 3. Defaut du DRV8833 */
        if (bsp_motors_fault()) {
            if (!fault_posted) { fault_posted = true; post(EVT_MOTOR_FAULT, 0); }
            cur.type = ORD_STOP;
        } else {
            fault_posted = false;
        }

        /* 4. Consigne selon l'ordre */
        int16_t tl = 0, tr = 0;
        bool finished = false;

        switch (cur.type) {
        case ORD_DRIVE:
            tl = cur.a;
            tr = cur.b;
            break;

        case ORD_MOVE: {
            done_mm += d;
            float rem = cur.a - done_mm;
            float timeout = 2000.0f + fabsf((float)cur.a) * 20.0f;   /* >= 50 mm/s */
            if (fabsf(rem) < MOVE_TOL_MM || (now - t_order) > timeout) { finished = true; break; }
            float sp = cur.speed;
            if (fabsf(rem) < SLOWDOWN_MM) sp = sp * fabsf(rem) / SLOWDOWN_MM;
            if (sp < MIN_MOVE_PCT) sp = MIN_MOVE_PCT;
            float dir  = (rem > 0) ? 1.0f : -1.0f;
            float corr = KP_HEADING * bsp_angle_diff(hold_deg, theta);   /* > 0 : revenir a gauche */
            tl = clamp_pct(dir * sp - corr);
            tr = clamp_pct(dir * sp + corr);
            break;
        }

        case ORD_TURN_TO: {
            float err = bsp_angle_diff(cur.angle, theta);
            if (fabsf(err) < TURN_TOL_DEG || (now - t_order) > TURN_TIMEOUT_MS) { finished = true; break; }
            float sp = KP_TURN * fabsf(err);
            if (sp > cur.speed)   sp = cur.speed;
            if (sp < MIN_TURN_PCT) sp = MIN_TURN_PCT;
            int16_t s = (err > 0) ? 1 : -1;          /* > 0 : tourner a gauche */
            tl = (int16_t)(-s * sp);
            tr = (int16_t)( s * sp);
            break;
        }

        case ORD_STOP:
        default:
            break;
        }

        if (finished) {
            post(EVT_MOTION_DONE, cur.id);
            cur.type = ORD_STOP;
            tl = tr = 0;
        }

        /* 5. Rampe puis PWM */
        out_l = ramp(out_l, tl);
        out_r = ramp(out_r, tr);
        bsp_motors_set(MOTOR_LEFT,  (int8_t)(LEFT_SIGN  * out_l));
        bsp_motors_set(MOTOR_RIGHT, (int8_t)(RIGHT_SIGN * out_r));
    }
}

/* ======================================================================== */
/*                          Sorties et console USART1                        */
/* ======================================================================== */

void bsp_gripper_set_angle(uint8_t deg)
{
    bsp_servo_set_angle(deg);
}

void bsp_leds_set(uint8_t r, uint8_t g, uint8_t b)
{
    bsp_neopixel_fill(r, g, b);
    bsp_neopixel_show();
}

void bsp_vcp_receive(void)
{
    HAL_UART_Receive_IT(&huart1, &vcp_chr, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        app_post_event_from_isr((app_event_t){ .type = EVT_VCP_RX, .data = vcp_chr });
        /* la reception est re-armee par l'app (bsp_vcp_receive) apres traitement */
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) bsp_vcp_receive();   /* overrun, bruit : on relance */
}

/* printf -> USART1 (VCP du STLINK, 115200 8N1) */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 10);
    return ch;
}
