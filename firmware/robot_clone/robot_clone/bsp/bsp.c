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
#include <stdlib.h>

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

#define MOTION_STACK_DEPTH   384
#define MOTION_PERIOD_MS     10
#define MOTION_QUEUE_LEN     4
#define RAMP_STEP_PCT        5       /* variation max par periode (0 -> 100 % en 200 ms) */
#define KP_HEADING           1.5f    /* % de correction par degre d'ecart (tout droit) */
#define KP_TURN              0.8f    /* % par degre restant (rotation)                  */
#define MIN_MOVE_PCT         15      /* minimum en ligne droite (vitesse regulee)        */
#define MIN_TURN_PCT         20

/* Regulation de vitesse (PI) par roue, avec les encodeurs.
 * Une consigne de X % = X % de VMAX_MM_S. Si un encodeur ne marche pas, la
 * roue repasse automatiquement en boucle ouverte (PWM = consigne). */
#define SPEED_LOOP           1       /* 0 = boucle ouverte comme avant                  */
#define VMAX_MM_S            350.0f  /* vitesse d'une roue a 100 % (a mesurer : v on)   */
#define KP_SPEED             0.10f   /* % par mm/s d'erreur                             */
#define KI_SPEED             1.0f    /* % par (mm/s * s)                                */
#define I_MAX_PCT            40.0f
#define SPEED_FILTER         0.3f    /* filtre de la vitesse mesuree (0..1)             */

/* Verification du sens des encodeurs (debut de mission) */
#define CAL_PCT              35
#define CAL_MS               300
#define CAL_MIN_TICKS        20      /* en dessous : encodeur considere comme mort      */

/* Roues bloquees (bordure trop basse pour les ToF) */
#define STALL_MIN_PCT        25
#define STALL_MS             600
#define STALL_MM_S           15.0f

/* Pince vide pendant le transport */
#define EMPTY_MS             300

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
    bool can_seen, can_close, obstacle, in_gripper, bat_low;
    volatile bool holding;              /* canette dans la pince : ToF milieu ignore */
    uint32_t can_since;                 /* debut de la confirmation (ms), 0 = non    */
    uint32_t lost_since;                /* debut de la perte (ms), 0 = non           */
    uint32_t empty_since;               /* pince tenue mais APDS vide depuis (ms)    */
    bool     empty_posted;
    bsp_color_t color_posted;
} sensors_ctx_t;

typedef enum { ORD_STOP, ORD_DRIVE, ORD_MOVE, ORD_TURN_TO, ORD_SPIN, ORD_CAL } order_type_t;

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

/* Sens des encodeurs (verifie en debut de mission) et etat de la regulation */
static int8_t         enc_sgn[2]   = { LEFT_SIGN, RIGHT_SIGN };   /* [0] gauche, [1] droite */
static bool           enc_alive[2] = { true, true };
static volatile float v_meas[2];                                  /* mm/s, pour l'affichage */

/* Pince : mouvement progressif */
static volatile float grip_pos = -1.0f, grip_target, grip_step;

/* Scan : canettes vues pendant une rotation, en coordonnees terrain */
#define SCAN_MAX_TARGETS  10
#define SCAN_MERGE_MM     150.0f
static struct { float x, y; uint16_t hits; } scan_tg[SCAN_MAX_TARGETS];
static volatile uint8_t scan_n;
static volatile bool    scanning;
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
        .can_detect_mm = 400, .can_side_margin_mm = 50, .can_close_mm = 110,
        .obstacle_mm = 120, .side_obstacle_mm = 100, .side_min_valid_mm = 100,
        .confirm_ms = 60, .lost_ms = 300, .grab_prox = 120, .hold_prox = 60,
        .front_offset_mm = 85, .scan_detect_mm = 1000, .battery_low_mv = 3400,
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
bool bsp_can_in_view(void)        { return sens.can_seen; }

void bsp_scan_start(void)
{
    scan_n = 0;
    scanning = true;
}

uint8_t bsp_scan_stop(bsp_target_t *out, uint8_t max)
{
    scanning = false;
    uint8_t k = 0;
    for (uint8_t i = 0; i < scan_n && k < max; i++) {
        if (scan_tg[i].hits < 5) continue;          /* vue au moins 50 ms : pas un parasite */
        out[k].x_mm = scan_tg[i].x;
        out[k].y_mm = scan_tg[i].y;
        out[k].hits = scan_tg[i].hits;
        k++;
    }
    return k;
}

/* Une canette vue a `f` mm devant pendant un scan : on la place sur le terrain */
static void scan_record(uint16_t f)
{
    bsp_pose_t p = bsp_get_pose();
    float d  = f + sens.cfg.front_offset_mm;
    float x  = p.x_mm + d * cosf(DEG2RAD(p.theta_deg));
    float y  = p.y_mm + d * sinf(DEG2RAD(p.theta_deg));
    for (uint8_t i = 0; i < scan_n; i++) {
        if (hypotf(x - scan_tg[i].x, y - scan_tg[i].y) < SCAN_MERGE_MM) {
            float h = scan_tg[i].hits;              /* moyenne des positions */
            scan_tg[i].x = (scan_tg[i].x * h + x) / (h + 1.0f);
            scan_tg[i].y = (scan_tg[i].y * h + y) / (h + 1.0f);
            if (scan_tg[i].hits < 0xFFFF) scan_tg[i].hits++;
            return;
        }
    }
    if (scan_n < SCAN_MAX_TARGETS) {
        scan_tg[scan_n].x = x;
        scan_tg[scan_n].y = y;
        scan_tg[scan_n].hits = 1;
        scan_n++;
    }
}
void bsp_sensors_set_holding(bool holding)
{
    sens.holding = holding;
    sens.rearm = true;          /* les etats canette / obstacle repartent de zero */
}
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
/* Filtre des ToF. Une canette en metal brillant et arrondie renvoie mal la
 * lumiere : le ToF donne de temps en temps une mesure fausse ou "rien".
 *  - "rien" n'est accepte qu'apres TOF_FAR_COUNT mesures vides de suite ;
 *  - sinon on garde la MEDIANE des 3 dernieres mesures (elimine un pic isole). */
#define TOF_FAR_COUNT  3

static uint16_t med3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

static void tof_update(void)
{
    static uint16_t hist[3][3] = { { BSP_DIST_FAR, BSP_DIST_FAR, BSP_DIST_FAR },
                                   { BSP_DIST_FAR, BSP_DIST_FAR, BSP_DIST_FAR },
                                   { BSP_DIST_FAR, BSP_DIST_FAR, BSP_DIST_FAR } };
    static uint8_t  idx[3], far_cnt[3];

    for (int pos = BSP_TOF_LEFT; pos <= BSP_TOF_RIGHT; pos++) {
        uint8_t id = TOF_ID[pos];
        uint16_t mm;
        if (!bsp_tof_is_ready(id)) { sens.dist[pos] = BSP_DIST_FAR; continue; }
        if (!bsp_tof_poll(id, &mm)) continue;                    /* pas de nouvelle mesure */

        if (mm >= BSP_DIST_FAR) mm = BSP_DIST_FAR;
        /* ToF gauche/droit : moins de 10 cm = le bras de la pince -> ignore */
        if (pos != BSP_TOF_FRONT && mm < sens.cfg.side_min_valid_mm) mm = BSP_DIST_FAR;

        if (mm >= BSP_DIST_FAR) {
            if (far_cnt[pos] < 255) far_cnt[pos]++;
            if (far_cnt[pos] < TOF_FAR_COUNT) continue;          /* trou isole : on garde l'ancienne */
            hist[pos][0] = hist[pos][1] = hist[pos][2] = BSP_DIST_FAR;
            sens.dist[pos] = BSP_DIST_FAR;
            continue;
        }
        far_cnt[pos] = 0;
        hist[pos][idx[pos]] = mm;
        idx[pos] = (uint8_t)((idx[pos] + 1) % 3);
        /* apres un "rien", la premiere vraie mesure remplit tout l'historique */
        for (int k = 0; k < 3; k++) if (hist[pos][k] >= BSP_DIST_FAR) hist[pos][k] = mm;
        sens.dist[pos] = med3(hist[pos][0], hist[pos][1], hist[pos][2]);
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
        sens.can_seen = sens.can_close = sens.obstacle = sens.in_gripper = false;
        sens.can_since = 0;
        sens.lost_since = 0;
        sens.empty_since = 0;
        sens.empty_posted = false;
        sens.color_posted = BSP_COLOR_NONE;
    }

    uint32_t now = bsp_get_tick_ms();
    uint16_t l = sens.dist[BSP_TOF_LEFT], r = sens.dist[BSP_TOF_RIGHT];
    /* Canette dans la pince : le ToF du milieu la voit en permanence -> ignore */
    uint16_t f = sens.holding ? BSP_DIST_FAR : sens.dist[BSP_TOF_FRONT];

    /* Objet LARGE : un ToF de cote voit aussi quelque chose, a peu pres a la
     * meme distance que le milieu (bordure, mur, gros objet). */
    bool wide = (l < f + cfg.can_side_margin_mm) || (r < f + cfg.can_side_margin_mm);

    /* ---- 1. Canette : vue par le milieu SEUL, pendant confirm_ms ---- */
    bool can_now = (f < cfg.can_detect_mm) && !wide;
    /* Scan : on note aussi les canettes plus lointaines (portee du scan) */
    if (scanning && f < cfg.scan_detect_mm && !wide) scan_record(f);
    if (can_now) {
        sens.lost_since = 0;
        if (sens.can_since == 0) sens.can_since = now ? now : 1;
        if (!sens.can_seen && (now - sens.can_since) >= cfg.confirm_ms) {
            sens.can_seen = true;
            post(EVT_CAN_SEEN, f);
        }
    } else {
        sens.can_since = 0;
        /* perdue seulement si le milieu ne voit plus rien de proche
         * pendant lost_ms (une mesure ratee ne suffit pas) */
        if (sens.can_seen && f > cfg.can_detect_mm + HYST_MM) {
            if (sens.lost_since == 0) sens.lost_since = now ? now : 1;
            if ((now - sens.lost_since) >= cfg.lost_ms) {
                sens.can_seen = false;
                sens.lost_since = 0;
                post(EVT_CAN_LOST, f);
            }
        } else {
            sens.lost_since = 0;
        }
    }

    /* ---- 2. Canette a l'entree de la pince ---- */
    if (sens.can_seen && f <= cfg.can_close_mm && !sens.can_close) {
        sens.can_close = true;
        post(EVT_CAN_CLOSE, f);
    } else if (f > cfg.can_close_mm + HYST_MM && f < BSP_DIST_FAR) {
        sens.can_close = false;
    }

    /* ---- 3. Obstacle : objet large devant, ou quelque chose tout pres d'un cote ---- */
    int side = -1;
    if (f < cfg.obstacle_mm && wide)   side = BSP_TOF_FRONT;
    else if (l < cfg.side_obstacle_mm) side = BSP_TOF_LEFT;
    else if (r < cfg.side_obstacle_mm) side = BSP_TOF_RIGHT;

    if (side >= 0 && !sens.obstacle) {
        sens.obstacle = true;
        post(EVT_OBSTACLE, side);
    } else if (side < 0 && l > cfg.side_obstacle_mm + HYST_MM && r > cfg.side_obstacle_mm + HYST_MM
               && !(f < cfg.obstacle_mm + HYST_MM && wide)) {
        sens.obstacle = false;
    }

    /* Pince fermee mais l'APDS ne voit plus la canette : elle est tombee */
    if (sens.holding && sens.prox < cfg.hold_prox) {
        if (sens.empty_since == 0) sens.empty_since = now ? now : 1;
        if (!sens.empty_posted && (now - sens.empty_since) >= EMPTY_MS) {
            sens.empty_posted = true;
            post(EVT_GRIPPER_EMPTY, sens.prox);
        }
    } else {
        sens.empty_since = 0;
        if (!sens.holding) sens.empty_posted = false;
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

static volatile bool bsp_verbose = false;   /* commande "v on" / "v off" */
void bsp_set_verbose(bool on) { bsp_verbose = on; }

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

        /* Pince : avance progressivement vers l'angle demande */
        if (grip_pos >= 0.0f && grip_pos != grip_target) {
            float e = grip_target - grip_pos;
            grip_pos = (fabsf(e) <= grip_step) ? grip_target : grip_pos + (e > 0 ? grip_step : -grip_step);
            bsp_servo_set_angle((uint8_t)(grip_pos + 0.5f));
        }

        /* Capteurs toutes les 500 ms, seulement apres la commande "v on" */
        if (bsp_verbose && n % 50 == 0)
            printf("ToF G/M/D : %4u / %4u / %4u mm | prox %3u | %s | v G/D %4d / %4d mm/s%s%s%s\r\n",
                   sens.dist[BSP_TOF_LEFT], sens.dist[BSP_TOF_FRONT],
                   sens.dist[BSP_TOF_RIGHT], sens.prox, bsp_color_name(sens.color),
                   (int)v_meas[0], (int)v_meas[1],
                   sens.can_seen ? " CANETTE" : "", sens.obstacle ? " OBSTACLE" : "",
                   sens.holding ? " (tenue)" : "");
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

uint8_t bsp_motion_spin(float total_deg, uint8_t speed_pct)
{
    return send_order((motion_order_t){ .type = ORD_SPIN, .angle = total_deg, .speed = speed_pct });
}

uint8_t bsp_motion_calibrate(void)
{
    return send_order((motion_order_t){ .type = ORD_CAL });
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
    float    done_mm = 0.0f, hold_deg = 0.0f, spun_deg = 0.0f, prev_theta = 0.0f;
    float    integ[2] = { 0.0f, 0.0f };
    uint32_t t_order = 0;
    int16_t  tgt_l = 0, tgt_r = 0;          /* consignes en % apres la rampe   */
    bool     fault_posted = false, imu_used = false;
    bool     stall_posted = false;
    uint16_t stall_ticks = 0, wrong_ticks[2] = { 0, 0 };
    int32_t  raw0_l = 0, raw0_r = 0;        /* calibration : compteurs au debut */
    int32_t  prev_l = enc_sgn[0] * bsp_encoder_get(MOTOR_LEFT);
    int32_t  prev_r = enc_sgn[1] * bsp_encoder_get(MOTOR_RIGHT);
    const float dt = MOTION_PERIOD_MS / 1000.0f;

    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(MOTION_PERIOD_MS));
        uint32_t now = bsp_get_tick_ms();

        /* 1. Odometrie */
        int32_t raw_l = bsp_encoder_get(MOTOR_LEFT);
        int32_t raw_r = bsp_encoder_get(MOTOR_RIGHT);
        int32_t el = enc_sgn[0] * raw_l;
        int32_t er = enc_sgn[1] * raw_r;
        float dl = (el - prev_l) * MM_PER_TICK;
        float dr = (er - prev_r) * MM_PER_TICK;
        prev_l = el;
        prev_r = er;
        float d = (dl + dr) / 2.0f;
        v_meas[0] += SPEED_FILTER * (dl / dt - v_meas[0]);
        v_meas[1] += SPEED_FILTER * (dr / dt - v_meas[1]);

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
            spun_deg = 0.0f;
            prev_theta = theta;
            hold_deg = theta;
            t_order = now;
            stall_ticks = 0;
            stall_posted = false;
            raw0_l = raw_l;
            raw0_r = raw_r;
        }

        /* 3. Defaut du DRV8833 */
        if (bsp_motors_fault()) {
            if (!fault_posted) { fault_posted = true; post(EVT_MOTOR_FAULT, 0); }
            cur.type = ORD_STOP;
        } else {
            fault_posted = false;
        }

        /* 4. Consigne selon l'ordre (en % de VMAX) */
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

        case ORD_SPIN: {                            /* tourner sur place de X degres au total */
            spun_deg += fabsf(bsp_angle_diff(theta, prev_theta));
            prev_theta = theta;
            float total = fabsf(cur.angle);
            float timeout = 3000.0f + total * 40.0f;
            if (spun_deg >= total || (now - t_order) > timeout) { finished = true; break; }
            int16_t s = (cur.angle >= 0) ? 1 : -1;
            tl = (int16_t)(-s * cur.speed);
            tr = (int16_t)( s * cur.speed);
            break;
        }

        case ORD_CAL:                               /* avance un peu pour verifier le sens des encodeurs */
            if ((now - t_order) < CAL_MS) {
                tl = tr = CAL_PCT;
                integ[0] = integ[1] = 0.0f;
            } else {
                int32_t dlr = raw_l - raw0_l, drr = raw_r - raw0_r;
                const int32_t dd[2] = { dlr, drr };
                for (int w = 0; w < 2; w++) {
                    if (dd[w] > CAL_MIN_TICKS)       { enc_sgn[w] = +1; enc_alive[w] = true; }
                    else if (dd[w] < -CAL_MIN_TICKS) { enc_sgn[w] = -1; enc_alive[w] = true; }
                    else                             { enc_alive[w] = false; }
                }
                printf("[BSP] encodeurs : G %ld ticks, D %ld ticks -> sens G=%+d D=%+d%s%s\r\n",
                       (long)dlr, (long)drr, enc_sgn[0], enc_sgn[1],
                       enc_alive[0] ? "" : " (G MORT)", enc_alive[1] ? "" : " (D MORT)");
                prev_l = enc_sgn[0] * raw_l;     /* repartir des bons signes */
                prev_r = enc_sgn[1] * raw_r;
                finished = true;
            }
            break;

        case ORD_STOP:
        default:
            break;
        }

        if (finished) {
            post(EVT_MOTION_DONE, cur.id);
            cur.type = ORD_STOP;
            tl = tr = 0;
        }

        /* 5. Rampe sur la consigne */
        tgt_l = ramp(tgt_l, tl);
        tgt_r = ramp(tgt_r, tr);

        /* 6. Regulation de vitesse : PWM = consigne + correction PI */
        const int16_t tgt[2] = { tgt_l, tgt_r };
        float out[2];
        for (int w = 0; w < 2; w++) {
            out[w] = tgt[w];
#if SPEED_LOOP
            if (tgt[w] == 0) { integ[w] = 0.0f; wrong_ticks[w] = 0; continue; }
            if (!enc_alive[w] || cur.type == ORD_CAL) continue;
            float vref = tgt[w] * VMAX_MM_S / 100.0f;
            float err  = vref - v_meas[w];
            /* securite : la roue part dans le mauvais sens -> plus de regulation */
            if (v_meas[w] * vref < 0.0f && fabsf(v_meas[w]) > 50.0f) {
                if (++wrong_ticks[w] > 20) {
                    enc_alive[w] = false;
                    printf("[BSP] encodeur %s dans le mauvais sens : regulation coupee\r\n", w ? "D" : "G");
                }
            } else {
                wrong_ticks[w] = 0;
            }
            integ[w] += KI_SPEED * err * dt;
            if (integ[w] >  I_MAX_PCT) integ[w] =  I_MAX_PCT;
            if (integ[w] < -I_MAX_PCT) integ[w] = -I_MAX_PCT;
            out[w] = tgt[w] + KP_SPEED * err + integ[w];
            /* jamais de marche arriere par la correction : on garde le sens demande */
            if (tgt[w] > 0 && out[w] < 0) out[w] = 0;
            if (tgt[w] < 0 && out[w] > 0) out[w] = 0;
#endif
        }

        /* 7. Roues bloquees ? (encodeurs immobiles alors qu'on pousse) */
        bool pushing = (abs(tgt_l) >= STALL_MIN_PCT) || (abs(tgt_r) >= STALL_MIN_PCT);
        bool still   = fabsf(v_meas[0]) < STALL_MM_S && fabsf(v_meas[1]) < STALL_MM_S;
        if ((enc_alive[0] || enc_alive[1]) && pushing && still && cur.type != ORD_CAL) {
            if (stall_ticks < 0xFFFF) stall_ticks++;
        } else {
            stall_ticks = 0;
        }
        if (stall_ticks * MOTION_PERIOD_MS >= STALL_MS && !stall_posted) {
            stall_posted = true;
            cur.type = ORD_STOP;
            post(EVT_STALL, 0);
        }

        bsp_motors_set(MOTOR_LEFT,  (int8_t)(LEFT_SIGN  * clamp_pct(out[0])));
        bsp_motors_set(MOTOR_RIGHT, (int8_t)(RIGHT_SIGN * clamp_pct(out[1])));
    }
}

/* ======================================================================== */
/*                          Sorties et console USART1                        */
/* ======================================================================== */

void bsp_gripper_set_angle(uint8_t deg)          /* immediat */
{
    grip_target = deg;
    grip_pos = deg;
    bsp_servo_set_angle(deg);
}

void bsp_gripper_move(uint8_t deg, uint16_t duration_ms)   /* progressif */
{
    if (grip_pos < 0.0f || duration_ms < BSP_PERIOD_MS) { bsp_gripper_set_angle(deg); return; }
    float steps = (float)duration_ms / BSP_PERIOD_MS;
    grip_step   = fabsf((float)deg - grip_pos) / steps;
    if (grip_step < 0.1f) grip_step = 0.1f;
    grip_target = deg;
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
