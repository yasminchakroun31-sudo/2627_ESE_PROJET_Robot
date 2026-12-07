/*
 * bsp.h : SEULE interface de la carte PAC-Man vue par l'app.
 *
 * La BSP cree deux taches (priorites choisies par le main) :
 *   - BSP    : scrute les capteurs toutes les 10 ms et poste des evenements
 *              a l'app quand un seuil est franchi (comme les boutons du TD)
 *   - MOTION : execute les ordres de mouvement toutes les 10 ms et poste
 *              EVT_MOTION_DONE quand un ordre est termine
 * Les autres fonctions ne bloquent jamais : l'app peut les appeler depuis
 * un handler (run-to-completion).
 */

#ifndef BSP_H
#define BSP_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------------------------------------------------------- Types */

/* Les 3 ToF a l'avant du robot */
typedef enum {
    BSP_TOF_LEFT = 0,
    BSP_TOF_FRONT,
    BSP_TOF_RIGHT,
} bsp_tof_pos_t;

#define BSP_DIST_FAR  2000      /* mm : rien devant (ou capteur absent) */

typedef enum {
    BSP_COLOR_NONE = 0,         /* rien devant l'APDS */
    BSP_COLOR_RED,
    BSP_COLOR_GREEN,
    BSP_COLOR_BLUE,
    BSP_COLOR_UNKNOWN,          /* un objet, mais couleur non reconnue */
} bsp_color_t;

/* Seuils de detection : fournis par l'app (robot_config.h) au demarrage */
typedef struct {
    uint16_t can_detect_mm;       /* EVT_CAN_SEEN si ToF milieu < seuil...           */
    uint16_t can_side_margin_mm;  /* ...et ToF gauche ET droit plus loin de la marge */
    uint16_t obstacle_mm;         /* EVT_OBSTACLE si un ToF < seuil (pas une canette) */
    uint8_t  grab_prox;           /* EVT_CAN_IN_GRIPPER si proximite APDS >= seuil   */
    uint16_t battery_low_mv;      /* EVT_BATTERY_LOW si tension < seuil pendant 5 s  */
} bsp_sensors_cfg_t;

/* Position du robot sur le terrain (odometrie + gyro)
 * x, y en mm ; theta en degres, sens trigo, 0 = axe x */
typedef struct {
    float x_mm;
    float y_mm;
    float theta_deg;
} bsp_pose_t;

/* --------------------------------------------- Init (dans le main, avant
 * vTaskStartScheduler). Chaque fonction cree sa tache. */
void bsp_init(unsigned int task_priority);          /* tache BSP    */
void bsp_init_motion(unsigned int task_priority);   /* tache MOTION */

/* ------------------------------------------------------------ Capteurs */
void        bsp_sensors_configure(const bsp_sensors_cfg_t *cfg);
void        bsp_sensors_rearm(void);   /* les evenements d'etat seront re-postes s'ils sont vrais */
bool        bsp_sensors_ready(void);   /* init + calibration du gyro terminees */
uint16_t    bsp_get_distance(bsp_tof_pos_t pos);   /* mm, BSP_DIST_FAR si rien */
bsp_color_t bsp_get_color(void);       /* couleur confirmee (3 mesures identiques) */
uint8_t     bsp_get_proximity(void);   /* 0..255 */
uint16_t    bsp_get_battery_mv(void);  /* 0 si jauge absente */
uint8_t     bsp_get_battery_soc(void); /* % */
const char *bsp_color_name(bsp_color_t c);

/* ------------------------------------------------------------ Position */
bsp_pose_t  bsp_get_pose(void);
void        bsp_set_pose(float x_mm, float y_mm, float theta_deg);
float       bsp_angle_diff(float a_deg, float b_deg);   /* a - b ramene dans -180..180 */

/* ----------------------------------------------------------- Mouvement
 * Non bloquant. Renvoie le numero de l'ordre ; EVT_MOTION_DONE{.data = ce
 * numero} arrive quand il est termine (sauf drive, qui dure jusqu'au
 * prochain ordre). Un nouvel ordre remplace le precedent. */
uint8_t bsp_motion_drive(int8_t left_pct, int8_t right_pct);  /* -100..100 %          */
uint8_t bsp_motion_move(int16_t mm, uint8_t speed_pct);       /* tout droit, mm < 0 = recule */
uint8_t bsp_motion_turn(float delta_deg, uint8_t speed_pct);  /* > 0 = vers la gauche */
uint8_t bsp_motion_turn_to(float heading_deg, uint8_t speed_pct);
void    bsp_motion_stop(void);

/* ------------------------------------------------------------- Sorties */
void     bsp_gripper_set_angle(uint8_t deg);           /* servo de la pince */
void     bsp_leds_set(uint8_t r, uint8_t g, uint8_t b);/* toutes les NeoPixel */
void     bsp_vcp_receive(void);                        /* arme la reception d'1 caractere (USART1) */
uint32_t bsp_get_tick_ms(void);

#endif /* BSP_H */
