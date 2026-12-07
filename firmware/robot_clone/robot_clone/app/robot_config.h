/*
 * robot_config.h : TOUS les reglages du comportement du robot.
 * (La mecanique - roues, encodeurs, sens des moteurs - est dans bsp.c.)
 *
 * Terrain de TEST (en attendant le vrai) : 1500 x 1500 mm, entoure de murs.
 * Origine (0, 0) = coin bas-gauche, x vers la droite, y vers le haut,
 * angles en degres dans le sens trigo (0 = vers +x, 90 = vers +y).
 *
 *    y
 *  1500 +-----------------------------+
 *       | ROUGE               VERT    |
 *       | (250,1250)      (1250,1250) |
 *       |                             |
 *       |      canettes au milieu     |
 *       |      (y entre 500 et 1000)  |
 *       |                             |
 *       | BLEU                        |
 *       | (250,250)    ^ depart       |
 *     0 +-----------------------------+ 1500  x
 *                   (750,150) face a +y
 */

#ifndef APP_ROBOT_CONFIG_H_
#define APP_ROBOT_CONFIG_H_

/* ---------------------------------------------------------------- Terrain */
#define ARENA_W_MM            1500
#define ARENA_H_MM            1500
#define WALL_MARGIN_MM        100     /* objet a moins de 100 mm d'un mur = le mur */

#define START_X_MM            750
#define START_Y_MM            150
#define START_THETA_DEG       90      /* robot pose face au milieu du terrain */

#define ZONE_RED_X_MM         250
#define ZONE_RED_Y_MM         1250
#define ZONE_GREEN_X_MM       1250
#define ZONE_GREEN_Y_MM       1250
#define ZONE_BLUE_X_MM        250
#define ZONE_BLUE_Y_MM        250
#define ZONE_HALF_MM          200     /* zones carrees de 400 x 400 mm */

/* ---------------------------------------------------------------- Robot */
#define ROBOT_FRONT_MM        85      /* centre du robot -> ToF (chassis 170 mm)   */
#define CAN_HOLD_MM           110     /* centre du robot -> canette dans la pince  */

/* ---------------------------------------------------------------- Depart */
#define AUTO_START            1       /* 1 = depart seul apres le reset, 0 = commande g */
#define START_DELAY_MS        3000

/* ---------------------------------------------------------------- Seuils capteurs */
#define CAN_DETECT_MM         400     /* canette vue a moins de 40 cm                 */
#define CAN_SIDE_MARGIN_MM    50      /* les ToF des cotes doivent voir 5 cm plus loin */
#define OBSTACLE_MM           120
#define GRAB_PROX             120     /* proximite APDS : canette dans la pince (0..255) */
#define BATTERY_LOW_MV        3400    /* LiPo 1 cellule (6800 si 2 cellules)          */

/* ---------------------------------------------------------------- Vitesses (%) */
#define SEARCH_TURN_PCT       25
#define WANDER_PCT            35
#define APPROACH_PCT          25
#define TRANSPORT_PCT         35
#define TURN_PCT              35

/* ---------------------------------------------------------------- Distances (mm), angles */
#define WANDER_MM             300     /* avance entre deux rotations de recherche   */
#define BLIND_MM              120     /* fin d'approche quand la canette sort du ToF */
#define BACKOFF_MM            200     /* recul apres le depot                       */
#define AVOID_BACK_MM         150
#define AVOID_TURN_DEG        90

/* ---------------------------------------------------------------- Durees (ms) */
#define SEARCH_TURN_MS        6000    /* tourne 6 s avant d'avancer un peu         */
#define APPROACH_TIMEOUT_MS   6000
#define IDENTIFY_TIMEOUT_MS   1500
#define GRAB_MS               500     /* temps de fermeture de la pince            */
#define DROP_MS               400
#define TRANSPORT_TIMEOUT_MS  20000
#define MANUAL_TIMEOUT_MS     3000    /* mode manuel : arret si plus de commande   */
#define BLINK_MS              300

/* ---------------------------------------------------------------- Pince (servo) */
#define GRIP_OPEN_DEG         30      /* A CALIBRER */
#define GRIP_CLOSED_DEG       100     /* A CALIBRER */

/* ---------------------------------------------------------------- LEDs */
#define LED_MAX               40      /* luminosite max (0..255) */

#endif /* APP_ROBOT_CONFIG_H_ */
