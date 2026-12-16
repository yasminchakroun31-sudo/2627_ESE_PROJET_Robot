/*
 * robot_config.h : TOUS les reglages du comportement du robot.
 * (La mecanique - roues, encodeurs, sens des moteurs - est dans bsp.c.)
 *

 */

#ifndef APP_ROBOT_CONFIG_H_
#define APP_ROBOT_CONFIG_H_

/* ---------------------------------------------------------------- Terrain */
/* ---------------------------------------------------------------- Terrain */
/* Terrain du challenge : 4 m (x, gauche -> droite) sur 3 m (y, bas -> haut).
 * Origine (0,0) = coin bas-gauche = coin de DEPART. Zones 30 x 30 cm dans
 * les 3 autres coins. Pour changer la couleur d'un coin : echanger les
 * valeurs X/Y entre les zones. */
#define ARENA_W_MM            4000
#define ARENA_H_MM            3000
#define WALL_MARGIN_MM        100     /* objet a moins de 100 mm d'un mur = le mur */

#define START_X_MM            200     /* centre du robot pose dans le coin de depart */
#define START_Y_MM            200
#define START_THETA_DEG       90      /* robot pose face au haut du terrain (+y)   */

#define ZONE_RED_X_MM         150     /* coin haut-gauche  */
#define ZONE_RED_Y_MM         2850
#define ZONE_GREEN_X_MM       3850    /* coin haut-droite  */
#define ZONE_GREEN_Y_MM       2850
#define ZONE_BLUE_X_MM        3850    /* coin bas-droite   */
#define ZONE_BLUE_Y_MM        150
#define ZONE_HALF_MM          150     /* zones carrees de 300 x 300 mm */

/* ---------------------------------------------------------------- Robot */
#define ROBOT_FRONT_MM        85      /* centre du robot -> ToF (chassis 170 mm)   */
#define CAN_HOLD_MM           110     /* centre du robot -> canette dans la pince  */

/* ---------------------------------------------------------------- Depart */
#define AUTO_START            1     /* 1 = depart seul apres le reset, 0 = commande g */
#define START_DELAY_MS        1000    /* 1 s : juste le temps de retirer la main */

/* ---------------------------------------------------------------- Seuils capteurs */
#define CAN_DETECT_MM         400     /* canette vue a moins de 40 cm                 */
#define CAN_SIDE_MARGIN_MM    50      /* les ToF des cotes doivent voir 5 cm plus loin */
#define OBSTACLE_MM           120
#define GRAB_PROX             120     /* proximite APDS : canette dans la pince (0..255) */
#define BATTERY_LOW_MV        3400    /* LiPo 1 cellule (6800 si 2 cellules)          */

/* ---------------------------------------------------------------- Vitesses (%) */
#define SEARCH_TURN_PCT       70
#define WANDER_PCT            70
#define APPROACH_PCT          8
#define TRANSPORT_PCT         70
#define TURN_PCT              70

/* ---------------------------------------------------------------- Distances (mm), angles */
#define WANDER_MM             300     /* avance entre deux rotations de recherche   */
#define BLIND_MM              50    /* fin d'approche quand la canette sort du ToF */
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
#define GRIP_CLOSED_DEG       75  /* A CALIBRER */

/* ---------------------------------------------------------------- LEDs */
#define LED_MAX               40      /* luminosite max (0..255) */

#endif /* APP_ROBOT_CONFIG_H_ */
