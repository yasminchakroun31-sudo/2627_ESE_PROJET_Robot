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
#define ARENA_W_MM            3000
#define ARENA_H_MM            2000
#define WALL_MARGIN_MM        100     /* objet a moins de 100 mm d'un mur = le mur */
#define ARENA_FILTER          0       /* 0 = ramasser toute canette vue
                                         1 = ignorer celles pres d'un mur ou dans une zone
                                             (seulement quand la position est calibree) */

#define START_X_MM            200     /* centre du robot pose dans le coin de depart */
#define START_Y_MM            200
#define START_THETA_DEG       90      /* robot pose face au haut du terrain (+y)   */

#define ZONE_RED_X_MM         150     /* coin haut-gauche  */
#define ZONE_RED_Y_MM         1850
#define ZONE_GREEN_X_MM       2850    /* coin haut-droit   */
#define ZONE_GREEN_Y_MM       1850
#define ZONE_BLUE_X_MM        2850    /* coin bas-droit    */
#define ZONE_BLUE_Y_MM        150
#define ZONE_HALF_MM          150     /* zones carrees de 300 x 300 mm */

/* ---------------------------------------------------------------- Robot */
#define ROBOT_FRONT_MM        85      /* centre du robot -> ToF (chassis 170 mm)   */
#define CAN_HOLD_MM           110     /* centre du robot -> canette dans la pince  */

/* ---------------------------------------------------------------- Depart */
#define AUTO_START            1     /* 1 = depart seul apres le reset, 0 = commande g */
#define START_DELAY_MS        3000    /* 3 s pour poser le robot */

/* ---------------------------------------------------------------- Seuils capteurs */
/* Detection (regler avec "v on") :
 *   canette  = objet ETROIT : M < CAN_DETECT et G, D > M + CAN_SIDE_MARGIN, vu 60 ms
 *   obstacle = objet LARGE devant (M < OBSTACLE et un cote le voit aussi)
 *              ou quelque chose a moins de SIDE_OBSTACLE sur un cote          */
#define CAN_DETECT_MM         400     /* canette vue a moins de 40 cm                  */
#define SCAN_DETECT_MM        1000    /* pendant le tour de scan : jusqu'a 1 m         */
#define CAN_SIDE_MARGIN_MM    50      /* les ToF des cotes doivent voir 5 cm plus loin */
#define CAN_CONFIRM_MS        60      /* vue au moins 60 ms (2 mesures ToF)            */
#define CAN_LOST_MS           300     /* perdue seulement apres 300 ms sans la voir    */
#define CAN_CLOSE_MM          110     /* canette a l'entree de la pince : approche finale */
#define OBSTACLE_MM           120
#define SIDE_OBSTACLE_MM      100
#define SIDE_MIN_VALID_MM     100     /* ToF des cotes : plus court = bras de la pince */
#define GRAB_PROX             120     /* APDS pince OUVERTE : canette au fond (0..255)  */
#define HOLD_PROX             60      /* APDS pince FERMEE : en dessous = pince vide    */
#define BATTERY_LOW_MV        3400    /* LiPo 1 cellule (6800 si 2 cellules)          */

/* ---------------------------------------------------------------- Vitesses (%)
 * Vitesse REGULEE : X % = X % de VMAX_MM_S (bsp.c), quel que soit le sol.  */
#define SCAN_PCT              25      /* tour de scan et petits balayages            */
#define GOTO_PCT              45      /* vers une canette connue                     */
#define APPROACH_PCT          35      /* derniers 40 cm vers la canette              */
#define FINAL_PCT             20      /* derniers cm, pince ouverte : lent           */
#define PATROL_PCT            45      /* lignes droites quand plus rien n'est connu  */
#define TRANSPORT_PCT         45
#define TURN_PCT              40

/* ---------------------------------------------------------------- Recherche */
#define SCAN_TURNS_MAX        2       /* au depart : 1 tour, 2 au maximum si rien vu */
#define GOTO_STOP_MM          250     /* s'arreter a 25 cm de la canette connue      */
#define ACQUIRE_DEG           30      /* balayage +30 / -30 deg pour la retrouver    */
#define PATROL_MM             700     /* longueur d'une ligne de patrouille          */
#define PATROL_LEGS_PER_SCAN  3       /* un tour de scan toutes les 3 lignes         */
#define FENCE_MM              250     /* la patrouille reste a 25 cm des bords       */
#define MAX_TRIES             3       /* essais par canette avant de passer a une autre */

/* ---------------------------------------------------------------- Distances (mm), angles */
#define FINAL_MM              90      /* avance lente apres "canette a l'entree"     */
#define RELEASE_BACK_MM       120     /* recul apres une prise ratee                 */
#define RELEASE_TURN_DEG      120     /* couleur inconnue : on se detourne           */
#define BACKOFF_MM            200     /* recul apres le depot                        */
#define AVOID_BACK_MM         150
#define AVOID_TURN_DEG        90

/* ---------------------------------------------------------------- Durees (ms) */
#define GOTO_TIMEOUT_MS       15000
#define APPROACH_TIMEOUT_MS   5000
#define IDENTIFY_TIMEOUT_MS   800     /* la couleur est souvent deja lue avant       */
#define TRANSPORT_TIMEOUT_MS  20000
#define DROP_MS               300
#define RELEASE_MS            250
#define MANUAL_TIMEOUT_MS     3000    /* mode manuel : arret si plus de commande     */
#define BLINK_MS              300

/* ---------------------------------------------------------------- Pince (servo) */
#define GRIP_OPEN_DEG         30      /* A CALIBRER avec "p <angle>" */
#define GRIP_CLOSED_DEG       75      /* A CALIBRER */
#define GRIP_CLOSE_MS         800     /* fermeture LENTE en 0,8 s (la canette ne tombe pas) */
#define GRIP_SETTLE_MS        150     /* puis on attend avant de verifier            */

/* ---------------------------------------------------------------- LEDs */
#define LED_MAX               40      /* luminosite max (0..255) */

#endif /* APP_ROBOT_CONFIG_H_ */
