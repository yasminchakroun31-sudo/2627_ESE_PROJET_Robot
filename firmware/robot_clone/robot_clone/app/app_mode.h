#ifndef APP_APP_MODE_H_
#define APP_APP_MODE_H_

/*
 * Mode au sommet de l'app (comme APP_MODE_MENU / TIME_BOMB / RUNNER du TD) :
 *   IDLE    : attente du depart (automatique 3 s apres l'init des capteurs)
 *   MISSION : la machine a etats de collecte (mission_t) a la main
 *   MANUAL  : pilotage de test depuis le shell (manual_t)
 *   FAULT   : moteurs coupes (batterie faible ou defaut moteur), LEDs rouges
 *
 * Fichier a part pour que mission/ et manual/ puissent le connaitre sans
 * dependre d'app.h.
 */
typedef enum {
    APP_MODE_IDLE,
    APP_MODE_MISSION,
    APP_MODE_MANUAL,
    APP_MODE_FAULT,
} app_mode_t;

#endif /* APP_APP_MODE_H_ */
