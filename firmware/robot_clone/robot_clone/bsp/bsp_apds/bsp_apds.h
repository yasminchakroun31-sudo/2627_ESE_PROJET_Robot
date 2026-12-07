#ifndef BSP_APDS_H
#define BSP_APDS_H

#include <stdint.h>

/* Couleur de la canette détectée */
typedef enum {
  APDS_RIEN = 0,        /* pas d'objet devant le capteur */
  APDS_SOMBRE,          /* objet présent mais trop peu de lumière */
  APDS_ROUGE,
  APDS_VERT,
  APDS_BLEU,
  APDS_INCONNUE
} bsp_apds_color_t;

/* Mesure brute des 4 canaux */
typedef struct { uint16_t c, r, g, b; } bsp_apds_rgbc_t;

/* Vérifie l'identifiant (0xAB) et active couleur + proximité.
   Renvoie 0 si OK, -1 si pas de réponse, -2 si mauvais identifiant. */
int bsp_apds_init(void);

int bsp_apds_read_rgbc(bsp_apds_rgbc_t *col);      /* 0 = OK */
int bsp_apds_read_proximity(uint8_t *prox);        /* 0 = OK, 0..255 */

/* Décision à partir d'une mesure déjà faite (seuils validés sur la NUCLEO) */
bsp_apds_color_t bsp_apds_classify(const bsp_apds_rgbc_t *col, uint8_t prox);

/* Seuil de proximité "objet dans la pince" (même valeur que dans bsp_apds.c) */
#define BSP_APDS_PROX_MIN  50

/* Mesure + décision avec les seuils validés sur la NUCLEO */
bsp_apds_color_t bsp_apds_get_color(void);

/* Texte de la couleur, pratique pour printf */
const char *bsp_apds_color_name(bsp_apds_color_t c);

#endif /* BSP_APDS_H */
