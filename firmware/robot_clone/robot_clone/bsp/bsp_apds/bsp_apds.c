/* =====================================================================
 * bsp_apds.c : BSP du capteur couleur/proximité APDS-9960 (carte PAC-Man)
 *  - Bus I2C3 (PC8/PC9), adresse 0x39, partagé avec les ToF
 *  - Code repris du test validé sur NUCLEO-G431RB (03/11/2026)
 *  - Bleu ajouté : seuils RATIO_BLEU_* à calibrer avec une vraie canette
 * ===================================================================== */
#include "bsp_apds.h"
#include "bsp_i2c.h"
#include "main.h"           /* HAL_Delay */

/* --- Registres APDS-9960 --- */
#define APDS_ADDR        0x39
#define APDS_ID_VALUE    0xAB
#define REG_ENABLE       0x80
#define REG_ATIME        0x81
#define REG_PPULSE       0x8E
#define REG_CONTROL      0x8F
#define REG_ID           0x92
#define REG_CDATAL       0x94
#define REG_PDATA        0x9C
#define PON              (1 << 0)
#define AEN              (1 << 1)
#define PEN              (1 << 2)

/* --- Seuils de décision (réglés sur la NUCLEO avec du papier coloré) --- */
#define PROX_MIN         BSP_APDS_PROX_MIN  /* en dessous : rien devant le capteur */
#define CLEAR_MIN        20      /* en dessous : trop sombre            */
#define RATIO_ROUGE      2.5f    /* rouge si R > 2,5 x G                */
#define RATIO_VERT       1.3f    /* vert  si G > 1,3 x R                */
#define RATIO_BLEU_R     1.2f    /* bleu  si B > 1,2 x R ...  A CALIBRER  */
#define RATIO_BLEU_G     1.0f    /* ... et B > 1,0 x G        A CALIBRER  */

static int write_reg(uint8_t reg, uint8_t val)
{
  return bsp_i2c3_write(APDS_ADDR, reg, &val, 1);
}

int bsp_apds_init(void)
{
  uint8_t id = 0;
  if (bsp_i2c3_read(APDS_ADDR, REG_ID, &id, 1) != 0) return -1;   /* pas de réponse */
  if (id != APDS_ID_VALUE)                            return -2;   /* mauvais ID     */

  if (write_reg(REG_ENABLE,  0x00)) return -1;   /* tout éteint                       */
  if (write_reg(REG_ATIME,   0xB6)) return -1;   /* intégration ~206 ms               */
  if (write_reg(REG_CONTROL, 0x07)) return -1;   /* gain couleur 64x, prox 4x, LED 100 mA */
  if (write_reg(REG_PPULSE,  0x87)) return -1;   /* 8 impulsions IR                   */
  if (write_reg(REG_ENABLE, PON | AEN | PEN)) return -1;

  HAL_Delay(250);                                /* attendre la 1re mesure            */
  return 0;
}

int bsp_apds_read_rgbc(bsp_apds_rgbc_t *col)
{
  uint8_t b[8];
  if (bsp_i2c3_read(APDS_ADDR, REG_CDATAL, b, 8) != 0) return -1;
  col->c = b[0] | (b[1] << 8);
  col->r = b[2] | (b[3] << 8);
  col->g = b[4] | (b[5] << 8);
  col->b = b[6] | (b[7] << 8);
  return 0;
}

int bsp_apds_read_proximity(uint8_t *prox)
{
  return bsp_i2c3_read(APDS_ADDR, REG_PDATA, prox, 1);
}

bsp_apds_color_t bsp_apds_classify(const bsp_apds_rgbc_t *col, uint8_t prox)
{
  if (prox < PROX_MIN)                  return APDS_RIEN;
  if (col->c < CLEAR_MIN)               return APDS_SOMBRE;
  if (col->r > RATIO_ROUGE * col->g)    return APDS_ROUGE;
  if (col->b > RATIO_BLEU_R * col->r &&
      col->b > RATIO_BLEU_G * col->g)   return APDS_BLEU;   /* teste avant le vert */
  if (col->g > RATIO_VERT  * col->r)    return APDS_VERT;
  return APDS_INCONNUE;
}

bsp_apds_color_t bsp_apds_get_color(void)
{
  bsp_apds_rgbc_t col;
  uint8_t prox = 0;

  if (bsp_apds_read_rgbc(&col) != 0 || bsp_apds_read_proximity(&prox) != 0)
    return APDS_INCONNUE;
  return bsp_apds_classify(&col, prox);
}

const char *bsp_apds_color_name(bsp_apds_color_t c)
{
  switch (c)
  {
    case APDS_RIEN:   return "rien";
    case APDS_SOMBRE: return "trop sombre";
    case APDS_ROUGE:  return "ROUGE";
    case APDS_VERT:   return "VERT";
    case APDS_BLEU:   return "BLEU";
    default:          return "?";
  }
}
