/* bsp_gauge.c : jauge de batterie BQ27220 (I2C2, 0x55)
 * Commandes "standard" du BQ27220 : valeurs 16 bits, octet de poids faible en premier. */
#include "bsp_gauge.h"
#include "bsp_i2c.h"

#define GAUGE_ADDR       0x55
#define CMD_TEMPERATURE  0x06    /* 0.1 K  */
#define CMD_VOLTAGE      0x08    /* mV     */
#define CMD_CURRENT      0x0C    /* mA     */
#define CMD_SOC          0x2C    /* %      */

static int rd16(uint8_t cmd, uint16_t *v)
{
  uint8_t b[2];
  if (bsp_i2c2_read(GAUGE_ADDR, cmd, b, 2) != 0) return -1;
  *v = (uint16_t)(b[0] | (b[1] << 8));
  return 0;
}

int bsp_gauge_read(bsp_gauge_t *g)
{
  uint16_t t, v, c, s;
  if (rd16(CMD_VOLTAGE, &v) || rd16(CMD_CURRENT, &c) ||
      rd16(CMD_SOC, &s)     || rd16(CMD_TEMPERATURE, &t))
    return -1;

  g->voltage_mv = v;
  g->current_ma = (int16_t)c;
  g->soc_pct    = (s > 100) ? 100 : (uint8_t)s;
  g->temp_dc    = (int16_t)(t - 2731);           /* 0.1 K -> 0.1 degC */
  return 0;
}
