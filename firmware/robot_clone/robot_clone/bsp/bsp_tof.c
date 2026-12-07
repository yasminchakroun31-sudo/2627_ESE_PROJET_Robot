/* =====================================================================
 * bsp_tof.c : BSP des 3 capteurs ToF VL53L0X de la carte PAC-Man
 *  - I2C3 : PC8 = SCL, PC9 = SDA (pull-ups internes du STM32)
 *  - XSHUT : PA1 (ToF1), PA2 (ToF2), PA7 (ToF3)
 *  - Adresses : 0x30, 0x31, 0x32
 * Seul fichier du projet qui connaît le VL53L0X et ses broches.
 * ===================================================================== */
#include "bsp_tof.h"
#include "main.h"     /* HAL : autorisé ici, on est dans le BSP */
#include "i2c.h"      /* hi2c3 */

#define TOF_I2C   (&hi2c3)

static GPIO_TypeDef * const xshut_port[BSP_TOF_NB] = {GPIOA, GPIOA, GPIOA};
static const uint16_t       xshut_pin[BSP_TOF_NB]  = {GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_7};
static const uint8_t        tof_addr[BSP_TOF_NB]   = {0x30, 0x31, 0x32};
static uint8_t              tof_ready[BSP_TOF_NB];

/* ===================================================================
 * Initialisation COMPLETE du VL53L0X (calibration + réglages d'usine)
 * Portage en C/HAL de la bibliothèque Pololu vl53l0x-arduino
 * (c) 2017-2022 Pololu Corporation, licence MIT,
 * elle-même basée sur l'API ST STSW-IMG005 (c) STMicroelectronics.
 * =================================================================== */
#define TOF_TIMEOUT_MS  500

static uint8_t tof_stop_var[BSP_TOF_NB] = {0};

static void wr8(uint8_t a, uint8_t reg, uint8_t v)
{ HAL_I2C_Mem_Write(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 100); }

static void wr16(uint8_t a, uint8_t reg, uint16_t v)
{ uint8_t b[2] = {v >> 8, v & 0xFF};
  HAL_I2C_Mem_Write(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 100); }

static void wrN(uint8_t a, uint8_t reg, uint8_t *src, uint8_t n)
{ HAL_I2C_Mem_Write(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, src, n, 100); }

static uint8_t rd8(uint8_t a, uint8_t reg)
{ uint8_t v = 0;
  HAL_I2C_Mem_Read(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 100);
  return v; }

static uint16_t rd16(uint8_t a, uint8_t reg)
{ uint8_t b[2] = {0};
  HAL_I2C_Mem_Read(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 100);
  return (uint16_t)((b[0] << 8) | b[1]); }

static void rdN(uint8_t a, uint8_t reg, uint8_t *dst, uint8_t n)
{ HAL_I2C_Mem_Read(TOF_I2C, a << 1, reg, I2C_MEMADD_SIZE_8BIT, dst, n, 100); }

#define decodeVcselPeriod(r)  (((r) + 1) << 1)
#define calcMacroPeriod(p)    ((((uint32_t)2304 * (p) * 1655) + 500) / 1000)

typedef struct { uint8_t tcc, msrc, dss, pre_range, final_range; } seq_en_t;
typedef struct {
  uint16_t pre_range_vcsel_period_pclks, final_range_vcsel_period_pclks;
  uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
  uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
} seq_to_t;

static uint16_t decodeTimeout(uint16_t r)
{ return (uint16_t)((r & 0x00FF) << (uint16_t)((r & 0xFF00) >> 8)) + 1; }

static uint16_t encodeTimeout(uint32_t mclks)
{
  uint32_t ls = 0; uint16_t ms = 0;
  if (mclks == 0) return 0;
  ls = mclks - 1;
  while ((ls & 0xFFFFFF00) > 0) { ls >>= 1; ms++; }
  return (ms << 8) | (ls & 0xFF);
}

static uint32_t mclksToUs(uint16_t mclks, uint8_t vcsel)
{ uint32_t mp = calcMacroPeriod(vcsel); return ((mclks * mp) + 500) / 1000; }

static uint32_t usToMclks(uint32_t us, uint8_t vcsel)
{ uint32_t mp = calcMacroPeriod(vcsel); return (((us * 1000) + (mp / 2)) / mp); }

static void getSeqEnables(uint8_t a, seq_en_t *e)
{
  uint8_t c = rd8(a, 0x01);                 /* SYSTEM_SEQUENCE_CONFIG */
  e->tcc = (c >> 4) & 1; e->dss = (c >> 3) & 1; e->msrc = (c >> 2) & 1;
  e->pre_range = (c >> 6) & 1; e->final_range = (c >> 7) & 1;
}

static void getSeqTimeouts(uint8_t a, const seq_en_t *e, seq_to_t *t)
{
  t->pre_range_vcsel_period_pclks = decodeVcselPeriod(rd8(a, 0x50));
  t->msrc_dss_tcc_mclks = rd8(a, 0x46) + 1;
  t->msrc_dss_tcc_us = mclksToUs(t->msrc_dss_tcc_mclks, t->pre_range_vcsel_period_pclks);
  t->pre_range_mclks = decodeTimeout(rd16(a, 0x51));
  t->pre_range_us = mclksToUs(t->pre_range_mclks, t->pre_range_vcsel_period_pclks);
  t->final_range_vcsel_period_pclks = decodeVcselPeriod(rd8(a, 0x70));
  t->final_range_mclks = decodeTimeout(rd16(a, 0x71));
  if (e->pre_range) t->final_range_mclks -= t->pre_range_mclks;
  t->final_range_us = mclksToUs(t->final_range_mclks, t->final_range_vcsel_period_pclks);
}

static uint32_t getTimingBudget(uint8_t a)
{
  seq_en_t e; seq_to_t t;
  uint32_t b = 1910 + 960;
  getSeqEnables(a, &e); getSeqTimeouts(a, &e, &t);
  if (e.tcc) b += t.msrc_dss_tcc_us + 590;
  if (e.dss) b += 2 * (t.msrc_dss_tcc_us + 690);
  else if (e.msrc) b += t.msrc_dss_tcc_us + 660;
  if (e.pre_range) b += t.pre_range_us + 660;
  if (e.final_range) b += t.final_range_us + 550;
  return b;
}

static uint8_t setTimingBudget(uint8_t a, uint32_t budget)
{
  seq_en_t e; seq_to_t t;
  uint32_t used = 1910 + 960;
  getSeqEnables(a, &e); getSeqTimeouts(a, &e, &t);
  if (e.tcc) used += t.msrc_dss_tcc_us + 590;
  if (e.dss) used += 2 * (t.msrc_dss_tcc_us + 690);
  else if (e.msrc) used += t.msrc_dss_tcc_us + 660;
  if (e.pre_range) used += t.pre_range_us + 660;
  if (e.final_range)
  {
    used += 550;
    if (used > budget) return 0;
    uint32_t fr = usToMclks(budget - used, t.final_range_vcsel_period_pclks);
    if (e.pre_range) fr += t.pre_range_mclks;
    wr16(a, 0x71, encodeTimeout(fr));
  }
  return 1;
}

static uint8_t getSpadInfo(uint8_t a, uint8_t *count, uint8_t *aperture)
{
  uint8_t tmp;
  wr8(a, 0x80, 0x01); wr8(a, 0xFF, 0x01); wr8(a, 0x00, 0x00);
  wr8(a, 0xFF, 0x06); wr8(a, 0x83, rd8(a, 0x83) | 0x04);
  wr8(a, 0xFF, 0x07); wr8(a, 0x81, 0x01);
  wr8(a, 0x80, 0x01);
  wr8(a, 0x94, 0x6b); wr8(a, 0x83, 0x00);
  uint32_t t0 = HAL_GetTick();
  while (rd8(a, 0x83) == 0x00)
    if (HAL_GetTick() - t0 > TOF_TIMEOUT_MS) return 0;
  wr8(a, 0x83, 0x01);
  tmp = rd8(a, 0x92);
  *count = tmp & 0x7F; *aperture = (tmp >> 7) & 0x01;
  wr8(a, 0x81, 0x00); wr8(a, 0xFF, 0x06); wr8(a, 0x83, rd8(a, 0x83) & ~0x04);
  wr8(a, 0xFF, 0x01); wr8(a, 0x00, 0x01);
  wr8(a, 0xFF, 0x00); wr8(a, 0x80, 0x00);
  return 1;
}

static uint8_t singleRefCal(uint8_t a, uint8_t vhv)
{
  wr8(a, 0x00, 0x01 | vhv);
  uint32_t t0 = HAL_GetTick();
  while ((rd8(a, 0x13) & 0x07) == 0)
    if (HAL_GetTick() - t0 > TOF_TIMEOUT_MS) return 0;
  wr8(a, 0x0B, 0x01);
  wr8(a, 0x00, 0x00);
  return 1;
}

/* Initialisation complète d'un ToF déjà à son adresse a. Renvoie 1 si OK. */
static uint8_t tof_full_init(uint8_t i, uint8_t a)
{
  if (rd8(a, 0xC0) != 0xEE) return 0;

  /* --- DataInit --- */
  wr8(a, 0x89, rd8(a, 0x89) | 0x01);              /* mode I/O 2V8 */
  wr8(a, 0x88, 0x00);
  wr8(a, 0x80, 0x01); wr8(a, 0xFF, 0x01); wr8(a, 0x00, 0x00);
  tof_stop_var[i] = rd8(a, 0x91);
  wr8(a, 0x00, 0x01); wr8(a, 0xFF, 0x00); wr8(a, 0x80, 0x00);
  wr8(a, 0x60, rd8(a, 0x60) | 0x12);              /* MSRC_CONFIG_CONTROL */
  wr16(a, 0x44, (uint16_t)(0.25 * (1 << 7)));     /* signal rate limit 0.25 MCPS */
  wr8(a, 0x01, 0xFF);

  /* --- StaticInit : SPAD de référence --- */
  uint8_t spad_count, aperture;
  if (!getSpadInfo(a, &spad_count, &aperture)) return 0;
  uint8_t map[6];
  rdN(a, 0xB0, map, 6);
  wr8(a, 0xFF, 0x01); wr8(a, 0x4F, 0x00); wr8(a, 0x4E, 0x2C);
  wr8(a, 0xFF, 0x00); wr8(a, 0xB6, 0xB4);
  uint8_t first = aperture ? 12 : 0, enabled = 0;
  for (uint8_t k = 0; k < 48; k++)
  {
    if (k < first || enabled == spad_count) map[k / 8] &= ~(1 << (k % 8));
    else if ((map[k / 8] >> (k % 8)) & 0x1) enabled++;
  }
  wrN(a, 0xB0, map, 6);

  /* --- Réglages par défaut (DefaultTuningSettings ST) --- */
  static const uint8_t tuning[][2] = {
    {0xFF,0x01},{0x00,0x00},{0xFF,0x00},{0x09,0x00},{0x10,0x00},{0x11,0x00},
    {0x24,0x01},{0x25,0xFF},{0x75,0x00},{0xFF,0x01},{0x4E,0x2C},{0x48,0x00},
    {0x30,0x20},{0xFF,0x00},{0x30,0x09},{0x54,0x00},{0x31,0x04},{0x32,0x03},
    {0x40,0x83},{0x46,0x25},{0x60,0x00},{0x27,0x00},{0x50,0x06},{0x51,0x00},
    {0x52,0x96},{0x56,0x08},{0x57,0x30},{0x61,0x00},{0x62,0x00},{0x64,0x00},
    {0x65,0x00},{0x66,0xA0},{0xFF,0x01},{0x22,0x32},{0x47,0x14},{0x49,0xFF},
    {0x4A,0x00},{0xFF,0x00},{0x7A,0x0A},{0x7B,0x00},{0x78,0x21},{0xFF,0x01},
    {0x23,0x34},{0x42,0x00},{0x44,0xFF},{0x45,0x26},{0x46,0x05},{0x40,0x40},
    {0x0E,0x06},{0x20,0x1A},{0x43,0x40},{0xFF,0x00},{0x34,0x03},{0x35,0x44},
    {0xFF,0x01},{0x31,0x04},{0x4B,0x09},{0x4C,0x05},{0x4D,0x04},{0xFF,0x00},
    {0x44,0x00},{0x45,0x20},{0x47,0x08},{0x48,0x28},{0x67,0x00},{0x70,0x04},
    {0x71,0x01},{0x72,0xFE},{0x76,0x00},{0x77,0x00},{0xFF,0x01},{0x0D,0x01},
    {0xFF,0x00},{0x80,0x01},{0x01,0xF8},{0xFF,0x01},{0x8E,0x01},{0x00,0x01},
    {0xFF,0x00},{0x80,0x00}
  };
  for (uint32_t k = 0; k < sizeof(tuning) / 2; k++) wr8(a, tuning[k][0], tuning[k][1]);

  /* --- Interruption "nouvelle mesure prête" --- */
  wr8(a, 0x0A, 0x04);
  wr8(a, 0x84, rd8(a, 0x84) & ~0x10);
  wr8(a, 0x0B, 0x01);

  uint32_t budget = getTimingBudget(a);
  wr8(a, 0x01, 0xE8);
  setTimingBudget(a, budget);

  /* --- Calibrations de référence (VHV puis phase) --- */
  wr8(a, 0x01, 0x01);
  if (!singleRefCal(a, 0x40)) return 0;
  wr8(a, 0x01, 0x02);
  if (!singleRefCal(a, 0x00)) return 0;
  wr8(a, 0x01, 0xE8);
  return 1;
}


/* Pull-ups internes sur PC8/PC9 (R2/R13 non effectives sur la carte) */
static void i2c_pullups(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_AF_OD;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF8_I2C3;
  HAL_GPIO_Init(GPIOC, &g);
}

/* ============================ API publique ============================ */

uint8_t bsp_tof_init(void)
{
  uint8_t ready = 0;
  i2c_pullups();

  /* 1. Éteindre les 3 ToF */
  for (uint8_t i = 0; i < BSP_TOF_NB; i++)
  {
    tof_ready[i] = 0;
    HAL_GPIO_WritePin(xshut_port[i], xshut_pin[i], GPIO_PIN_RESET);
  }
  HAL_Delay(10);

  /* 2. Les allumer un par un : adresse puis initialisation complète */
  for (uint8_t i = 0; i < BSP_TOF_NB; i++)
  {
    HAL_GPIO_WritePin(xshut_port[i], xshut_pin[i], GPIO_PIN_SET);
    HAL_Delay(10);

    if (rd8(0x29, 0xC0) != 0xEE)                 /* absent : on l'éteint */
    {
      HAL_GPIO_WritePin(xshut_port[i], xshut_pin[i], GPIO_PIN_RESET);
      continue;
    }
    wr8(0x29, 0x8A, tof_addr[i]);                 /* nouvelle adresse */
    HAL_Delay(2);

    if (tof_full_init(i, tof_addr[i]))
    {
      tof_ready[i] = 1;
      ready++;
    }
  }
  return ready;
}

uint8_t bsp_tof_is_ready(uint8_t id)
{
  return (id < BSP_TOF_NB) ? tof_ready[id] : 0;
}

uint16_t bsp_tof_read_mm(uint8_t id)
{
  if (id >= BSP_TOF_NB || !tof_ready[id]) return BSP_TOF_ERROR;
  uint8_t a = tof_addr[id];

  wr8(a, 0x80, 0x01); wr8(a, 0xFF, 0x01); wr8(a, 0x00, 0x00);
  wr8(a, 0x91, tof_stop_var[id]);
  wr8(a, 0x00, 0x01); wr8(a, 0xFF, 0x00); wr8(a, 0x80, 0x00);
  wr8(a, 0x00, 0x01);                             /* SYSRANGE_START */

  uint32_t t0 = HAL_GetTick();
  while (rd8(a, 0x00) & 0x01)
    if (HAL_GetTick() - t0 > TOF_TIMEOUT_MS) return BSP_TOF_ERROR;
  t0 = HAL_GetTick();
  while ((rd8(a, 0x13) & 0x07) == 0)
    if (HAL_GetTick() - t0 > TOF_TIMEOUT_MS) return BSP_TOF_ERROR;

  uint16_t mm = rd16(a, 0x1E);                    /* RESULT_RANGE_STATUS + 10 */
  wr8(a, 0x0B, 0x01);                             /* effacer l'interruption */
  return mm;
}
