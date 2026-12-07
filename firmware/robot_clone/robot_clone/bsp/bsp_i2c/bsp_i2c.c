/* =====================================================================
 * bsp_i2c.c : acces aux bus I2C3 (DMA) et I2C2 (bloquant)
 * ===================================================================== */
#include "bsp_i2c.h"
#include "main.h"
#include "i2c.h"            /* hi2c2, hi2c3, MX_I2C3_Init */

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#define I2C_TIMEOUT_MS  20

static SemaphoreHandle_t i2c3_done;          /* donne par l'ISR en fin de DMA */
static volatile int8_t   i2c3_status;        /* 0 = OK, -1 = erreur          */

/* Pull-ups internes sur PC8/PC9 : R2/R13 ne sont pas montees sur la carte */
static void i2c3_pullups(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode      = GPIO_MODE_AF_OD;
  g.Pull      = GPIO_PULLUP;
  g.Speed     = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF8_I2C3;
  HAL_GPIO_Init(GPIOC, &g);
}

void bsp_i2c_init(void)
{
  i2c3_pullups();
  i2c3_done = xSemaphoreCreateBinary();
  configASSERT(i2c3_done != NULL);
}

static int scheduler_running(void)
{
  return xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

/* Bus bloque (un capteur tient SDA, DMA perdu...) : on relance le peripherique */
static void i2c3_recover(void)
{
  HAL_I2C_DeInit(&hi2c3);
  MX_I2C3_Init();
  i2c3_pullups();
}

static int i2c3_wait(void)
{
  if (xSemaphoreTake(i2c3_done, pdMS_TO_TICKS(I2C_TIMEOUT_MS)) != pdTRUE)
  {
    i2c3_recover();
    return -1;
  }
  return i2c3_status;
}

int bsp_i2c3_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
  if (!scheduler_running())
    return (HAL_I2C_Mem_Read(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                             data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;

  xSemaphoreTake(i2c3_done, 0);              /* purge un ancien jeton */
  i2c3_status = -1;
  if (HAL_I2C_Mem_Read_DMA(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, data, len) != HAL_OK)
    return -1;
  return i2c3_wait();
}

int bsp_i2c3_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len)
{
  if (!scheduler_running())
    return (HAL_I2C_Mem_Write(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                              (uint8_t *)data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;

  xSemaphoreTake(i2c3_done, 0);
  i2c3_status = -1;
  if (HAL_I2C_Mem_Write_DMA(&hi2c3, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            (uint8_t *)data, len) != HAL_OK)
    return -1;
  return i2c3_wait();
}

int bsp_i2c2_read(uint8_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
  return (HAL_I2C_Mem_Read(&hi2c2, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                           data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

int bsp_i2c2_write(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len)
{
  return (HAL_I2C_Mem_Write(&hi2c2, addr << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            (uint8_t *)data, len, I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

/* ---------- Fin de transfert DMA I2C3 (sous interruption) ---------- */
static void i2c3_done_from_isr(int8_t status)
{
  BaseType_t woken = pdFALSE;
  i2c3_status = status;
  xSemaphoreGiveFromISR(i2c3_done, &woken);
  portYIELD_FROM_ISR(woken);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C3) i2c3_done_from_isr(0);
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C3) i2c3_done_from_isr(0);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C3) i2c3_done_from_isr(-1);
}
