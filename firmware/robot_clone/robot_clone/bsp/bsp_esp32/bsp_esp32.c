/* bsp_esp32.c : liaison ESP32 sur USART3 (envoi seulement pour l'instant) */
#include "bsp_esp32.h"
#include "main.h"
#include "usart.h"        /* huart3 */
#include <string.h>

int bsp_esp32_send(const char *text)
{
  return (HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)strlen(text), 50) == HAL_OK) ? 0 : -1;
}
