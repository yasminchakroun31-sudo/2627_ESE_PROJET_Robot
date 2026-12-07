/*
 * stats.c
 *
 * Objet "stats" (repris du TD6) : affiche des statistiques toutes les secondes.
 *
 * Pourquoi une tache dediee, et pas un handler de l'app ?
 * - printf sur l'UART, en polling : des dizaines de ms. Dans un handler de
 *   l'app, ca casserait le run-to-completion.
 * - uxTaskGetSystemState() suspend le scheduler pendant son execution : outil
 *   de debug, a garder en priorite basse.
 */

#include "stats.h"

#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#define STATS_STACK_DEPTH 384     /* en mots de 32 bits (tableau des taches + printf) */
#define STATS_PERIOD_MS   1000
#define STATS_MAX_TASKS   12

static volatile bool enabled = false;

void stats_enable(bool on)
{
    enabled = on;
}

static void stats_task(void *unused)
{
    (void)unused;
    static TaskStatus_t tasks[STATS_MAX_TASKS];

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATS_PERIOD_MS));
        if (!enabled) continue;

        unsigned long uptime_s = (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ);
        printf("\r\n--- uptime: %lu s ---\r\n", uptime_s);

        /* 1. Le tas : taille, libre, minimum jamais atteint */
        printf("Tas : %u octets, libre %u, minimum atteint %u\r\n",
               (unsigned)configTOTAL_HEAP_SIZE, (unsigned)xPortGetFreeHeapSize(),
               (unsigned)xPortGetMinimumEverFreeHeapSize());

        /* 2. Les piles : marge minimale restante de chaque tache (high water mark) */
        UBaseType_t n = uxTaskGetSystemState(tasks, STATS_MAX_TASKS, NULL);
        for (UBaseType_t i = 0; i < n; i++) {
            printf("  %-8s prio %2u  marge pile %4u mots\r\n", tasks[i].pcTaskName,
                   (unsigned)tasks[i].uxCurrentPriority, (unsigned)tasks[i].usStackHighWaterMark);
        }
    }
}

void stats_init(unsigned int task_priority)
{
    BaseType_t ok = xTaskCreate(stats_task, "STATS", STATS_STACK_DEPTH,
                                NULL, task_priority, NULL);
    configASSERT(ok == pdPASS);
}
