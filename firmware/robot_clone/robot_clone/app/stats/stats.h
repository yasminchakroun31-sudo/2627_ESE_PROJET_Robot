/*
 * stats.h
 *
 * Objet "stats" (repris du TD6) : une tache de priorite basse qui affiche
 * des statistiques FreeRTOS sur la console toutes les secondes.
 * Desactive au demarrage pour ne pas noyer le shell : commande "s on".
 */

#ifndef STATS_STATS_H_
#define STATS_STATS_H_

#include <stdbool.h>

/* A appeler dans le main, avant vTaskStartScheduler(). L'objet cree sa
 * propre tache ; le main choisit la priorite. */
void stats_init(unsigned int task_priority);

/* Active / coupe l'affichage periodique. */
void stats_enable(bool on);

#endif /* STATS_STATS_H_ */
