/**
  ******************************************************************************
  * @file    str_app.h
  * @brief   Nucli de planificacio en temps real (Exercici 5: RMS + Servidor
  *          Esporadic) per a STM32F767ZI + FreeRTOS (CMSIS_V2).
  ******************************************************************************
  */

#ifndef STR_APP_H
#define STR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/**
 * Escalat temporal de l'Exercici 5: 1 ms teoric -> 1 s real (1000 ms).
 */
#define STR_TAU1_PERIOD_MS          5000U
#define STR_TAU1_COMPUTE_MS         1000U

#define STR_TAU2_PERIOD_MS         10000U
#define STR_TAU2_COMPUTE_MS         2000U

#define STR_SS_PERIOD_MS           10000U
#define STR_SS_Q_MAX                   2U
#define STR_SS_COMPUTE_MS           1000U

/**
 * Parametres del boto aperiòdic i cues internes.
 * STR_ALLOW_ONBOARD_USER_BTN = 1 permet provar en sec tambe amb B1 (PC13).
 */
#define STR_BTN_DEBOUNCE_MS          250U
#define STR_APERIODIC_QUEUE_LEN       16U
#define STR_LOG_QUEUE_LEN             32U
#define STR_ALLOW_ONBOARD_USER_BTN     1U

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief Habilita el comptador de cicles Cortex-M7 DWT->CYCCNT.
 *        Inclou el desbloqueig obligatori DWT->LAR = 0xC5ACCE55.
 */
void STR_DWT_Init(void);

/**
 * @brief Consumeix temps real de CPU (busy-wait) calibrat amb DWT->CYCCNT.
 *        Nomes acumula cicles mentre aquesta tasca te la CPU (resistent a preempcio).
 * @param duration_ms Temps de còmput C_i en mil·lisegons.
 */
void STR_BusyWait_CPU_ms(uint32_t duration_ms);

/**
 * @brief Crea les cues, semafors, software timers i tasques FreeRTOS (RMS).
 * @param huart_log Handler d'USART3 per a les traces segures per port serie.
 */
void STR_App_Init(UART_HandleTypeDef *huart_log);

/**
 * @brief Retorna la capacitat Q disponible del Servidor Esporadic de forma segura.
 * @return Capacitat actual dins [0, STR_SS_Q_MAX].
 */
uint32_t STR_App_GetSSCapacity(void);

#ifdef __cplusplus
}
#endif

#endif /* STR_APP_H */
