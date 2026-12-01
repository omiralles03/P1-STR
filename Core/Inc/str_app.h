/**
  ******************************************************************************
  * @file    str_app.h
  * @brief   Nucli de planificacio en temps real (Exercici 5: RMS + Servidor
  *          Esporadic) per a STM32F767ZI + FreeRTOS (CMSIS_V2).
  *
  *          Defineix tots els parametres temporals (escalats 1 ms -> 1 s) i
  *          la interficie publica que es crida des de main.c dins dels blocs
  *          USER CODE protegits de STM32CubeMX.
  ******************************************************************************
  */

#ifndef STR_APP_H
#define STR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "str_drivers.h"
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/**
 * Parametres temporals de l'Exercici 5 (escala 1 ms teoric -> 1 s real):
 * - tau1 : T1 = 5 s, C1 = 1 s  (Prioritat Alta)
 * - SS   : P  = 10 s, Q = 2 s, C_Ai = 1 s (Prioritat Mitjana)
 * - tau2 : T2 = 10 s, C2 = 2 s (Prioritat Baixa)
 */
#define STR_TAU1_PERIOD_MS          5000U
#define STR_TAU1_COMPUTE_MS         1000U

#define STR_TAU2_PERIOD_MS         10000U
#define STR_TAU2_COMPUTE_MS         2000U

#define STR_SS_PERIOD_MS           10000U
#define STR_SS_Q_MAX                   2U
#define STR_SS_COMPUTE_MS           1000U

/**
 * Parametres d'interrupcio del boto i cues FreeRTOS.
 * STR_ALLOW_ONBOARD_USER_BTN = 1 permet disparar SS tambe amb el boto B1 (PC13).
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
 *        Nomes acumula cicles mentre la tasca te la CPU (resistent a preempcio).
 * @param duration_ms Temps de comput C_i a consumir en mil·lisegons.
 */
void STR_BusyWait_CPU_ms(uint32_t duration_ms);

/**
 * @brief Inicialitza els drivers Grove, les cues, semafors, software timers
 *        de reposicio i les tasques FreeRTOS amb prioritats RMS.
 * @param huart_log Handler d'USART3 per a les traces segures per port serie.
 * @param hw        Punter als handlers HAL dels perifèrics Grove (ADC1, I2C1, TIM1).
 */
void STR_App_Init(UART_HandleTypeDef *huart_log, const STR_HwHandles_t *hw);

/**
 * @brief Retorna la capacitat Q disponible del Servidor Esporadic de forma atomica.
 * @return Capacitat actual dins [0, STR_SS_Q_MAX].
 */
uint32_t STR_App_GetSSCapacity(void);

#ifdef __cplusplus
}
#endif

#endif /* STR_APP_H */
