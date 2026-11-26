/**
  ******************************************************************************
  * @file    str_drivers.h
  * @brief   Interficie modular dels drivers de sensors i actuadors (Grove).
  *          Fase 1: stubs desacoplables per validar la planificacio en sec.
  ******************************************************************************
  */

#ifndef STR_DRIVERS_H
#define STR_DRIVERS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Estat compartit dels sensors i actuadors del sistema STR.
 */
typedef struct
{
  float    temperature_c;     /**< Temperatura llegida del Grove Temp (C) */
  float    temp_threshold_c;  /**< Llindar ajustat pel potenciometre (C) */
  bool     relay_on;          /**< Estat actual del Grove Relay */
  uint16_t light_raw;         /**< Lectura bruta ADC del Grove Light Sensor */
  uint16_t pot_raw;           /**< Lectura bruta ADC del Grove Rotary Angle */
  bool     buzzer_active;     /**< Estat del Grove Buzzer durant SS */
  uint8_t  servo_angle_deg;   /**< Posicio del Grove Analog Servo (0..180) */
  uint32_t current_q;         /**< Capacitat Q actual del Servidor Esporadic */
  uint32_t aperiodic_count;   /**< Nombre de peticions aperiòdiques ateses */
} STR_SystemState_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief Inicialitza l'estat dels drivers i el maquinari associat.
 * @param state Punter a l'estructura d'estat del sistema.
 */
void STR_Drivers_Init(STR_SystemState_t *state);

/**
 * @brief Pas funcional de la tasca tau1 (temperatura + rele).
 * @param state Punter a l'estructura d'estat del sistema.
 */
void STR_Drivers_Tau1_Step(STR_SystemState_t *state);

/**
 * @brief Pas funcional del Servidor Esporadic (buzzer + servo).
 * @param state  Punter a l'estructura d'estat del sistema.
 * @param req_id Identificador sequencial de la peticio aperiòdica.
 */
void STR_Drivers_SS_Step(STR_SystemState_t *state, uint32_t req_id);

/**
 * @brief Pas funcional de la tasca tau2 (llum + potenciometre + LCD RGB).
 * @param state     Punter a l'estructura d'estat del sistema.
 * @param current_q Capacitat Q disponible en aquest instant.
 */
void STR_Drivers_Tau2_Step(STR_SystemState_t *state, uint32_t current_q);

#ifdef __cplusplus
}
#endif

#endif /* STR_DRIVERS_H */
