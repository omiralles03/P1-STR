/**
  ******************************************************************************
  * @file    str_drivers.h
  * @brief   Interficie modular dels drivers reals dels sensors i actuadors Grove
  *          (Fase 2) per a la Practica 1 de Sistemes de Temps Real (STR).
  *
  *          Mapa de connexions sobre ST Nucleo-F767ZI + Grove Base Shield (3V3):
  *          - A0 (PA3  / ADC1_IN3)  : Grove Temperature Sensor v1.2 (tau1)
  *          - A1 (PC0  / ADC1_IN10) : Grove Light Sensor v1.2       (tau2)
  *          - A2 (PC3  / ADC1_IN13) : Grove Rotary Angle Sensor v1.2(tau2)
  *          - D7 (PF13 / GPIO_Out)  : Grove Relay v1.2              (tau1)
  *          - D6 (PE9  / GPIO_Out)  : Grove Buzzer v1.2             (SS)
  *          - D5 (PE11 / TIM1_CH2)  : Grove Analog Servo (PWM 50Hz) (SS)
  *          - I2C (PB8/PB9 / I2C1)  : Grove LCD RGB Backlight v1.4  (tau2)
  ******************************************************************************
  */

#ifndef STR_DRIVERS_H
#define STR_DRIVERS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Agrupa els handlers HAL generats per CubeMX que necessiten els drivers.
 *        Passar-los per punter evita dependre de variables globals externes.
 */
typedef struct
{
  ADC_HandleTypeDef *hadc;   /**< Handler d'ADC1 (temperatura, llum, potenciometre) */
  I2C_HandleTypeDef *hi2c;   /**< Handler d'I2C1 (pantalla Grove LCD RGB v1.4) */
  TIM_HandleTypeDef *htim;   /**< Handler de TIM1 (PWM CH2 a 50 Hz per al servo) */
} STR_HwHandles_t;

/**
 * @brief Estat compartit dels sensors i actuadors del sistema STR.
 *        Cada tasca actualitza els seus camps i llegeix els de les altres.
 */
typedef struct
{
  float    temperature_c;     /**< Temperatura actual en graus Celsius (tau1) */
  float    temp_threshold_c;  /**< Llindar de temperatura ajustat pel potenciometre (tau2) */
  bool     relay_on;          /**< Estat actual del Grove Relay: true=ON, false=OFF (tau1) */
  uint16_t light_raw;         /**< Lectura bruta ADC de 12 bits del sensor de llum (0..4095) */
  uint8_t  light_pct;         /**< Nivell de llum normalitzat en percentatge (0..100%) */
  uint16_t pot_raw;           /**< Lectura bruta ADC de 12 bits del potenciometre (0..4095) */
  bool     buzzer_active;     /**< Estat del Grove Buzzer durant l'execucio de SS */
  uint8_t  servo_angle_deg;   /**< Posicio actual del Grove Analog Servo (0 o 180 graus) */
  uint32_t current_q;         /**< Capacitat Q actual del Servidor Esporadic */
  uint32_t aperiodic_count;   /**< Nombre total de peticions aperiòdiques ateses */
  bool     lcd_ready;         /**< true si s'ha detectat la pantalla LCD al bus I2C1 */
} STR_SystemState_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief Inicialitza el maquinari dels drivers Grove, el mutex d'ADC1,
 *        el canal PWM del servo i la pantalla LCD RGB per I2C1.
 * @param hw    Punter als handlers HAL (hadc1, hi2c1, htim1).
 * @param state Punter a l'estructura d'estat del sistema a inicialitzar.
 */
void STR_Drivers_Init(const STR_HwHandles_t *hw, STR_SystemState_t *state);

/**
 * @brief Executa la logica funcional de la tasca tau1:
 *        llegeix el sensor de temperatura (ADC1_IN3) i acciona el rele (D7).
 * @param state Punter a l'estructura d'estat compartit del sistema.
 */
void STR_Drivers_Tau1_Step(STR_SystemState_t *state);

/**
 * @brief Inicia l'actuacio fisica del Servidor Esporadic (SS):
 *        activa el buzzer (D6) i mou el servo analogic (D5 / TIM1_CH2).
 * @param state  Punter a l'estructura d'estat compartit del sistema.
 * @param req_id Identificador sequencial de la peticio aperiòdica.
 */
void STR_Drivers_SS_Begin(STR_SystemState_t *state, uint32_t req_id);

/**
 * @brief Finalitza l'actuacio fisica del Servidor Esporadic (SS):
 *        apaga el buzzer en acabar el temps de comput C_Ai = 1 s.
 * @param state Punter a l'estructura d'estat compartit del sistema.
 */
void STR_Drivers_SS_End(STR_SystemState_t *state);

/**
 * @brief Executa la logica funcional de la tasca tau2:
 *        llegeix llum (ADC1_IN10), potenciometre (ADC1_IN13) i refresca
 *        el text i color RGB de la pantalla Grove LCD (I2C1).
 * @param state     Punter a l'estructura d'estat compartit del sistema.
 * @param current_q Capacitat Q disponible en aquest instant.
 */
void STR_Drivers_Tau2_Step(STR_SystemState_t *state, uint32_t current_q);

#ifdef __cplusplus
}
#endif

#endif /* STR_DRIVERS_H */
