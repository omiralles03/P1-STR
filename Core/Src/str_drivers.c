/**
  ******************************************************************************
  * @file    str_drivers.c
  * @brief   Implementacio Fase 1 (stubs) dels drivers Grove per a STR Pràctica 1.
  *          No utilitza retards bloquejants; el temps de comput C_i es simula
  *          exclusivament amb DWT->CYCCNT a str_app.c.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "str_drivers.h"
#include <stddef.h>

/* Private defines -----------------------------------------------------------*/
#define STR_DEFAULT_TEMP_C            22.0f
#define STR_DEFAULT_THRESHOLD_C       25.0f

/* Public functions ----------------------------------------------------------*/

void STR_Drivers_Init(STR_SystemState_t *state)
{
  if (state == NULL)
  {
    return;
  }

  state->temperature_c    = STR_DEFAULT_TEMP_C;
  state->temp_threshold_c = STR_DEFAULT_THRESHOLD_C;
  state->relay_on         = false;
  state->light_raw        = 0U;
  state->pot_raw          = 0U;
  state->buzzer_active    = false;
  state->servo_angle_deg  = 0U;
  state->current_q        = 2U;
  state->aperiodic_count  = 0U;

  /* TODO (Fase 2): Inicialitzar ADC1, PWM TIM1 (buzzer/servo), GPIO rele i LCD RGB I2C1 */
}

void STR_Drivers_Tau1_Step(STR_SystemState_t *state)
{
  if (state == NULL)
  {
    return;
  }

  /* TODO (Fase 2):
   * 1. Llegir Grove Temperature Sensor v1.2 (ADC1_IN3 / PA3) i convertir a graus C.
   * 2. Comparar amb state->temp_threshold_c i accionar Grove Relay v1.2 (PF13 / D7).
   */
  state->relay_on = (state->temperature_c >= state->temp_threshold_c);
}

void STR_Drivers_SS_Step(STR_SystemState_t *state, uint32_t req_id)
{
  if (state == NULL)
  {
    return;
  }

  state->aperiodic_count = req_id;
  state->buzzer_active   = true;
  state->servo_angle_deg = ((req_id % 2U) != 0U) ? 180U : 0U;

  /* TODO (Fase 2):
   * 1. Activar Grove Buzzer v1.2 (D6 / PE9).
   * 2. Moure Grove Analog Servo (D5 / PE11 PWM) a state->servo_angle_deg.
   *    (Nota: desactivar buzzer en sortir si cal dins la mateixa fase sense bloquejar).
   */
}

void STR_Drivers_Tau2_Step(STR_SystemState_t *state, uint32_t current_q)
{
  if (state == NULL)
  {
    return;
  }

  state->current_q = current_q;

  /* TODO (Fase 2):
   * 1. Llegir Grove Light Sensor v1.2 (ADC1_IN10 / PC0) -> state->light_raw.
   * 2. Llegir Grove Rotary Angle Sensor v1.2 (ADC1_IN13 / PC3) -> state->pot_raw
   *    i actualitzar state->temp_threshold_c.
   * 3. Actualitzar Grove LCD RGB Backlight v1.4 (I2C1: 0x3E text, 0x62 RGB)
   *    amb temperatura, llindar, estat del rele i capacitat Q.
   */
}
