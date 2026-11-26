/**
  ******************************************************************************
  * @file    str_app.c
  * @brief   Implementacio del planificador RMS amb Servidor Esporadic (Exercici 5)
  *          sobre STM32F767ZI (96 MHz) i FreeRTOS CMSIS_V2.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "str_app.h"
#include "str_drivers.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
#include "cmsis_os2.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* Compile-time checks -------------------------------------------------------*/
#if (configUSE_PREEMPTION == 0)
#error "STR: configUSE_PREEMPTION ha d'estar activat (1) per a planificacio RMS."
#endif

#if (configUSE_TIMERS == 0)
#error "STR: configUSE_TIMERS ha d'estar activat (1) per a les reposicions del Servidor Esporadic."
#endif

#if (INCLUDE_vTaskDelayUntil == 0)
#error "STR: INCLUDE_vTaskDelayUntil ha d'estar activat (1) per a periodicitat estricta."
#endif

#if (configTIMER_TASK_PRIORITY <= 40)
#warning "STR: configTIMER_TASK_PRIORITY ha de ser > 40 (recomanat 48) a P1-ST.ioc per garantir reposicio exacta de Q sota preempcio!"
#endif

/* Private defines -----------------------------------------------------------*/
#define DWT_LAR_UNLOCK_KEY          0xC5ACCE55UL

/* Prioritats RMS alineades amb CMSIS_V2 (configMAX_PRIORITIES = 56) */
#define STR_PRIO_TAU1               ((UBaseType_t)osPriorityHigh)         /* 40 */
#define STR_PRIO_SS                 ((UBaseType_t)osPriorityAboveNormal)  /* 32 */
#define STR_PRIO_TAU2               ((UBaseType_t)osPriorityNormal)       /* 24 */
#define STR_PRIO_LOGGER             ((UBaseType_t)osPriorityLow)          /*  8 */

/* Piles en paraules de 32 bits (4 * 384 = 1536 B per tasca) */
#define STR_STACK_TAU1              384U
#define STR_STACK_SS                384U
#define STR_STACK_TAU2              384U
#define STR_STACK_LOGGER            384U

/* Mascares d'estat actiu a CPU per governar els LEDs sense interferencies */
#define STR_CPU_MASK_TAU2           (1U << 0)
#define STR_CPU_MASK_SS             (1U << 1)
#define STR_CPU_MASK_TAU1           (1U << 2)

/* Private typedef -----------------------------------------------------------*/
typedef struct
{
  uint32_t   req_id;
  TickType_t arrival_tick;
} STR_AperiodicEvent_t;

typedef enum
{
  STR_LOG_BOOT = 0,
  STR_LOG_TAU1_START,
  STR_LOG_TAU1_END,
  STR_LOG_TAU2_START,
  STR_LOG_TAU2_END,
  STR_LOG_EXTI_ARRIVAL,
  STR_LOG_EXTI_DROPPED,
  STR_LOG_SS_WAIT_Q,
  STR_LOG_SS_START,
  STR_LOG_SS_END,
  STR_LOG_SS_REPLENISH,
  STR_LOG_SS_TMR_ERR
} STR_LogEventType_t;

typedef struct
{
  TickType_t         tick;
  STR_LogEventType_t type;
  uint32_t           arg1;
  uint32_t           arg2;
  uint32_t           arg3;
} STR_LogMsg_t;

/* Private variables ---------------------------------------------------------*/
static UART_HandleTypeDef *s_logUart = NULL;

static QueueHandle_t     s_aperiodicQueue = NULL;
static QueueHandle_t     s_logQueue       = NULL;
static SemaphoreHandle_t s_ssCapacitySem  = NULL;
static TimerHandle_t     s_replenishTimers[STR_SS_Q_MAX];

static volatile uint32_t s_capacityQ       = STR_SS_Q_MAX;
static volatile uint8_t  s_timerInUse[STR_SS_Q_MAX];
static volatile uint32_t s_activeCpuMask   = 0U;

static volatile uint32_t   s_aperiodicSeq  = 0U;
static volatile TickType_t s_lastBtnTick   = 0U;
static volatile uint8_t    s_btnFirstPress = 1U;

static TickType_t        s_systemStartTick = 0U;
static STR_SystemState_t s_sysState;

/* Private function prototypes -----------------------------------------------*/
static void prvUpdateCpuLeds(void);
static void prvTaskEnterCpu(uint32_t mask);
static void prvTaskExitCpu(uint32_t mask);

static void prvLogEvent(STR_LogEventType_t type, uint32_t arg1, uint32_t arg2, uint32_t arg3);
static void prvLogEventFromISR(TickType_t tick,
                               STR_LogEventType_t type,
                               uint32_t arg1,
                               uint32_t arg2,
                               uint32_t arg3,
                               BaseType_t *pxHigherPriorityTaskWoken);

static void prvReplenishTimerCallback(TimerHandle_t xTimer);
static void prvTaskTau1(void *pvParameters);
static void prvTaskSS(void *pvParameters);
static void prvTaskTau2(void *pvParameters);
static void prvTaskLogger(void *pvParameters);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Actualitza els 3 LEDs de la Nucleo mostrant exclusivament la tasca
 *        activa de maxima prioritat (Verd=tau1, Vermell=SS, Blau=tau2).
 * @note  S'ha de cridar dins d'una seccio critica.
 */
static void prvUpdateCpuLeds(void)
{
  GPIO_PinState ld1 = GPIO_PIN_RESET; /* Verd  - tau1 */
  GPIO_PinState ld3 = GPIO_PIN_RESET; /* Vermell - SS */
  GPIO_PinState ld2 = GPIO_PIN_RESET; /* Blau  - tau2 */

  if ((s_activeCpuMask & STR_CPU_MASK_TAU1) != 0U)
  {
    ld1 = GPIO_PIN_SET;
  }
  else if ((s_activeCpuMask & STR_CPU_MASK_SS) != 0U)
  {
    ld3 = GPIO_PIN_SET;
  }
  else if ((s_activeCpuMask & STR_CPU_MASK_TAU2) != 0U)
  {
    ld2 = GPIO_PIN_SET;
  }

  HAL_GPIO_WritePin(LD1_GPIO_Port, LD1_Pin, ld1);
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, ld3);
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, ld2);
}

static void prvTaskEnterCpu(uint32_t mask)
{
  taskENTER_CRITICAL();
  s_activeCpuMask |= mask;
  prvUpdateCpuLeds();
  taskEXIT_CRITICAL();
}

static void prvTaskExitCpu(uint32_t mask)
{
  taskENTER_CRITICAL();
  s_activeCpuMask &= ~mask;
  prvUpdateCpuLeds();
  taskEXIT_CRITICAL();
}

static void prvLogEvent(STR_LogEventType_t type, uint32_t arg1, uint32_t arg2, uint32_t arg3)
{
  STR_LogMsg_t msg;

  if (s_logQueue == NULL)
  {
    return;
  }

  msg.tick = xTaskGetTickCount();
  msg.type = type;
  msg.arg1 = arg1;
  msg.arg2 = arg2;
  msg.arg3 = arg3;

  (void)xQueueSend(s_logQueue, &msg, 0U);
}

static void prvLogEventFromISR(TickType_t tick,
                               STR_LogEventType_t type,
                               uint32_t arg1,
                               uint32_t arg2,
                               uint32_t arg3,
                               BaseType_t *pxHigherPriorityTaskWoken)
{
  STR_LogMsg_t msg;

  if (s_logQueue == NULL)
  {
    return;
  }

  msg.tick = tick;
  msg.type = type;
  msg.arg1 = arg1;
  msg.arg2 = arg2;
  msg.arg3 = arg3;

  (void)xQueueSendFromISR(s_logQueue, &msg, pxHigherPriorityTaskWoken);
}

/**
 * @brief Callback del Software Timer one-shot de reposicio del Servidor Esporadic.
 *        S'executa exactament a t_A + P i retorna +1 unitat a Q (fins a STR_SS_Q_MAX).
 */
static void prvReplenishTimerCallback(TimerHandle_t xTimer)
{
  uint32_t slot = (uint32_t)(uintptr_t)pvTimerGetTimerID(xTimer);
  uint32_t q_after = 0U;
  uint8_t  do_give = 0U;

  taskENTER_CRITICAL();
  if (slot < STR_SS_Q_MAX)
  {
    s_timerInUse[slot] = 0U;
  }
  if (s_capacityQ < STR_SS_Q_MAX)
  {
    s_capacityQ++;
    do_give = 1U;
  }
  q_after = s_capacityQ;
  taskEXIT_CRITICAL();

  if (do_give != 0U)
  {
    (void)xSemaphoreGive(s_ssCapacitySem);
  }

  prvLogEvent(STR_LOG_SS_REPLENISH, slot, q_after, STR_SS_Q_MAX);
}

static void prvTaskTau1(void *pvParameters)
{
  TickType_t xLastWakeTime = s_systemStartTick;
  uint32_t instance = 0U;
  (void)pvParameters;

  for (;;)
  {
    instance++;

    prvTaskEnterCpu(STR_CPU_MASK_TAU1);
    prvLogEvent(STR_LOG_TAU1_START, instance, 0U, 0U);

    STR_Drivers_Tau1_Step(&s_sysState);
    STR_BusyWait_CPU_ms(STR_TAU1_COMPUTE_MS);

    prvTaskExitCpu(STR_CPU_MASK_TAU1);
    prvLogEvent(STR_LOG_TAU1_END, instance, 0U, 0U);

    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(STR_TAU1_PERIOD_MS));
  }
}

static void prvTaskSS(void *pvParameters)
{
  STR_AperiodicEvent_t ev;
  (void)pvParameters;

  for (;;)
  {
    if (xQueueReceive(s_aperiodicQueue, &ev, portMAX_DELAY) == pdPASS)
    {
      /* Comprova si hi ha capacitat Q > 0; si Q == 0, s'espera fins la reposicio */
      if (xSemaphoreTake(s_ssCapacitySem, 0U) != pdTRUE)
      {
        prvLogEvent(STR_LOG_SS_WAIT_Q, ev.req_id, 0U, STR_SS_Q_MAX);
        (void)xSemaphoreTake(s_ssCapacitySem, portMAX_DELAY);
      }

      /* Instant d'activacio t_A un cop adquirida 1 unitat de capacitat */
      TickType_t t_act = xTaskGetTickCount();
      uint32_t q_after = 0U;
      uint32_t slot = STR_SS_Q_MAX;

      taskENTER_CRITICAL();
      if (s_capacityQ > 0U)
      {
        s_capacityQ--;
      }
      q_after = s_capacityQ;

      for (uint32_t i = 0U; i < STR_SS_Q_MAX; i++)
      {
        if (s_timerInUse[i] == 0U)
        {
          s_timerInUse[i] = 1U;
          slot = i;
          break;
        }
      }
      taskEXIT_CRITICAL();

      if (slot < STR_SS_Q_MAX)
      {
        if (xTimerStart(s_replenishTimers[slot], 0U) != pdPASS)
        {
          taskENTER_CRITICAL();
          s_timerInUse[slot] = 0U;
          taskEXIT_CRITICAL();
          prvLogEvent(STR_LOG_SS_TMR_ERR, ev.req_id, slot, 0U);
        }
      }
      else
      {
        prvLogEvent(STR_LOG_SS_TMR_ERR, ev.req_id, slot, 0U);
      }

      prvLogEvent(STR_LOG_SS_START,
                  ev.req_id,
                  q_after,
                  (uint32_t)(t_act + pdMS_TO_TICKS(STR_SS_PERIOD_MS)));

      prvTaskEnterCpu(STR_CPU_MASK_SS);

      STR_Drivers_SS_Step(&s_sysState, ev.req_id);
      STR_BusyWait_CPU_ms(STR_SS_COMPUTE_MS);

      prvTaskExitCpu(STR_CPU_MASK_SS);

      uint32_t resp_ms = (uint32_t)(xTaskGetTickCount() - ev.arrival_tick);
      prvLogEvent(STR_LOG_SS_END, ev.req_id, resp_ms, STR_App_GetSSCapacity());
    }
  }
}

static void prvTaskTau2(void *pvParameters)
{
  TickType_t xLastWakeTime = s_systemStartTick;
  uint32_t instance = 0U;
  (void)pvParameters;

  for (;;)
  {
    instance++;

    prvTaskEnterCpu(STR_CPU_MASK_TAU2);
    prvLogEvent(STR_LOG_TAU2_START, instance, STR_App_GetSSCapacity(), 0U);

    STR_Drivers_Tau2_Step(&s_sysState, STR_App_GetSSCapacity());
    STR_BusyWait_CPU_ms(STR_TAU2_COMPUTE_MS);

    prvTaskExitCpu(STR_CPU_MASK_TAU2);
    prvLogEvent(STR_LOG_TAU2_END, instance, STR_App_GetSSCapacity(), 0U);

    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(STR_TAU2_PERIOD_MS));
  }
}

static void prvTaskLogger(void *pvParameters)
{
  STR_LogMsg_t msg;
  char buf[160];
  (void)pvParameters;

  for (;;)
  {
    if (xQueueReceive(s_logQueue, &msg, portMAX_DELAY) == pdPASS)
    {
      int len = 0;

      switch (msg.type)
      {
        case STR_LOG_BOOT:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] BOOT   STR P1 Ex5 | T1=5s C1=1s | SS P=10s Q=%lus | T2=10s C2=2s | SYSCLK=%lu Hz\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2);
          break;

        case STR_LOG_TAU1_START:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] TAU1   INICI inst=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1);
          break;

        case STR_LOG_TAU1_END:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] TAU1   FI    inst=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1);
          break;

        case STR_LOG_TAU2_START:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] TAU2   INICI inst=%lu Q=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2);
          break;

        case STR_LOG_TAU2_END:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] TAU2   FI    inst=%lu Q=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2);
          break;

        case STR_LOG_EXTI_ARRIVAL:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] EXTI   ARRIBADA req=%lu pin=0x%04lX Q=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2,
                         (unsigned long)msg.arg3);
          break;

        case STR_LOG_EXTI_DROPPED:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] EXTI   DESCARTADA (cua plena) req=%lu pin=0x%04lX\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2);
          break;

        case STR_LOG_SS_WAIT_Q:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] SS     ESPERA_Q req=%lu Q=%lu/%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2,
                         (unsigned long)msg.arg3);
          break;

        case STR_LOG_SS_START:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] SS     INICI req=%lu Q_restant=%lu repl_a=%lu ms\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2,
                         (unsigned long)msg.arg3);
          break;

        case STR_LOG_SS_END:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] SS     FI    req=%lu R=%lu ms Q=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2,
                         (unsigned long)msg.arg3);
          break;

        case STR_LOG_SS_REPLENISH:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] SS     REPOSICIO slot=%lu Q=%lu/%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2,
                         (unsigned long)msg.arg3);
          break;

        case STR_LOG_SS_TMR_ERR:
          len = snprintf(buf, sizeof(buf),
                         "[%6lu ms] SS     ERROR_TIMER req=%lu slot=%lu\r\n",
                         (unsigned long)msg.tick,
                         (unsigned long)msg.arg1,
                         (unsigned long)msg.arg2);
          break;

        default:
          len = 0;
          break;
      }

      if ((len > 0) && (s_logUart != NULL))
      {
        uint16_t tx_len = (len < (int)sizeof(buf)) ? (uint16_t)len : (uint16_t)(sizeof(buf) - 1U);
        (void)HAL_UART_Transmit(s_logUart, (uint8_t *)buf, tx_len, HAL_MAX_DELAY);
      }
    }
  }
}

/* Public functions ----------------------------------------------------------*/

void STR_DWT_Init(void)
{
  /* Habilita el modul de depuracio/traça del nucli Cortex-M7 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  /* A Cortex-M7 cal desbloquejar els registres DWT abans d'escriure-hi */
  DWT->LAR = DWT_LAR_UNLOCK_KEY;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void STR_BusyWait_CPU_ms(uint32_t duration_ms)
{
  if (duration_ms == 0U)
  {
    return;
  }

  const uint64_t target_cycles = ((uint64_t)SystemCoreClock / 1000ULL) * (uint64_t)duration_ms;
  /* Salts > 100 us indiquen que la tasca ha estat desallotjada per una tasca o ISR */
  const uint32_t max_step_cycles = SystemCoreClock / 10000U;

  uint64_t accumulated = 0ULL;
  uint32_t prev = DWT->CYCCNT;

  while (accumulated < target_cycles)
  {
    uint32_t now = DWT->CYCCNT;
    uint32_t delta = now - prev; /* Resta modular segura davant wrap-around de 32 bits */
    prev = now;

    if (delta <= max_step_cycles)
    {
      accumulated += (uint64_t)delta;
    }
  }
}

uint32_t STR_App_GetSSCapacity(void)
{
  uint32_t q_val;

  taskENTER_CRITICAL();
  q_val = s_capacityQ;
  taskEXIT_CRITICAL();

  return q_val;
}

void STR_App_Init(UART_HandleTypeDef *huart_log)
{
  if (huart_log == NULL)
  {
    Error_Handler();
  }

  s_logUart = huart_log;
  s_systemStartTick = xTaskGetTickCount();
  s_capacityQ = STR_SS_Q_MAX;
  s_activeCpuMask = 0U;
  prvUpdateCpuLeds();

  STR_Drivers_Init(&s_sysState);

  s_logQueue = xQueueCreate(STR_LOG_QUEUE_LEN, sizeof(STR_LogMsg_t));
  if (s_logQueue == NULL)
  {
    Error_Handler();
  }

  s_aperiodicQueue = xQueueCreate(STR_APERIODIC_QUEUE_LEN, sizeof(STR_AperiodicEvent_t));
  if (s_aperiodicQueue == NULL)
  {
    Error_Handler();
  }

  s_ssCapacitySem = xSemaphoreCreateCounting(STR_SS_Q_MAX, STR_SS_Q_MAX);
  if (s_ssCapacitySem == NULL)
  {
    Error_Handler();
  }

  for (uint32_t i = 0U; i < STR_SS_Q_MAX; i++)
  {
    s_timerInUse[i] = 0U;
    s_replenishTimers[i] = xTimerCreate("SS_Repl",
                                        pdMS_TO_TICKS(STR_SS_PERIOD_MS),
                                        pdFALSE,
                                        (void *)(uintptr_t)i,
                                        prvReplenishTimerCallback);
    if (s_replenishTimers[i] == NULL)
    {
      Error_Handler();
    }
  }

  if (xTaskCreate(prvTaskTau1, "Tau1", STR_STACK_TAU1, NULL, STR_PRIO_TAU1, NULL) != pdPASS)
  {
    Error_Handler();
  }

  if (xTaskCreate(prvTaskSS, "ServEsp", STR_STACK_SS, NULL, STR_PRIO_SS, NULL) != pdPASS)
  {
    Error_Handler();
  }

  if (xTaskCreate(prvTaskTau2, "Tau2", STR_STACK_TAU2, NULL, STR_PRIO_TAU2, NULL) != pdPASS)
  {
    Error_Handler();
  }

  if (xTaskCreate(prvTaskLogger, "Logger", STR_STACK_LOGGER, NULL, STR_PRIO_LOGGER, NULL) != pdPASS)
  {
    Error_Handler();
  }

  prvLogEvent(STR_LOG_BOOT, STR_SS_Q_MAX, SystemCoreClock, 0U);
}

/**
 * @brief Callback HAL d'interrupcio externa per al boto del Grove (PF14 / D4)
 *        i opcionalment el boto d'usuari de la Nucleo (PC13).
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  bool is_valid_pin = (GPIO_Pin == Button_PIN_D4_Pin);

#if (STR_ALLOW_ONBOARD_USER_BTN == 1U)
  if (GPIO_Pin == USER_Btn_Pin)
  {
    is_valid_pin = true;
  }
#endif

  if (!is_valid_pin)
  {
    return;
  }

  if ((s_aperiodicQueue == NULL) || (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING))
  {
    return;
  }

  TickType_t now = xTaskGetTickCountFromISR();
  if ((s_btnFirstPress == 0U) && ((now - s_lastBtnTick) < pdMS_TO_TICKS(STR_BTN_DEBOUNCE_MS)))
  {
    return;
  }
  s_btnFirstPress = 0U;
  s_lastBtnTick = now;

  s_aperiodicSeq++;

  STR_AperiodicEvent_t ev;
  ev.req_id = s_aperiodicSeq;
  ev.arrival_tick = now;

  UBaseType_t uxSaved = taskENTER_CRITICAL_FROM_ISR();
  uint32_t q_now = s_capacityQ;
  taskEXIT_CRITICAL_FROM_ISR(uxSaved);

  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  if (xQueueSendFromISR(s_aperiodicQueue, &ev, &xHigherPriorityTaskWoken) == pdPASS)
  {
    prvLogEventFromISR(now,
                       STR_LOG_EXTI_ARRIVAL,
                       ev.req_id,
                       (uint32_t)GPIO_Pin,
                       q_now,
                       &xHigherPriorityTaskWoken);
  }
  else
  {
    prvLogEventFromISR(now,
                       STR_LOG_EXTI_DROPPED,
                       ev.req_id,
                       (uint32_t)GPIO_Pin,
                       q_now,
                       &xHigherPriorityTaskWoken);
  }

  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
