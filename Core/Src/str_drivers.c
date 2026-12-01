/**
  ******************************************************************************
  * @file    str_drivers.c
  * @brief   Implementacio dels drivers reals dels sensors i actuadors Grove
  *          (Fase 2) sobre STM32F767ZI (HAL) i FreeRTOS.
  *
  *          Decisions clau de temps real:
  *          1. ADC1 es compartit entre tau1 (alta prioritat) i tau2 (baixa),
  *             per aixo cada conversio es protegeix amb un mutex FreeRTOS
  *             (amb herencia de prioritat) que nomes dura ~10 us.
  *          2. Mai es crida HAL_Delay() ni vTaskDelay(): els petits retards
  *             d'inicialitzacio del controlador LCD s'executen amb DWT->CYCCNT.
  *          3. La pantalla LCD es detecta automaticament al bus I2C1; si esta
  *             desconnectada, les escriptures s'ometen sense bloquejar tau2.
  *          4. El formatat de decimals es fa amb enters (decimes) per evitar
  *             dependre del flag de linker "-u _printf_float" de newlib-nano.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "str_drivers.h"
#include "str_app.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* Private defines -----------------------------------------------------------*/

/* Valors inicials segurs abans de la primera lectura de sensors */
#define STR_DEFAULT_TEMP_C              22.0f
#define STR_DEFAULT_THRESHOLD_C         25.0f

/* Parametres del termistor NTC del Grove Temperature Sensor v1.2 */
#define STR_NTC_BETA                    4275.0f   /* Constant B del termistor (K) */
#define STR_NTC_R0_OHM                  100000.0f /* Resistencia nominal a 25 C (100 kOhm) */
#define STR_NTC_T0_KELVIN               298.15f   /* 25.0 C en Kelvin */
#define STR_ADC_MAX_VALUE               4095.0f   /* Resolucio ADC de 12 bits */
#define STR_ADC_VREF_V					3.3f
#define STR_SENSOR_VCC_V				5.0f

/* Light sensor */
#define STR_LIGHT_ADC_MAX				1760U

/* Rang de llindar configurable amb el potenciometre Grove Rotary Angle (15..40 C) */
#define STR_THRESH_MIN_C                15.0f
#define STR_THRESH_SPAN_C               25.0f

/* Polsos PWM en microsegons per al Grove Analog Servo (TIM1 a 1 MHz -> 1 tick = 1 us) */
#define STR_SERVO_PULSE_0DEG_US         1000U     /* Posicio 0 graus (1.0 ms) */
#define STR_SERVO_PULSE_180DEG_US       2000U     /* Posicio 180 graus (2.0 ms) */

/* Adreces I2C (desplacades 1 bit a l'esquerra per a la HAL de STM32) */
#define LCD_I2C_ADDR                    (0x3EU << 1) /* Controlador text AiP31068L / JHD1313 */
#define RGB_I2C_ADDR_V4                 (0x62U << 1) /* Controlador RGB PCA9633 (LCD v1.4/v4) */
#define RGB_I2C_ADDR_V5                 (0x30U << 1) /* Fallback SGM31323 (LCD v5) */

/* Registres del controlador RGB PCA9633 (Grove LCD RGB v1.4) */
#define RGB_REG_MODE1                   0x00U
#define RGB_REG_MODE2                   0x01U
#define RGB_REG_OUTPUT                  0x08U
#define RGB_REG_BLUE                    0x02U
#define RGB_REG_GREEN                   0x03U
#define RGB_REG_RED                     0x04U

/* Comandes del controlador de text HD44780 / AiP31068L */
#define LCD_CMD_PREFIX                  0x80U
#define LCD_DATA_PREFIX                 0x40U
#define LCD_CMD_CLEAR                   0x01U
#define LCD_CMD_DISPLAY_ON              0x0CU /* Pantalla ON, cursor OFF, parpelleig OFF */
#define LCD_CMD_ENTRY_MODE              0x06U /* Increment dreta, sense desplacament */
#define LCD_CMD_FUNCTION_2LINE          0x28U /* 2 linies, font 5x8 */
#define LCD_CMD_SET_DDRAM_L1            0x80U /* Inici linia 1 (columna 0) */
#define LCD_CMD_SET_DDRAM_L2            0xC0U /* Inici linia 2 (columna 0) */

#define STR_I2C_TIMEOUT_MS              10U
#define STR_ADC_TIMEOUT_MS              10U

/* Private variables ---------------------------------------------------------*/
static STR_HwHandles_t   s_hw = { NULL, NULL, NULL };
static SemaphoreHandle_t s_adcMutex = NULL;
static bool              s_lcdPresent = false;
static volatile bool	 s_lcd_needs_reInit = false;
static uint8_t           s_rgbAddr = 0U; /* 0 = no detectat, 0xC4 (v1.4) o 0x60 (v5) */

/* Private function prototypes -----------------------------------------------*/
static uint16_t prvReadAdcChannel(uint32_t channel);
static float    prvAdcToTemperatureC(uint16_t raw);
static int32_t  prvFloatToTenths(float val);
static void     prvServoSetAngle(uint8_t angle_deg);

static void     prvLcdSendCmd(uint8_t cmd);
static void     prvLcdSendData(uint8_t data);
static void     prvLcdInit(void);
static void     prvLcdSetColor(uint8_t r, uint8_t g, uint8_t b);
static void     prvLcdWriteLine(uint8_t ddram_addr, const char *text16);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Converteix un float a decimes enteres arrodonides (p. ex. 23.46 -> 235)
 *        per imprimir decimals sense requerir suport de float a snprintf().
 */
static int32_t prvFloatToTenths(float val)
{
  return (val >= 0.0f) ? (int32_t)(val * 10.0f + 0.5f) : (int32_t)(val * 10.0f - 0.5f);
}

/**
 * @brief Llegeix un canal concret d'ADC1 en mode polling protegit amb mutex.
 *
 *        Com que tau1 (temperatura) i tau2 (llum i potenciometre) comparteixen
 *        el mateix periferic ADC1, el mutex garanteix acces exclusiu i evita
 *        inversio de prioritat gracies a l'herencia de prioritat de FreeRTOS.
 *
 * @param channel Constant HAL del canal (ADC_CHANNEL_3, _10 o _13).
 * @return Valor de conversio de 12 bits (0..4095), o 0 en cas d'error.
 */
static uint16_t prvReadAdcChannel(uint32_t channel)
{
  uint16_t value = 0U;
  ADC_ChannelConfTypeDef sConfig = { 0 };

  if (s_hw.hadc == NULL)
  {
    return 0U;
  }

  /* Adquireix el mutex nomes si el planificador ja esta corrent */
  bool use_mutex = (s_adcMutex != NULL) && (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
  if (use_mutex)
  {
    if (xSemaphoreTake(s_adcMutex, pdMS_TO_TICKS(50U)) != pdTRUE)
    {
      return 0U;
    }
  }

  /* Temps de mostreig llarg (144 cicles) per estabilitzar senyals d'alta impedancia (NTC/LDR) */
  sConfig.Channel      = channel;
  sConfig.Rank         = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;

  if (HAL_ADC_ConfigChannel(s_hw.hadc, &sConfig) == HAL_OK)
  {
    if (HAL_ADC_Start(s_hw.hadc) == HAL_OK)
    {
      if (HAL_ADC_PollForConversion(s_hw.hadc, STR_ADC_TIMEOUT_MS) == HAL_OK)
      {
        value = (uint16_t)HAL_ADC_GetValue(s_hw.hadc);
      }
      (void)HAL_ADC_Stop(s_hw.hadc);
    }
  }

  if (use_mutex)
  {
    (void)xSemaphoreGive(s_adcMutex);
  }

  return value;
}

/**
 * @brief Converteix la lectura bruta de l'ADC (0..4095) a graus Celsius
 *        segons l'equacio Beta del Grove Temperature Sensor v1.2.
 *
 *        Circuit divisor ratiometric: R_ntc = R0 * (ADC_max / raw - 1).
 *        En ser ratiometric, la formula es independent de si s'alimenta a 3.3V o 5V.
 *
 * @param raw Lectura de 12 bits d'ADC1_IN3.
 * @return Temperatura estimada en graus Celsius.
 */
static float prvAdcToTemperatureC(uint16_t raw)
{
  /* Evita divisions per zero o logf(0) si el sensor esta desconnectat */
  if ((raw < 10U) || (raw >= 4085U))
  {
    return STR_DEFAULT_TEMP_C;
  }
  float v_out = ((float) raw / STR_ADC_MAX_VALUE) * STR_ADC_VREF_V;
  float r_ntc = ((STR_SENSOR_VCC_V / v_out) - 1.0f) * STR_NTC_R0_OHM;
  float inv_t = (logf(r_ntc / STR_NTC_R0_OHM) / STR_NTC_BETA) + (1.0f / STR_NTC_T0_KELVIN);
  return (1.0f / inv_t) - 273.15f;
}

/**
 * @brief Posiciona el Grove Analog Servo escrivint l'amplada de pols al registre CCR2 de TIM1.
 *        TIM1 esta configurat amb PSC=95 i ARR=19999 (50 Hz, 1 tick = 1 us).
 * @param angle_deg Angle desitjat dins [0, 180].
 */
static void prvServoSetAngle(uint8_t angle_deg)
{
  if (s_hw.htim == NULL)
  {
    return;
  }

  if (angle_deg > 180U)
  {
    angle_deg = 180U;
  }

  /* Interpolacio lineal segura entre 1000 us (0 deg) i 2000 us (180 deg) */
  uint32_t pulse_us = STR_SERVO_PULSE_0DEG_US
                    + (((uint32_t)angle_deg * (STR_SERVO_PULSE_180DEG_US - STR_SERVO_PULSE_0DEG_US)) / 180U);

  __HAL_TIM_SET_COMPARE(s_hw.htim, TIM_CHANNEL_2, pulse_us);
}

/**
 * @brief Envia una comanda de control (prefix 0x80) al controlador de text LCD.
 */
static void prvLcdSendCmd(uint8_t cmd)
{
  if ((!s_lcdPresent) || (s_hw.hi2c == NULL))
  {
    return;
  }

  uint8_t frame[2] = { LCD_CMD_PREFIX, cmd };
  (void)HAL_I2C_Master_Transmit(s_hw.hi2c, LCD_I2C_ADDR, frame, 2U, STR_I2C_TIMEOUT_MS);
}

/**
 * @brief Envia un caracter ASCII (prefix 0x40) al controlador de text LCD.
 */
static void prvLcdSendData(uint8_t data)
{
  if ((!s_lcdPresent) || (s_hw.hi2c == NULL))
  {
    return;
  }

  uint8_t frame[2] = { LCD_DATA_PREFIX, data };
  (void)HAL_I2C_Master_Transmit(s_hw.hi2c, LCD_I2C_ADDR, frame, 2U, STR_I2C_TIMEOUT_MS);
}

/**
 * @brief Escriu un registre del controlador RGB (PCA9633 o SGM31323) per I2C1.
 */
static void prvRgbWriteReg(uint8_t reg, uint8_t val)
{
  if ((s_rgbAddr == 0U) || (s_hw.hi2c == NULL))
  {
    return;
  }

  uint8_t frame[2] = { reg, val };
  (void)HAL_I2C_Master_Transmit(s_hw.hi2c, s_rgbAddr, frame, 2U, STR_I2C_TIMEOUT_MS);
}

/**
 * @brief Detecta i inicialitza la pantalla Grove LCD RGB Backlight v1.4 per I2C1.
 *        Utilitza STR_BusyWait_CPU_ms() en lloc de HAL_Delay() per respectar les regles STR.
 */
static void prvLcdInit(void)
{
  s_lcdPresent = false;
  s_rgbAddr = 0U;

  if (s_hw.hi2c == NULL)
  {
    return;
  }

  /* Comprova si el controlador de text (0x3E) respon al bus I2C1 */
  if (HAL_I2C_IsDeviceReady(s_hw.hi2c, LCD_I2C_ADDR, 2U, STR_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return;
  }
  s_lcdPresent = true;

  /* Sequencia d'encesa HD44780 / AiP31068L (sense HAL_Delay) */
  STR_BusyWait_CPU_ms(50U);
  prvLcdSendCmd(LCD_CMD_FUNCTION_2LINE);
  STR_BusyWait_CPU_ms(5U);
  prvLcdSendCmd(LCD_CMD_FUNCTION_2LINE);
  STR_BusyWait_CPU_ms(1U);
  prvLcdSendCmd(LCD_CMD_FUNCTION_2LINE);

  prvLcdSendCmd(LCD_CMD_DISPLAY_ON);
  prvLcdSendCmd(LCD_CMD_CLEAR);
  STR_BusyWait_CPU_ms(2U);
  prvLcdSendCmd(LCD_CMD_ENTRY_MODE);

  /* Autodeteccio del xip RGB: v1.4/v4 (PCA9633 a 0x62) o v5 (SGM31323 a 0x30) */
  if (HAL_I2C_IsDeviceReady(s_hw.hi2c, RGB_I2C_ADDR_V4, 2U, STR_I2C_TIMEOUT_MS) == HAL_OK)
  {
    s_rgbAddr = RGB_I2C_ADDR_V4;
    prvRgbWriteReg(RGB_REG_MODE1, 0x00U);  /* Mode normal (oscil·lador actiu) */
    prvRgbWriteReg(RGB_REG_OUTPUT, 0xAAU); /* Tots els LEDs controlats per PWM individual */
    prvRgbWriteReg(RGB_REG_MODE2, 0x20U);  /* Mode dimmer (no blink) */
  }
  else if (HAL_I2C_IsDeviceReady(s_hw.hi2c, RGB_I2C_ADDR_V5, 2U, STR_I2C_TIMEOUT_MS) == HAL_OK)
  {
    s_rgbAddr = RGB_I2C_ADDR_V5;
    prvRgbWriteReg(0x00U, 0x07U); /* Reset / activacio del controlador v5 */
    prvRgbWriteReg(0x04U, 0x15U); /* Activa sortides RGB */
  }

  /* Missatge inicial de benvinguda amb retroil·luminat blau suau */
  prvLcdSetColor(0U, 128U, 255U);
  prvLcdWriteLine(LCD_CMD_SET_DDRAM_L1, "STR P1 - Ex5 RMS");
  prvLcdWriteLine(LCD_CMD_SET_DDRAM_L2, "Iniciant...     ");
}

/**
 * @brief Reinicialitza rapidament el periferic I2C1 i els xips LCD/RGB (~8 ms)
 *        per recuperar la pantalla despres d'una caiguda de tensio del servo.
 */
static void prvLcdReinit(void)
{
	if (s_hw.hi2c == NULL)
	{
		return;
	}

	/* Reseteja possibles errors del periferic I2C1 */
	(void)HAL_I2C_DeInit(s_hw.hi2c);
	(void)HAL_I2C_Init(s_hw.hi2c);

	if (HAL_I2C_IsDeviceReady(s_hw.hi2c, LCD_I2C_ADDR, 2U, STR_I2C_TIMEOUT_MS) != HAL_OK)
	{
		return;
	}
	s_lcdPresent = true;

	/* Reconfigura el controlador de text HD44780 en mode 2 linies */
	prvLcdSendCmd(LCD_CMD_FUNCTION_2LINE);
	STR_BusyWait_CPU_ms(5U);
	prvLcdSendCmd(LCD_CMD_FUNCTION_2LINE);
	STR_BusyWait_CPU_ms(1U);
	prvLcdSendCmd(LCD_CMD_DISPLAY_ON);
	prvLcdSendCmd(LCD_CMD_ENTRY_MODE);

	/* Reconfigura el controlador de color RGB */
	if (s_rgbAddr == RGB_I2C_ADDR_V4)
	{
		prvRgbWriteReg(RGB_REG_MODE1, 0x00U);
		prvRgbWriteReg(RGB_REG_OUTPUT, 0xAAU);
		prvRgbWriteReg(RGB_REG_MODE2, 0x20U);
	}
	else if (s_rgbAddr == RGB_I2C_ADDR_V5)
	{
		prvRgbWriteReg(0x00U, 0x07U);
		prvRgbWriteReg(0x04U, 0x15U);
	}
}

/**
 * @brief Estableix el color del retroil·luminat RGB de la pantalla Grove LCD.
 */
static void prvLcdSetColor(uint8_t r, uint8_t g, uint8_t b)
{
  if (s_rgbAddr == RGB_I2C_ADDR_V4)
  {
    prvRgbWriteReg(RGB_REG_RED, r);
    prvRgbWriteReg(RGB_REG_GREEN, g);
    prvRgbWriteReg(RGB_REG_BLUE, b);
  }
  else if (s_rgbAddr == RGB_I2C_ADDR_V5)
  {
    prvRgbWriteReg(0x06U, r);
    prvRgbWriteReg(0x07U, g);
    prvRgbWriteReg(0x08U, b);
  }
}

/**
 * @brief Escriu exactament 16 caracters a una fila del LCD sobreescrivint la fila
 *        completa (evita usar CLEAR i elimina el parpelleig de la pantalla).
 */
static void prvLcdWriteLine(uint8_t ddram_addr, const char *text16)
{
  if ((!s_lcdPresent) || (text16 == NULL))
  {
    return;
  }

  prvLcdSendCmd(ddram_addr);
  for (uint8_t i = 0U; i < 16U; i++)
  {
    char ch = (text16[i] != '\0') ? text16[i] : ' ';
    prvLcdSendData((uint8_t)ch);
  }
}

/* Public functions ----------------------------------------------------------*/

void STR_Drivers_Init(const STR_HwHandles_t *hw, STR_SystemState_t *state)
{
  if (hw != NULL)
  {
    s_hw = *hw;
  }

  /* Crea el mutex que protegeix l'acces concurrent a ADC1 entre tau1 i tau2 */
  if (s_adcMutex == NULL)
  {
    s_adcMutex = xSemaphoreCreateMutex();
  }

  /* Estat inicial segur dels actuadors digitals (Rele i Buzzer apagats) */
  HAL_GPIO_WritePin(RELAY_D7_GPIO_Port, RELAY_D7_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BUZZER_D6_GPIO_Port, BUZZER_D6_Pin, GPIO_PIN_RESET);

  /* Arrenca el senyal PWM a 50 Hz per al Grove Analog Servo i el situa a 0 graus */
  if (s_hw.htim != NULL)
  {
    (void)HAL_TIM_PWM_Start(s_hw.htim, TIM_CHANNEL_2);
    prvServoSetAngle(0U);
  }

  /* Inicialitza la pantalla LCD RGB si esta connectada a I2C1 */
  prvLcdInit();

  if (state != NULL)
  {
    state->temperature_c    = STR_DEFAULT_TEMP_C;
    state->temp_threshold_c = STR_DEFAULT_THRESHOLD_C;
    state->relay_on         = false;
    state->light_raw        = 0U;
    state->light_pct        = 0U;
    state->pot_raw          = 0U;
    state->buzzer_active    = false;
    state->servo_angle_deg  = 0U;
    state->current_q        = STR_SS_Q_MAX;
    state->aperiodic_count  = 0U;
    state->lcd_ready        = s_lcdPresent;
  }
}

void STR_Drivers_Tau1_Step(STR_SystemState_t *state)
{
  if (state == NULL)
  {
    return;
  }

  /* 1. Llegeix el Grove Temperature Sensor v1.2 al port A0 (PA3 / ADC1_IN3) */
  uint16_t raw_temp = prvReadAdcChannel(ADC_CHANNEL_3);
  float temp_c = prvAdcToTemperatureC(raw_temp);

  /* 2. Compara amb el llindar ajustat per tau2 i governa el Grove Relay (D7 / PF13) */
  float threshold_c = state->temp_threshold_c;
  bool relay_on = (temp_c >= threshold_c);

  HAL_GPIO_WritePin(RELAY_D7_GPIO_Port,
                    RELAY_D7_Pin,
                    relay_on ? GPIO_PIN_SET : GPIO_PIN_RESET);

  state->temperature_c = temp_c;
  state->relay_on      = relay_on;
}

void STR_Drivers_SS_Begin(STR_SystemState_t *state, uint32_t req_id)
{
  if (state == NULL)
  {
    return;
  }

  /* Alterna el servo entre 180 i 0 graus a cada peticio aperiòdica per veure el moviment */
  uint8_t target_angle = ((req_id % 2U) != 0U) ? 135U : 45U;

  /* Activa el Grove Buzzer v1.2 (D6 / PE9) i mou el Grove Analog Servo (D5 / PE11) */
  HAL_GPIO_WritePin(BUZZER_D6_GPIO_Port, BUZZER_D6_Pin, GPIO_PIN_SET);
  prvServoSetAngle(target_angle);

  state->aperiodic_count = req_id;
  state->buzzer_active   = true;
  state->servo_angle_deg = target_angle;
}

void STR_Drivers_SS_End(STR_SystemState_t *state)
{
  /* Apaga el buzzer exactament en acabar el segon de comput C_Ai de SS */
  HAL_GPIO_WritePin(BUZZER_D6_GPIO_Port, BUZZER_D6_Pin, GPIO_PIN_RESET);

  if (state != NULL)
  {
    state->buzzer_active = false;
    s_lcd_needs_reInit = true;
  }
  if (s_hw.htim != NULL)
  {
	__HAL_TIM_SET_COMPARE(s_hw.htim, TIM_CHANNEL_2, 0U);
  }
}

void STR_Drivers_Tau2_Step(STR_SystemState_t *state, uint32_t current_q)
{
  if (state == NULL)
  {
    return;
  }

  /* 1. Llegeix el Grove Light Sensor v1.2 al port A1 (PC0 / ADC1_IN10) */
  uint16_t light_raw = prvReadAdcChannel(ADC_CHANNEL_10);
  uint16_t light_clamped = (light_raw > STR_LIGHT_ADC_MAX) ? STR_LIGHT_ADC_MAX : light_raw;
  uint8_t light_pct = (uint8_t)(((uint32_t)light_clamped * 100U) / (STR_LIGHT_ADC_MAX));

  /* 2. Llegeix el Grove Rotary Angle Sensor v1.2 al port A2 (PC3 / ADC1_IN13)
   *    i el mapeja a un llindar de temperatura entre 15.0 C i 40.0 C */
  uint16_t pot_raw = prvReadAdcChannel(ADC_CHANNEL_13);
  float threshold_c = STR_THRESH_MIN_C + (((float)pot_raw / STR_ADC_MAX_VALUE) * STR_THRESH_SPAN_C);

  state->light_raw        = light_raw;
  state->light_pct        = light_pct;
  state->pot_raw          = pot_raw;
  state->temp_threshold_c = threshold_c;
  state->current_q        = current_q;

  if (s_lcd_needs_reInit)
  {
	s_lcd_needs_reInit = false;
	prvLcdReinit();
  }

  /* 3. Actualitza la pantalla Grove LCD RGB Backlight v1.4 si esta connectada */
  if (s_lcdPresent)
  {
    float temp_c   = state->temperature_c;
    bool  relay_on = state->relay_on;

    int32_t t10   = prvFloatToTenths(temp_c);
    int32_t thr10 = prvFloatToTenths(threshold_c);
    int32_t t_abs = (t10 >= 0) ? (t10 % 10) : -(t10 % 10);
    int32_t u_abs = (thr10 >= 0) ? (thr10 % 10) : -(thr10 % 10);

    char line1[17];
    char line2[17];

    /* Fila 1 (16 caracters): Temperatura, Llindar i estat del Rele (R0/R1) */
    (void)snprintf(line1, sizeof(line1),
                   "T:%2ld.%1ld L:%2ld.%1ld R%u",
                   (long)(t10 / 10), (long)t_abs,
                   (long)(thr10 / 10), (long)u_abs,
                   relay_on ? 1U : 0U);

    /* Fila 2 (16 caracters): Capacitat Q del Servidor Esporadic i Llum (%) */
    (void)snprintf(line2, sizeof(line2),
                   "Q:%lu/%u Lum:%3u%%  ",
                   (unsigned long)current_q,
                   (unsigned int)STR_SS_Q_MAX,
                   (unsigned int)light_pct);

    prvLcdWriteLine(LCD_CMD_SET_DDRAM_L1, line1);
    prvLcdWriteLine(LCD_CMD_SET_DDRAM_L2, line2);

    /* Color de fons dinamic: Vermell=Rele ON, Groc=Q esgotada, Verd=Normal */
    if (relay_on)
    {
      prvLcdSetColor(255U, 0U, 0U);
    }
    else if (current_q == 0U)
    {
      prvLcdSetColor(255U, 150U, 0U);
    }
    else
    {
      prvLcdSetColor(0U, 255U, 0U);
    }
  }
}
