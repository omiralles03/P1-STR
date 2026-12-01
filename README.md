# Pràctica 1 — Sistemes de Temps Real (STR)

Implementació d'un sistema de temps real sobre una placa **ST Nucleo-F767ZI** (`STM32F767ZITx`) amb **FreeRTOS (CMSIS_RTOS_V2)**, seguint el model de planificació de l'**Exercici 5 (Servidor Esporàdic)** sota **Rate Monotonic Scheduling (RMS)**.

Per facilitar la validació visual i temporal mitjançant LEDs i traces sèrie, les unitats de temps teòriques s'escalen a **`1 ms → 1 s`** (és a dir, `1000` ticks de FreeRTOS a `configTICK_RATE_HZ = 1000 Hz`).

---

## 1. Especificació del Sistema i Planificabilitat RMS

### 1.1 Taula de paràmetres (Exercici 5 escalat `1 ms → 1 s`)

| Entitat | Tipus | Còmput (`C_i`) | Període (`T_i` / `P`) | Capacitat (`Q`) | Utilització (`U_i`) | Prioritat RMS (`CMSIS_V2`) | LED Nucleo | Funció |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`τ1`** | Tasca periòdica | `1 s` (`1000 ms`) | `5 s` (`5000 ms`) | — | `1/5 = 0.20` | Alta (`osPriorityHigh`, `40`) | **LD1 Verd** (`PB0`) | Lectura de temperatura (ADC) + control del relé segons llindar |
| **`SS`** | Servidor Esporàdic | `1 s` / petició | `10 s` (`10000 ms`) | `2 s` (`2` unitats) | `2/10 = 0.20` | Mitjana (`osPriorityAboveNormal`, `32`) | **LD3 Vermell** (`PB14`) | Servei de peticions aperiòdiques (`EXTI PF14`): buzzer + servo |
| **`τ2`** | Tasca periòdica | `2 s` (`2000 ms`) | `10 s` (`10000 ms`) | — | `2/10 = 0.20` | Baixa (`osPriorityNormal`, `24`) | **LD2 Blau** (`PB7`) | Lectura de llum + potenciòmetre (llindar) + refresc LCD RGB (`I2C`) |
| **`Logger`** | Tasca auxiliar | No bloquejant | A demanda | — | Despreciable | Mínima (`osPriorityLow`, `8`) | — | Enviament segur de traces per `USART3` (`115200 8N1`) |

### 1.2 Test de planificabilitat RMS (Liu & Layland)

La utilització total del processador comptant el Servidor Esporàdic com una tasca periòdica equivalent `(P = 10 s, Q = 2 s)` és:

$$U = \frac{C_1}{T_1} + \frac{Q}{P} + \frac{C_2}{T_2} = \frac{1}{5} + \frac{2}{10} + \frac{2}{10} = 0.20 + 0.20 + 0.20 = \mathbf{0.60}$$

El límit suficient de Liu & Layland per a $n = 3$ tasques és:

$$U_{LL}(3) = 3 \cdot \left(2^{1/3} - 1\right) \approx \mathbf{0.7798}$$

Com que **$U = 0.60 \le 0.7798$**, el conjunt és **estrictament planificable sota RMS** (i, a més, en tractar-se de períodes harmònics $T_1 = 5\text{ s}$, $P = T_2 = 10\text{ s}$, la cota exacta de planificabilitat arriba fins a $1.0$).

### 1.3 Comportament teòric de referència (Gantt de l'Exercici 5, `t = 0..25 s`)

Amb les activacions aperiòdiques de referència **`A1` a `t = 2 s`**, **`A2` a `t = 7 s`** i **`A3` a `t = 12 s`** (`C_Ai = 1 s`):

| Interval (s) | Tasca en CPU | Esdeveniment / Consum i reposició de `Q` |
| :---: | :---: | :--- |
| `0 → 1` | **`τ1`** (1a inst.) | S'activa a `t=0`, executa `1 s` (`Q = 2`) |
| `1 → 2` | **`τ2`** (1a inst.) | Executa `1 s` de `2 s` |
| `2 → 3` | **`SS` (`A1`)** | Arriba `A1` a `t=2`, desallotja `τ2`. `Q: 2 → 1`. Programa reposició `+1` a `2 + 10 = 12 s`. `R_A1 = 1 s` |
| `3 → 4` | **`τ2`** (1a inst.) | Reprèn `τ2` i completa el segon restant |
| `4 → 5` | *Idle* | Processador ociós |
| `5 → 6` | **`τ1`** (2a inst.) | Període `T1 = 5 s` |
| `6 → 7` | *Idle* | Processador ociós |
| `7 → 8` | **`SS` (`A2`)** | Arriba `A2` a `t=7`. `Q: 1 → 0`. Programa reposició `+1` a `7 + 10 = 17 s`. `R_A2 = 1 s` |
| `8 → 10` | *Idle* | `Q = 0` |
| `10 → 11` | **`τ1`** (3a inst.) | Període `T1 = 5 s` |
| `11 → 12` | **`τ2`** (2a inst.) | Executa `1 s` de `2 s` |
| `12 → 13` | **`SS` (`A3`)** | A `t=12` expira el timer d'`A1` (`Q: 0 → 1`), arriba `A3` i consumeix (`Q: 1 → 0`). Reposició `+1` a `12 + 10 = 22 s`. `R_A3 = 1 s` |
| `13 → 14` | **`τ2`** (2a inst.) | Completa `τ2` |
| `15 → 16` | **`τ1`** (4a inst.) | Període `T1 = 5 s` |
| `17` | *Timer `Tmr Svc`* | Reposició d'`A2` (`Q: 0 → 1`) |
| `20 → 21` | **`τ1`** (5a inst.) | Període `T1 = 5 s` |
| `21 → 23` | **`τ2`** (3a inst.) | Executa `2 s` continus (`t=22`: reposició d'`A3`, `Q: 1 → 2`) |

---

## 2. Mapa de Connexions (Grove Base Shield v2 a 3V3 → Nucleo-F767ZI)

### 2.1 Connectors del Grove Base Shield

| Port Grove | Pin Nucleo (Arduino Uno R3) | Perifèric STM32 | Dispositiu Grove | Tasca | Estat actual |
| :--- | :--- | :--- | :--- | :---: | :--- |
| **`A0`** | `PA3` (`Temp_A0`) | `ADC1_IN3` | Grove Temperature Sensor v1.2 | `τ1` | **Actiu (Fase 2)** |
| **`A1`** | `PC0` (`Light_A1`) | `ADC1_IN10` | Grove Light Sensor v1.2 | `τ2` | **Actiu (Fase 2)** |
| **`A2`** | `PC3` (`Rotary_A2`) | `ADC1_IN13` | Grove Rotary Angle Sensor v1.2 | `τ2` | **Actiu (Fase 2)** |
| **`D4`** | **`PF14`** (`Button_PIN_D4`) | **`EXTI14` (`EXTI15_10_IRQn`, prio 5)** | Grove Button v1.2 | `SS` | **Actiu (Fase 1+2)** |
| **`D5`** | `PE11` (`SERVO_D5`) | `TIM1_CH2` (PWM 50 Hz, 1–2 ms) | Grove Analog Servo | `SS` | **Actiu (Fase 2)** |
| **`D6`** | `PE9` (`BUZZER_D6`) | `GPIO_Output` | Grove Buzzer v1.2 | `SS` | **Actiu (Fase 2)** |
| **`D7`** | `PF13` (`RELAY_D7`) | `GPIO_Output` | Grove Relay v1.2 | `τ1` | **Actiu (Fase 2)** |
| **`I2C` (`D14/D15`)** | `PB9` (SDA) / `PB8` (SCL) | `I2C1` (`0x3E` LCD, `0x62` RGB) | Grove LCD RGB Backlight v1.4 | `τ2` | **Actiu (Fase 2)** |

*Nota d'alimentació del Servo:* Si el Grove Analog Servo provoca caigudes de tensió a la línia `3V3` en arrencar, alimenteu el servo externament a `5 V` compartint `GND` i connectant només el senyal PWM a `D5` (`PE11`).

### 2.2 Perifèrics integrats a la Nucleo-F767ZI

| Pin | Etiqueta CubeMX | Funció |
| :--- | :--- | :--- |
| `PB0` | `LD1 [Green]` | Indica ocupació de CPU per **`τ1`** |
| `PB14` | `LD3 [Red]` | Indica ocupació de CPU per **`SS`** |
| `PB7` | `LD2 [Blue]` | Indica ocupació de CPU per **`τ2`** |
| `PD8` / `PD9` | `USART3` (`STLK_RX`/`TX`) | Traces de depuració pel ST-Link VCP (`115200 8N1`) |
| `PC13` | `USER_Btn [B1]` | Botó blau de la placa (habilitat opcionalment per a proves en sec via `STR_ALLOW_ONBOARD_USER_BTN`) |

---

## 3. Arquitectura FreeRTOS i Decisions de Disseny

1. **API RTOS i gestió de memòria:** El projecte utilitza **CMSIS_RTOS_V2** sobre FreeRTOS v10.2.1 amb `heap_4` (`configUSE_PREEMPTION = 1`, `configUSE_TIMERS = 1`, `configUSE_NEWLIB_REENTRANT = 1`, `TIM6` com a base de temps HAL).
2. **Simulació real de `C_i` resistent a preempció (`DWT->CYCCNT`):**
   - Mai s'utilitzen `vTaskDelay()`, `osDelay()` ni `HAL_Delay()` per simular temps de còmput.
   - `STR_DWT_Init()` desbloqueja el registre de depuració Cortex-M7 (`DWT->LAR = 0xC5ACCE55`) i activa `DWT->CYCCNT` a `96 MHz`.
   - `STR_BusyWait_CPU_ms()` acumula deltes de cicles filtrant salts superiors a `100 µs` (`SystemCoreClock / 10000`). Si una tasca més prioritària desallotja la tasca actual, els cicles consumits durant la preempció **no** compten com a progrés de la tasca desallotjada, garantint la fidelitat exacta al diagrama de Gantt teòric.
3. **Periodicitat estricta sense deriva ni desfasament inicial:**
   - Tant `τ1` com `τ2` inicialitzen `xLastWakeTime` amb el mateix tick d'arrencada global (`s_systemStartTick = 0`) i utilitzen `vTaskDelayUntil()`. Així `τ2` manté activacions estrictes a `t = 0, 10, 20, ... s` encara que hagi estat retardada per `τ1` a `t = 0`.
4. **Implementació exacta del Servidor Esporàdic:**
   - La ISR `HAL_GPIO_EXTI_Callback()` aplica un *debounce* per programari de `250 ms` i envia l'esdeveniment mitjançant `xQueueSendFromISR()` a `s_aperiodicQueue` (màxim 16 peticions pendents).
   - La capacitat `Q` (`Q_max = 2`) es controla amb el semàfor comptador `s_ssCapacitySem` i un pool de `2` *Software Timers* *one-shot* (`xTimerCreate` / `xTimerStart`, `10000 ms`).
   - Quan `SS` obté 1 unitat de capacitat a l'instant `t_A`, programa immediatament un timer individual per reposar `+1` a `t_A + 10 s` (sense superar `Q_max = 2`). Si `Q == 0`, la tasca queda bloquejada a `xSemaphoreTake(..., portMAX_DELAY)` fins a la següent reposició.
5. **Traces segures per `USART3`:**
   - `prvLogEvent()` i `prvLogEventFromISR()` encolen estructures lleugeres a `s_logQueue` sense bloquejar mai les tasques de temps real ni les interrupcions.
   - `prvTaskLogger` (prioritat baixa) formata i transmet per `huart3` en temps ociós.

---

## 4. Estructura de Fitxers i Modularitat


```text
P1-STR/
├── P1-ST.ioc                  # Configuració STM32CubeMX
├── README.md                  # Aquesta documentació
└── Core/
    ├── Inc/
    │   ├── FreeRTOSConfig.h   # Configuració del nucli FreeRTOS
    │   ├── main.h             # Definicions de pins generades per CubeMX
    │   ├── str_app.h          # Paràmetres RMS/SS i API del nucli STR
    │   └── str_drivers.h      # Interfície dels drivers de sensors/actuadors
    └── Src/
        ├── main.c             # Inicialització CubeMX + crides dins USER CODE
        ├── stm32f7xx_it.c     # Vectors d'interrupció (EXTI15_10, TIM6)
        ├── str_app.c          # Tasques τ1, SS, τ2, DWT busy-wait, EXTI, logger
        └── str_drivers.c      # Stubs Fase 1 (ADC, Relé, Buzzer, Servo, LCD)
```

---


### 5 Compilació i execució

1. Obriu el projecte `P1-STR` a **STM32CubeIDE** (*File → Open Projects from File System...*).
2. Compileu amb **Project → Build Project** (`Debug`) i carregueu a la Nucleo-F767ZI amb **Run → Debug**.
3. Obriu un terminal sèrie connectat al port **ST-Link Virtual COM Port** a **`115200` bauds, `8N1`, sense control de flux** (p. ex. `picocom -b 115200 /dev/ttyACM0` o el terminal integrat de STM32CubeIDE).

``
