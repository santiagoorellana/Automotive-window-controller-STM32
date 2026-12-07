/**
 * @file    main.c
 * @brief   Controlador de ventanilla eléctrica automotriz.
 *
 *          Implementa:
 *            - Subida y bajada manual por pulsadores con antirrebote.
 *            - Antipinzamiento redundante (sensor de presión + barrera IR).
 *            - Finales de carrera superior e inferior.
 *            - Estimación de posición por integración temporal.
 *            - Protección térmica del motor por NTC.
 *            - Log de depuración por UART2.
 *
 *          Plataforma: STM32G431RB (HAL STM32G4).
 *
 * @author  Santiago Orellana
 * @date    2026
 */

/* =====================================================================
 *  PARTE 1 — Includes y configuración
 * ===================================================================== */
#include "stm32g4xx_hal.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* --- PWM del puente H --- */
#define MOTOR_PWM_CHANNEL       TIM_CHANNEL_1
#define MOTOR_PWM_PERIOD_ARR    999u          /* 20 kHz */
#define MOTOR_DUTY_PCT          80u           /* 0..100 % */

/* --- Sistema de posición (0 = abierta, 1000 = cerrada) --- */
#define POS_MIN                 0
#define POS_MAX                 1000
#define STEP_PER_MS             1             /* 1 s recorrido total */

/* --- Tiempos del lazo de control --- */
#define TICK_MS                 1u
#define DEBOUNCE_MS             5u
#define PINCH_REVERSE_MS        1500u
#define TEMP_POLL_MS            100u
#define STATUS_PRINT_MS         250u

/* --- NTC (divisor 10 kΩ / NTC 10 kΩ, β = 3950) --- */
#define V_REF                   3.3f
#define ADC_MAX_VALUE           4095.0f
#define NTC_R_FIXED             10000.0f
#define NTC_R0                  10000.0f
#define NTC_T0_K                298.15f
#define NTC_BETA                3950.0f
#define TEMP_WARN_C             80.0f
#define TEMP_STOP_C             100.0f

/* --- Log por UART2 --- */
#define DEBUG_LOG               1
#if DEBUG_LOG
    #define LOG(fmt, ...)                                                   \
        do {                                                                \
            char _b[128];                                                   \
            int _n = snprintf(_b, sizeof _b, fmt, ##__VA_ARGS__);           \
            HAL_UART_Transmit(&huart2, (uint8_t *)_b, (uint16_t)_n, 100);   \
        } while (0)
#else
    #define LOG(fmt, ...)       do {} while (0)
#endif

/* --- Mapa de pines --- */
#define MOTOR_IN1_Pin        GPIO_PIN_0
#define MOTOR_IN1_GPIO_Port  GPIOB
#define MOTOR_IN2_Pin        GPIO_PIN_1
#define MOTOR_IN2_GPIO_Port  GPIOB
#define PINCH_Pin            GPIO_PIN_13
#define PINCH_GPIO_Port      GPIOC
#define EOT_TOP_Pin          GPIO_PIN_14
#define EOT_TOP_GPIO_Port    GPIOC
#define EOT_BOT_Pin          GPIO_PIN_15
#define EOT_BOT_GPIO_Port    GPIOC
#define IR_Pin               GPIO_PIN_4
#define IR_GPIO_Port         GPIOB
#define BTN_UP_Pin           GPIO_PIN_5
#define BTN_UP_GPIO_Port     GPIOB
#define BTN_DOWN_Pin         GPIO_PIN_6
#define BTN_DOWN_GPIO_Port   GPIOB

/* Switches a GND con pull-up → activo = LOW. IR → activo = HIGH. */
#define READ_SWITCH(port, pin)  (HAL_GPIO_ReadPin((port), (pin)) == GPIO_PIN_RESET)
#define READ_IR()               (HAL_GPIO_ReadPin(IR_GPIO_Port, IR_Pin) == GPIO_PIN_SET)

/* =====================================================================
 *  PARTE 2 — Tipos y API pública
 * ===================================================================== */

/** Estados del controlador. */
typedef enum {
    WIN_IDLE = 0,
    WIN_MOVING_UP,
    WIN_MOVING_DOWN,
    WIN_REVERSING,
    WIN_FAULT_OVERHEAT
} win_state_t;

/* API pública del controlador de ventanilla. */
void        window_init(void);
void        window_tick(uint32_t now_ms);
win_state_t window_state(void);
int         window_position(void);
float       window_temperature(void);
bool        window_is_moving(void);

/* =====================================================================
 *  PARTE 3 — Estado interno y utilidades
 * ===================================================================== */

TIM_HandleTypeDef  htim1;
ADC_HandleTypeDef  hadc1;
UART_HandleTypeDef huart2;

typedef struct {
    bool     state;
    bool     last_raw;
    uint32_t last_change;
} debounce_t;

static bool deb_update(debounce_t *d, bool raw, uint32_t now)
{
    if (raw != d->last_raw) {
        d->last_raw    = raw;
        d->last_change = now;
    }
    if ((now - d->last_change) >= DEBOUNCE_MS && d->state != raw) {
        d->state = raw;
    }
    return d->state;
}

typedef struct {
    int          position;
    win_state_t  state;
    int          direction;         /* +1 sube, -1 baja, 0 parado */
    uint32_t     state_since;
    uint32_t     reverse_until;
    float        temperature_c;
    bool         overheat_latched;
    uint32_t     last_temp_poll;
    uint32_t     last_status_log;

    debounce_t   db_btn_up;
    debounce_t   db_btn_down;
    debounce_t   db_pinch;
    debounce_t   db_eot_top;
    debounce_t   db_eot_bot;
} win_ctx_t;

static win_ctx_t W;

/* Driver del puente H. */
static void motor_output(int dir, uint8_t duty_pct)
{
    if (duty_pct > 100u) duty_pct = 100u;
    uint32_t ccr = (MOTOR_PWM_PERIOD_ARR * (uint32_t)duty_pct) / 100u;

    if (dir > 0) {
        HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
    } else if (dir < 0) {
        HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(MOTOR_IN1_GPIO_Port, MOTOR_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
        ccr = 0;
    }
    __HAL_TIM_SET_COMPARE(&htim1, MOTOR_PWM_CHANNEL, ccr);
}

/* Lectura del NTC convertida a °C (ecuación Beta). */
static float read_temperature(void)
{
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return NAN;
    if (HAL_ADC_PollForConversion(&hadc1, 5) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return NAN;
    }
    uint32_t adc = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    float v = ((float)adc * V_REF) / ADC_MAX_VALUE;
    if (v <= 0.02f || v >= (V_REF - 0.02f)) return NAN;

    float r_ntc = NTC_R_FIXED * v / (V_REF - v);
    float inv_t = (1.0f / NTC_T0_K) + (1.0f / NTC_BETA) * logf(r_ntc / NTC_R0);
    if (inv_t <= 0.0f) return NAN;
    return (1.0f / inv_t) - 273.15f;
}

static void set_state(win_state_t s, uint32_t now)
{
    if (W.state != s) {
        W.state       = s;
        W.state_since = now;
    }
}

/* =====================================================================
 *  PARTE 4 — Lógica del controlador
 * ===================================================================== */

void window_init(void)
{
    memset(&W, 0, sizeof W);
    W.state         = WIN_IDLE;
    W.position      = POS_MIN;
    W.direction     = 0;
    W.temperature_c = 25.0f;

    uint32_t now = HAL_GetTick();
    W.db_btn_up.last_change   = now;
    W.db_btn_down.last_change = now;
    W.db_pinch.last_change    = now;
    W.db_eot_top.last_change  = now;
    W.db_eot_bot.last_change  = now;

    motor_output(0, 0);
    LOG("[INIT] window controller ready\r\n");
}

void window_tick(uint32_t now)
{
    /* 1) Entradas debounced ------------------------------------------ */
    bool btn_up   = deb_update(&W.db_btn_up,   READ_SWITCH(BTN_UP_GPIO_Port,   BTN_UP_Pin),   now);
    bool btn_down = deb_update(&W.db_btn_down, READ_SWITCH(BTN_DOWN_GPIO_Port, BTN_DOWN_Pin), now);
    bool pinch    = deb_update(&W.db_pinch,    READ_SWITCH(PINCH_GPIO_Port,    PINCH_Pin),    now);
    bool eot_top  = deb_update(&W.db_eot_top,  READ_SWITCH(EOT_TOP_GPIO_Port,  EOT_TOP_Pin),  now);
    bool eot_bot  = deb_update(&W.db_eot_bot,  READ_SWITCH(EOT_BOT_GPIO_Port,  EOT_BOT_Pin),  now);
    bool ir_obj   = READ_IR();

    /* 2) Temperatura ------------------------------------------------- */
    if ((now - W.last_temp_poll) >= TEMP_POLL_MS) {
        W.last_temp_poll = now;
        float t = read_temperature();
        if (!isnan(t)) {
            W.temperature_c = t;
            if      (t >= TEMP_STOP_C)          W.overheat_latched = true;
            else if (t <  TEMP_WARN_C - 5.0f)   W.overheat_latched = false;
        }
    }

    /* 3) Protección térmica ----------------------------------------- */
    if (W.overheat_latched &&
        (W.state == WIN_MOVING_UP || W.state == WIN_MOVING_DOWN ||
         W.state == WIN_REVERSING)) {
        LOG("[TEMP] overheat %.1fC -> FAULT\r\n", W.temperature_c);
        W.direction = 0;
        set_state(WIN_FAULT_OVERHEAT, now);
    }

    /* 4) Pulsadores -------------------------------------------------- */
    if (W.state != WIN_REVERSING && W.state != WIN_FAULT_OVERHEAT) {
        if (btn_up && !btn_down) {
            if (W.state != WIN_MOVING_UP && !eot_top) {
                W.direction = +1;
                set_state(WIN_MOVING_UP, now);
                LOG("[BTN] UP\r\n");
            }
        } else if (btn_down && !btn_up) {
            if (W.state != WIN_MOVING_DOWN && !eot_bot) {
                W.direction = -1;
                set_state(WIN_MOVING_DOWN, now);
                LOG("[BTN] DOWN\r\n");
            }
        } else if (!btn_up && !btn_down &&
                   (W.state == WIN_MOVING_UP || W.state == WIN_MOVING_DOWN)) {
            W.direction = 0;
            set_state(WIN_IDLE, now);
            LOG("[BTN] release -> IDLE\r\n");
        }
    }

    /* 5) Antipinzamiento (solo durante cierre) ----------------------- */
    if (W.state == WIN_MOVING_UP) {
        if (pinch) {
            LOG("[PINCH] pressure -> reverse\r\n");
            W.reverse_until = now + PINCH_REVERSE_MS;
            W.direction     = -1;
            set_state(WIN_REVERSING, now);
        } else if (ir_obj) {
            LOG("[PINCH] IR -> reverse\r\n");
            W.reverse_until = now + PINCH_REVERSE_MS;
            W.direction     = -1;
            set_state(WIN_REVERSING, now);
        }
    }

    /* 6) Fin de la reversa ------------------------------------------- */
    if (W.state == WIN_REVERSING && (int32_t)(now - W.reverse_until) >= 0) {
        W.direction = 0;
        set_state(WIN_IDLE, now);
        LOG("[REV] done -> IDLE\r\n");
    }

    /* 7) Integración de posición ------------------------------------- */
    if (W.state == WIN_MOVING_UP || W.state == WIN_REVERSING) {
        if (W.direction > 0) {
            W.position += STEP_PER_MS;
            if (W.position > POS_MAX) W.position = POS_MAX;
        } else if (W.direction < 0) {
            W.position -= STEP_PER_MS;
            if (W.position < POS_MIN) W.position = POS_MIN;
        }
    } else if (W.state == WIN_MOVING_DOWN) {
        W.position -= STEP_PER_MS;
        if (W.position < POS_MIN) W.position = POS_MIN;
    }

    /* 8) Finales de carrera (parada dura) ---------------------------- */
    if (eot_top && W.state == WIN_MOVING_UP) {
        W.position  = POS_MAX;
        W.direction = 0;
        set_state(WIN_IDLE, now);
        LOG("[EOT] top\r\n");
    }
    if (eot_bot && (W.state == WIN_MOVING_DOWN || W.state == WIN_REVERSING)) {
        W.position  = POS_MIN;
        W.direction = 0;
        set_state(WIN_IDLE, now);
        LOG("[EOT] bottom\r\n");
    }

    /* 9) Salida al puente H ------------------------------------------ */
    switch (W.state) {
    case WIN_MOVING_UP:    motor_output(+1, MOTOR_DUTY_PCT); break;
    case WIN_MOVING_DOWN:  motor_output(-1, MOTOR_DUTY_PCT); break;
    case WIN_REVERSING:    motor_output(-1, MOTOR_DUTY_PCT); break;
    case WIN_IDLE:
    case WIN_FAULT_OVERHEAT:
    default:               motor_output( 0, 0);              break;
    }

    /* 10) Log periódico ---------------------------------------------- */
    if ((now - W.last_status_log) >= STATUS_PRINT_MS) {
        W.last_status_log = now;
        LOG("[STATUS] pos=%d state=%d T=%.1fC\r\n",
            W.position, (int)W.state, W.temperature_c);
    }
}

win_state_t window_state(void)       { return W.state;         }
int         window_position(void)    { return W.position;      }
float       window_temperature(void) { return W.temperature_c; }
bool        window_is_moving(void)
{
    return W.state == WIN_MOVING_UP ||
           W.state == WIN_MOVING_DOWN ||
           W.state == WIN_REVERSING;
}

/* =====================================================================
 *  PARTE 5 — Inicialización de periféricos
 * ===================================================================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Salidas del puente H */
    HAL_GPIO_WritePin(GPIOB, MOTOR_IN1_Pin | MOTOR_IN2_Pin, GPIO_PIN_RESET);
    g.Pin   = MOTOR_IN1_Pin | MOTOR_IN2_Pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    /* Switches con pull-up interno */
    g.Pin  = PINCH_Pin | EOT_TOP_Pin | EOT_BOT_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &g);

    g.Pin  = BTN_UP_Pin | BTN_DOWN_Pin;
    HAL_GPIO_Init(GPIOB, &g);

    /* Entrada IR */
    g.Pin  = IR_Pin;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);

    /* PWM (AF1 = TIM1_CH1 en PA8) */
    g.Pin       = GPIO_PIN_8;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &g);
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef s = {0};
    __HAL_RCC_ADC12_CLK_ENABLE();

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(&hadc1);

    s.Channel      = ADC_CHANNEL_1;     /* PA0 = ADC1_IN1 */
    s.Rank         = ADC_REGULAR_RANK_1;
    s.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
    s.SingleDiff   = ADC_SINGLE_ENDED;
    s.OffsetNumber = ADC_OFFSET_NONE;
    HAL_ADC_ConfigChannel(&hadc1, &s);
}

static void MX_TIM1_Init(void)
{
    TIM_OC_InitTypeDef oc = {0};
    __HAL_RCC_TIM1_CLK_ENABLE();

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = MOTOR_PWM_PERIOD_ARR;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim1);

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode  = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, MOTOR_PWM_CHANNEL);
}

static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState       = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM       = RCC_PLLM_DIV4;
    osc.PLL.PLLN       = 85;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = RCC_PLLQ_DIV2;
    osc.PLL.PLLR       = RCC_PLLR_DIV2;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

/* =====================================================================
 *  PARTE 6 — Punto de entrada
 * ===================================================================== */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_TIM1_Init();
    MX_USART2_UART_Init();

    if (HAL_TIM_PWM_Start(&htim1, MOTOR_PWM_CHANNEL) != HAL_OK) {
        Error_Handler();
    }

    window_init();

    uint32_t last_tick = HAL_GetTick();
    while (1) {
        uint32_t now = HAL_GetTick();
        if ((now - last_tick) >= TICK_MS) {
            last_tick = now;
            window_tick(now);
        }
    }
}