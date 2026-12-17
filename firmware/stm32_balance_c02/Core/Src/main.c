#include "main.h"
#include "balance_ctrl.h"
#include "console.h"
#include "encoders.h"
#include "imu.h"
#include "motors.h"

I2C_HandleTypeDef  hi2c3;
TIM_HandleTypeDef  htim6;

static bal_ctrl_t  g_ctrl;

static void SystemClock_Config(void);
static void GPIO_Init(void);
static void update_leds(const bal_ctrl_t *c);

int main(void)
{
    imu_raw_t raw = {0};
    uint8_t   telem_div = 0;
    bal_state_t prev_state = BAL_STATE_CALIBRATING;

    HAL_Init();
    SystemClock_Config();
    GPIO_Init();

    motors_init();          /* TIM1 -> all outputs 0/0 (Coast) before anything else */
    encoders_init();

    i2c3_bus_recover();
    hi2c3.Instance             = I2C3;
    hi2c3.Init.ClockSpeed      = 400000;    /* Fast Mode 400 kHz, fallback 100 kHz in imu_init */
    hi2c3.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c3.Init.OwnAddress1     = 0;
    hi2c3.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c3.Init.OwnAddress2     = 0;
    hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c3.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c3) != HAL_OK) Error_Handler();

    console_init();

    htim6.Instance               = TIM6;
    htim6.Init.Prescaler         = 83;      /* 84 MHz -> 1 MHz */
    htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim6.Init.Period            = 4999;    /* 200 Hz (5 ms) */
    htim6.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) Error_Handler();

    balance_ctrl_init(&g_ctrl);
    console_printf("\n[STM32-C02] balance 168 MHz | 200 Hz PID | SlowDecay | cal 1.0s...\n");
    imu_init();
    console_help();

    for (;;) {
        console_poll(&g_ctrl);

        if (imu_take_tick()) {
            int32_t dl = 0, dr = 0;
            uint8_t imu_ok = imu_read_raw(&raw);
            encoders_poll(&dl, &dr);

            float u = balance_ctrl_step_raw(&g_ctrl,
                                            raw.ay, raw.az,
                                            raw.gx, raw.gy, raw.gz,
                                            dl, dr,
                                            imu_ok, CONTROL_DT_S);

            if (g_ctrl.state == BAL_STATE_ARMED) {
                motors_drive_balance_diff(u, g_ctrl.u_turn);
            } else {
                motors_stop();
            }

            if (prev_state == BAL_STATE_CALIBRATING && g_ctrl.state != BAL_STATE_CALIBRATING) {
                console_printf("cal done -> st=%s\n", balance_ctrl_state_str(g_ctrl.state));
                console_print_stat(&g_ctrl);
            } else if (prev_state != BAL_STATE_FAULT && g_ctrl.state == BAL_STATE_FAULT) {
                console_printf("FAULT: IMU offline -> motors coast\n");
            } else if (prev_state == BAL_STATE_ARMED && g_ctrl.state == BAL_STATE_DISARMED &&
                       g_ctrl.fall_latched) {
                console_printf("FALL CUTOFF -> motors coast\n");
            }
            prev_state = g_ctrl.state;

            update_leds(&g_ctrl);

            if (++telem_div >= 10) {        /* 200 Hz control, 20 Hz telemetry */
                telem_div = 0;
                if (g_ctrl.p.log_en && g_ctrl.state != BAL_STATE_CALIBRATING) {
                    console_print_telemetry(&g_ctrl, enc_left(), enc_right());
                }
            }
        }
    }
}

static void update_leds(const bal_ctrl_t *c)
{
    GPIO_PinState g = GPIO_PIN_RESET;
    GPIO_PinState o = GPIO_PIN_RESET;
    GPIO_PinState r = GPIO_PIN_RESET;
    GPIO_PinState b = GPIO_PIN_RESET;

    switch (c->state) {
    case BAL_STATE_CALIBRATING:
        b = GPIO_PIN_SET;
        break;
    case BAL_STATE_DISARMED:
        o = GPIO_PIN_SET;
        r = c->fall_latched ? GPIO_PIN_SET : GPIO_PIN_RESET;   /* PD14 solid after fall */
        break;
    case BAL_STATE_ARMED:
        g = GPIO_PIN_SET;
        break;
    case BAL_STATE_FAULT:
        r = GPIO_PIN_SET;                                      /* PD14 solid on FAULT */
        break;
    }

    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GREEN_PIN,  g);
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_ORANGE_PIN, o);
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_RED_PIN,    r);
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_BLUE_PIN,   b);
}

/* 8 MHz HSE -> PLL: M=8 N=336 P=2 Q=7 -> 168 MHz SYSCLK. */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 8;
    osc.PLL.PLLN       = 336;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    g.Pin   = LED_GREEN_PIN | LED_ORANGE_PIN | LED_RED_PIN | LED_BLUE_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &g);
    HAL_GPIO_WritePin(LED_GPIO_PORT, g.Pin, GPIO_PIN_RESET);

    g.Pin  = BTN_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(BTN_GPIO_PORT, &g);
}

void Error_Handler(void)
{
    __disable_irq();
    motors_stop();
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_RED_PIN, GPIO_PIN_SET);
    for (;;) { }
}
