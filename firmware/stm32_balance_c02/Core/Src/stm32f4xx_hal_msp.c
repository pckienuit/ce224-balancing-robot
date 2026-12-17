#include "main.h"

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}

/* I2C3: PA8 SCL (AF4), PC9 SDA (AF4), open-drain with pull-ups. */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef g = {0};

    if (hi2c->Instance != I2C3) return;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_I2C3_CLK_ENABLE();

    g.Pin       = GPIO_PIN_8;
    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF4_I2C3;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin       = GPIO_PIN_9;
    g.Alternate = GPIO_AF4_I2C3;
    HAL_GPIO_Init(GPIOC, &g);
}

/* TIM1 PWM: PE9 CH1, PE11 CH2 (m1 Right), PE13 CH3, PE14 CH4 (m2 Left) (AF1). */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef g = {0};

    if (htim->Instance != TIM1) return;

    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    g.Pin       = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &g);
}

/* TIM3 enc (Left): PB4 CH1, PB5 CH2 (AF2).
   TIM2 enc (Right): PA15 CH1, PB3 CH2 (AF1). */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef g = {0};

    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;

    if (htim->Instance == TIM3) {
        __HAL_RCC_TIM3_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        g.Pin       = GPIO_PIN_4 | GPIO_PIN_5;
        g.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOB, &g);
    } else if (htim->Instance == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        g.Pin       = GPIO_PIN_15;
        g.Alternate = GPIO_AF1_TIM2;
        HAL_GPIO_Init(GPIOA, &g);
        g.Pin       = GPIO_PIN_3;
        g.Alternate = GPIO_AF1_TIM2;
        HAL_GPIO_Init(GPIOB, &g);
    }
}

/* TIM6: 5 ms timebase for the 200 Hz balance loop. */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM6) return;

    __HAL_RCC_TIM6_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}
