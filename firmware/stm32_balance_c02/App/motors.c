#include "motors.h"
#include "balance_ctrl.h"
#include "main.h"

#include <math.h>

typedef struct {
    uint32_t ch_a;      /* m1 Right: PE9 CH1  | m2 Left: PE13 CH3 */
    uint32_t ch_b;      /* m1 Right: PE11 CH2 | m2 Left: PE14 CH4 */
} motor_cfg_t;

TIM_HandleTypeDef htim1;

static const motor_cfg_t s_cfg[2] = {
    {TIM_CHANNEL_1, TIM_CHANNEL_2},
    {TIM_CHANNEL_3, TIM_CHANNEL_4},
};
static float s_pct[2];

static float clamp_pct(float pct)
{
    if (pct > BAL_MAX_PCT_DEFAULT)  return BAL_MAX_PCT_DEFAULT;
    if (pct < -BAL_MAX_PCT_DEFAULT) return -BAL_MAX_PCT_DEFAULT;
    return pct;
}

static uint32_t pct_to_ccr(float pct)
{
    float mag = fabsf(pct);
    uint32_t counts = (uint32_t)(mag * ((float)(PWM_ARR + 1u) / 100.0f) + 0.5f);
    if (counts > PWM_ARR + 1u) counts = PWM_ARR + 1u;
    return counts;
}

static void apply(int idx)
{
    float pct = s_pct[idx];

    if (htim1.Instance == NULL) return;   /* Error_Handler before PWM init */

    /* DRV8871 Slow Decay (Brake-PWM):
       pct == 0 -> 0/0 (Coast - safe);
       pct > 0  -> CH_A = ARR+1, CH_B = (ARR+1) - duty;
       pct < 0  -> CH_A = (ARR+1) - duty, CH_B = ARR+1. */
    if (fabsf(pct) <= 0.01f) {
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_a, 0);
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_b, 0);
        return;
    }

    uint32_t full = PWM_ARR + 1u;
    uint32_t inv  = full - pct_to_ccr(pct);
    if (pct > 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_a, full);
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_b, inv);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_a, inv);
        __HAL_TIM_SET_COMPARE(&htim1, s_cfg[idx].ch_b, full);
    }
}

void motors_init(void)
{
    TIM_ClockConfigTypeDef clk = {0};
    TIM_MasterConfigTypeDef mst = {0};
    TIM_OC_InitTypeDef oc = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = PWM_ARR;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    clk.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &clk) != HAL_OK) Error_Handler();

    mst.MasterOutputTrigger = TIM_TRGO_RESET;
    mst.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &mst) != HAL_OK) Error_Handler();

    oc.OCMode      = TIM_OCMODE_PWM1;
    oc.Pulse       = 0;
    oc.OCPolarity  = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode  = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;

    for (int i = 0; i < 2; i++) {
        if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, s_cfg[i].ch_a) != HAL_OK) Error_Handler();
        if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, s_cfg[i].ch_b) != HAL_OK) Error_Handler();
        if (HAL_TIM_PWM_Start(&htim1, s_cfg[i].ch_a) != HAL_OK) Error_Handler();
        if (HAL_TIM_PWM_Start(&htim1, s_cfg[i].ch_b) != HAL_OK) Error_Handler();
    }
    s_pct[0] = s_pct[1] = 0.0f;
    apply(0);
    apply(1);
}

void motors_set_raw(int m, float pct)
{
    if (m < 1 || m > 2) return;
    int i = m - 1;
    s_pct[i] = clamp_pct(pct);
    apply(i);
}

/* Forward drive u_bal > 0 -> m1 (Right) = +u_bal, m2 (Left) = -u_bal. */
void motors_drive_balance(float u_bal_pct)
{
    motors_drive_balance_diff(u_bal_pct, 0.0f);
}

/* Differential: u_turn > 0 slows right wheel and speeds up left. */
void motors_drive_balance_diff(float u_bal_pct, float u_turn_pct)
{
    float m1_right = 0.0f, m2_left = 0.0f;
    balance_ctrl_motor_map_diff(u_bal_pct, u_turn_pct, &m1_right, &m2_left);
    s_pct[0] = clamp_pct(m1_right);
    s_pct[1] = clamp_pct(m2_left);
    apply(0);
    apply(1);
}

void motors_stop(void)
{
    s_pct[0] = 0.0f;
    s_pct[1] = 0.0f;
    apply(0);
    apply(1);
}

float motors_get_pct(int m)
{
    if (m < 1 || m > 2) return 0.0f;
    return s_pct[m - 1];
}
