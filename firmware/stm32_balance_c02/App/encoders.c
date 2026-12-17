#include "encoders.h"
#include "balance_ctrl.h"
#include "main.h"

TIM_HandleTypeDef htim2;   /* Right: PA15 CH1, PB3 CH2 (AF1) */
TIM_HandleTypeDef htim3;   /* Left : PB4  CH1, PB5 CH2 (AF2) */

static int16_t s_last_l, s_last_r;
static int32_t s_acc_l, s_acc_r;

static void encoder_hal_init(TIM_HandleTypeDef *h, TIM_TypeDef *inst)
{
    TIM_Encoder_InitTypeDef e = {0};

    h->Instance = inst;
    h->Init.Prescaler         = 0;
    h->Init.CounterMode       = TIM_COUNTERMODE_UP;
    h->Init.Period            = 0xFFFF;
    h->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    e.EncoderMode  = TIM_ENCODERMODE_TI12;
    e.IC1Polarity  = TIM_ICPOLARITY_RISING;
    e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1;
    e.IC1Filter    = 0;
    e.IC2Polarity  = TIM_ICPOLARITY_RISING;
    e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1;
    e.IC2Filter    = 0;

    if (HAL_TIM_Encoder_Init(h, &e) != HAL_OK) Error_Handler();
}

void encoders_init(void)
{
    encoder_hal_init(&htim3, TIM3);
    encoder_hal_init(&htim2, TIM2);

    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    s_last_l = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    s_last_r = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    s_acc_l  = 0;
    s_acc_r  = 0;
}

/* Both wheels negated (-TIM3 for Left, -TIM2 for Right) so forward motion
   produces POSITIVE delta and POSITIVE cumulative counts on BOTH sides. */
void encoders_poll(int32_t *d_left, int32_t *d_right)
{
    int16_t nl = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t nr = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);

    int32_t dl = -(int32_t)balance_ctrl_enc_delta(nl, s_last_l);
    int32_t dr = -(int32_t)balance_ctrl_enc_delta(nr, s_last_r);

    s_acc_l += dl;
    s_acc_r += dr;
    s_last_l = nl;
    s_last_r = nr;

    if (d_left)  *d_left  = dl;
    if (d_right) *d_right = dr;
}

void encoders_zero(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    s_last_l = 0;
    s_last_r = 0;
    s_acc_l  = 0;
    s_acc_r  = 0;
}

int32_t enc_left(void)  { return s_acc_l; }
int32_t enc_right(void) { return s_acc_r; }
