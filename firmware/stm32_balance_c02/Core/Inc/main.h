#ifndef MAIN_H
#define MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* TIM1 PWM: 20 kHz (168 MHz / (0+1) / (8399+1)) */
#define PWM_ARR         8399u
#define CONTROL_DT_S    0.005f

#define LED_GREEN_PIN   GPIO_PIN_12   /* PD12: ARMED */
#define LED_ORANGE_PIN  GPIO_PIN_13   /* PD13: DISARMED */
#define LED_RED_PIN     GPIO_PIN_14   /* PD14: FALL / FAULT */
#define LED_BLUE_PIN    GPIO_PIN_15   /* PD15: CALIBRATING */
#define LED_GPIO_PORT   GPIOD
#define BTN_PIN         GPIO_PIN_0    /* PA0 */
#define BTN_GPIO_PORT   GPIOA

extern I2C_HandleTypeDef  hi2c3;
extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim6;
extern UART_HandleTypeDef huart3;

void Error_Handler(void);
void i2c3_bus_recover(void);

#ifdef __cplusplus
}
#endif

#endif
