#ifndef COCONUT_BOARD_CONFIG_H
#define COCONUT_BOARD_CONFIG_H

#include "stm32f10x.h"

/* 从原工程迁移的实车配置，尚未重新核验。
 * 电机侧交换由chassis在测速/输出两端适配；底层通道0/1对应TIM2 CH3/CH4。
 * 右电机通道曾记录无法反转，须实测排查，不能靠改符号代替维修。
 * USART3不再用于STM32语音；语音模块移接X3。 */
#define MOTOR_PWM_ARR              3599
#define MOTOR_PWM_MAX              MOTOR_PWM_ARR
#define MOTOR_L_PWM_PORT           GPIOA
#define MOTOR_L_PWM_PIN            GPIO_Pin_2
#define MOTOR_L_IN1_PORT           GPIOB
#define MOTOR_L_IN1_PIN            GPIO_Pin_12
#define MOTOR_L_IN2_PORT           GPIOB
#define MOTOR_L_IN2_PIN            GPIO_Pin_13
#define MOTOR_R_PWM_PORT           GPIOA
#define MOTOR_R_PWM_PIN            GPIO_Pin_3
#define MOTOR_R_IN1_PORT           GPIOB
#define MOTOR_R_IN1_PIN            GPIO_Pin_14
#define MOTOR_R_IN2_PORT           GPIOB
#define MOTOR_R_IN2_PIN            GPIO_Pin_15
#define MOTOR_L_INVERT             1
#define MOTOR_R_INVERT             0
#define MOTOR_SIDE_SWAP            1
#define MOTOR_USE_STBY_PIN         0
#define MOTOR_STOP_BRAKE           1
#define MOTOR_STBY_PORT            GPIOB
#define MOTOR_STBY_PIN             GPIO_Pin_11
#define ENCODER_CPR                52.0f
#define GEAR_RATIO                 20.0f
#define WHEEL_DIAMETER_MM          45.0f
#define ENCODER_L_INVERT           0
#define ENCODER_R_INVERT           0
#define ENCODER_DEBUG_TOTAL        1
#define USE_LED                    1
#define LED_PORT                   GPIOC
#define LED_PIN                    GPIO_Pin_13

#define UART_USART USART1
#define UART_USART_IRQn USART1_IRQn
#define UART_GPIO_PORT GPIOA
#define UART_TX_PIN GPIO_Pin_9
#define UART_RX_PIN GPIO_Pin_10
#define UART_BAUDRATE 115200u

#endif
