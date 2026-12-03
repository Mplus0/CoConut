#include "motor.h"
#include "board_config.h"

/**
  * 文件：motor.c
  * 功能：TB6612 电机驱动（2 路 PWM + 4 个方向脚），对外只暴露"带符号占空比"
  * 说明：带符号PWM；0按配置短路制动。机械停稳时间仍须实测。
  */

/**
  * 函    数：Motor_PinOutInit
  * 功    能：把某个引脚配成普通推挽输出（方向脚用）
  * 参    数：GPIOx 端口；Pin 引脚号
  * 返 回 值：无
  */
static void Motor_PinOutInit(GPIO_TypeDef *GPIOx, uint16_t Pin)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = Pin;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOx, &GPIO_InitStructure);
}

/**
  * 函    数：Motor_PwmSet
  * 功    能：设置某一路 PWM 的比较值（= 占空比）
  * 参    数：ID 0 = 左轮 / 1 = 右轮；Value 0~MOTOR_PWM_ARR(3599)，3599 对应 100%
  * 返 回 值：无
  */
static void Motor_PwmSet(uint8_t ID, uint16_t Value)
{
    if (ID == 0u)
    {
        TIM_SetCompare3(TIM2, Value);   /* PA2 = TIM2_CH3 = 左 */
    }
    else
    {
        TIM_SetCompare4(TIM2, Value);   /* PA3 = TIM2_CH4 = 右 */
    }
}

/**
  * 函    数：Motor_ApplyDuty
  * 功    能：把"带符号占空比"翻译成 TB6612 的 IN1/IN2 电平 + PWM 占空比
  * 参    数：ID 0/1，IN1/IN2 的端口与引脚，Duty（带符号），Invert（1 = 整体翻号）
  * 返 回 值：无
  * 注意事项：TB6612 真值表（PWM 脚给占空比）——
  *             IN1 IN2 结果
  *              1   0  正转（速度由 PWM 决定）
  *              0   1  反转
  *              0   0  结合PWM/STBY查真值表，不单独据此认定制动
  *              1   1  短路制动（STBY高）
  */
static void Motor_ApplyDuty(uint8_t ID,
                            GPIO_TypeDef *IN1_GPIOx, uint16_t IN1_Pin,
                            GPIO_TypeDef *IN2_GPIOx, uint16_t IN2_Pin,
                            int16_t Duty, uint8_t Invert)
{
    uint16_t Duty_Abs;   /* 占空比的绝对值，PWM 只认大小，方向由 IN 脚决定 */

    /* 先限幅再翻号，避免int16最小值取负后溢出。 */
    if (Duty > (int16_t)MOTOR_PWM_MAX)    { Duty =  (int16_t)MOTOR_PWM_MAX; }
    if (Duty < (int16_t)(-MOTOR_PWM_MAX)) { Duty = (int16_t)(-MOTOR_PWM_MAX); }
    if (Invert != 0u)
    {
        Duty = (int16_t)(-Duty);
    }

    /* 限幅：PWM 寄存器只有 0~3599，超了会回绕成一个很小的值（车突然慢下来） */
    if (Duty > (int16_t)MOTOR_PWM_MAX)    { Duty =  (int16_t)MOTOR_PWM_MAX; }
    if (Duty < (int16_t)(-MOTOR_PWM_MAX)) { Duty = (int16_t)(-MOTOR_PWM_MAX); }

    if (Duty > 0)
    {
        /* 正转 */
        GPIO_SetBits(IN1_GPIOx, IN1_Pin);
        GPIO_ResetBits(IN2_GPIOx, IN2_Pin);
        Duty_Abs = (uint16_t)Duty;
    }
    else if (Duty < 0)
    {
        /* 反转：两个 IN 反过来，占空比取绝对值 */
        GPIO_ResetBits(IN1_GPIOx, IN1_Pin);
        GPIO_SetBits(IN2_GPIOx, IN2_Pin);
        Duty_Abs = (uint16_t)(-Duty);
    }
    else
    {
        /* TB6612真值表：STBY高、IN1=IN2高时，PWM任意，输出短路制动。 */
#if MOTOR_STOP_BRAKE
        GPIO_SetBits(IN1_GPIOx, IN1_Pin);
        GPIO_SetBits(IN2_GPIOx, IN2_Pin);
#else
        GPIO_ResetBits(IN1_GPIOx, IN1_Pin);
        GPIO_ResetBits(IN2_GPIOx, IN2_Pin);
#endif
        Duty_Abs = 0u;
    }

    Motor_PwmSet(ID, Duty_Abs);
}

/**
  * 函    数：Motor_Init
  * 功    能：初始化 PWM 输出（TIM2 CH3/CH4，20kHz）与 4 个方向脚
  * 参    数：无
  * 返 回 值：无
  * 注意事项：调用前必须先开好时钟；函数末尾会调用 Motor_Stop，
  *           保证上电第一件事是"确保不动"，而不是"准备动"
  */
void Motor_Init(void)
{
    GPIO_InitTypeDef        GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef       TIM_OCInitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* PWM 两路：复用推挽（AF_PP）。定时器的波形要从引脚出去，必须用"复用"模式，
     * 普通推挽输出会把定时器的信号堵在芯片内部 */
    GPIO_InitStructure.GPIO_Pin   = MOTOR_L_PWM_PIN | MOTOR_R_PWM_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 方向脚：普通推挽输出 */
    Motor_PinOutInit(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN);
    Motor_PinOutInit(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN);
    Motor_PinOutInit(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN);
    Motor_PinOutInit(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN);

#if MOTOR_USE_STBY_PIN
    Motor_PinOutInit(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    GPIO_SetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);   /* STBY 拉高才工作 */
#endif

    /* ---------------------------- TIM2：产生 20kHz PWM ----------------------------
     * Prescaler = 0    -> 计数器按 72MHz 数
     * Period = 3599    -> 数 3600 个算一个周期
     * 72MHz / 3600 = 20000Hz = 20kHz
     * 为什么是 20kHz：低于 20kHz 人耳能听到"吱——"的啸叫且电机抖动，
     * 再高（>100kHz）TB6612 的开关损耗变大。20kHz 是"听不见又不费劲"的甜点 */
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseStructure.TIM_Period        = MOTOR_PWM_ARR;     /* 3599 */
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    /* PWM1 模式：计数值 < Pulse 时输出高电平，所以 Pulse 就是"高电平占多少"= 占空比 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;                    /* 上电先从 0 开始，即不转 */
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC3Init(TIM2, &TIM_OCInitStructure);                    /* 左轮：PA2 */
    TIM_OC4Init(TIM2, &TIM_OCInitStructure);                    /* 右轮：PA3 */

    TIM_Cmd(TIM2, ENABLE);
    Motor_Stop();      /* 上电第一件事是"确保不动"，而不是"准备动" */
}

/**
  * 函    数：Motor_SetDuty
  * 功    能：同时设置左右轮的带符号占空比
  * 参    数：Left / Right为底层通道顺序，范围±3599，0按配置制动
  * 返 回 值：无
  * 注意事项：chassis.c 每 10ms 调一次
  */
void Motor_SetDuty(int16_t Left, int16_t Right)
{
    Motor_ApplyDuty(0u,
                    MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN,
                    MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN,
                    Left, (uint8_t)MOTOR_L_INVERT);

    Motor_ApplyDuty(1u,
                    MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN,
                    MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN,
                    Right, (uint8_t)MOTOR_R_INVERT);
}

/**
  * 函    数：Motor_SetDutySingle
  * 功    能：只设置一个轮子（单轮调试/测试程序用）
  * 参    数：ID 0 = 左 / 1 = 右；Duty 带符号占空比
  * 返 回 值：无
  */
void Motor_SetDutySingle(uint8_t ID, int16_t Duty)
{
    if (ID == 0u)
    {
        Motor_ApplyDuty(0u,
                        MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN,
                        MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN,
                        Duty, (uint8_t)MOTOR_L_INVERT);
    }
    else
    {
        Motor_ApplyDuty(1u,
                        MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN,
                        MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN,
                        Duty, (uint8_t)MOTOR_R_INVERT);
    }
}

/**
  * 函    数：Motor_Stop
  * 功    能：两通道停止，默认IN1=IN2高、PWM=0短路制动
  * 参    数：无
  * 返 回 值：无
  */
void Motor_Stop(void)
{
    Motor_SetDuty(0, 0);
}
