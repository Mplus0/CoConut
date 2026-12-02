#include "encoder.h"
#include "robot_config.h"

/**
  * 文件：encoder.c
  * 功能：编码器测速（TIM3 = 左，TIM4 = 右，AB 两相 4 倍频）
  * 说明：不清零计数器，只保存"上一次读到的值"，靠两次相减得到增量
  */

/* 上一次读到的计数器值。用 uint16_t 存，因为定时器计数器就是 16 位的，
 * 我们需要"原始值"来算差值，而不是清零后从头数（清零点丢脉冲，见 Encoder_GetDelta） */
static volatile uint16_t s_last_l = 0u;
static volatile uint16_t s_last_r = 0u;

#if ENCODER_DEBUG_TOTAL
/* 标定用累计计数（只增不减，int32 足够跑很久）。
 * 用法：Keil 进 Debug，Watch 里加 g_enc_total_l，把左轮【手转 10 整圈】，
 * 读数 / 10 = 输出轴一圈的计数 = ENCODER_CPR × GEAR_RATIO。
 * 拿它反推 ENCODER_CPR（或者验证减速比是不是铭牌上那个） */
volatile int32_t g_enc_total_l = 0;
volatile int32_t g_enc_total_r = 0;
#endif

/**
  * 函    数：Encoder_TimInit
  * 功    能：把某个定时器配成"编码器接口"模式
  * 参    数：TIMx 要配置的定时器（TIM3 或 TIM4）
  * 返 回 值：无
  * 注意事项：配完之后这个定时器不再"随时间计数"，而是"随编码器脉冲计数"：
  *           正转 +1，反转 -1，我们只要读它的当前值就行
  */
static void Encoder_TimInit(TIM_TypeDef *TIMx)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef       TIM_ICInitStructure;

    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Prescaler     = 0;      /* 不分频，每个编码器脉冲都算 */
    TIM_TimeBaseStructure.TIM_Period        = 65535;  /* 让计数器自然回绕（0~65535 转一圈），靠 int16 差值处理溢出 */
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIMx, &TIM_TimeBaseStructure);

    /* 两个输入捕获通道都要配：编码器模式需要同时看 A、B 两相 */
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0x06;    /* 输入滤波，抑制电机碳刷/长线上的毛刺，数值越大滤得越狠 */
    TIM_ICInit(TIMx, &TIM_ICInitStructure);

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICFilter = 0x06;
    TIM_ICInit(TIMx, &TIM_ICInitStructure);

    /* TI12 = 同时用 TI1 和 TI2 计数 = 4 倍频：
     * 单相只数上升沿是 1 倍频，AB 两相各数上下沿就是 4 倍。
     * 分辨率变成 4 倍，低速时量化误差更小 */
    TIM_EncoderInterfaceConfig(TIMx,
                               TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_SetCounter(TIMx, 0u);      /* 上电从 0 开始数，只是为了起始值好看 */
    TIM_Cmd(TIMx, ENABLE);
}

/**
  * 函    数：Encoder_Init
  * 功    能：初始化左右编码器的输入脚与定时器
  * 参    数：无
  * 返 回 值：无
  * 注意事项：左编码器 A/B -> PA6/PA7（TIM3_CH1/CH2），右编码器 A/B -> PB6/PB7（TIM4_CH1/CH2）
  */
void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);

    /* 左编码器 A/B -> PA6 / PA7 (TIM3_CH1 / CH2) */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;  /* 上拉输入：编码器输出开漏/推挽都能吃，悬空时也不会乱跳 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 右编码器 A/B -> PB6 / PB7 (TIM4_CH1 / CH2) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    Encoder_TimInit(TIM3);   /* 左 */
    Encoder_TimInit(TIM4);   /* 右 */

    /* 记下当前的计数器值作为"上一次"，第一次算差值才不会凭空多出一大截 */
    s_last_l = (uint16_t)TIM_GetCounter(TIM3);
    s_last_r = (uint16_t)TIM_GetCounter(TIM4);
}

/**
  * 函    数：Encoder_GetDelta
  * 功    能：取一个控制周期（10ms）内的编码器增量
  * 参    数：ID  ENC_LEFT = 左轮，其他 = 右轮
  * 返 回 值：自上次调用以来转过的计数，正数 = 前进方向，负数 = 倒转
  * 注意事项：核心是 (int16_t)(Now - Last)，靠 16 位溢出自动处理回绕——
  *           上次 65530、这次 5 -> 5-65530 = -65525，转成 int16 正好是 +11
  *           若少了这个 int16 转换，跨零点那一瞬间会读出巨大的负数，速度环直接疯掉
  */
int16_t Encoder_GetDelta(uint8_t ID)
{
    uint16_t Count_Now;
    int16_t  Delta;

    if (ID == ENC_LEFT)
    {
        Count_Now = (uint16_t)TIM_GetCounter(TIM3);
        Delta     = (int16_t)(Count_Now - s_last_l);

        s_last_l = Count_Now;   /* 记住本次，下次接着算差值（不清零计数器，避免丢掉清零瞬间的脉冲） */
#if ENCODER_L_INVERT
        Delta = (int16_t)(-Delta);   /* 电机装反了（线序相反）就在这里整体翻号 */
#endif
#if ENCODER_DEBUG_TOTAL
        g_enc_total_l += Delta;      /* 标定用，见文件上方注释 */
#endif
        return Delta;
    }

    /* 右轮同理 */
    Count_Now = (uint16_t)TIM_GetCounter(TIM4);
    Delta     = (int16_t)(Count_Now - s_last_r);
    s_last_r  = Count_Now;
#if ENCODER_R_INVERT
    Delta = (int16_t)(-Delta);
#endif
#if ENCODER_DEBUG_TOTAL
    g_enc_total_r += Delta;
#endif
    return Delta;
}

/**
  * 函    数：Encoder_Reset
  * 功    能：把两个编码器计数器清零
  * 参    数：无
  * 返 回 值：无
  * 注意事项：一般只在调试时用，正常跑起来不要调（会导致丢一段计数）
  */
void Encoder_Reset(void)
{
    TIM_SetCounter(TIM3, 0u);
    TIM_SetCounter(TIM4, 0u);
    s_last_l = 0u;
    s_last_r = 0u;
}
