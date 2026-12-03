#include "timebase.h"

/**
  * 文件：timebase.c
  * 功能：系统时基（TIM1 每 1ms 中断一次，供全工程计时/超时判断）
  * 说明：本文件只负责"报时"和"打旗子"，所有耗时操作都放在主循环里做
  */

/* ============================== 时间账本 ============================== */
/* 这三个变量在"中断里写、主循环里读"，必须加 volatile：
 * 否则编译器看到主循环里没人改它，会把值缓存进寄存器，导致永远读到旧值 */
static volatile uint32_t s_ms      = 0;   /* 上电以来的毫秒数（32 位，约 49 天回绕一次） */
static volatile uint8_t  s_flag10  = 0;   /* 10ms 到了的旗子：中断置 1，主循环取走后清 0 */
static volatile uint8_t  s_flag100 = 0;   /* 100ms 到了的旗子 */

/**
  * 函    数：Time_Init
  * 功    能：初始化 TIM1，让它每 1ms 产生一次更新中断
  * 参    数：无
  * 返 回 值：无
  * 注意事项：上电后必须先调用本函数，否则 Time_Millis 永远是 0
  */
void Time_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef        NVIC_InitStructure;

    s_ms = 0u;
    s_flag10 = s_flag100 = 0u;

    /* 开 TIM1 的时钟。STM32 的定时器平时不供电，不开时钟后面写进去的配置全部无效，
     * 这是新手最常见的"配了半天没反应"原因。TIM1 挂在 APB2 上 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    /* 先把结构体填成默认值，避免漏赋某个成员导致行为诡异 */
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);

    /* 定时周期的两级换算（Prescaler / Period 都是"减 1 后写进去"，因为硬件从 0 开始数）：
     *   72MHz / (Prescaler+1) = 72MHz / 72  = 1MHz   -> 计数器每 1µs 加 1
     *   1MHz  / (Period+1)    = 1MHz / 1000 = 1kHz   -> 每 1ms 溢出一次（产生更新中断）
     * 所以这两个宏看起来奇怪的 "-1"，是在换算"分频系数"而不是直接写频率 */
    TIM_TimeBaseStructure.TIM_Prescaler         = 72 - 1;      /* 72MHz / 72  = 1MHz */
    TIM_TimeBaseStructure.TIM_Period            = 1000 - 1;    /* 1MHz / 1000 = 1kHz -> 1ms */
    TIM_TimeBaseStructure.TIM_CounterMode       = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    /* 清掉配置过程中可能已经产生的"假溢出"标志，
     * 否则一开中断就会立刻跳进去一次，ms 从 1 开始而不是 0 */
    TIM_ClearFlag(TIM1, TIM_FLAG_Update);

    /* 允许"更新（溢出）"事件产生中断。只置使能位还不够，还得配 NVIC */
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    /* NVIC：让 CPU 认可这个中断请求。
     * 抢占优先级 2，而串口是 1（数字越小越急）——这样串口收字节时能打断时基中断，
     * 不会因为时基中断恰好在跑而把串口数据挤丢。子优先级都是 0 */
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 最后才启动计数：前面所有配置都就位了再开始跑 */
    TIM_Cmd(TIM1, ENABLE);
}

/**
  * 函    数：Time_Millis
  * 功    能：读当前毫秒数
  * 参    数：无
  * 返 回 值：上电以来经过的毫秒数
  * 注意事项：32 位读在 Cortex-M3 上是一条指令，不会被中断打断成"半新半旧"，所以不用关中断
  *           做超时判断时请写成 (Time_Millis() - Start) > 200，不要写成 Time_Millis() > 200
  */
uint32_t Time_Millis(void)
{
    return s_ms;
}

/**
  * 函    数：Time_Flag10ms
  * 功    能：询问并清除"10ms 到了"的旗子
  * 参    数：无
  * 返 回 值：1 = 这 10ms 还没被处理过；0 = 没到时间或已经被取走
  * 注意事项：问一次就清，这样同一个 10ms 周期绝不会触发两次控制任务
  */
uint8_t Time_Flag10ms(void)
{
    uint8_t Flag;
    uint32_t mask = __get_PRIMASK();

    __disable_irq();
    Flag    = s_flag10;      /* 先存下来，再清，最后返回存的值 */
    s_flag10 = 0;
    __set_PRIMASK(mask);
    return Flag;
}

/**
  * 函    数：Time_Flag100ms
  * 功    能：询问并清除"100ms 到了"的旗子
  * 参    数：无
  * 返 回 值：1 = 该发一帧状态给 RDK 了
  * 注意事项：同样问一次就清
  */
uint8_t Time_Flag100ms(void)
{
    uint8_t Flag;
    uint32_t mask = __get_PRIMASK();

    __disable_irq();
    Flag     = s_flag100;
    s_flag100 = 0;
    __set_PRIMASK(mask);
    return Flag;
}

/**
  * 函    数：TIM1_UP_IRQHandler
  * 功    能：TIM1 更新中断服务函数（每 1ms 进一次）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：TIM1 的更新中断在 F1 上的入口名就是 TIM1_UP_IRQHandler（不是 TIM1_IRQHandler），
  *           名字写错编译器不报错，只会"中断永远进不去"，很难查
  *           中断里只做"插旗"这一件小事：中断停留期间串口数据仍在进来，停留越久越容易丢字节
  */
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)   /* 确认确实是"溢出"触发的 */
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);      /* 必须清标志，否则一退出中断就立刻再进一次，主循环被彻底饿死 */

        s_ms++;                                          /* 报时：给所有超时判断提供时间基准 */

        /* 到整 10ms / 100ms 就在旗子上做个标记，具体活儿交给主循环干 */
        if ((s_ms % 10u) == 0u)  { s_flag10  = 1; }
        if ((s_ms % 100u) == 0u) { s_flag100 = 1; }
    }
}
