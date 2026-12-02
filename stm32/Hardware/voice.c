#include "voice.h"
#include "robot_config.h"
#include "bsp_time.h"

/**
  * 文件：voice.c
  * 功能：SU-03T 离线语音模块驱动（USART3：PB10=TX、PB11=RX，9600 8N1）
  * 说明：只做三件事——初始化串口、中断里逐字节解析成事件、主循环取事件。
  *       底盘的加减速、PID、状态机全在 chassis.c，这里不碰电机。
  *
  * 帧格式（SU-03T 串口输出，4 字节）：
  *     AA  55  CMD  CHK         CHK = 0xAA ^ 0x55 ^ CMD
  *   为什么留两个帧头：单字节 0xAA 在噪声里很容易撞上，两个固定字节能挡掉绝大部分误判。
  *   为什么有校验：语音模块和单片机之间是排线，插拔时可能只过去半个字节，
  *                 没有 CHK 的话半帧会被当成一条合法指令，车会莫名其妙动一下。
  */

#define VOICE_HEAD1   0xAAu
#define VOICE_HEAD2   0x55u

/* 解析状态机：0 等帧头1，1 等帧头2，2 等命令字，3 等校验 */
static volatile uint8_t s_step = 0u;
static volatile uint8_t s_cmd  = 0u;

/* 事件槽：只存"最近一个还没被取走的事件"。
 * 为什么不做队列：语音是人在说话，1 秒最多两三条，主循环 10ms 就能取走，
 * 真堆起来说明底盘已经卡死了，那时候丢几条语音比乱动更安全。 */
static volatile uint8_t s_evt = VOICE_EVT_NONE;

/* 收到过多少条合法语音帧（调试用，Keil Watch 里看） */
volatile uint16_t g_voice_frames = 0u;
/* 校验失败 / 帧格式错误的次数（调试用：一直涨说明波特率或线有问题） */
volatile uint16_t g_voice_errors = 0u;
/* 串口上收到过多少个"原始字节"（不管帧对不对）。调试用：
 *   说话时它不涨 = 模块根本没发 / 线没接对 / 波特率完全不匹配
 *   它涨而 g_voice_frames 不涨 = 收到字节但帧解析不对（多半波特率或帧格式） */
volatile uint16_t g_voice_bytes = 0u;

/**
  * 函    数：Voice_Check
  * 功    能：算一帧的校验字节
  * 参    数：Cmd 命令字
  * 返 回 值：校验字节
  */
static uint8_t Voice_Check(uint8_t Cmd)
{
    return (uint8_t)(VOICE_HEAD1 ^ VOICE_HEAD2 ^ Cmd);
}

/**
  * 函    数：voice_gpio_init
  * 功    能：USART3 的两个引脚：PB10=TX（复用推挽）、PB11=RX（上拉输入）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：RX 用上拉输入（IPU）——语音模块没上电时引脚是浮空的，
  *           浮空脚会被噪声拉出一堆假起始位，上拉能压住
  */
static void voice_gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;          /* USART3_TX */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;      /* 复用推挽：波形从定时器/串口出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_11;           /* USART3_RX */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;         /* 上拉输入 */
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
  * 函    数：Voice_Init
  * 功    能：初始化 USART3（9600 8N1）+ 开接收中断
  * 参    数：无
  * 返 回 值：无
  * 注意事项：1) 不能在 MOTOR_TEST 模式下调用（测试模式不初始化串口）
  *           2) 中断优先级和视觉串口一样是 1：两个串口不会互相打断，
  *              因为它们各自只在"收到一个字节"时进来，一次几十微秒
  */
void Voice_Init(void)
{
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    s_step = 0u;
    s_cmd  = 0u;
    s_evt  = VOICE_EVT_NONE;
    g_voice_frames = 0u;
    g_voice_errors = 0u;
    g_voice_bytes = 0u;

    voice_gpio_init();

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* 9600 8N1：SU-03T 出厂默认就是这个，改它必须和语音模块配置一致，
     * 不然收到的全是乱码（表现为 g_voice_errors 一直涨） */
    USART_InitStructure.USART_BaudRate            = VOICE_UART_BAUD;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &USART_InitStructure);

    /* 只开"收到一个字节"的中断，其他都不用 */
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;   /* 和视觉串口同级 */
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART3, ENABLE);
}

/**
  * 函    数：voice_on_byte
  * 功    能：喂一个字节给解析状态机（中断里调用）
  * 参    数：b 收到的字节
  * 返 回 值：无
  * 注意事项：帧尾不匹配时，如果这个字节本身就是 0xAA，就地重新当成帧头，
  *           否则要等下一帧才能重新同步（会多丢一帧）
  */
static void voice_on_byte(uint8_t b)
{
    switch (s_step)
    {
    case 0u:
        if (b == VOICE_HEAD1) { s_step = 1u; }
        break;

    case 1u:
        s_step = (b == VOICE_HEAD2) ? 2u : 0u;
        break;

    case 2u:
        s_cmd  = b;
        s_step = 3u;
        break;

    case 3u:
        if (b == Voice_Check(s_cmd))
        {
            /* 只认 01~05，其他命令字当没收到（模块里加了新词条也不会误动作） */
            if (s_cmd >= VOICE_EVT_START && s_cmd <= VOICE_EVT_SLOW)
            {
                s_evt = s_cmd;
                g_voice_frames++;
            }
        }
        else
        {
            g_voice_errors++;
        }
        s_step = 0u;
        break;

    default:
        s_step = 0u;
        break;
    }
}

/**
  * 函    数：Voice_Poll
  * 功    能：取走一个语音事件（取走即清）
  * 参    数：无
  * 返 回 值：VOICE_EVT_xxx，没有则 VOICE_EVT_NONE
  */
uint8_t Voice_Poll(void)
{
    uint8_t Event;

    __disable_irq();
    Event = s_evt;
    s_evt = VOICE_EVT_NONE;
    __enable_irq();

    return Event;
}

/**
  * 函    数：Voice_Send
  * 功    能：向语音模块发一帧（让它播报指定语音）
  * 参    数：Cmd 命令字（和模块里配置的播报编号一致）
  * 返 回 值：无
  * 注意事项：轮询发送，等 TXE 最多 20ms 就放弃——语音播报失败无所谓，
  *           绝不能让一次播报把 10ms 控制节拍拖死
  */
void Voice_Send(uint8_t Cmd)
{
    uint8_t Frame[4];
    uint8_t i;
    uint32_t Start_Ms;

    Frame[0] = VOICE_HEAD1;
    Frame[1] = VOICE_HEAD2;
    Frame[2] = Cmd;
    Frame[3] = Voice_Check(Cmd);

    Start_Ms = Time_Millis();

    for (i = 0u; i < 4u; i++)
    {
        while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
        {
            if ((Time_Millis() - Start_Ms) > 20u) { return; }
        }
        USART_SendData(USART3, Frame[i]);
    }
}

/**
  * 函    数：USART3_IRQHandler
  * 功    能：语音串口中断：收一个字节 -> 喂给解析状态机
  * 参    数：无
  * 返 回 值：无
  * 注意事项：1) 中断里绝不做浮点和长逻辑，只解析 4 个字节
  *           2) 必须处理溢出（ORE）：不清 ORE 会一直进中断，主循环被拖死
  */
void USART3_IRQHandler(void)
{
    /* 溢出错误：读 SR 再读 DR 就能清掉，不清会卡死在中断里 */
    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART3);
        return;
    }

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        g_voice_bytes++;            /* 原始字节计数，先加再解析 */
        voice_on_byte((uint8_t)USART_ReceiveData(USART3));
    }
}
