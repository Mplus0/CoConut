#include "link.h"
#include "robot_config.h"
#include "bsp_time.h"

/**
  * 文件：link.c
  * 功能：与 RDK X3 的串口链路（收帧解析 + 上行状态帧）
  * 说明：全部 115200 8N1，均定长、高字节在前——
  *         下行 传感器帧：AA | 偏差高 | 偏差低 | 航向高 | 航向低 | 55       (6 字节)
  *                        偏差 int16，正 = 黑块在画面左侧
  *                        航向 int16 = 角度×100（如 2650 = 26.50°）
  *                        丢线时整帧发哨兵：AA 7F FF 7F FF 55
  *         下行 指令帧  ：AB | 命令 | ~命令 | 55                  (01 起步 / 02 停车)
  *         上行 状态帧  ：BB | 状态 | vl高 | vl低 | vr高 | vr低 | 55  (100ms 一次)
  *
  *       注意：v1 的 4 字节传感器帧（AA 高 低 55）已被 B 的 6 字节版本取代。
  *       这里只认 6 字节，不做兼容——两种长度混在一起时状态机无法可靠区分，
  *       伪装兼容的结果是"偶尔能把 4 字节帧的前两个字节当偏差"，比直接不支持更危险。
  *
  *       设计原则：中断只负责"收字节进缓冲"，解析和业务逻辑全在主循环，互不阻塞。
  */

/* ============================== 接收环形缓冲 ============================== */
/* 中断里只写 head，主循环只写 tail，单生产者/单消费者，不需要关中断 */
#define LINK_RX_RING    64u

static volatile uint8_t  s_ring[LINK_RX_RING];   /* 64 字节的环：中断往里塞，主循环往外掏 */
static volatile uint16_t s_head = 0u;            /* 写指针，只有串口中断改 */
static volatile uint16_t s_tail = 0u;            /* 读指针，只有主循环改 */

static volatile uint16_t s_overflow = 0u;        /* 缓冲满被丢掉的字节数，调试用 */
static volatile uint16_t s_bad      = 0u;        /* 坏帧/坏字节计数，调试用 */

/* 帧率统计：B 声称 20Hz，实测靠这个 */
volatile uint8_t g_link_fps   = 0u;              /* 最近一秒的实际帧率（Keil Watch 里看） */
static uint16_t  s_frame_cnt  = 0u;              /* 本统计窗口内收到的帧数 */
static uint32_t  s_fps_ms     = 0u;              /* 本统计窗口的起点时刻 */

/**
  * 函    数：Link_RingPush
  * 功    能：塞一个字节进环形缓冲（串口中断里调用）
  * 参    数：Byte 收到的字节
  * 返 回 值：无
  * 注意事项：满了就丢，绝不在中断里等待。慢慢丢一个字节最多导致一帧解析失败，
  *           阻塞等待则会把整个系统卡死
  */
static void Link_RingPush(uint8_t Byte)
{
    uint16_t Next;

    Next = (uint16_t)((s_head + 1u) % LINK_RX_RING);   /* 下一个写位置（% 让指针绕回 0） */

    if (Next == s_tail)
    {
        s_overflow++;      /* 写指针追上读指针 = 满了 */
        return;
    }

    s_ring[s_head] = Byte;
    s_head = Next;
}

/**
  * 函    数：Link_RingPop
  * 功    能：从环形缓冲取一个字节（主循环里调用）
  * 参    数：Byte 输出指针
  * 返 回 值：1 = 取到了；0 = 缓冲空了
  */
static uint8_t Link_RingPop(uint8_t *Byte)
{
    if (s_tail == s_head)          /* 读指针追上写指针 = 空 */
    {
        return 0u;
    }

    *Byte  = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1u) % LINK_RX_RING);
    return 1u;
}

/* ============================== 帧解析状态机 ============================== */
/* 串口来的是一串连续字节，可能是半截帧、两帧粘一起、上电乱码，
 * 所以不能"读固定个字节就当一帧"，必须逐字节走状态机
 *
 *   P_WAIT_HEAD --0xAA--> P_OFF_H --> P_OFF_L --> P_HDG_H --> P_HDG_L --> P_TAIL --0x55--> 完成
 *   P_WAIT_HEAD --0xAB--> P_CMD   --> P_CMD_CHK --> P_CMD_TAIL --0x55--> 完成
 * 任何不认识的字节 -> 回到 P_WAIT_HEAD 重新找帧头 */
typedef enum
{
    P_WAIT_HEAD = 0,   /* 等帧头 AA / AB */
    P_OFF_H,           /* 等偏差高字节 */
    P_OFF_L,           /* 等偏差低字节 */
    P_HDG_H,           /* 等航向高字节（v2 新增） */
    P_HDG_L,           /* 等航向低字节（v2 新增） */
    P_TAIL,            /* 等传感器帧尾 55 */
    P_CMD,             /* 等命令字节 */
    P_CMD_CHK,         /* 等命令反码（校验用） */
    P_CMD_TAIL         /* 等命令帧尾 55 */
} ParseState;

static ParseState s_ps = P_WAIT_HEAD;   /* 当前状态 */
static uint8_t    s_b1 = 0u;            /* 暂存：偏差高字节 */
static uint8_t    s_b2 = 0u;            /* 暂存：偏差低字节 */
static uint8_t    s_b3 = 0u;            /* 暂存：航向高字节 */
static uint8_t    s_b4 = 0u;            /* 暂存：航向低字节 */

/* 解析结果（只在主循环里读写，无竞争）。
 * 加 volatile 是防编译器把主循环里的重复读优化成一次 */
static volatile int16_t s_error      = 0;                    /* 最近一次有效偏差 */
static volatile int16_t s_heading    = LINK_HEADING_INVALID; /* 最近一次有效航向（角度×100） */
static volatile uint8_t s_err_new    = 0u;                   /* 有新偏差待取（"取走即清"标志） */
static volatile uint8_t s_lost       = 0u;                   /* 最近一帧是丢线哨兵 */
static volatile uint8_t s_lost_new   = 0u;                   /* 有一次"开始丢线"事件待取 */
static volatile uint8_t s_cmd        = LINK_CMD_NONE;        /* 最近一条命令 */
static volatile uint8_t s_ever_alive = 0u;                   /* 是否曾经收到过合法帧 */
static uint32_t         s_last_ms    = 0u;                   /* 最近一次收到合法帧的时刻，超时判断用 */
static uint16_t         s_hdg_bad    = 0u;                   /* 航向字段不合理被丢弃的次数，调试用 */

/**
  * 函    数：Link_OnSensorFrame
  * 功    能：一帧传感器数据校验通过后的处理（已在主循环上下文）
  * 参    数：Error 偏差 int16（正 = 黑块在画面左侧）；Heading 航向 int16 = 角度×100
  * 返 回 值：无
  * 注意事项：注意顺序——先刷新看门狗，再判断数值合不合理。
  *           意思是一帧坏值不该让车急刹（50ms 后就来新的了），
  *           但"一整个帧都不来"才该刹——这才是拔线/板子死机的真实特征
  */
static void Link_OnSensorFrame(int16_t Error, int16_t Heading)
{
    s_ever_alive = 1u;
    s_last_ms    = Time_Millis();   /* 先刷新看门狗：只要帧格式正确就算"通信活着" */
    s_frame_cnt++;                  /* 帧率统计 */

    if (Error == LINK_ERR_LOST)
    {
        /* 哨兵：B 说"我看不到线了"。
         * 如果没有这个哨兵，B 丢线时会一直发最后一次的偏差（比如 0），
         * 我这边看到的是"偏差 0，一切正常"，车会全速直冲 */
        s_lost     = 1u;
        s_lost_new = 1u;
        s_heading  = LINK_HEADING_INVALID;   /* 丢线时航向没有意义，别让降速逻辑拿旧值 */
        return;
    }

    s_lost = 0u;                    /* 收到正常偏差 = 又看到线了 */

    /* 数值离谱（超出 ±500，B 的量程只有 ±320）：认为是干扰，丢掉。
     * 这里要判两个方向，只判 "> 500" 的话一个大负数能直接穿过 */
    if (Error >  LINK_ERROR_LIMIT) { s_bad++; return; }
    if (Error < -LINK_ERROR_LIMIT) { s_bad++; return; }

    /* 航向角单独校验，而且**故意不假设它的正负和量程**：
     * B 用的 OpenCV 版本不同，cv2.minAreaRect 返回的角度可能是 [-90,0) 也可能是 [0,90)，
     * 他再按 w<h 加了 90，最后 ×100 发过来。
     * 所以只要求 |Heading| <= LINK_HEADING_LIMIT，超了就标 INVALID 让底盘忽略航向项，
     * **偏差照用** —— 一个字段坏掉不应该毁掉整帧 */
    if (Heading == LINK_ERR_LOST ||
        Heading >  LINK_HEADING_LIMIT ||
        Heading < -LINK_HEADING_LIMIT)
    {
        s_heading = LINK_HEADING_INVALID;
        s_hdg_bad++;
    }
    else
    {
        s_heading = Heading;
    }

    s_error   = Error;
    s_err_new = 1u;                 /* 通知主循环"有新偏差" */
}

/**
  * 函    数：Link_OnCmdFrame
  * 功    能：一帧命令校验通过后的处理
  * 参    数：Command 命令字节（01 起步 / 02 停车）
  * 返 回 值：无
  */
static void Link_OnCmdFrame(uint8_t Command)
{
    if (Command == LINK_CMD_START || Command == LINK_CMD_STOP)
    {
        s_cmd        = Command;
        s_ever_alive = 1u;          /* 能收到合法命令，说明链路是通的 */
        s_last_ms    = Time_Millis();
    }
    else
    {
        s_bad++;                    /* 未知命令码，丢弃 */
    }
}

/**
  * 函    数：Link_ParseByte
  * 功    能：喂一个字节给状态机（所有帧的拼装都在这里完成）
  * 参    数：Byte 待解析的字节
  * 返 回 值：无
  */
static void Link_ParseByte(uint8_t Byte)
{
    switch (s_ps)
    {
    case P_WAIT_HEAD:
        if (Byte == LINK_HEAD_SENSOR)   { s_ps = P_OFF_H; }   /* 0xAA：后面跟传感器帧 */
        else if (Byte == LINK_HEAD_CMD) { s_ps = P_CMD; }     /* 0xAB：后面跟命令帧 */
        /* 其它字节直接忽略：上电时串口上常有一堆乱码/半个字节 */
        break;

    case P_OFF_H:
        s_b1 = Byte;            /* 偏差高字节 */
        s_ps = P_OFF_L;
        break;

    case P_OFF_L:
        s_b2 = Byte;            /* 偏差低字节 */
        s_ps = P_HDG_H;
        break;

    case P_HDG_H:
        s_b3 = Byte;            /* 航向高字节 */
        s_ps = P_HDG_L;
        break;

    case P_HDG_L:
        s_b4 = Byte;            /* 航向低字节 */
        s_ps = P_TAIL;
        break;

    case P_TAIL:
        if (Byte == LINK_TAIL)
        {
            /* 拼出 int16：高字节左移 8 位，再或上低字节。
             * 先转 uint16_t 是为了防符号扩展（若用 char，0xFF 会变成 0xFFFFFFxx，全错）；
             * 最后转 int16_t，0xFF16(65302) 就变成 -234
             * 例：AA 00 64 0A 6C 55 -> 偏差 +100，航向 26.68°
             *     AA FF 16 FF 8B 55 -> 偏差 -234，航向 -1.17° */
            Link_OnSensorFrame((int16_t)(((uint16_t)s_b1 << 8) | (uint16_t)s_b2),
                               (int16_t)(((uint16_t)s_b3 << 8) | (uint16_t)s_b4));
            s_ps = P_WAIT_HEAD;
        }
        /* 帧尾不对 = 丢过字节，整串数据错位了。这时候"就地重新同步"：
         * 如果这个本应是帧尾的字节恰好又是帧头，就立刻把它当新帧的头，
         * 一帧都不浪费。只回 P_WAIT_HEAD 傻等下一个 0xAA 会白丢最多 4 个字节 */
        else if (Byte == LINK_HEAD_SENSOR) { s_ps = P_OFF_H; }
        else if (Byte == LINK_HEAD_CMD)    { s_ps = P_CMD; }
        else                               { s_ps = P_WAIT_HEAD; s_bad++; }
        break;

    case P_CMD:
        s_b1 = Byte;            /* 命令字节 */
        s_ps = P_CMD_CHK;
        break;

    case P_CMD_CHK:
        s_b2 = Byte;            /* 命令的反码，用来校验 */
        s_ps = P_CMD_TAIL;
        break;

    case P_CMD_TAIL:
        /* 三个条件同时成立才算一条合法命令：帧尾对、反码对（cmd ^ 0xFF == ~cmd） */
        if ((Byte == LINK_TAIL) && ((uint8_t)(s_b1 ^ 0xFFu) == s_b2))
        {
            Link_OnCmdFrame(s_b1);
        }
        else
        {
            s_bad++;
        }

        /* 命令帧结束时同样做一次就地重同步 */
        if (Byte == LINK_HEAD_SENSOR)   { s_ps = P_OFF_H; }
        else if (Byte == LINK_HEAD_CMD) { s_ps = P_CMD; }
        else                            { s_ps = P_WAIT_HEAD; }
        break;

    default:
        s_ps = P_WAIT_HEAD;     /* 状态变量被意外改坏时兜底复位 */
        break;
    }
}

/**
  * 函    数：Link_Init
  * 功    能：初始化 USART1（PA9=TX / PA10=RX，115200 8N1）与接收中断
  * 参    数：无
  * 返 回 值：无
  * 注意事项：先把所有状态清零，避免热重启时残留上一轮的标志
  */
void Link_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    s_ps         = P_WAIT_HEAD;
    s_head       = 0u;
    s_tail       = 0u;
    s_overflow   = 0u;
    s_bad        = 0u;
    s_err_new    = 0u;
    s_lost       = 0u;
    s_lost_new   = 0u;
    s_cmd        = LINK_CMD_NONE;
    s_ever_alive = 0u;
    s_last_ms    = 0u;
    s_heading    = LINK_HEADING_INVALID;   /* 航向无效，等第一帧真实数据 */
    s_hdg_bad    = 0u;
    s_b1 = s_b2 = s_b3 = s_b4 = 0u;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = TX 复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = LINK_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINK_GPIO_PORT, &GPIO_InitStructure);

    /* PA10 = RX 上拉输入（上拉可以在对方没接好时避免悬空读到乱跳的电平） */
    GPIO_InitStructure.GPIO_Pin  = LINK_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(LINK_GPIO_PORT, &GPIO_InitStructure);

    /* 115200 8N1，和 B 那边必须一字不差（波特率对不上收到的全是乱码） */
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate            = LINK_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(LINK_USART, &USART_InitStructure);

    /* 只开"收到一个字节"中断（RXNE）。发送不用中断，靠轮询等 TXE 就够了 */
    USART_ITConfig(LINK_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(LINK_USART, ENABLE);

    /* 串口中断抢占优先级 1：比 1ms 时基（2）更急，避免收字节被打断太久而丢数据 */
    NVIC_InitStructure.NVIC_IRQChannel                   = LINK_USART_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* ============================== 主循环侧接口 ============================== */

/**
  * 函    数：Link_Poll
  * 功    能：把缓冲里的字节全部喂给状态机（每圈主循环都调）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：非阻塞——没数据就立刻返回，不会在这里等
  */
void Link_Poll(void)
{
    uint8_t Byte;

    while (Link_RingPop(&Byte) != 0u)
    {
        Link_ParseByte(Byte);
    }
}

/**
  * 函    数：Link_TakeError
  * 功    能：取一个新偏差
  * 参    数：Error 输出指针
  * 返 回 值：1 = 取到了（并写入 *Error）；0 = 没有新数据
  * 注意事项："取走即清"保证同一个偏差不会被处理两次
  */
uint8_t Link_TakeError(int16_t *Error)
{
    if (s_err_new == 0u)
    {
        return 0u;
    }

    s_err_new = 0u;
    if (Error != 0) { *Error = s_error; }
    return 1u;
}

/**
  * 函    数：Link_GetHeading
  * 功    能：取最近一帧的航向角（角度×100）
  * 参    数：无
  * 返 回 值：LINK_HEADING_INVALID = 这一帧的航向不可用（丢线、越界或还没收到过）
  * 注意事项：调用方必须把这种情况当成"没有航向"，而不是当成 0 度
  */
int16_t Link_GetHeading(void)
{
    return s_heading;
}

/**
  * 函    数：Link_GetHeadingBadCount
  * 功    能：航向字段被判为不合理的次数
  * 参    数：无
  * 返 回 值：次数
  * 注意事项：联调时看它——一直涨说明 B 的 ×100 换算或量程和约定不一致
  */
uint16_t Link_GetHeadingBadCount(void)
{
    return s_hdg_bad;
}

/**
  * 函    数：Link_TakeLost
  * 功    能：取"开始丢线"事件
  * 参    数：无
  * 返 回 值：1 = 有（本次是刚丢线的那一刻）
  */
uint8_t Link_TakeLost(void)
{
    if (s_lost_new == 0u)
    {
        return 0u;
    }

    s_lost_new = 0u;
    return 1u;
}

/**
  * 函    数：Link_TakeCommand
  * 功    能：取一条命令
  * 参    数：无
  * 返 回 值：LINK_CMD_START / LINK_CMD_STOP / LINK_CMD_NONE
  * 注意事项：取走以后自动变回 NONE，所以"停车"不会每个周期都重新执行
  */
uint8_t Link_TakeCommand(void)
{
    uint8_t Command;

    Command = s_cmd;
    s_cmd   = LINK_CMD_NONE;
    return Command;
}

/**
  * 函    数：Link_IsAlive
  * 功    能：判断链路是否活着
  * 参    数：无
  * 返 回 值：1 = 活着；0 = 从来没收到过帧，或超过 LINK_TIMEOUT_MS 没有合法帧
  * 注意事项：这是断连刹停的唯一依据
  *           无符号减法判超时：即使 Time_Millis() 回绕（49 天才一次），差值依然正确。
  *           千万别写成 if (Time_Millis() > s_last_ms + 500)，回绕时会误判
  */
uint8_t Link_IsAlive(void)
{
    if (s_ever_alive == 0u)
    {
        return 0u;
    }

    if ((Time_Millis() - s_last_ms) > LINK_TIMEOUT_MS)
    {
        return 0u;
    }

    return 1u;
}

/**
  * 函    数：Link_GetBadFrameCount
  * 功    能：坏帧/坏字节计数（调试用）
  * 参    数：无
  * 返 回 值：次数
  */
uint16_t Link_GetBadFrameCount(void)
{
    return s_bad;
}

/**
  * 函    数：Link_GetOverflowCount
  * 功    能：接收缓冲溢出丢弃的字节数（调试用）
  * 参    数：无
  * 返 回 值：字节数
  */
uint16_t Link_GetOverflowCount(void)
{
    return s_overflow;
}

/**
  * 函    数：Link_GetFps
  * 功    能：统计并返回实际帧率
  * 参    数：无
  * 返 回 值：最近一秒内收到的帧数（每秒结算一次）
  * 注意事项：用来核实 B 到底发多快；满 1 秒才结算一次，平时返回上次结果
  */
uint8_t Link_GetFps(void)
{
    uint32_t Now_Ms;
    uint32_t Elapsed_Ms;
    uint32_t Frame_Rate;

    Now_Ms     = Time_Millis();
    Elapsed_Ms = Now_Ms - s_fps_ms;

    if (Elapsed_Ms >= 1000u)     /* 满 1 秒就结算一次 */
    {
        Frame_Rate = ((uint32_t)s_frame_cnt * 1000u) / Elapsed_Ms;   /* 换算成"每秒帧数" */

        if (Frame_Rate > 255u) { Frame_Rate = 255u; }                /* 卡在 255 以内，放得进 uint8 */
        g_link_fps  = (uint8_t)Frame_Rate;
        s_frame_cnt = 0u;
        s_fps_ms    = Now_Ms;
    }

    return g_link_fps;
}

/* ============================== 发送 ============================== */

/**
  * 函    数：Link_SendByte
  * 功    能：阻塞发送一个字节
  * 参    数：Byte 要发的字节
  * 返 回 值：无
  * 注意事项：轮询等发送寄存器空再写。115200 下一个字节约 87µs，
  *           一帧 7 字节最多堵 0.6ms，100ms 才发一次，完全无所谓
  */
void Link_SendByte(uint8_t Byte)
{
    while (USART_GetFlagStatus(LINK_USART, USART_FLAG_TXE) == RESET)
    {
    }

    USART_SendData(LINK_USART, Byte);
}

/**
  * 函    数：Link_SendTelemetry
  * 功    能：发一帧上行状态给 RDK：BB | 状态 | vl高 | vl低 | vr高 | vr低 | 55
  * 参    数：State 底盘状态；Left_Speed / Right_Speed 左右轮速度 mm/s
  * 返 回 值：无
  * 注意事项：速度是 int16，先转 uint16 再拆高低字节（负数按补码原样发，B 那边按 int16 解就对）
  *           例：左轮 -234 -> vl = 0xFF16 -> 发 FF 16
  */
void Link_SendTelemetry(uint8_t State, int16_t Left_Speed, int16_t Right_Speed)
{
    uint16_t Left_Value;
    uint16_t Right_Value;

    Left_Value  = (uint16_t)Left_Speed;
    Right_Value = (uint16_t)Right_Speed;

    Link_SendByte(0xBBu);
    Link_SendByte(State);
    Link_SendByte((uint8_t)(Left_Value  >> 8));
    Link_SendByte((uint8_t)(Left_Value  & 0xFFu));
    Link_SendByte((uint8_t)(Right_Value >> 8));
    Link_SendByte((uint8_t)(Right_Value & 0xFFu));
    Link_SendByte(LINK_TAIL);
}

/* ============================== 串口中断 ============================== */

/**
  * 函    数：USART1_IRQHandler
  * 功    能：串口接收中断：处理溢出错误 + 把收到的字节塞进环形缓冲
  * 参    数：无
  * 返 回 值：无
  * 注意事项：绝不在中断里解析帧、算浮点、打印——中断停留越久，主循环越晚跑
  */
void USART1_IRQHandler(void)
{
    /* 溢出错误必须读 DR 才能清，否则会一直进中断把主循环饿死。
     * ORE 出现说明主循环太久没来取数据（或对面发太快），记录并丢弃 */
    if (USART_GetFlagStatus(LINK_USART, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(LINK_USART);
        s_bad++;
    }

    if (USART_GetITStatus(LINK_USART, USART_IT_RXNE) != RESET)
    {
        Link_RingPush((uint8_t)USART_ReceiveData(LINK_USART));   /* 读出字节 -> 入环 */
        /* 读 DR 已经清了 RXNE，不需要再 USART_ClearITPendingBit */
    }
}
