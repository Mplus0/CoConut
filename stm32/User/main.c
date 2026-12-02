#include "stm32f10x.h"
#include "robot_config.h"
#include "bsp_time.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "link.h"
#include "chassis.h"
#include "voice.h"

/**
  * 文件：main.c
  * 功能：程序入口。两种模式二选一（见下面的 MOTOR_TEST 开关）
  * 说明：没有 RTOS，主循环靠三个节拍轮询：每圈收串口 / 每 10ms 跑控制 / 每 100ms 上报
  */

/* =========================================================================
 *  电机自测开关 —— 只改这一个数字
 *
 *     0 = 正常模式（比赛/循迹用，串口 + 编码器 + 闭环全部工作）
 *     1 = 电机自测模式（只接了 STM32 + TB6612 + 电机的时候用）
 *
 *  自测模式下：不初始化串口、不初始化编码器、不跑速度环，
 *  只是按固定节拍给占空比，用肉眼确认"线接对没、轮子转不转、方向对不对"。
 *  跑完一轮会自己循环，按复位键重来。
 * ========================================================================= */
#define MOTOR_TEST  0

/* =========================================================================
 *  语音台架自测开关 —— 只想验证"语音能不能控制轮子"时用这个，别用 MOTOR_TEST
 *
 *     0 = 关（正常）
 *     1 = 语音台架自测：只初始化语音串口、电机和 LED，不接视觉、不跑 PID
 *
 *  每说一句，LED 闪对应次数，然后轮子朝对应方向转一小会儿：
 *      出发  -> 闪 1 下 + 前进 0.8s
 *      停车  -> 闪 2 下 + 立即停
 *      接管  -> 闪 3 下 + 前进 1.5s 后停
 *      变速跑-> 闪 4 下 + 前进 1.2s 后停
 *      龟速  -> 闪 5 下 + 前进 0.6s 后停（占空比只有一半，明显更慢）
 *  这样能一眼看出"这一句到底被识别成了哪条命令"。
 *  跑这个模式时电机是开环的，仍然建议架空或留出 1 米空间。
 * ========================================================================= */
#define VOICE_TEST  0

/* =========================================================================
 *  视觉联动台架测试开关
 *
 *     0 = 关
 *     1 = 只测"视觉能不能让轮子动起来"：接 USART1（PA9/PA10）+ 电机即可，
 *         不接编码器、不跑 PID、不跑速度闭环。
 *
 *  行为（架空测试用，两轮都会真的转）：
 *     收到任一合法偏差帧 -> 两轮前进，并按偏差做差速（err>0 时左轮慢）
 *     收到丢线哨兵       -> 立刻停
 *     超过 500ms 没有合法帧 -> 立刻停（通信看门狗）
 *     收到 02 停车指令   -> 停
 *
 *  LED 语言：慢闪 = 在等视觉（一直没数据）；常亮 = 收到视觉、轮子在转。
 *  串口侧仍会每 100ms 上报 BB 帧，state 1=在转、0=停，速度字段填的是占空比。
 * ========================================================================= */
#define VISION_TEST  0

/* ============================ 板载 LED（调试用状态灯） ============================ */
#if USE_LED

/**
  * 函    数：LED_Init
  * 功    能：初始化板载 LED（PC13）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：PC13 是灌电流接法，低电平点亮
  */
static void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_PORT, &GPIO_InitStructure);

    GPIO_SetBits(LED_PORT, LED_PIN);        /* 灭 */
}

/**
  * 函    数：LED_Show
  * 功    能：用一颗灯显示底盘状态，不连电脑也能判断车在干什么
  * 参    数：State 底盘状态
  * 返 回 值：无
  * 注意事项：亮 = RUN（正在循迹）；灭 = IDLE（待机）或 FAULT（通信断了）
  */
static void LED_Show(uint8_t State)
{
    if (State == CHASSIS_RUN)
    {
        GPIO_ResetBits(LED_PORT, LED_PIN);   /* 亮 = 在跑 */
    }
    else
    {
        GPIO_SetBits(LED_PORT, LED_PIN);     /* 灭 = 待机/故障 */
    }
}

#if MOTOR_TEST
static void LED_On(void)  { GPIO_ResetBits(LED_PORT, LED_PIN); }   /* 低电平点亮 */
static void LED_Off(void) { GPIO_SetBits(LED_PORT, LED_PIN); }
#endif

#else   /* 没接 LED 时的空实现，保证下面代码照样能编译 */

static void LED_Init(void) {}
static void LED_Show(uint8_t State) { (void)State; }
#if MOTOR_TEST
static void LED_On(void)  {}
static void LED_Off(void) {}
#endif

#endif

#if VOICE_TEST

/* ---------- 语音台架自测 ---------- */

#if USE_LED
static void VoiceTest_LedOn(void)  { GPIO_ResetBits(LED_PORT, LED_PIN); }
static void VoiceTest_LedOff(void) { GPIO_SetBits(LED_PORT, LED_PIN); }
#else
static void VoiceTest_LedOn(void)  {}
static void VoiceTest_LedOff(void) {}
#endif

/**
  * 函    数：VoiceTest_Wait
  * 功    能：阻塞等待若干毫秒（靠 1ms 时基）
  * 参    数：Ms 毫秒
  * 返 回 值：无
  */
static void VoiceTest_Wait(uint16_t Ms)
{
    uint32_t Start_Ms;

    Start_Ms = Time_Millis();
    while ((uint32_t)(Time_Millis() - Start_Ms) < (uint32_t)Ms)
    {
    }
}

/**
  * 函    数：VoiceTest_Blink
  * 功    能：闪 N 下，用来"报出"收到的是哪一条语音命令
  * 参    数：Count 闪几下
  * 返 回 值：无
  */
static void VoiceTest_Blink(uint8_t Count)
{
    uint8_t i;

    for (i = 0u; i < Count; i++)
    {
        VoiceTest_LedOn();
        VoiceTest_Wait(250);
        VoiceTest_LedOff();
        VoiceTest_Wait(250);
    }

    VoiceTest_Wait(200);
}

/* 语音驱动的调试计数器（在 voice.c 里定义，Watch 窗口也能看） */
extern volatile uint16_t g_voice_frames;
extern volatile uint16_t g_voice_errors;
extern volatile uint16_t g_voice_bytes;

/**
  * 函    数：VoiceTest_Run
  * 功    能：语音台架自测主循环（永不返回）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：这个模式专门用来回答"语音到底有没有控制到车"。
  *           为了不靠猜，它用灯光把三种情况区分开：
  *             开机慢闪 3 下      = 固件确实是 VOICE_TEST 这一版（没烧错）
  *             每 2 秒短闪一下    = 程序还活着（心跳）
  *             收到字节时亮 100ms = 串口上有数据进来（线接对了）
  *             之后闪 N 下        = 这一句被识别成了第 N 条命令
  */
static void VoiceTest_Run(void)
{
    uint8_t  Event;
    uint8_t  Count;
    uint16_t Bytes_Prev;
    uint32_t Beat_Ms;

    Motor_Init();
    Voice_Init();
#if USE_LED
    LED_Init();
    VoiceTest_LedOff();
#endif
    Motor_Stop();

    /* 开机先慢闪 3 下：让你确认芯片里跑的是这个自测固件，而不是旧的电机测试固件 */
    for (Count = 0u; Count < 3u; Count++)
    {
        VoiceTest_LedOn();
        VoiceTest_Wait(400);
        VoiceTest_LedOff();
        VoiceTest_Wait(400);
    }

    Bytes_Prev = g_voice_bytes;
    Beat_Ms    = Time_Millis();

    while (1)
    {
        /* 只要串口上有字节进来就亮一下。说话时这一下会跟着亮，
         * 不亮就说明模块一个字节都没发过来，问题在接线/波特率，不在代码。 */
        if (g_voice_bytes != Bytes_Prev)
        {
            Bytes_Prev = g_voice_bytes;
            VoiceTest_LedOn();
            VoiceTest_Wait(100);
            VoiceTest_LedOff();
        }

        Event = Voice_Poll();

        switch (Event)
        {
        case VOICE_EVT_START:                    /* 出发：闪 1 + 前进 */
            VoiceTest_Blink(1);
            Motor_SetDuty(800, 800);
            VoiceTest_Wait(800);
            Motor_Stop();
            break;

        case VOICE_EVT_STOP:                     /* 停车：闪 2 + 立即抱死 */
            Motor_Stop();
            VoiceTest_Blink(2);
            break;

        case VOICE_EVT_TAKEOVER:                 /* 接管：闪 3 + 前进 1.5s */
            VoiceTest_Blink(3);
            Motor_SetDuty(1000, 1000);
            VoiceTest_Wait(1500);
            Motor_Stop();
            break;

        case VOICE_EVT_CYCLE:                    /* 变速跑：闪 4 + 前进 1.2s */
            VoiceTest_Blink(4);
            Motor_SetDuty(1500, 1500);
            VoiceTest_Wait(1200);
            Motor_Stop();
            break;

        case VOICE_EVT_SLOW:                     /* 龟速：闪 5 + 半速前进 */
            VoiceTest_Blink(5);
            Motor_SetDuty(400, 400);
            VoiceTest_Wait(1500);
            Motor_Stop();
            break;

        default:
            break;
        }

        /* 心跳：每 2 秒短闪 30ms，证明主循环没死（也顺便证明没卡在中断里） */
        if ((uint32_t)(Time_Millis() - Beat_Ms) >= 2000u)
        {
            Beat_Ms = Time_Millis();
            VoiceTest_LedOn();
            VoiceTest_Wait(30);
            VoiceTest_LedOff();
        }
    }
}
#endif /* VOICE_TEST */

#if VISION_TEST

/* ---------- 视觉联动台架测试 ---------- */

/* 测试用的基础占空比：800≈22%，够看方向，又不至于把车射出去 */
#define VT_DUTY      800
/* 偏差 -> 差速的系数：每 1 像素偏差，左右各差多少占空比（1/4 比较温和） */
#define VT_STEER_DIV 4

/**
  * 函    数：VisionTest_LedCtrl
  * 功    能：按"在转 / 在等"两种状态控制 LED（在转常亮，在等慢闪）
  * 参    数：On 1=常亮 0=慢闪
  * 返 回 值：无
  */
static void VisionTest_LedCtrl(uint8_t On)
{
#if USE_LED
    static uint32_t Blink_Ms = 0u;
    static uint8_t  Blink_On = 0u;

    if (On != 0u)
    {
        GPIO_ResetBits(LED_PORT, LED_PIN);      /* 常亮 */
        return;
    }

    if ((uint32_t)(Time_Millis() - Blink_Ms) >= 500u)
    {
        Blink_Ms = Time_Millis();
        Blink_On = (uint8_t)(Blink_On == 0u ? 1u : 0u);
        if (Blink_On != 0u) { GPIO_ResetBits(LED_PORT, LED_PIN); }
        else                { GPIO_SetBits(LED_PORT, LED_PIN); }
    }
#else
    (void)On;
#endif
}

/**
  * 函    数：VisionTest_Run
  * 功    能：视觉联动台架测试主循环（永不返回）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：这里的电机是开环的，占空比直接给，不经过 PID。
  *           所以"轮子转不转"只反映"视觉有没有发帧"，不掺别的因素。
  */
static void VisionTest_Run(void)
{
    int16_t  Err;
    int16_t  Delta;
    int16_t  Left_Duty;
    int16_t  Right_Duty;
    uint8_t  Running;
    uint8_t  Command;
    uint32_t Tel_Ms;

    Running = 0u;
    Err     = 0;

    Motor_Init();
    Link_Init();
#if USE_LED
    LED_Init();
#endif
    Motor_Stop();
    Tel_Ms = Time_Millis();

    while (1)
    {
        Link_Poll();

        /* 1) 收到合法偏差帧：立即开跑，并记住最新偏差用于差速 */
        if (Link_TakeError(&Err) != 0u)
        {
            Running = 1u;
        }

        /* 2) 丢线哨兵：视觉明确说"看不到线了"，立刻停 */
        if (Link_TakeLost() != 0u)
        {
            Running = 0u;
        }

        /* 3) 命令帧：02 停车，01 放行 */
        Command = Link_TakeCommand();
        if (Command == LINK_CMD_STOP)
        {
            Running = 0u;
        }
        else if (Command == LINK_CMD_START)
        {
            Running = 1u;
        }

        /* 4) 通信看门狗：500ms 没合法帧就停（拔线/视觉崩了必须停） */
        if (Link_IsAlive() == 0u)
        {
            Running = 0u;
        }

        /* 5) 差速：err>0 表示黑块偏左，车要左转 -> 左轮慢、右轮快 */
        Delta = (int16_t)(Err / VT_STEER_DIV);
        Left_Duty  = (int16_t)(VT_DUTY - Delta);
        Right_Duty = (int16_t)(VT_DUTY + Delta);

        /* 限幅，别让某一边变成负的（负占空比在测试里没有意义） */
        if (Left_Duty  < 0) { Left_Duty  = 0; }
        if (Right_Duty < 0) { Right_Duty = 0; }
        if (Left_Duty  > VT_DUTY * 2) { Left_Duty  = (int16_t)(VT_DUTY * 2); }
        if (Right_Duty > VT_DUTY * 2) { Right_Duty = (int16_t)(VT_DUTY * 2); }

        if (Running != 0u)
        {
            Motor_SetDuty(Left_Duty, Right_Duty);
        }
        else
        {
            Motor_Stop();
        }

        VisionTest_LedCtrl(Running);

        /* 6) 每 100ms 上报一次，串口侧能直接看到"在转没有" */
        if ((uint32_t)(Time_Millis() - Tel_Ms) >= 100u)
        {
            Tel_Ms = Time_Millis();
            Link_SendTelemetry(Running, Left_Duty, Right_Duty);
        }
    }
}
#endif /* VISION_TEST */

#if MOTOR_TEST

/* =========================================================================
 *  电机自测程序（只接 STM32 + TB6612 + 电机，不接串口、不接编码器）
 *
 *  ⚠️ 一定要把车架起来（轮子离地）再跑！这套程序是开环的，
 *     车一旦落地就会直接开走，而且它不知道前面有没有墙。
 *
 *  占空比范围 0 ~ 3599（= 100%），其中约 300 以下是死区电机不转：
 *      600  ≈ 17%   慢速，适合看方向
 *      800  ≈ 22%   原地转用
 *     1200  ≈ 33%   明显有力但不快
 *     2500  ≈ 70%   只在确认接线正确后才试
 *
 *  简版（MT_FULL=0，默认）只有两段，LED 亮着 = 正在转、灭 = 正在停：
 *      ① 两轮一起前进 3s  -> 左右极性是否一致
 *      ② 两轮一起后退 3s  -> 倒转是否也正常
 *  哪一段不对，就只查那一段对应的两个方向脚 + 一个 PWM 脚。
 * ========================================================================= */

/* 占空比档位：觉得太猛就改小，觉得没劲就改大（别超过 2500）
 * 3599 = 100%，约 300 以下是死区（电机不转），800 ≈ 22% */
#define MT_DUTY   800

/* 测试详细程度：
 *   0 = 简版（默认）：左轮 3s → 停 1s → 右轮 3s → 停 1s →
 *                      双轮前进 3s → 停 1s → 双轮后退 3s → 停 2s → 循环
 *   1 = 完整版：闪灯编号 + 原地右转/左转 + 死区扫描（找启动最小占空比）
 */
#define MT_FULL   0

/* 两轮同向测试用的三个时间/力度参数 */
#define MT_RUN_DUTY   2000    /* 转的时候的占空比：2000≈55%（800≈22%，300 以下是死区） */
#define MT_RUN_MS     15000   /* 每个方向转多久（15 秒，够看清方向和稳定性） */
#define MT_STOP_MS    2000    /* 中间停多久（2 秒，确认停得住、不滑行） */

/**
  * 函    数：MotorTest_Wait
  * 功    能：阻塞等待若干毫秒（靠 1ms 时基，所以 main 里必须先调 Time_Init）
  * 参    数：Ms 等待毫秒数
  * 返 回 值：无
  */
static void MotorTest_Wait(uint16_t Ms)
{
    uint32_t Start_Ms;

    Start_Ms = Time_Millis();
    while ((uint32_t)(Time_Millis() - Start_Ms) < (uint32_t)Ms)
    {
    }
}

#if MT_FULL
/* 一步：左占空比、右占空比、保持毫秒数、开始前闪几下灯（0 = 不闪） */
typedef struct
{
    int16_t  Left;
    int16_t  Right;
    uint16_t Ms;
    uint8_t  Blinks;
} MotorTest_Step_t;

static const MotorTest_Step_t MotorTest_Steps[] =
{
    /*   左        右     ms   闪  说明 */
    {        0,        0,  3000,  0 },   /* 上电静默：确认没有一上电就窜出去 */
    { MT_DUTY,        0,  2500,  1 },   /* 闪1：只左轮前进 */
    {        0,        0,   800,  0 },   /*      停 */
    {        0, MT_DUTY,  2500,  2 },   /* 闪2：只右轮前进 */
    {        0,        0,   800,  0 },   /*      停 */
    { MT_DUTY, MT_DUTY,   2500,  3 },   /* 闪3：双轮前进 */
    {        0,        0,   800,  0 },   /*      停 */
    {-MT_DUTY,-MT_DUTY,   2500,  4 },   /* 闪4：双轮后退 */
    {        0,        0,  1000,  0 },   /*      停 */
    { MT_DUTY,-MT_DUTY,   1800,  5 },   /* 闪5：原地右转（左前右后） */
    {        0,        0,   800,  0 },   /*      停 */
    {-MT_DUTY, MT_DUTY,   1800,  6 },   /* 闪6：原地左转（左后右前） */
    {        0,        0,  1500,  0 },   /*      停，进死区扫描 */
};

#define MT_STEP_COUNT  (sizeof(MotorTest_Steps) / sizeof(MotorTest_Steps[0]))

/* 死区扫描：占空比 400->1400，每档 500ms；听"嗒"一声就是启动点 */
#define MT_SWEEP_FROM   400
#define MT_SWEEP_TO    1400
#define MT_SWEEP_STEP   200
#define MT_SWEEP_MS     500

/**
  * 函    数：MotorTest_Blink
  * 功    能：闪灯 N 下，用来"报编号"
  * 参    数：Count 闪几下
  * 返 回 值：无
  */
static void MotorTest_Blink(uint8_t Count)
{
    uint8_t i;

    Motor_Stop();

    for (i = 0u; i < Count; i++)
    {
        LED_On();
        MotorTest_Wait(150);
        LED_Off();
        MotorTest_Wait(150);
    }

    MotorTest_Wait(200);
}
#endif /* MT_FULL */

/**
  * 函    数：MotorTest_Run
  * 功    能：电机自测主循环（永不返回）
  * 参    数：无
  * 返 回 值：无
  */
static void MotorTest_Run(void)
{
    Motor_Stop();                 /* 先抱死，清掉上电残留 */
    LED_Off();
    MotorTest_Wait(500);

#if !MT_FULL
    /* ================= 简版：前进 / 后退 各 15 秒，带段落信号灯 =================
     * 这一版专门解决"看错段"的问题，灯的含义必须记牢：
     *     LED 常亮   = 正在前进（两轮都该往前）
     *     LED 快闪   = 正在后退（两轮都该往后），1 秒闪 2 次
     *     LED 全灭   = 停着呢（轮子必须停住，不能滑）
     *
     * 前进段开头先静默 2 秒再上电，方便你把手从车上拿开。
     * 判断（只看这一段就够）：
     *   · 常亮时两个轮子都往前 -> 方向对
     *   · 快闪时两个轮子都往后 -> 双向都对
     *   · 快闪时某一个还往前   -> 那个通道只会一个方向（模块/接线坏） */
    while (1)
    {
        uint16_t i;

        /* ① 前进：常亮 */
        Motor_Stop();
        LED_Off();
        MotorTest_Wait(2000);

        LED_On();
        Motor_SetDuty(MT_RUN_DUTY, MT_RUN_DUTY);
        MotorTest_Wait(MT_RUN_MS);
        Motor_Stop();

        /* 停：灭 */
        LED_Off();
        Motor_Stop();
        MotorTest_Wait(MT_STOP_MS);

        /* ② 后退：快闪（每 250ms 翻一次 = 1 秒 2 个周期） */
        for (i = 0u; i < MT_RUN_MS / 250u; i++)
        {
            LED_On();
            Motor_SetDuty(-MT_RUN_DUTY, -MT_RUN_DUTY);
            MotorTest_Wait(250);
            LED_Off();
            Motor_SetDuty(-MT_RUN_DUTY, -MT_RUN_DUTY);
            MotorTest_Wait(250);
        }
        Motor_Stop();

        /* 停：灭 */
        LED_Off();
        Motor_Stop();
        MotorTest_Wait(MT_STOP_MS);
    }
#else
    {
        uint8_t i;
        int16_t Duty;

        while (1)
        {
            /* 按表走完一圈（每段前面可能先闪灯报编号） */
            for (i = 0u; i < MT_STEP_COUNT; i++)
            {
                if (MotorTest_Steps[i].Blinks != 0u)
                {
                    MotorTest_Blink(MotorTest_Steps[i].Blinks);
                }

                Motor_SetDuty(MotorTest_Steps[i].Left, MotorTest_Steps[i].Right);
                MotorTest_Wait(MotorTest_Steps[i].Ms);
            }

            /* 死区扫描（LED 常亮）：找"给多少占空比轮子才动" */
            LED_On();
            for (Duty = MT_SWEEP_FROM; Duty <= MT_SWEEP_TO; Duty += MT_SWEEP_STEP)
            {
                Motor_SetDuty(Duty, Duty);
                MotorTest_Wait(MT_SWEEP_MS);
            }
            LED_Off();

            Motor_Stop();
            MotorTest_Wait(2000);
        }
    }
#endif /* MT_FULL */
}
#endif /* MOTOR_TEST */

#if VOICE_ENABLE
/* ------------------------- 语音事件 -> 底盘动作 -------------------------
 * 变速跑的时间曲线（0~8s 一个循环，四段各 2s）：
 *   0~2s   1.000 倍（原速，起飞稳）
 *   2~4s   1.333 倍（冲一段，让人看得见"它在加速"）
 *   4~6s   1.000 倍
 *   6~8s   0.667 倍（慢一段）
 * 为什么用线性插值而不是台阶式跳变：台阶式会让"目标速度"瞬间跳 60mm/s，
 * 速度环跟不上，表现是一窜一窜；线性过度 2s，看不出跳变但速度确实变了 */
static float Voice_CycleScale(uint32_t Ms)
{
    uint32_t Seg;
    float    From;
    float    To;
    float    K;

    Seg = (Ms / VOICE_CYCLE_SEG_MS) % 4u;          /* 现在在第几段 */
    K   = (float)(Ms % VOICE_CYCLE_SEG_MS) / (float)VOICE_CYCLE_SEG_MS;

    if (Seg == 0u)      { From = 1.0f; To = (float)VOICE_CYCLE_PEAK   / 1000.0f; }
    else if (Seg == 1u) { From = (float)VOICE_CYCLE_PEAK / 1000.0f;  To = 1.0f; }
    else if (Seg == 2u) { From = 1.0f; To = (float)VOICE_CYCLE_TROUGH / 1000.0f; }
    else                { From = (float)VOICE_CYCLE_TROUGH / 1000.0f; To = 1.0f; }

    return From + (To - From) * K;
}

/**
  * 函    数：Voice_Task
  * 功    能：语音事件翻译层（主循环每圈调一次，非阻塞）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：这里只"翻译"，不碰电机也不碰 PID：
  *           具体动作全交给 chassis 的接口，底盘逻辑与语音来源解耦
  */
void Voice_Task(void)
{
    uint8_t  Event;
    static uint8_t  s_cycle_on = 0u;
    static uint32_t s_cycle_ms = 0u;

    Event = Voice_Poll();

    switch (Event)
    {
    case VOICE_EVT_START:
        s_cycle_on = 0u;
        Chassis_SetSpeedScale(1.0f);
        Chassis_VoiceStart();
        break;

    case VOICE_EVT_STOP:
        s_cycle_on = 0u;
        Chassis_SetSpeedScale(1.0f);
        Chassis_VoiceStop();
        break;

    case VOICE_EVT_TAKEOVER:
        s_cycle_on = 0u;
        Chassis_SetSpeedScale(1.0f);
        Chassis_VoiceTakeover();
        break;

    case VOICE_EVT_CYCLE:
        s_cycle_on = 1u;
        s_cycle_ms = Time_Millis();
        break;

    case VOICE_EVT_SLOW:
        s_cycle_on = 0u;
        Chassis_SetSpeedScale((float)VOICE_SLOW_PERMILLE / 1000.0f);
        break;

    default:
        break;
    }

    /* 变速跑：每圈重算一次倍数（8 秒循环无限跑，直到说"停车"或"接管"） */
    if (s_cycle_on != 0u)
    {
        Chassis_SetSpeedScale(Voice_CycleScale(Time_Millis() - s_cycle_ms));
    }
}
#endif /* VOICE_ENABLE */

/**
  * 函    数：main
  * 功    能：程序入口
  * 参    数：无
  * 返 回 值：永不返回
  * 注意事项：初始化顺序有讲究——
  *           1) 先有时基，后面所有"超时/循环节拍"都靠它
  *           2) 串口中断先开，B 一上电发数据就能收，不会漏帧
  *           3) 编码器和电机就位（Motor_Init 里会 Motor_Stop，保证上电是抱死的）
  *           4) 最后 Chassis_Init 清 PID、置 IDLE
  */
int main(void)
{
    float Left_Speed;
    float Right_Speed;

    /* NVIC 分组：2 位抢占 + 2 位子优先级，和江协工程保持一致。
     * 抢占优先级决定"能不能打断"，子优先级只在同时挂起时决定谁先跑。
     * 我们的分配：串口 = 1（最急，丢字节就麻烦），1ms 时基 = 2 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* ---- 时基：两种模式都要，所有节拍都靠它 ---- */
    Time_Init();        /* 1ms 时基（TIM1） */

#if VISION_TEST
    /* 视觉联动台架测试：只验证"视觉发帧 -> 轮子转" */
    VisionTest_Run();   /* 永不返回 */
#endif

#if VOICE_TEST
    /* 语音台架自测：只测"语音 -> 电机"这条链路，不碰视觉 */
    VoiceTest_Run();    /* 永不返回 */
#endif

#if MOTOR_TEST
    /* =====================================================================
     *  自测模式：只初始化电机，然后进死循环
     *  这里刻意不初始化串口/编码器/底盘：
     *    - 不初始化串口 → 串口中断不会插进来
     *    - 不初始化编码器 → 用不到，也避免引脚冲突
     *    - 不初始化底盘 → Chassis_Task 根本不跑，没有 PID 干扰
     * ===================================================================== */
    Motor_Init();       /* PWM + 方向脚，内部会先 Motor_Stop 抱死 */
#if USE_LED
    LED_Init();
#endif
    MotorTest_Run();    /* 永不返回 */
#endif

    /* ---- 正常模式 ---- */
    Link_Init();        /* USART1 115200，开 RXNE 中断 */
    Encoder_Init();     /* TIM3 / TIM4 编码器模式 */
    Motor_Init();       /* TIM2 20kHz PWM + 方向脚 */
    Chassis_Init();     /* PID 初始化、电机抱死 */
#if VOICE_ENABLE
    Voice_Init();       /* USART3 9600：语音模块（SU-03T） */
#endif

#if USE_LED
    LED_Init();
    LED_Show(CHASSIS_IDLE);
#endif

    /* ========================= 主循环 =========================
     * 没有 RTOS，就靠"三个节拍"轮询：
     *   每圈        收串口（非阻塞，有就掏）
     *   每 10ms     跑一次控制
     *   每 100ms    发一帧状态
     * 空闲时主循环就是空转，速度极快，所以串口缓冲不会堆 */
    while (1)
    {
        /* 1. 永远先收串口：解析是非阻塞的，只把字节喂给状态机。
         *    放在最前面是因为它最"等不得"——晚处理就可能丢字节 */
        Link_Poll();
#if VOICE_ENABLE
        Voice_Task();       /* 语音事件翻译（非阻塞，没事件就返回） */
#endif

        /* 2. 10ms 控制节拍：测速 -> 决策 -> PID -> 输出 PWM
         *    Time_Flag10ms() 是"取走即清"，所以这次进去只会执行一次 */
        if (Time_Flag10ms() != 0u)
        {
            Chassis_Task();
#if USE_LED
            LED_Show(Chassis_GetState());
#endif
        }

        /* 3. 100ms 上报一次状态，方便 B 那边看数；
         *    顺便刷新 g_link_fps（Keil Watch 里看这个就知道他到底多少 Hz） */
        if (Time_Flag100ms() != 0u)
        {
            (void)Link_GetFps();
            Chassis_GetSpeed(&Left_Speed, &Right_Speed);
            Link_SendTelemetry(Chassis_GetState(), (int16_t)Left_Speed, (int16_t)Right_Speed);
        }
    }
}
