#include "chassis.h"
#include "robot_config.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "link.h"
#include "bsp_time.h"
#include <math.h>

/**
  * 文件：chassis.c
  * 功能：底盘控制核心（10ms 任务）——测速、收指令、状态机、循迹、差速、双轮闭环
  * 说明：九步流水线，顺序不能乱：
  *         1 测速   2 收指令   3 状态机   4 丢线/循迹   5 斜坡
  *         6 差速   7 限幅     8 停稳判定 9 双轮闭环
  */

/* 1 个编码器计数 = 多少 mm/s（按 10ms 周期换算成速度）
 *   = (轮周长 / 一圈计数) / 0.01s
 * 代入本车数值：轮周长 = π×45 = 141.4mm，一圈计数 = 52×20 = 1040（MG310P20）
 *   -> 1 个计数 = 0.136mm 位移（轮径 45mm，见 robot_config.h）
 *   -> 10ms 内走 1 个计数 = 0.136mm/0.01s = 13.6mm/s
 * 所以这个宏的值约等于 13.6：编码器增量 10 -> 速度约 136mm/s
 * 注意：换了电机/轮子只需要改 robot_config.h 的 CPR、减速比、轮径，这个宏会跟着变 */
#define SPEED_MM_S_PER_COUNT  (3.1415926f * WHEEL_DIAMETER_MM \
                               / (ENCODER_CPR * GEAR_RATIO) * (1000.0f / CTRL_PERIOD_MS))

/* ============================ 模块内部状态 ============================ */
static uint8_t  s_state      = CHASSIS_IDLE;  /* 当前状态：IDLE 待机 / RUN 循迹 / FAULT 断连 */
static float    s_base       = 0.0f;    /* 当前基础速度（已经过加减速斜坡），mm/s */
static float    s_speed_l    = 0.0f;    /* 左轮实测速度（低通滤波后），mm/s */
static float    s_speed_r    = 0.0f;    /* 右轮实测速度（低通滤波后），mm/s */
static float    s_turn       = 0.0f;    /* 当前差速量，mm/s；正 = 向右转 */
static int16_t  s_error      = 0;       /* B 最近发来的循迹偏差（像素），正 = 黑块在画面左侧 */
static int16_t  s_heading    = LINK_HEADING_INVALID;  /* B 最近发来的航向（角度×100） */
static int16_t  s_err_prev   = 0;       /* 上一周期的偏差，用来算微分 */
static uint8_t  s_err_valid  = 0u;      /* 0 = 还没有"上一周期"，第一帧的微分按 0 处理 */
static float    s_err_d      = 0.0f;    /* 偏差的微分（px/s，已低通）= 抗画龙的 D 项 */

/* 1 = 收到过 B 的停车指令（02），已经被"锁"在停车状态。
 * 必须再来一条 01（起步）才会清掉。为什么需要这个锁：见状态机那一段的注释 */
static uint8_t  s_stop_latch = 0u;

/* ---------------- 语音相关的两个状态（说话的人随时可能插一句） ----------------
 * s_voice_scale：巡航速度的倍数。龟速 0.5、变速跑在 0.667~1.333 之间摆。
 *                乘在"巡航速度"上而不是乘在最终占空比上，这样弯道降速、
 *                死区补偿、PID 全都还照常工作，不需要另写一套。
 * s_takeover_*："接管"是一个 2.6 秒的线性减速过程，要用时间戳算进度 */
static float    s_voice_scale     = 1.0f;

#if VOICE_ENABLE
/* 接管状态只在语音使能时才有意义，语音关掉时连声明一起编掉，
   否则会触发 #177-D: variable ... was declared but never referenced */
static uint8_t  s_takeover_active = 0u;
static uint32_t s_takeover_ms     = 0u;
#endif

static uint8_t  s_lost       = 0u;      /* 1 = 视觉正在丢线（B 发了哨兵） */
static uint32_t s_lost_ms    = 0u;      /* 开始丢线的时刻，用来算"找了多久" */
static int8_t   s_search_dir = 1;       /* 找线方向：+1 向右拧，-1 向左拧 */

static PID_t s_pid_l;                   /* 左右轮各一个 PID，参数相同但积分状态独立 */
static PID_t s_pid_r;

/**
  * 函    数：Chassis_DutyFF
  * 功    能：前馈——目标速度 -> 大概需要的占空比
  * 参    数：Speed_Target 目标速度 mm/s
  * 返 回 值：占空比（0~3599 量纲，可能为负）
  * 注意事项：线性近似：MOTOR_FF_SPEED_MM_S(830mm/s) 大约对应满占空比 3599。
  *           于是 200mm/s 直接给 200×3600/830 ≈ 867，剩下的小误差交给 PID 修。
  *           纯靠 PID 从 0 往上冲会又慢又超调，加了前馈以后好调一个数量级
  */
static float Chassis_DutyFF(float Speed_Target)
{
    float Duty;

    Duty = Speed_Target * (MOTOR_PWM_MAX / MOTOR_FF_SPEED_MM_S);

    if (Duty >  (float)MOTOR_PWM_MAX) { Duty =  (float)MOTOR_PWM_MAX; }
    if (Duty < -(float)MOTOR_PWM_MAX) { Duty = -(float)MOTOR_PWM_MAX; }

    return Duty;
}

/**
  * 函    数：Chassis_ShapeOutput
  * 功    能：死区补偿 + 限幅
  * 参    数：Duty 原始输出；Speed_Target 目标速度（用来判断"想不想转"）
  * 返 回 值：处理后的占空比
  * 注意事项：电机在低占空比下不转（克服不了静摩擦），要顶过死区。
  *           不加这个：PID 算出 250，轮子纹丝不动，误差一直都在，积分继续累，
  *           最后突然冲过死区，车"咯噔"一顿。补偿办法：只要目标不为 0，最低也给 300
  */
static float Chassis_ShapeOutput(float Duty, float Speed_Target)
{
    if (Speed_Target > 1.0f && Duty >= 0.0f && Duty < (float)MOTOR_MIN_DUTY)
    {
        Duty = (float)MOTOR_MIN_DUTY;
    }
    else if (Speed_Target < -1.0f && Duty <= 0.0f && Duty > -(float)MOTOR_MIN_DUTY)
    {
        Duty = -(float)MOTOR_MIN_DUTY;
    }

    if (Duty >  (float)MOTOR_PWM_MAX) { Duty =  (float)MOTOR_PWM_MAX; }
    if (Duty < -(float)MOTOR_PWM_MAX) { Duty = -(float)MOTOR_PWM_MAX; }

    return Duty;
}

/**
  * 函    数：Chassis_SpeedSchedule
  * 功    能：弯道降速——偏差越大 / 车头越歪 -> 目标速度越低
  * 参    数：Speed_Cruise 巡航速度；Error_Abs 偏差绝对值（px）；Heading_Degree 航向绝对值（度）
  * 返 回 值：本周期应该走的巡航速度 mm/s
  * 注意事项：B 现在只发偏差不发速度，靠这个在锐角弯前先把速度压下来。
  *           线性插值：偏差 0 时用巡航速度，偏差到 VISION_ERR_MAX_PX(320) 时降到
  *           CORNER_MIN_SPEED_MM_S(110)
  *           v2 起多了航向输入：只看"弯有多急"，不看往哪边转——因为 B 发来的角度符号
  *           不可信（见 robot_config.h 5.6）。两个指标谁更急就用谁：
  *           车头已经歪 40° 但黑块还在画面正中间时，光看偏差会以为在直道
  */
static float Chassis_SpeedSchedule(float Speed_Cruise, float Error_Abs, float Heading_Degree)
{
#if SPEED_SCHEDULE_ENABLE
    float Ratio;          /* 0 = 直道，1 = 最急的弯 */

    Ratio = Error_Abs / VISION_ERR_MAX_PX;

    if (Ratio > 1.0f) { Ratio = 1.0f; }              /* 偏差超过量程也按最急处理 */
    if (Ratio < 0.0f) { Ratio = 0.0f; }

#if HEADING_SLOW_ENABLE
    if (Heading_Degree > 0.0f)                       /* 航向无效时调用方传 0 进来 */
    {
        float Ratio_Heading;                         /* 只在这个宏打开时才需要 */

        Ratio_Heading = Heading_Degree / HEADING_MAX_DEG;
        if (Ratio_Heading > 1.0f) { Ratio_Heading = 1.0f; }
        if (Ratio_Heading > Ratio) { Ratio = Ratio_Heading; }   /* 取两者中更急的那个 */
    }
#else
    (void)Heading_Degree;                            /* 关掉航向降速时，参数用不到 */
#endif

    return Speed_Cruise - (Speed_Cruise - CORNER_MIN_SPEED_MM_S) * Ratio;   /* 在巡航速度和最低速度之间插值 */
#else
    (void)Error_Abs;                                 /* 关掉降速时，参数用不到，这句防止编译告警 */
    (void)Heading_Degree;
    return Speed_Cruise;
#endif
}

/**
  * 函    数：Chassis_Init
  * 功    能：初始化底盘：两个 PID、所有内部状态清零、电机抱死
  * 参    数：无
  * 返 回 值：无
  * 注意事项：上电是 IDLE 待机，不会自己跑；复位一次就会清掉停车锁
  */
void Chassis_Init(void)
{
    PID_Init(&s_pid_l, PID_KP, PID_KI, PID_KD, PID_I_MAX, PID_OUT_MAX);
    PID_Init(&s_pid_r, PID_KP, PID_KI, PID_KD, PID_I_MAX, PID_OUT_MAX);

    s_state      = CHASSIS_IDLE;
    s_base       = 0.0f;
    s_speed_l    = 0.0f;
    s_speed_r    = 0.0f;
    s_turn       = 0.0f;
    s_error      = 0;
    s_lost       = 0u;
    s_lost_ms    = 0u;
    s_search_dir = 1;
    s_stop_latch = 0u;             /* 上电锁清零：复位一次就能重新跑 */
    s_err_d      = 0.0f;
    s_err_valid  = 0u;
    s_heading    = LINK_HEADING_INVALID;

    Motor_Stop();                  /* 上电先抱死 */
}

/**
  * 函    数：Chassis_Task
  * 功    能：底盘 10ms 控制任务（九步流水线）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：由 main.c 每 10ms 调用一次；内部有多处提前 return（断连/找线超时/停稳），
  *           那些分支都会把电机置为抱死并清 PID
  */
void Chassis_Task(void)
{
    int16_t  Vision_Error;      /* 本周期收到的循迹偏差 */
    uint8_t  Command;           /* 本周期收到的指令 */
    uint8_t  Link_Alive;        /* 500ms 内有没有收到过合法帧 */
    float    Base_Speed_Goal;   /* 本周期"想要"的基础速度（还没过斜坡） */
    float    Steer_Turn_Goal;   /* 本周期"想要"的差速 */
    float    Left_Speed_Raw;
    float    Right_Speed_Raw;
    float    Left_Speed_Target; /* 左轮目标速度 */
    float    Right_Speed_Target;/* 右轮目标速度 */
    float    Left_Duty;         /* 左轮输出占空比 */
    float    Right_Duty;        /* 右轮输出占空比 */
    float    Heading_Degree = 0.0f;   /* 本周期航向角的绝对值（度）；0 = 没有可用航向 */
    float    Error_Rate;        /* 偏差的变化率 px/s */
#if HEADING_SLOW_ENABLE
    float    Heading_Abs;       /* B 发来的航向换算成度 */
#endif

    /* ---------------------- 1. 测速（10ms 增量 -> mm/s，再一阶低通） ---------------------- */
    /* 编码器只会告诉你"过去 10ms 转了多少个计数"，乘以系数才变成 mm/s */
    Left_Speed_Raw  = (float)Encoder_GetDelta(ENC_LEFT)  * SPEED_MM_S_PER_COUNT;
    Right_Speed_Raw = (float)Encoder_GetDelta(ENC_RIGHT) * SPEED_MM_S_PER_COUNT;

#if MOTOR_SIDE_SWAP
    /* 左右电机整机对调过：ENC_LEFT 读到的是物理右轮。
     * 在这里换回来，后面的低通/PID/差速就都还在"逻辑左右"的坐标系里 */
    {
        float Side_Tmp;

        Side_Tmp        = Left_Speed_Raw;
        Left_Speed_Raw  = Right_Speed_Raw;
        Right_Speed_Raw = Side_Tmp;
    }
#endif

    /* 一阶低通：等价于 新值 = (1-α)×旧值 + α×本次测量。
     * 为什么要滤：10ms 内只有几十个计数，±1 个计数就是 ±13.6mm/s 的量化抖动，
     * PID 会把这当成真实误差去追，电机"嗡嗡"抖。α 越大越跟手、越抖；越小越平滑、越迟钝。
     * 0.45 是折中值 */
    s_speed_l += SPEED_LPF_ALPHA * (Left_Speed_Raw  - s_speed_l);
    s_speed_r += SPEED_LPF_ALPHA * (Right_Speed_Raw - s_speed_r);

    /* ------------------------- 2. 收指令（从 link 模块"取走"，取完即清） ------------------------- */
    if (Link_TakeLost() != 0u)          /* B 说"我看不到线了" */
    {
        if (s_lost == 0u)               /* 只在"刚开始丢"的那一帧做初始化 */
        {
            s_lost    = 1u;
            s_lost_ms = Time_Millis();  /* 记下丢线时刻，后面用来判断找多久了 */

            /* 朝最后偏的方向转过去找线（线大概率还在那一侧）；偏差为 0 时默认向右拧 */
            s_search_dir = (s_turn > 0.0f) ? (int8_t)1 : (int8_t)(-1);

            /* 丢线期间偏差保持"冻结的最后值"，它的微分毫无意义，必须清掉，
             * 否则重新找到线的那一帧 D 项会按"冻结了 1.2 秒"算出一个巨大尖峰 */
            s_err_d     = 0.0f;
            s_err_valid = 0u;
        }
    }

    if (Link_TakeError(&Vision_Error) != 0u)     /* B 给了正常偏差（不是哨兵） */
    {
        /* 偏差的微分（px/s），也就是 PD 里的 D。用来抑制画龙：
         * 偏差本身还没变大时，它的变化率已经很大了，提前反向打一点差速。
         * 首帧没有"上一次"，微分直接记 0（不然一上电就是 (err-0)/0.01 的虚假冲击）。
         * 限幅 ±2000px/s：重新捕获时偏差可能从 -300 跳到 +300，那种跳变不该被当成转向指令 */
        if (s_err_valid == 0u)
        {
            s_err_d = 0.0f;
        }
        else
        {
            Error_Rate = ((float)Vision_Error - (float)s_err_prev) / CTRL_DT;

            if (Error_Rate >  2000.0f) { Error_Rate =  2000.0f; }
            if (Error_Rate < -2000.0f) { Error_Rate = -2000.0f; }

            s_err_d += KD_ERR_LPF_ALPHA * (Error_Rate - s_err_d);   /* 一阶低通，D 项最怕噪声 */
        }

        s_err_prev  = Vision_Error;
        s_err_valid = 1u;
        s_error     = Vision_Error;     /* 记下最新偏差，供后面算差速 */
        s_lost      = 0u;               /* 能收到正常偏差 = 又看到线了，退出丢线状态 */
    }

    /* 航向角（v2 新增）：只取绝对值参与降速，无效值 LINK_HEADING_INVALID 时当"没有航向"。
     * 这里不判正负、也不往转向项里加，原因见 robot_config.h 5.6
     *
     * 注意减 HEADING_ZERO_DEG：B 发的不是标准意义的"偏航角"，是黑块长轴的角度，
     * 直道读数可能是 0、15 或 90（取决于 OpenCV 版本和摄像头俯角），
     * 所以这个基准必须实测标定。当前 HEADING_SLOW_ENABLE=0，整段不参与控制，
     * 标定完再打开——见 robot_config.h 里那 4 步 */
    s_heading = Link_GetHeading();
#if HEADING_SLOW_ENABLE
    if (s_heading != LINK_HEADING_INVALID)
    {
        Heading_Abs    = fabsf((float)s_heading) * 0.01f;      /* B 发的是角度×100 */
        Heading_Degree = fabsf(Heading_Abs - HEADING_ZERO_DEG); /* 换算成偏航量，直道 = 0 */
    }
#endif

    Command    = Link_TakeCommand();    /* 01 起步 / 02 停车 / 00 没有新指令 */
    Link_Alive = Link_IsAlive();        /* 500ms 内有没有收到过合法帧 */

    /* ---------------------------------- 3. 状态机 ---------------------------------- */
    if (Link_Alive == 0u)
    {
        /* 断连：立刻刹停，不走减速斜坡。这是唯一允许"急刹"的场合——
         * 因为通信断了说明我们不知道车现在在哪、前面是什么，尽快停住是唯一正确动作 */
        s_state     = CHASSIS_FAULT;
        s_base      = 0.0f;
        s_turn      = 0.0f;
        s_lost      = 0u;
        s_err_d     = 0.0f;             /* 断连后偏差序列断档，微分作废 */
        s_err_valid = 0u;
        Motor_Stop();
        PID_Reset(&s_pid_l);            /* 积分清零，防止恢复时"带着旧账"猛冲 */
        PID_Reset(&s_pid_r);
        return;                         /* 本周期到此为止，下面全部不执行 */
    }

    /* 先处理"停车锁存"。为什么需要它：
     *   终点线是 B 每帧都在判的，判到就发一条 02。以前 02 只是把状态打回 IDLE，
     *   而下一帧传感器数据一到、LINK_AUTO_START 又把车放跑了 —— 冲过终点线接着跑第二圈。
     *   所以 02 必须是个"锁"：锁住之后只认 01（起步），不能再被数据帧自动放行
     *   STOP  ⇒ s_stop_latch = 1
     *   START ⇒ s_stop_latch = 0
     * 现场想重新跑一圈：让 B 发 01，或者按 STM32 复位键（复位后锁自动清零） */
    if (Command == LINK_CMD_STOP)
    {
        s_stop_latch = 1u;
    }
    else if (Command == LINK_CMD_START)
    {
        /* 显式起步：解锁并直接切 RUN。这里不等"下一帧数据"再自启，
         * 否则发完 01 还要等一个周期才动，现场会以为指令没生效 */
        s_stop_latch = 0u;
        s_state      = CHASSIS_RUN;
    }

    if (s_state == CHASSIS_FAULT)          /* 通信恢复，退出故障 */
    {
        s_state = CHASSIS_IDLE;            /* 先退回待机，下面再按需自动起步 */
    }

#if LINK_AUTO_START
    /* 自动起步（调试期省事用）：上电时状态是 IDLE，如果这里不放开，
     * B 不实现 01 指令车就永远不会动。三个条件缺一不可：
     *   没被停车锁住 + 手里有有效偏差（s_err_valid）+ 此刻没在丢线 */
    if (s_state == CHASSIS_IDLE &&
        s_stop_latch == 0u &&
        s_lost == 0u &&
        s_err_valid != 0u)
    {
        s_state = CHASSIS_RUN;
    }
#endif

    if (s_stop_latch != 0u)                /* 锁存优先于一切自动起步 */
    {
        s_state = CHASSIS_IDLE;
    }

    /* -------------------------- 4. 丢线：先找线，找太久就停 -------------------------- */
    if (s_lost != 0u)
    {
        if ((Time_Millis() - s_lost_ms) > SEARCH_TIMEOUT_MS)
        {
            /* 找不回来了，停下来等人摆正，别抱着最后方向一直冲。
             * 宁可停着被裁判催，也不要闭着眼睛冲出去撞墙 */
            s_state = CHASSIS_IDLE;
#if SEARCH_TIMEOUT_LATCH
            /* 顺手也上锁：否则"人把车摆回线上"的瞬间它就自己窜出去了，
             * 而此刻人正好蹲在车边上。关掉这个宏就回到"线回来就继续跑" */
            s_stop_latch = 1u;
#endif
            s_base      = 0.0f;
            s_turn      = 0.0f;
            s_err_d     = 0.0f;
            s_err_valid = 0u;
            Motor_Stop();
            PID_Reset(&s_pid_l);
            PID_Reset(&s_pid_r);
            return;
        }

        if (s_state == CHASSIS_RUN)
        {
            Base_Speed_Goal = SEARCH_SPEED_MM_S;                          /* 降到 70mm/s 慢慢走 */
            Steer_Turn_Goal = (float)s_search_dir * SEARCH_TURN_MM_S;     /* 朝丢线前偏的那一侧拧 */
        }
        else
        {
            Base_Speed_Goal = 0.0f;                                       /* 待机/故障时不动 */
            Steer_Turn_Goal = 0.0f;
        }
    }
    else
    {
        /* ------------------ 4b. 正常循迹（即上面 if 的 else 分支）：弯道降速 + 偏差 -> 差速 ------------------ */
        if (s_state == CHASSIS_RUN)
        {
            /* 速度：偏差大（弯急）或车头已经歪了就自动降速 */
            /* 语音的倍数乘在这里：龟速就是"巡航 100"，而不是"占空比减半"，
             * 否则死区补偿（MOTOR_MIN_DUTY）会被一起减掉，轮子反而不转 */
            Base_Speed_Goal = Chassis_SpeedSchedule(CRUISE_SPEED_MM_S * s_voice_scale,
                                                    fabsf((float)s_error),
                                                    Heading_Degree);

            /* 偏差 -> 差速。符号链条（改之前务必理清）：
             *   B 的偏差 = 画面中心 - 黑块中心，黑块在左时为正
             *   -> 黑块在左 = 车在线的右边 = 车要向左转
             *   -> 向左转 = 左轮要慢（左轮 = base + turn）
             *   -> 所以 turn 必须是负的 -> STEER_SIGN = -1
             * 唯一能让整体反号的情形：摄像头装反/镜像
             *
             * v2 起括号里多了 KD_STEER_ERR * s_err_d（偏差的微分）。
             * 这就是 PD 的 D：偏差还在长的时候提前往回带一点，压住画龙。
             * 注意 s_err_d 和 s_error 共用同一套符号约定（偏差变大 = 同一个方向），
             * 所以它可以和 s_error 直接相加、一起被 STEER_SIGN 翻号 */
            Steer_Turn_Goal = STEER_SIGN * KP_STEER *
                              ((float)s_error + KD_STEER_ERR * s_err_d);

            if (Steer_Turn_Goal >  TURN_LIMIT_MM_S) { Steer_Turn_Goal =  TURN_LIMIT_MM_S; }   /* 差速最多 ±250 */
            if (Steer_Turn_Goal < -TURN_LIMIT_MM_S) { Steer_Turn_Goal = -TURN_LIMIT_MM_S; }
        }
        else
        {
            Base_Speed_Goal = 0.0f;                                       /* 待机/故障时不动 */
            Steer_Turn_Goal = 0.0f;
        }
    }

#if VOICE_ENABLE
    /* ------------------ 4c. 语音"接管"：2.6 秒线性把速度拧到 0 ------------------
     * 放在这里（斜坡之前）是因为要同时压住"基础速度"和"差速"：
     * 只压基础速度的话，车会边减速边猛打方向，看着像失控。
     * 减到 0 后上停车锁存，等于"停稳 + 不许自己再起步"，
     * 正好满足规则里"接管后 3 秒内停住且不再动" */
    if (s_takeover_active != 0u)
    {
        uint32_t Takeover_Dt = Time_Millis() - s_takeover_ms;

        if (Takeover_Dt >= VOICE_TAKEOVER_MS)
        {
            /* 减到 0：清掉一切让车继续动的东西，然后交回正常流程去停稳 */
            s_takeover_active = 0u;
            s_stop_latch      = 1u;
            s_state           = CHASSIS_IDLE;
            Base_Speed_Goal   = 0.0f;
            Steer_Turn_Goal   = 0.0f;
        }
        else
        {
            float Takeover_K = 1.0f - (float)Takeover_Dt / (float)VOICE_TAKEOVER_MS;
            Base_Speed_Goal *= Takeover_K;
            Steer_Turn_Goal *= Takeover_K;
        }
    }
#endif

    /* ------------------------ 5. 基础速度斜坡（起步不打滑，停车不点头） ------------------------ */
    /* 每 10ms 只允许速度变化 ACCEL×0.01 = 5mm/s，
     * 从 0 加到 200 需要 40 个周期 = 0.4 秒。
     * 为什么不让它一步到位：占空比瞬间给满 = 轮胎空转打滑 = 车头一甩，
     * 而且此时编码器测到的是"轮子在转"不是"车在走"，速度环会被骗 */
    if (Base_Speed_Goal > s_base)
    {
        s_base += ACCEL_MM_S2 * CTRL_DT;
        if (s_base > Base_Speed_Goal) { s_base = Base_Speed_Goal; }   /* 别冲过目标 */
    }
    else if (Base_Speed_Goal < s_base)
    {
        s_base -= DECEL_MM_S2 * CTRL_DT;
        if (s_base < Base_Speed_Goal) { s_base = Base_Speed_Goal; }
    }

    s_turn = Steer_Turn_Goal;   /* 差速不做斜坡，直接跟上（差速是"转向"，慢了会拖弯） */

    /* -------------------- 6. 差速混合：速度 + 差速 -> 左右轮 --------------------
     *   直行：turn=0        -> 左 200 右 200
     *   左转：turn=-60      -> 左 140 右 260（左慢右快）
     *   右转：turn=+60      -> 左 260 右 140
     * 一加一减的好处：两轮平均速度不变，转弯时车不会莫名加速或减速 */
    Left_Speed_Target  = s_base + s_turn;
    Right_Speed_Target = s_base - s_turn;

    /* ------------------------------- 7. 限幅 ------------------------------- */
    if (Left_Speed_Target  > SPEED_LIMIT_MM_S) { Left_Speed_Target  = SPEED_LIMIT_MM_S; }   /* 上限 500mm/s */
    if (Right_Speed_Target > SPEED_LIMIT_MM_S) { Right_Speed_Target = SPEED_LIMIT_MM_S; }

#if ALLOW_INNER_REVERSE
    /* 允许内轮反转：转弯半径更小、能啃锐角弯，但容易甩尾 */
    if (Left_Speed_Target  < -SPEED_LIMIT_MM_S) { Left_Speed_Target  = -SPEED_LIMIT_MM_S; }
    if (Right_Speed_Target < -SPEED_LIMIT_MM_S) { Right_Speed_Target = -SPEED_LIMIT_MM_S; }
#else
    if (Left_Speed_Target  < 0.0f) { Left_Speed_Target  = 0.0f; }   /* 内轮最低到停转，不反转：稳，但转得慢一点 */
    if (Right_Speed_Target < 0.0f) { Right_Speed_Target = 0.0f; }
#endif

    /* ----------------------------- 8. 停稳判定 ----------------------------- */
    /* 三个条件同时满足才算"真的停了"：状态待机 + 目标速度已降到 0 + 两轮实测都 <8mm/s。
     * 满足就直接抱死并清 PID，不让 PID 去追一个本来就是 0 的目标
     * （否则电机会"嗡嗡"地小幅正反转） */
    if (s_state == CHASSIS_IDLE &&
        s_base < 0.5f &&
        fabsf(s_speed_l) < 8.0f && fabsf(s_speed_r) < 8.0f)
    {
        Motor_Stop();
        PID_Reset(&s_pid_l);
        PID_Reset(&s_pid_r);
        s_err_d     = 0.0f;   /* 停住了就没有"运动趋势"，下次起步重新建立微分 */
        s_err_valid = 0u;
        return;
    }

    /* --------------------- 9. 双轮速度闭环 = 前馈 + PID ---------------------
     *        目标 200mm/s
     *             │
     *     ┌───────┴────────┐
     *     ▼                ▼
     *  前馈 duty_ff       PID 修正
     * "200 大概需要      "实际比目标
     *  867 占空比"        差多少，补多少"
     *     │                │
     *     └───────┬────────┘
     *             ▼
     *        占空比 867±修正
     * 为什么要有前馈：纯 PID 里 P 项一开始很大（冲），I 项要几秒才累够；
     * 有了前馈一上来就给了"大概对"的量，PID 只修剩下的 10%，响应快、不超调、好调参 */
    Left_Duty  = Chassis_DutyFF(Left_Speed_Target)  + PID_Update(&s_pid_l, Left_Speed_Target,  s_speed_l, CTRL_DT);
    Right_Duty = Chassis_DutyFF(Right_Speed_Target) + PID_Update(&s_pid_r, Right_Speed_Target, s_speed_r, CTRL_DT);

    /* 内轮已经给 0 速，就不要再让 PID 去"追"一个停着的轮子：
     * 否则 PID 会输出负占空比让轮子反转，实际是在跟摩擦力打架，还容易抖 */
    if (Left_Speed_Target  <= 0.05f) { Left_Duty  = 0.0f; PID_Reset(&s_pid_l); }
    if (Right_Speed_Target <= 0.05f) { Right_Duty = 0.0f; PID_Reset(&s_pid_r); }

    /* 目标是非负的（前进或停住），就绝不允许 PID 把占空比压成负数。
     * 为什么需要：低速时前馈很小（50mm/s -> 217），而死区补偿会把实际转速顶到 60~70，
     * PID 看到"超速"就往负方向压，压穿了 0 就变成反向驱动（IN1=0/IN2=1），
     * 表现是轮子一顿一顿地刹车。ALLOW_INNER_REVERSE=0 说的是"永不倒转"，
     * 这里必须把这句话落实到占空比上，而不只是夹目标速度 */
    if (Left_Speed_Target  >= 0.0f && Left_Duty  < 0.0f) { Left_Duty  = 0.0f; }
    if (Right_Speed_Target >= 0.0f && Right_Duty < 0.0f) { Right_Duty = 0.0f; }

    /* 死区补偿 + 限幅后输出 */
    Left_Duty  = Chassis_ShapeOutput(Left_Duty,  Left_Speed_Target);
    Right_Duty = Chassis_ShapeOutput(Right_Duty, Right_Speed_Target);

#if MOTOR_SIDE_SWAP
    /* 同理：逻辑左轮的占空比要发给物理左轮所在的通道（这里是 RC 通道）。
     * 只在这里换一次，上面所有计算都不需要知道"电机装反了"这件事 */
    Motor_SetDuty((int16_t)Right_Duty, (int16_t)Left_Duty);
#else
    Motor_SetDuty((int16_t)Left_Duty, (int16_t)Right_Duty);
#endif
}

/* ======================== 给外部（LED/上报/调试）查状态用 ======================== */

/**
  * 函    数：Chassis_GetState
  * 功    能：读当前底盘状态
  * 参    数：无
  * 返 回 值：CHASSIS_IDLE / CHASSIS_RUN / CHASSIS_FAULT
  */
uint8_t Chassis_GetState(void)
{
    return s_state;
}

/**
  * 函    数：Chassis_GetSpeed
  * 功    能：读左右轮实测速度（滤波后）
  * 参    数：Left / Right 输出指针，可传 0 表示不取该项
  * 返 回 值：无
  */
void Chassis_GetSpeed(float *Left, float *Right)
{
    if (Left  != 0) { *Left  = s_speed_l; }
    if (Right != 0) { *Right = s_speed_r; }
}

/**
  * 函    数：Chassis_GetHeading
  * 功    能：读最近的航向角（角度×100）
  * 参    数：无
  * 返 回 值：LINK_HEADING_INVALID = 这一帧没有可用航向
  * 注意事项：联调用途——Watch 里看它，能立刻判断 B 的航向字段到底有没有被正确解析
  */
int16_t Chassis_GetHeading(void)
{
    return s_heading;
}

/**
  * 函    数：Chassis_GetTurn
  * 功    能：读当前差速量
  * 参    数：无
  * 返 回 值：mm/s，正 = 向右转
  */
float Chassis_GetTurn(void)
{
    return s_turn;
}

/**
  * 函    数：Chassis_GetError
  * 功    能：读最近一次循迹偏差
  * 参    数：无
  * 返 回 值：像素，正 = 黑块在画面左侧
  */
int16_t Chassis_GetError(void)
{
    return s_error;
}

/**
  * 函    数：Chassis_GetStopLatch
  * 功    能：读停车锁存状态
  * 参    数：无
  * 返 回 值：1 = 收到过 02 或找线超时被锁住，只在收到 01 后才清
  * 注意事项：联调时 Watch 看它——如果车"明明有数据却不动"，十有八九是这里还是 1
  */
uint8_t Chassis_GetStopLatch(void)
{
    return s_stop_latch;
}

#if VOICE_ENABLE
/**
  * 函    数：Chassis_SetSpeedScale
  * 功    能：设置巡航速度倍数（语音"变速跑"/"龟速"用）
  * 参    数：Scale 倍数，0.1 ~ 1.5
  * 返 回 值：无
  * 注意事项：钳在 0.1 ~ 1.5 是因为再大就超过 SPEED_LIMIT，再小会被死区吃掉、
  *           轮子根本转不起来（看着像"指令没生效"）
  */
void Chassis_SetSpeedScale(float Scale)
{
    if (Scale < 0.1f) { Scale = 0.1f; }
    if (Scale > 1.5f) { Scale = 1.5f; }
    s_voice_scale = Scale;
}

/**
  * 函    数：Chassis_VoiceStart
  * 功    能：语音"出发"：解除停车锁存并进入循迹
  * 参    数：无
  * 返 回 值：无
  */
void Chassis_VoiceStart(void)
{
    s_takeover_active = 0u;
    s_stop_latch      = 0u;

#if VOICE_START_REQUIRE_LINK
    /* 安全约束：视觉没在发数据时，语音说"出发"也不许真的跑起来。
     * 原因：没有偏差帧 = 车不知道赛道在哪，此刻进 RUN 只会沿上一帧/0 偏差
     * 直冲，最多 500ms 后又被看门狗刹停 —— 表现是"说了出发，车猛地一窜就停"，
     * 非常容易撞到人。这里只解锁，进 RUN 交给第 3 步的自动起步
     * （它要求 s_err_valid != 0，也就是"手上有有效偏差"） */
    if (Link_IsAlive() != 0u)
    {
        s_state = CHASSIS_RUN;
    }
    else
    {
        s_state = CHASSIS_IDLE;
    }
#else
    s_state = CHASSIS_RUN;
#endif
}

/**
  * 函    数：Chassis_VoiceStop
  * 功    能：语音"停车"：立即抱死并上锁（任何状态都生效，等同于收到 02 帧）
  * 参    数：无
  * 返 回 值：无
  */
void Chassis_VoiceStop(void)
{
    s_takeover_active = 0u;
    s_stop_latch      = 1u;
    s_state           = CHASSIS_IDLE;
    s_base            = 0.0f;
    s_turn            = 0.0f;
    s_err_d           = 0.0f;
    s_err_valid       = 0u;
    Motor_Stop();
    PID_Reset(&s_pid_l);
    PID_Reset(&s_pid_r);
}

/**
  * 函    数：Chassis_VoiceTakeover
  * 功    能：语音"接管"：开始 2.6 秒线性减速（只在跑的时候有效）
  * 参    数：无
  * 返 回 值：无
  */
void Chassis_VoiceTakeover(void)
{
    if (s_state == CHASSIS_RUN)
    {
        s_takeover_active = 1u;
        s_takeover_ms     = Time_Millis();
    }
}
#endif /* VOICE_ENABLE */
