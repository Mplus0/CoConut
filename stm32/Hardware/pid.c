#include "pid.h"
#include "robot_config.h"
#include <math.h>

/**
  * 文件：pid.c
  * 功能：位置式 PID（速度环用），带积分分离、积分限幅、输出限幅、微分先行
  * 说明：这里只做"数学"，不碰硬件；每 10ms 由 chassis.c 调用两次（左右轮各一次）
  */

/**
  * 函    数：PID_Init
  * 功    能：给 PID 结构体填参数，并清空历史状态
  * 参    数：p       要初始化的 PID 结构体
  *           kp/ki/kd 三个系数
  *           i_max   积分项限幅（绝对值）
  *           out_max 总输出限幅（绝对值），即占空比的上下界
  * 返 回 值：无
  */
void PID_Init(PID_t *p, float kp, float ki, float kd, float i_max, float out_max)
{
    p->kp      = kp;
    p->ki      = ki;
    p->kd      = kd;
    p->i_max   = i_max;      /* 积分项的上限（绝对值），防止积分"饱死" */
    p->out_max = out_max;    /* 总输出的上限（绝对值），即占空比的上下界 */
    PID_Reset(p);            /* 清空上次运行留下的积分/历史测量值 */
}

/**
  * 函    数：PID_Reset
  * 功    能：把积分、上次测量值、上次输出全部清零
  * 参    数：p 要清空的 PID 结构体
  * 返 回 值：无
  * 注意事项：断连恢复、停车、内轮给 0 速时都要调，
  *           否则积分里还攒着"以前的账"，一恢复就会冲一下
  */
void PID_Reset(PID_t *p)
{
    p->i_term    = 0.0f;    /* 积分项归零 */
    p->prev_meas = 0.0f;    /* 上一次的测量值，微分用 */
    p->out       = 0.0f;
}

/**
  * 函    数：PID_Update
  * 功    能：算一个周期的 PID 输出
  * 参    数：p        PID 结构体
  *           target   目标速度 mm/s
  *           meas     实测速度 mm/s
  *           dt       本周期时长 s（本工程固定 0.01）
  * 返 回 值：本次应该给出的占空比修正量（和 MOTOR_PWM_MAX=3599 同量纲）
  * 注意事项：位置式 PID——
  *           1 微分先行（对测量值求导），目标值突变时不会有微分冲击
  *           2 积分分离：误差很大时积分只按 PID_I_SEP_SCALE 累加，抑制起步超调
  *           3 积分和输出都限幅，防止长时间堵转把积分喂饱
  *           典型用法：Duty = duty_ff(目标) + PID_Update(&pid, 目标, 实测, CTRL_DT)
  */
float PID_Update(PID_t *p, float target, float meas, float dt)
{
    float Error;
    float P_Term;
    float D_Term;
    float Output;

    /* dt 为 0 会除零（微分项里要 /dt），直接跳过本次计算 */
    if (dt <= 0.0f)
    {
        return 0.0f;
    }

    /* ---------------------------- P：误差越大，给的力越大 ---------------------------- */
    Error  = target - meas;   /* 正的误差 = 我还不够快，要多给油 */
    P_Term = p->kp * Error;

    /* ---------------------- I：把历史误差累加，消灭"永远差一点" ---------------------- */
    if (fabsf(Error) > PID_I_SEP_TH)
    {
        /* 积分分离：误差很大（通常发生在起步瞬间）时只按 15% 的速度累积分。
         * 不加这一步的话，起步的几百毫秒里积分会累到极大，
         * 等速度追上目标了积分还降不下来 -> 车冲过头再荡回来（超调） */
        p->i_term += p->ki * Error * dt * PID_I_SEP_SCALE;
    }
    else
    {
        p->i_term += p->ki * Error * dt;   /* 误差小了，正常速度累积分 */
    }

    /* 积分限幅：车被卡住时误差一直很大，积分会一直涨；
     * 卡住的东西一松，这一大堆积分会瞬间变成满占空比 -> 车弹射出去 */
    if (p->i_term >  p->i_max) { p->i_term =  p->i_max; }
    if (p->i_term < -p->i_max) { p->i_term = -p->i_max; }

    /* ------------------ D：看"误差变化的速度"，用来提前刹车 ------------------
     * 注意是 -(meas - prev_meas) 而不是对误差求导，这叫"微分先行"：
     * 只对实测速度求导，不对目标值求导。这样目标值突然跳变（比如 B 发了个大偏差）
     * 不会在微分项上炸出一个尖峰，输出更平滑
     * 本工程的 PID_KD 默认是 0：编码器测速本身有噪声，求导会放大噪声，越加越抖 */
    D_Term       = -p->kd * (meas - p->prev_meas) / dt;
    p->prev_meas = meas;   /* 记住本次测量值，下个周期当"上一次"用 */

    /* ------------------------------- 三项相加 ------------------------------- */
    Output = P_Term + p->i_term + D_Term;

    /* 输出限幅：占空比不可能超过满载（3599），也不可能比满载更负 */
    if (Output >  p->out_max) { Output =  p->out_max; }
    if (Output < -p->out_max) { Output = -p->out_max; }

    p->out = Output;   /* 存一份，调试时在 Keil Watch 里能直接看 */
    return Output;
}
