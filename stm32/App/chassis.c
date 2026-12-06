#include "chassis.h"
#include "app_config.h"
#include "board_config.h"
#include "motor.h"
#include "encoder.h"
#include "timebase.h"
#include "pid.h"
#include <math.h>

static uint8_t s_state, s_fault;
static uint32_t s_last_task, s_last_command, s_takeover_ms;
static uint32_t s_stall_l, s_stall_r, s_reverse_ms;
static float s_speed_l, s_speed_r, s_goal_l, s_goal_r, s_target_l, s_target_r;
static float s_takeover_l, s_takeover_r;
static PID_t s_pid_l, s_pid_r;
static uint16_t s_duty_l, s_duty_r;

static void Chassis_ClearMotion(void)
{
    s_goal_l = s_goal_r = s_target_l = s_target_r = 0.0f;
    s_stall_l = s_stall_r = s_reverse_ms = 0u;
    PID_Reset(&s_pid_l);
    PID_Reset(&s_pid_r);
    s_duty_l = s_duty_r = 0u;
    Motor_Stop();
}

void Chassis_Init(void)
{
    Motor_Init();
    Encoder_Init();
    PID_Init(&s_pid_l, PID_KP, PID_KI, PID_KD, PID_I_MAX, PID_OUT_MAX);
    PID_Init(&s_pid_r, PID_KP, PID_KI, PID_KD, PID_I_MAX, PID_OUT_MAX);
    s_state = CHASSIS_IDLE;
    s_fault = CHASSIS_FAULT_NONE;
    s_speed_l = s_speed_r = 0.0f;
    s_last_task = s_last_command = Time_Millis();
    s_takeover_ms = 0u;
    s_takeover_l = s_takeover_r = 0.0f;
    Chassis_ClearMotion();
}

void Chassis_Stop(void)
{
    /* STOP不掩盖既有故障；重新START才明确清故障。 */
    if (s_state != CHASSIS_FAULT) { s_state = CHASSIS_IDLE; }
    Chassis_ClearMotion();
}

void Chassis_TripFault(uint8_t fault)
{
    if (s_state != CHASSIS_FAULT) { s_fault = fault; }
    s_state = CHASSIS_FAULT;
    Chassis_ClearMotion();
}

void Chassis_Poll(void)
{
    if (s_state == CHASSIS_RUN &&
        (uint32_t)(Time_Millis() - s_last_command) >= COMMAND_TIMEOUT_MS)
    {
        Chassis_TripFault(CHASSIS_FAULT_TIMEOUT);
    }
    /* STOPPING不需要上位机继续发速度，按本地期限停车。 */
    if (s_state == CHASSIS_STOPPING &&
        (uint32_t)(Time_Millis() - s_takeover_ms) >= TAKEOVER_STOP_MS)
    {
        Chassis_Stop();
    }
}

uint8_t Chassis_Start(void)
{
    Chassis_Poll();
#if !APP_MOTION_READY
    Chassis_TripFault(CHASSIS_FAULT_DISABLED);
    return 0u;
#else
    if (s_state == CHASSIS_STOPPING) { return 0u; }
    if (s_state == CHASSIS_RUN) { return 1u; }
    Chassis_ClearMotion();
    s_fault = CHASSIS_FAULT_NONE;
    s_state = CHASSIS_RUN;
    s_last_command = Time_Millis();  /* 首个轮速帧也必须在300ms内到达 */
    return 1u;
#endif
}

uint8_t Chassis_SetTargetSpeed(int16_t left_mm_s, int16_t right_mm_s)
{
    /* 先判旧许可是否已过期，避免“恰好恢复的一帧”绕过超时锁存。 */
    Chassis_Poll();
    if (s_state != CHASSIS_RUN || left_mm_s < 0 || right_mm_s < 0 ||
        left_mm_s > SPEED_LIMIT_MM_S || right_mm_s > SPEED_LIMIT_MM_S)
    {
        return 0u;
    }
    s_goal_l = (float)left_mm_s;
    s_goal_r = (float)right_mm_s;
    s_last_command = Time_Millis();
    return 1u;
}

uint8_t Chassis_Takeover(void)
{
    Chassis_Poll();
    if (s_state == CHASSIS_STOPPING) { return 1u; }
    if (s_state != CHASSIS_RUN) { return 0u; }
    s_takeover_ms = Time_Millis();
    s_takeover_l = s_target_l;
    s_takeover_r = s_target_r;
    s_state = CHASSIS_STOPPING;
    return 1u;
}

static float Chassis_Ramp(float current, float goal, float dt)
{
    float step = (goal > current ? ACCEL_MM_S2 : DECEL_MM_S2) * dt;
    if (goal > current) { return current + step < goal ? current + step : goal; }
    return current - step > goal ? current - step : goal;
}

static float Chassis_Duty(float target, float measured, PID_t *pid, float dt)
{
    float duty;
    if (target < 0.5f)
    {
        PID_Reset(pid);
        return 0.0f;
    }
    duty = target * ((float)MOTOR_PWM_MAX / MOTOR_FF_SPEED_MM_S) +
           PID_Update(pid, target, measured, dt);
    /* 正向目标绝不因PI修正变成反向驱动；零输出允许制动超速。 */
    if (duty < 0.0f) { duty = 0.0f; }
    if (duty > 0.0f && duty < MOTOR_MIN_DUTY) { duty = MOTOR_MIN_DUTY; }
    if (duty > MOTOR_PWM_MAX) { duty = MOTOR_PWM_MAX; }
    return duty;
}

static uint8_t Chassis_CheckEncoders(uint32_t elapsed)
{
    if ((s_target_l >= ENCODER_CHECK_TARGET_MM_S && s_speed_l < -ENCODER_REVERSE_MM_S) ||
        (s_target_r >= ENCODER_CHECK_TARGET_MM_S && s_speed_r < -ENCODER_REVERSE_MM_S))
    {
        s_reverse_ms += elapsed;
    }
    else { s_reverse_ms = 0u; }
    s_stall_l = s_target_l >= ENCODER_CHECK_TARGET_MM_S && fabsf(s_speed_l) < STALL_MIN_SPEED_MM_S ? s_stall_l + elapsed : 0u;
    s_stall_r = s_target_r >= ENCODER_CHECK_TARGET_MM_S && fabsf(s_speed_r) < STALL_MIN_SPEED_MM_S ? s_stall_r + elapsed : 0u;
    if (s_reverse_ms >= ENCODER_REVERSE_TIMEOUT_MS)
    {
        Chassis_TripFault(CHASSIS_FAULT_ENCODER);
        return 0u;
    }
    if (s_stall_l >= STALL_TIMEOUT_MS || s_stall_r >= STALL_TIMEOUT_MS)
    {
        Chassis_TripFault(CHASSIS_FAULT_STALL);
        return 0u;
    }
    return 1u;
}

void Chassis_Task(void)
{
    uint32_t now = Time_Millis();
    uint32_t elapsed = (uint32_t)(now - s_last_task);
    float dt, factor, left, right, duty_l, duty_r;
    if (elapsed == 0u) { return; }
    s_last_task = now;
    if (elapsed > CONTROL_MAX_GAP_MS &&
        (s_state == CHASSIS_RUN || s_state == CHASSIS_STOPPING))
    {
        Chassis_TripFault(CHASSIS_FAULT_CONTROL);
    }
    dt = (float)elapsed * 0.001f;
    factor = 3.14159265f * WHEEL_DIAMETER_MM / (ENCODER_CPR * GEAR_RATIO * dt);
    left = (float)Encoder_GetDelta(ENC_LEFT) * factor;
    right = (float)Encoder_GetDelta(ENC_RIGHT) * factor;
#if MOTOR_SIDE_SWAP
    {
        float tmp = left;
        left = right;
        right = tmp;
    }
#endif
    s_speed_l += SPEED_LPF_ALPHA * (left - s_speed_l);
    s_speed_r += SPEED_LPF_ALPHA * (right - s_speed_r);
    Chassis_Poll();
    if (s_state != CHASSIS_RUN && s_state != CHASSIS_STOPPING)
    {
        s_duty_l = s_duty_r = 0u;
        Motor_Stop();
        return;
    }
    if (s_state == CHASSIS_STOPPING)
    {
        float k = 1.0f - (float)(uint32_t)(now - s_takeover_ms) / TAKEOVER_STOP_MS;
        s_target_l = s_takeover_l * k;
        s_target_r = s_takeover_r * k;
    }
    else
    {
        s_target_l = Chassis_Ramp(s_target_l, s_goal_l, dt);
        s_target_r = Chassis_Ramp(s_target_r, s_goal_r, dt);
    }
    if (Chassis_CheckEncoders(elapsed) == 0u) { return; }
    duty_l = Chassis_Duty(s_target_l, s_speed_l, &s_pid_l, dt);
    duty_r = Chassis_Duty(s_target_r, s_speed_r, &s_pid_r, dt);
    s_duty_l = (uint16_t)duty_l; s_duty_r = (uint16_t)duty_r;
#if MOTOR_SIDE_SWAP
    Motor_SetDuty((int16_t)duty_r, (int16_t)duty_l);
#else
    Motor_SetDuty((int16_t)duty_l, (int16_t)duty_r);
#endif
}

uint8_t Chassis_GetState(void) { return s_state; }
uint8_t Chassis_GetFault(void) { return s_fault; }
void Chassis_GetSpeed(float *left_mm_s, float *right_mm_s)
{
    if (left_mm_s != 0) { *left_mm_s = s_speed_l; }
    if (right_mm_s != 0) { *right_mm_s = s_speed_r; }
}
void Chassis_GetTargetSpeed(float *left_mm_s, float *right_mm_s)
{
    if (left_mm_s != 0) { *left_mm_s = s_target_l; }
    if (right_mm_s != 0) { *right_mm_s = s_target_r; }
}


uint8_t Chassis_SetPid(uint8_t side, uint8_t coefficient, uint16_t milli)
{
    PID_t *p;
    static const uint16_t limits[3] = {20000u, 50000u, 2000u};
    if (side > 1u || coefficient > 2u || milli > limits[coefficient])
    { return CHASSIS_PID_INVALID; }
    if (s_state != CHASSIS_IDLE || fabsf(s_speed_l) >= 8.0f || fabsf(s_speed_r) >= 8.0f)
    { return CHASSIS_PID_NOT_STOPPED; }
    p = side == 0u ? &s_pid_l : &s_pid_r;
    if (coefficient == 0u) { p->kp = (float)milli / 1000.0f; }
    else if (coefficient == 1u) { p->ki = (float)milli / 1000.0f; }
    else { p->kd = (float)milli / 1000.0f; }
    PID_Reset(p);
    return CHASSIS_PID_OK;
}

uint8_t Chassis_GetPid(uint8_t side, uint8_t coefficient, uint16_t *milli)
{
    PID_t *p;
    float value;
    if (side > 1u || coefficient > 2u || milli == 0) { return 0u; }
    p = side == 0u ? &s_pid_l : &s_pid_r;
    value = coefficient == 0u ? p->kp : coefficient == 1u ? p->ki : p->kd;
    *milli = (uint16_t)(value * 1000.0f + 0.5f);
    return 1u;
}

void Chassis_GetDuty(uint16_t *left, uint16_t *right)
{
    if (left != 0) { *left = s_duty_l; }
    if (right != 0) { *right = s_duty_r; }
}
