#ifndef COCONUT_APP_CONFIG_H
#define COCONUT_APP_CONFIG_H

/* 原底盘参数作为起点；闭环已接入，实车仍须标定。 */
#define MOTOR_MIN_DUTY             300
#define CTRL_PERIOD_MS             10u
#define CTRL_DT                    (0.010f)
#define SPEED_LIMIT_MM_S           500.0f
#define ACCEL_MM_S2                400.0f
#define DECEL_MM_S2                700.0f
#define SPEED_LPF_ALPHA            0.45f
#define MOTOR_FF_SPEED_MM_S        830.0f
#define PID_KP                     2.2f
#define PID_KI                     0.5f
#define PID_KD                     0.0f
#define PID_I_MAX                  900.0f
#define PID_OUT_MAX                2000.0f
#define PID_I_SEP_TH               120.0f
#define PID_I_SEP_SCALE            0.15f

#define COMMAND_TIMEOUT_MS 300u
/* 允许显式START后的轮速控制；上电/收到轮速帧本身不会起步。 */
#define APP_MOTION_READY 1
#define TAKEOVER_STOP_MS 2600u
#define CONTROL_MAX_GAP_MS 50u
#define PROTOCOL_PARTIAL_TIMEOUT_MS 100u
#define ENCODER_CHECK_TARGET_MM_S 80.0f
#define ENCODER_REVERSE_MM_S 30.0f
#define ENCODER_REVERSE_TIMEOUT_MS 100u
#define STALL_MIN_SPEED_MM_S 10.0f
#define STALL_TIMEOUT_MS 1000u
#define HARDWARE_WATCHDOG_ENABLE 1

#endif
