#include "protocol.h"
#include "uart.h"
#include "timebase.h"
#include "chassis.h"
#include "app_config.h"

/* 固定9字节：AA 55 TYPE D0 D1 D2 D3 XOR 0D；小端。
 * 缓冲以滑动窗口重同步，正文允许AA/55/0D；不能遇帧头就盲目重置。 */
static uint8_t s_frame[9], s_length, s_last_command;
static uint16_t s_bad, s_rejected, s_uart_errors, s_uart_overflow;
static uint32_t s_last_byte, s_sample_at;
static void Protocol_Send(uint8_t type, const uint8_t data[4]);
static void Protocol_SendSample(void);

static int16_t Protocol_I16(uint8_t low, uint8_t high)
{
    uint16_t raw = (uint16_t)low | ((uint16_t)high << 8);
    int32_t value = raw;
    if (raw >= 32768u) { value -= 65536; }
    return (int16_t)value;
}

static void Protocol_Dispatch(uint8_t *batch_stop)
{
    uint8_t command, result, reply[4];
    uint16_t milli;
    if (s_frame[2] == PROTOCOL_TARGETS)
    {
        if (*batch_stop != 0u || Chassis_SetTargetSpeed(Protocol_I16(s_frame[3], s_frame[4]),
                                                     Protocol_I16(s_frame[5], s_frame[6])) == 0u)
        { s_rejected++; }
    }
    else if (s_frame[2] == PROTOCOL_COMMAND)
    {
        command = s_frame[3];
        if (s_frame[4] != 0u || s_frame[5] != 0u || s_frame[6] != 0u)
        { s_rejected++; return; }
        if (command == PROTOCOL_STOP)
        {
            Chassis_Stop();
            s_last_command = command;
            *batch_stop = 1u;
        }
        else if (*batch_stop == 0u &&
                 ((command == PROTOCOL_START && Chassis_Start() != 0u) ||
                  (command == PROTOCOL_TAKEOVER && Chassis_Takeover() != 0u)))
        { s_last_command = command; }
        else { s_rejected++; }
    }
    else if (s_frame[2] == PROTOCOL_PID_SET || s_frame[2] == PROTOCOL_PID_GET)
    {
        reply[0] = s_frame[3]; reply[1] = s_frame[4];
        milli = (uint16_t)s_frame[5] | ((uint16_t)s_frame[6] << 8);
        result = CHASSIS_PID_OK;
        if (s_frame[2] == PROTOCOL_PID_SET)
        { result = Chassis_SetPid(reply[0], reply[1], milli); }
        else if (milli != 0u || Chassis_GetPid(reply[0], reply[1], &milli) == 0u)
        { result = CHASSIS_PID_INVALID; }
        if (result == CHASSIS_PID_OK)
        {
            reply[2] = (uint8_t)milli; reply[3] = (uint8_t)(milli >> 8);
            Protocol_Send(s_frame[2] == PROTOCOL_PID_SET ? PROTOCOL_PID_ACK : PROTOCOL_PID_VALUE, reply);
        }
        else
        {
            s_rejected++;
            reply[0] = s_frame[2]; reply[1] = s_frame[3]; reply[2] = s_frame[4]; reply[3] = result;
            Protocol_Send(PROTOCOL_PID_ERROR, reply);
        }
    }
    else if (s_frame[2] == PROTOCOL_SAMPLE)
    {
        if (s_frame[3] != 0u || s_frame[4] != 0u || s_frame[5] != 0u || s_frame[6] != 0u)
        { s_rejected++; }
        else if ((uint32_t)(Time_Millis() - s_sample_at) >= 40u)
        { s_sample_at = Time_Millis(); Protocol_SendSample(); }
    }
    else { s_rejected++; }
}

static void Protocol_Byte(uint8_t byte, uint8_t *batch_stop)
{
    uint8_t i, check;
    s_frame[s_length++] = byte;
    /* 保留可能成为帧头的尾部数据；不假设串口每次正好收到整帧。 */
    while (s_length != 0u)
    {
        if (s_frame[0] == 0xAAu && (s_length == 1u || s_frame[1] == 0x55u))
        { break; }
        for (i = 1u; i < s_length; i++) { s_frame[i-1u] = s_frame[i]; }
        s_length--;
    }
    if (s_length != 9u) { return; }
    check = s_frame[2];
    for (i = 3u; i <= 6u; i++) { check ^= s_frame[i]; }
    if (s_frame[7] == check && s_frame[8] == 0x0Du)
    {
        Protocol_Dispatch(batch_stop);
        s_length = 0u;
    }
    else
    {
        s_bad++;
        for (i = 1u; i < 9u; i++) { s_frame[i-1u] = s_frame[i]; }
        s_length = 8u;
        /* 下一字节进入后再滑动，保留嵌在坏帧尾部的新帧头。 */
    }
}

void Protocol_Init(void)
{
    Uart_Init();
    s_length = s_last_command = 0u;
    s_bad = s_rejected = 0u;
    s_uart_errors = Uart_GetErrorCount();
    s_uart_overflow = Uart_GetOverflowCount();
    s_last_byte = Time_Millis();
    s_sample_at = s_last_byte - 40u;
}

void Protocol_Poll(void)
{
    uint8_t byte, batch_stop = 0u;
    uint16_t count = 0u;
    uint16_t errors = Uart_GetErrorCount();
    uint16_t overflow = Uart_GetOverflowCount();
    uint32_t now = Time_Millis();
    Chassis_Poll();
    if (errors != s_uart_errors || overflow != s_uart_overflow)
    {
        /* 丢字节后的残帧不参与运动；清空当前接收批次，故障需显式重启。 */
        s_uart_errors = errors;
        s_uart_overflow = overflow;
        s_length = 0u;
        Chassis_TripFault(CHASSIS_FAULT_UART);
        while (count++ < 128u && Uart_ReadByte(&byte) != 0u) { }
        return;
    }
    if (s_length != 0u && (uint32_t)(now - s_last_byte) >= PROTOCOL_PARTIAL_TIMEOUT_MS)
    { s_length = 0u; s_bad++; }
    /* 有界解析，异常持续输入也不能饿死10ms控制任务。 */
    while (count++ < 128u && Uart_ReadByte(&byte) != 0u)
    {
        s_last_byte = Time_Millis();
        Protocol_Byte(byte, &batch_stop);
    }
}

static void Protocol_Send(uint8_t type, const uint8_t data[4])
{
    uint8_t frame[9], i;
    frame[0] = 0xAAu; frame[1] = 0x55u; frame[2] = type;
    frame[7] = type;
    for (i = 0u; i < 4u; i++) { frame[i+3u] = data[i]; frame[7] ^= data[i]; }
    frame[8] = 0x0Du;
    for (i = 0u; i < 9u; i++)
    {
        if (Uart_WriteByte(frame[i]) == 0u)
        { Chassis_TripFault(CHASSIS_FAULT_UART); return; }
    }
}

void Protocol_SendStatus(void)
{
    float left, right;
    int16_t vl, vr;
    uint16_t ul, ur;
    uint8_t data[4];
    Chassis_GetSpeed(&left, &right);
    if (left > 32767.0f) { left = 32767.0f; }
    if (left < -32768.0f) { left = -32768.0f; }
    if (right > 32767.0f) { right = 32767.0f; }
    if (right < -32768.0f) { right = -32768.0f; }
    vl = (int16_t)left; vr = (int16_t)right;
    ul = (uint16_t)vl; ur = (uint16_t)vr;
    data[0] = (uint8_t)ul; data[1] = (uint8_t)(ul >> 8);
    data[2] = (uint8_t)ur; data[3] = (uint8_t)(ur >> 8);
    Protocol_Send(PROTOCOL_SPEEDS, data);
    data[0] = Chassis_GetState(); data[1] = Chassis_GetFault();
    data[2] = s_last_command; data[3] = 0u;
    Protocol_Send(PROTOCOL_STATE, data);
}
uint16_t Protocol_GetBadCount(void) { return s_bad; }
uint16_t Protocol_GetRejectedCount(void) { return s_rejected; }
uint8_t Protocol_GetLastCommand(void) { return s_last_command; }


/* One bounded, rate-limited snapshot. SAMPLE_TIME terminates the group; millis wraps. */
static void Protocol_SendSample(void)
{
    float left, right;
    uint16_t l, r;
    uint32_t stamp = Time_Millis();
    uint8_t data[4];
    Protocol_SendStatus();
    Chassis_GetTargetSpeed(&left, &right);
    l = (uint16_t)left; r = (uint16_t)right;
    data[0]=(uint8_t)l; data[1]=(uint8_t)(l>>8); data[2]=(uint8_t)r; data[3]=(uint8_t)(r>>8);
    Protocol_Send(PROTOCOL_SAMPLE_TARGETS, data);
    Chassis_GetDuty(&l, &r);
    data[0]=(uint8_t)l; data[1]=(uint8_t)(l>>8); data[2]=(uint8_t)r; data[3]=(uint8_t)(r>>8);
    Protocol_Send(PROTOCOL_SAMPLE_DUTY, data);
    data[0]=(uint8_t)stamp; data[1]=(uint8_t)(stamp>>8); data[2]=(uint8_t)(stamp>>16); data[3]=(uint8_t)(stamp>>24);
    Protocol_Send(PROTOCOL_SAMPLE_TIME, data);
}
