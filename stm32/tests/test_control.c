/* 编译真实App代码，替换时间、串口、电机和编码器；不模拟机械动力学。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "chassis.h"
#include "protocol.h"
#include "app_config.h"
#include "board_config.h"

static uint32_t now;
static int16_t motor_a, motor_b, enc_a, enc_b;
static uint8_t rx[4096], tx[1024];
static unsigned rx_head, rx_tail, tx_count;
static uint16_t uart_errors, uart_overflow;
static uint8_t tx_fail;
uint32_t Time_Millis(void) { return now; }
void Motor_Init(void) { motor_a = motor_b = 0; }
void Motor_Stop(void) { motor_a = motor_b = 0; }
void Motor_SetDuty(int16_t a, int16_t b)
{
    assert(a >= 0 && a <= MOTOR_PWM_MAX && b >= 0 && b <= MOTOR_PWM_MAX);
    motor_a = a; motor_b = b;
}
void Encoder_Init(void) { enc_a = enc_b = 0; }
int16_t Encoder_GetDelta(uint8_t id) { return id == 0 ? enc_a : enc_b; }
void Uart_Init(void) { rx_head = rx_tail = tx_count = 0; uart_errors = uart_overflow = 0; tx_fail = 0; }
uint8_t Uart_ReadByte(uint8_t *byte)
{
    if (rx_tail == rx_head) { rx_tail = rx_head = 0; return 0; }
    *byte = rx[rx_tail++]; return 1;
}
uint8_t Uart_WriteByte(uint8_t byte) { if(tx_fail)return 0; assert(tx_count < sizeof(tx)); tx[tx_count++] = byte; return 1; }
uint16_t Uart_GetErrorCount(void) { return uart_errors; }
uint16_t Uart_GetOverflowCount(void) { return uart_overflow; }
static void reset(void) { now = 0; Chassis_Init(); Protocol_Init(); }
static void step(void) { now += 10; Chassis_Task(); }
static void append(const uint8_t *bytes, unsigned count)
{
    assert(rx_head + count < sizeof(rx)); memcpy(rx+rx_head, bytes, count); rx_head += count;
}
static void packet(uint8_t type, const uint8_t data[4], uint8_t out[9])
{
    unsigned i; out[0]=0xAA; out[1]=0x55; out[2]=type; out[7]=type; out[8]=0x0D;
    for(i=0;i<4;i++){out[3+i]=data[i];out[7]^=data[i];}
}
static void command(uint8_t cmd)
{
    uint8_t out[9], data[4]={cmd,0,0,0}; packet(PROTOCOL_COMMAND,data,out);append(out,9);Protocol_Poll();
}
static void targets(int16_t left,int16_t right)
{
    uint16_t l=(uint16_t)left,r=(uint16_t)right;
    uint8_t out[9],data[4]={(uint8_t)l,(uint8_t)(l>>8),(uint8_t)r,(uint8_t)(r>>8)};
    packet(PROTOCOL_TARGETS,data,out);append(out,9);Protocol_Poll();
}

static void test_idle_start_and_mapping(void)
{
    float left,right;
    reset();targets(80,0);step();assert(Chassis_GetState()==CHASSIS_IDLE&&motor_a==0&&motor_b==0);
    command(PROTOCOL_START);assert(Chassis_GetState()==CHASSIS_RUN);
    step();assert(motor_a==0&&motor_b==0); /* START清除旧目标 */
    targets(80,0);step();Chassis_GetTargetSpeed(&left,&right);
    assert(fabsf(left-4.0f)<0.01f&&right==0);
#if MOTOR_SIDE_SWAP
    assert(motor_a==0&&motor_b>0);
#else
    assert(motor_a>0&&motor_b==0);
#endif
    enc_a=10;enc_b=0;step();Chassis_GetSpeed(&left,&right);
#if MOTOR_SIDE_SWAP
    assert(left==0&&right>0);
#else
    assert(left>0&&right==0);
#endif
    Chassis_Stop();assert(motor_a==0&&motor_b==0&&Chassis_GetState()==CHASSIS_IDLE);
    assert(!Chassis_SetTargetSpeed(80,80));
}
static void test_timeout_and_repeated_start(void)
{
    reset();command(PROTOCOL_START);targets(80,80);
    now=250;command(PROTOCOL_START);now=300;Chassis_Poll();
    assert(Chassis_GetFault()==CHASSIS_FAULT_TIMEOUT);
    assert(!Chassis_SetTargetSpeed(80,80));
    command(PROTOCOL_START);assert(Chassis_GetState()==CHASSIS_RUN&&Chassis_GetFault()==0);
    now+=301;assert(!Chassis_SetTargetSpeed(80,80));assert(Chassis_GetState()==CHASSIS_FAULT);
}
static void test_invalid_targets_do_not_renew(void)
{
    reset();command(PROTOCOL_START);targets(80,80);now=150;
    targets(-1,80);targets(501,80);assert(Protocol_GetRejectedCount()==2);
    now=300;Chassis_Poll();assert(Chassis_GetFault()==CHASSIS_FAULT_TIMEOUT);
}
static void test_stop_wins_in_batch(void)
{
    uint8_t out[9],stop[4]={2,0,0,0},start[4]={1,0,0,0},speed[4]={80,0,80,0};
    reset();command(PROTOCOL_START);targets(80,80);step();
    packet(PROTOCOL_COMMAND,stop,out);append(out,9);
    packet(PROTOCOL_COMMAND,start,out);append(out,9);
    packet(PROTOCOL_TARGETS,speed,out);append(out,9);Protocol_Poll();
    assert(Chassis_GetState()==CHASSIS_IDLE&&Protocol_GetLastCommand()==PROTOCOL_STOP);
    assert(motor_a==0&&motor_b==0);
}
static void test_split_noise_and_bad_frames(void)
{
    uint8_t out[9],data[4]={1,0,0,0},noise[4]={0x12,0xAA,0xAA,0x00};unsigned i;
    for(i=0;i<9;i++)
    {
        reset();packet(PROTOCOL_COMMAND,data,out);out[i]^=1;append(out,9);Protocol_Poll();
        assert(Chassis_GetState()==CHASSIS_IDLE);
        packet(PROTOCOL_COMMAND,data,out);append(out,9);Protocol_Poll();assert(Chassis_GetState()==CHASSIS_RUN);
    }
    reset();packet(PROTOCOL_COMMAND,data,out);append(noise,4);append(out,4);Protocol_Poll();
    assert(Chassis_GetState()==CHASSIS_IDLE);append(out+4,5);Protocol_Poll();assert(Chassis_GetState()==CHASSIS_RUN);
    reset();packet(PROTOCOL_COMMAND,data,out);append(out,4);Protocol_Poll();now=100;
    append(out+4,5);Protocol_Poll();assert(Chassis_GetState()==CHASSIS_IDLE);
    /* 正文帧头字节不能破坏后续帧重同步。 */
    {uint8_t payload[4]={0xAA,0x55,0x0D,0};packet(0x55,payload,out);append(out,9);Protocol_Poll();}
    command(PROTOCOL_START);assert(Chassis_GetState()==CHASSIS_RUN);
}
static void test_takeover_local_deadline(void)
{
    unsigned i;float before,after;
    reset();command(PROTOCOL_START);targets(100,100);
    for(i=0;i<20;i++){if(i%4==0)targets(100,100);step();}
    command(PROTOCOL_TAKEOVER);assert(Chassis_GetState()==CHASSIS_STOPPING);
    Chassis_GetTargetSpeed(&before,0);
    command(PROTOCOL_START);targets(500,500);assert(Chassis_GetState()==CHASSIS_STOPPING);
    for(i=0;i<100;i++)step();
    Chassis_GetTargetSpeed(&after,0);assert(after<before&&Chassis_GetState()==CHASSIS_STOPPING);
    command(PROTOCOL_TAKEOVER); /* 不延长第一次接管期限 */
    for(i=0;i<160;i++)step();
    assert(Chassis_GetState()==CHASSIS_IDLE&&motor_a==0&&motor_b==0);
    targets(100,100);assert(Chassis_GetState()==CHASSIS_IDLE);
}
static void test_control_gap_and_wraparound(void)
{
    reset();command(PROTOCOL_START);targets(80,80);now=51;Chassis_Task();
    assert(Chassis_GetFault()==CHASSIS_FAULT_CONTROL);
    reset();now=0xFFFFFFF0u;command(PROTOCOL_START);targets(80,80);
    now=0x00000020u;Chassis_Poll();assert(Chassis_GetState()==CHASSIS_RUN);
    now=0x00000130u;Chassis_Poll();assert(Chassis_GetFault()==CHASSIS_FAULT_TIMEOUT);
}
static void test_uart_fault_and_status(void)
{
    unsigned i;uint8_t checksum;
    reset();command(PROTOCOL_START);targets(80,80);step();uart_errors++;
    Protocol_Poll();assert(Chassis_GetFault()==CHASSIS_FAULT_UART&&motor_a==0&&motor_b==0);
    Protocol_SendStatus();assert(tx_count==18);
    for(i=0;i<18;i+=9){assert(tx[i]==0xAA&&tx[i+1]==0x55&&tx[i+8]==0x0D);
      checksum=tx[i+2]^tx[i+3]^tx[i+4]^tx[i+5]^tx[i+6];assert(checksum==tx[i+7]);}
    assert(tx[12]==CHASSIS_FAULT&&tx[13]==CHASSIS_FAULT_UART);
    reset();command(PROTOCOL_START);uart_overflow++;Protocol_Poll();assert(Chassis_GetFault()==CHASSIS_FAULT_UART);
    reset();command(PROTOCOL_START);targets(80,80);step();tx_fail=1;Protocol_SendStatus();
    assert(Chassis_GetFault()==CHASSIS_FAULT_UART&&motor_a==0&&motor_b==0);
}
static void test_reverse_and_stall(void)
{
    unsigned i;
    reset();command(PROTOCOL_START);targets(100,100);
    enc_a=enc_b=-8;
    for(i=0;i<60&&Chassis_GetState()==CHASSIS_RUN;i++){if(i%4==0)targets(100,100);step();}
    assert(Chassis_GetFault()==CHASSIS_FAULT_ENCODER&&motor_a==0&&motor_b==0);
    reset();command(PROTOCOL_START);targets(100,100);
    for(i=0;i<160&&Chassis_GetState()==CHASSIS_RUN;i++){if(i%4==0)targets(100,100);step();}
    assert(Chassis_GetFault()==CHASSIS_FAULT_STALL&&motor_a==0&&motor_b==0);
}
static void pid_packet(uint8_t kind, uint8_t side, uint8_t coefficient, uint16_t value)
{
    uint8_t out[9], data[4] = {side, coefficient, (uint8_t)value, (uint8_t)(value >> 8)};
    packet(kind, data, out); append(out, 9); Protocol_Poll();
}
static void test_pid_tuning_and_snapshot(void)
{
    uint16_t value, left_duty, right_duty;
    unsigned i;
    uint8_t out[9], data[4] = {0,0,0,0};
    reset();
    assert(Chassis_GetPid(0,0,&value) && value == 2200u);
    pid_packet(PROTOCOL_PID_SET,0,0,4000);
    assert(tx_count == 9 && tx[2] == PROTOCOL_PID_ACK && tx[3] == 0 && tx[5] == 0xA0 && tx[6] == 0x0F);
    assert(Chassis_GetPid(0,0,&value) && value == 4000u);
    assert(Chassis_GetPid(1,0,&value) && value == 2200u);
    pid_packet(PROTOCOL_PID_GET,0,0,0); assert(tx[11] == PROTOCOL_PID_VALUE);
    for(i=0;i<3;i++)
    {
        pid_packet(PROTOCOL_PID_SET,1,(uint8_t)i,65535);
        assert(tx[tx_count-7] == PROTOCOL_PID_ERROR && tx[tx_count-3] == CHASSIS_PID_INVALID);
    }
    pid_packet(PROTOCOL_PID_SET,2,0,1000); assert(tx[tx_count-3] == CHASSIS_PID_INVALID);
    pid_packet(PROTOCOL_PID_GET,0,0,1); assert(tx[tx_count-7] == PROTOCOL_PID_ERROR);
    command(PROTOCOL_START);
    pid_packet(PROTOCOL_PID_SET,0,0,5000); assert(tx[tx_count-3] == CHASSIS_PID_NOT_STOPPED);
    assert(Chassis_GetPid(0,0,&value) && value == 4000u);
    targets(100,100);
    for(i=0;i<20;i++){if(i%4==0)targets(100,100);step();}
    Chassis_GetDuty(&left_duty,&right_duty); assert(left_duty > right_duty && right_duty > 0);
    tx_count=0; packet(PROTOCOL_SAMPLE,data,out); append(out,9); Protocol_Poll();
    assert(tx_count==45 && tx[20]==PROTOCOL_SAMPLE_TARGETS && tx[29]==PROTOCOL_SAMPLE_DUTY && tx[38]==PROTOCOL_SAMPLE_TIME);
    assert(((uint16_t)tx[30]|((uint16_t)tx[31]<<8)) == left_duty);
    append(out,9); Protocol_Poll(); assert(tx_count==45); /* limited to 25Hz */
    now+=40; append(out,9); Protocol_Poll(); assert(tx_count==90);
    Chassis_Stop(); Chassis_GetDuty(&left_duty,&right_duty); assert(left_duty==0 && right_duty==0);
    command(PROTOCOL_START); assert(Chassis_GetPid(0,0,&value) && value==4000u);
    Chassis_TripFault(CHASSIS_FAULT_UART);
    assert(Chassis_SetPid(0,0,3000) == CHASSIS_PID_NOT_STOPPED);
    reset(); assert(Chassis_GetPid(0,0,&value) && value==2200u); /* reset restores defaults */
    command(PROTOCOL_START); enc_a=enc_b=8; step(); Chassis_Stop();
    assert(Chassis_SetPid(0,0,3000) == CHASSIS_PID_NOT_STOPPED); /* wheels coasting */
    reset(); pid_packet(PROTOCOL_PID_SET,0,1,50000); assert(Chassis_GetPid(0,1,&value) && value==50000);
    tx_fail=1; pid_packet(PROTOCOL_PID_GET,0,0,0); assert(Chassis_GetFault()==CHASSIS_FAULT_UART);
}
int main(void)
{
    test_idle_start_and_mapping();test_timeout_and_repeated_start();test_invalid_targets_do_not_renew();
    test_stop_wins_in_batch();test_split_noise_and_bad_frames();test_takeover_local_deadline();
    test_control_gap_and_wraparound();test_uart_fault_and_status();test_reverse_and_stall();
    test_pid_tuning_and_snapshot();
    puts("PASS: 10 groups, real chassis/protocol/PID with fake hardware");return 0;
}
