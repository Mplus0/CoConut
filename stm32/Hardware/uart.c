#include "uart.h"
#include "board_config.h"
#include "timebase.h"

/* 复用原link.c的接收环形缓冲、GPIO/USART初始化和中断。
 * 不解析视觉、语音或运动命令。 */
#define UART_RX_RING    64u

static volatile uint8_t  s_ring[UART_RX_RING];   /* 64 字节的环：中断往里塞，主循环往外掏 */
static volatile uint16_t s_head = 0u;            /* 写指针，只有串口中断改 */
static volatile uint16_t s_tail = 0u;            /* 读指针，只有主循环改 */

static volatile uint16_t s_overflow = 0u;        /* 缓冲满被丢掉的字节数，调试用 */
static volatile uint16_t s_bad      = 0u;        /* 坏帧/坏字节计数，调试用 */

/**
  * 函    数：Uart_RingPush
  * 功    能：塞一个字节进环形缓冲（串口中断里调用）
  * 参    数：Byte 收到的字节
  * 返 回 值：无
  * 注意事项：满了就丢，绝不在中断里等待。慢慢丢一个字节最多导致一帧解析失败，
  *           阻塞等待则会把整个系统卡死
  */
static void Uart_RingPush(uint8_t Byte)
{
    uint16_t Next;

    Next = (uint16_t)((s_head + 1u) % UART_RX_RING);   /* 下一个写位置（% 让指针绕回 0） */

    if (Next == s_tail)
    {
        s_overflow++;      /* 写指针追上读指针 = 满了 */
        return;
    }

    s_ring[s_head] = Byte;
    s_head = Next;
}

/**
  * 函    数：Uart_ReadByte
  * 功    能：从环形缓冲取一个字节（主循环里调用）
  * 参    数：Byte 输出指针
  * 返 回 值：1 = 取到了；0 = 缓冲空了
  */
uint8_t Uart_ReadByte(uint8_t *Byte)
{
    if (s_tail == s_head)          /* 读指针追上写指针 = 空 */
    {
        return 0u;
    }

    *Byte  = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1u) % UART_RX_RING);
    return 1u;
}


void Uart_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    s_head = s_tail = s_overflow = s_bad = 0u;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = TX 复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = UART_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(UART_GPIO_PORT, &GPIO_InitStructure);

    /* PA10 = RX 上拉输入（上拉可以在对方没接好时避免悬空读到乱跳的电平） */
    GPIO_InitStructure.GPIO_Pin  = UART_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(UART_GPIO_PORT, &GPIO_InitStructure);

    /* 115200 8N1，与X3或PC台架工具一致。 */
    USART_StructInit(&USART_InitStructure);
    USART_InitStructure.USART_BaudRate            = UART_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(UART_USART, &USART_InitStructure);

    /* 只开"收到一个字节"中断（RXNE）。发送不用中断，靠轮询等 TXE 就够了 */
    USART_ITConfig(UART_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(UART_USART, ENABLE);

    /* 串口中断抢占优先级 1：比 1ms 时基（2）更急，避免收字节被打断太久而丢数据 */
    NVIC_InitStructure.NVIC_IRQChannel                   = UART_USART_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}


uint8_t Uart_WriteByte(uint8_t byte)
{
    uint32_t start = Time_Millis();
    while (USART_GetFlagStatus(UART_USART, USART_FLAG_TXE) == RESET)
    {
        if ((uint32_t)(Time_Millis() - start) >= 5u) { return 0u; }
    }
    USART_SendData(UART_USART, byte);
    return 1u;
}

uint16_t Uart_GetOverflowCount(void) { return s_overflow; }
uint16_t Uart_GetErrorCount(void) { return s_bad; }

void USART1_IRQHandler(void)
{
    /* 溢出错误必须读 DR 才能清，否则会一直进中断把主循环饿死。
     * ORE 出现说明主循环太久没来取数据（或对面发太快），记录并丢弃 */
    if (USART_GetFlagStatus(UART_USART, USART_FLAG_ORE) != RESET ||
        USART_GetFlagStatus(UART_USART, USART_FLAG_FE) != RESET ||
        USART_GetFlagStatus(UART_USART, USART_FLAG_NE) != RESET ||
        USART_GetFlagStatus(UART_USART, USART_FLAG_PE) != RESET)
    {
        (void)USART_ReceiveData(UART_USART);
        s_bad++;
        return;
    }

    if (USART_GetITStatus(UART_USART, USART_IT_RXNE) != RESET)
    {
        Uart_RingPush((uint8_t)USART_ReceiveData(UART_USART));   /* 读出字节 -> 入环 */
        /* 读 DR 已经清了 RXNE，不需要再 USART_ClearITPendingBit */
    }
}
