#include "stm32f10x.h"
#include "timebase.h"
#include "chassis.h"
#include "protocol.h"
#include "app_config.h"

/* 上电停；串口明确定义START后才允许新轮速目标。 */
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Time_Init();
    Chassis_Init();
    Protocol_Init();
#if HARDWARE_WATCHDOG_ENABLE
    /* LSI典型40kHz /64，250计数约400ms；实际受LSI公差影响。
     * 只在控制任务后喂狗；主循环或时基卡死会复位并回到上电停车。 */
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(250u);
    IWDG_ReloadCounter();
    IWDG_Enable();
#endif
    while (1)
    {
        Protocol_Poll();
        if (Time_Flag10ms() != 0u)
        {
            Chassis_Task();
#if HARDWARE_WATCHDOG_ENABLE
            IWDG_ReloadCounter();
#endif
        }
        if (Time_Flag100ms() != 0u) { Protocol_SendStatus(); }
    }
}
