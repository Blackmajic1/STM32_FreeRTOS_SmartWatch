#include "main.h"
#include "Delay.h"
#include "cmsis_os.h"

/**
  * @brief  微秒级延时 (CPU 阻塞方式)
  * @param  us: 延时时长
  * @retval 无
  * @note   使用简单的循环实现，避免操作 SysTick 寄存器
  */
// 替换现有的 Delay_us
void Delay_us(uint32_t us)
{
    // 在 72MHz 和 Keil 默认的 -O0 编译环境下，
    // 循环一次大概消耗 8~9 个 CPU 周期。72M / 8M = 9。
    uint32_t delay = us * (SystemCoreClock / 8000000); 
    while(delay--);
}
/**
  * @brief  毫秒级延时
  * @param  ms: 延时时长
  * @retval 无
  */
void Delay_ms(uint32_t ms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        osDelay(ms);
    }
    else
    {
        HAL_Delay(ms);
    }
}

/**
  * @brief  秒级延时
  * @param  s: 延时时长
  * @retval 无
  */
void Delay_s(uint32_t s)
{
    Delay_ms(s * 1000);
}

