#include "DHT11.h"
#include "Delay.h"

/* ===== FreeRTOS 互斥与临界区 ===== */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// DHT11 GPIO 配置 (使用 PA2)
#define DHT11_PORT GPIOA
#define DHT11_PIN  GPIO_PIN_2

// 切换 PA2 为输出模式 (推挽输出)
static void DHT11_IO_OUT(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = DHT11_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

// 切换 PA2 为输入模式 (上拉输入)
static void DHT11_IO_IN(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = DHT11_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

#define DHT11_DQ_OUT(x) HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, (GPIO_PinState)x)
#define DHT11_DQ_IN    HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN)

void DHT11_Init(void)
{
    // GPIO 时钟已在 MX_GPIO_Init 中开启
    DHT11_IO_OUT();
    DHT11_DQ_OUT(1);
}


// 复位DHT11
void DHT11_Rst(void)
{
    DHT11_IO_OUT();
    DHT11_DQ_OUT(0);
    Delay_ms(20);
    DHT11_DQ_OUT(1);
    Delay_us(30);
}

// 等待DHT11回应
uint8_t DHT11_Check(void)
{
    uint8_t retry=0;
    DHT11_IO_IN();
    while (DHT11_DQ_IN && retry<100) {retry++; Delay_us(1);}
    if(retry>=100) return 1; else retry=0;
    while (!DHT11_DQ_IN && retry<100) {retry++; Delay_us(1);}
    if(retry>=100) return 1;
    return 0;
}

uint8_t DHT11_Read_Bit(void)
{
    uint8_t retry=0;
    while(DHT11_DQ_IN && retry<100) {retry++; Delay_us(1);}
    retry=0;
    while(!DHT11_DQ_IN && retry<100) {retry++; Delay_us(1);}
    Delay_us(40); // 等待40us后判断电平
    if(DHT11_DQ_IN) return 1; else return 0;
}

uint8_t DHT11_Read_Byte(void)
{
    uint8_t i, dat=0;
    for (i=0; i<8; i++)
    {
        dat <<= 1;
        dat |= DHT11_Read_Bit();
    }
    return dat;
}

/* ===================================================================== */
/* ======================= RTOS 缓存层 ================================= */
/* ===================================================================== */

static SemaphoreHandle_t s_dht_mutex = NULL;
static uint8_t s_temp = 0;
static uint8_t s_humi = 0;
static uint8_t s_valid = 0;

void DHT11_CacheInit(void)
{
    if (s_dht_mutex == NULL)
    {
        s_dht_mutex = xSemaphoreCreateMutex();
    }
    s_valid = 0;
}

/* 读一次 DHT11 并更新缓存（⚠️已修复：返回1代表成功，0代表失败） */
uint8_t DHT11_CacheUpdate(void)
{
    uint8_t buf[5];
    uint8_t t = 0, h = 0;
    uint8_t ret = 0; // 默认 0 为失败，完美契合 main.c 的判定逻辑

    /* 最多重试 3 次 */
    for (uint8_t attempt = 0; attempt < 3; attempt++)
    {
        /* 1) 复位阶段：耗时较长，不要关中断 */
        DHT11_Rst();

        /* 2) 微秒读时序阶段：使用 FreeRTOS 官方临界区保护，替换粗暴的汇编关中断 */
        taskENTER_CRITICAL(); 

        if (DHT11_Check() == 0)
        {
            for (uint8_t i = 0; i < 5; i++)
            {
                buf[i] = DHT11_Read_Byte();
            }

            taskEXIT_CRITICAL(); // 读完立刻退出临界区，恢复系统心跳

            /* 校验数据 */
            if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) == buf[4])
            {
                h = buf[0];
                t = buf[2];
                ret = 1; // 校验通过，设为 1 (成功)
                break;   // 成功就跳出重试循环
            }
        }
        else
        {
            taskEXIT_CRITICAL(); // 就算 Check 失败，也要记得退出临界区
        }

        /* 失败后给传感器一点恢复时间再试 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* 3) 更新缓存并上锁保护 */
    if (ret == 1)
    {
        if (s_dht_mutex != NULL)
        {
            (void)xSemaphoreTake(s_dht_mutex, portMAX_DELAY);
            s_temp = t;
            s_humi = h;
            s_valid = 1;
            (void)xSemaphoreGive(s_dht_mutex);
        }
        else
        {
            s_temp = t;
            s_humi = h;
            s_valid = 1;
        }
    }

    return ret; // 成功返回 1，失败返回 0
}

/* 从缓存取数据：返回1表示数据有效，0表示还没成功采样过 */
uint8_t DHT11_CacheGet(uint8_t *temp, uint8_t *humi)
{
    if (temp == NULL || humi == NULL) return 0;

    if (s_dht_mutex != NULL)
    {
        if (xSemaphoreTake(s_dht_mutex, pdMS_TO_TICKS(5)) == pdPASS)
        {
            *temp = s_temp;
            *humi = s_humi;
            uint8_t v = s_valid;
            (void)xSemaphoreGive(s_dht_mutex);
            return v;
        }
        return 0;
    }
    else
    {
        *temp = s_temp;
        *humi = s_humi;
        return s_valid;
    }
}