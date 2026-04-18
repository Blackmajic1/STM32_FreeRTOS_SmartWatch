/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "OLED.h"  
#include "usart.h"    
#include <string.h>   
#include <stdio.h>    
#include <math.h>     
#include "DHT11.h"
#include "MPU6050.h"
#include "rtc.h"
#include "iwdg.h"   
#include "OLED_Data.h"
// --- WiFi 配置 ---
#define WIFI_SSID "WSM"
#define WIFI_PWD  "123456798"

// --- 巴法云 IoT 配置 ---
#define BEMFA_UID "686d512a3c5c77121b15ce20afc7c72a"
#define BEMFA_TOPIC "kPwT9ljkh004"

// 数据结构体
typedef struct {
    uint8_t temperature;
    uint8_t humidity;
    int16_t accel_x; 
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} SmartWatchData_t;

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
volatile uint32_t last_active_time = 0;  // 记录最后一次活跃的时间
uint8_t is_screen_off = 0;      // 屏幕状态标志位
SmartWatchData_t my_watch_data = {0};  
// ====== 1. 系统与传感器全局变量 ======

uint32_t step_count = 0;        // 计步器数据

// ====== 2. 串口网络接收全局变量 ======
char net_tips[32] = "System Boot...";
uint8_t rx_data;
uint16_t rx_index = 0;
char rx_buffer[1024];

// ====== 3. 看门狗全局句柄 ======
extern IWDG_HandleTypeDef hiwdg;

#define KEY_NONE   0
#define KEY_LEFT   1
#define KEY_RIGHT  2
#define KEY_ENTER  3
uint8_t key_event = KEY_NONE;
typedef enum {
    PAGE_MAIN = 0,      
    PAGE_MENU,          
		PAGE_ALARM_SET,    // 闹钟设置页面
    PAGE_APP_STOPWATCH, 
    PAGE_APP_ENV,       
    PAGE_APP_MOTION,    
    PAGE_APP_SYS,       
    PAGE_MAX
} UI_Page_t;

UI_Page_t current_ui_state = PAGE_MAIN;
uint8_t menu_select_index = 0;

// ====== 5. 秒表全局变量 ======
uint8_t stopwatch_running = 0;
uint32_t stopwatch_start_tick = 0;
uint32_t stopwatch_elapsed_ms = 0;

/* 2. 闹钟相关变量 */
uint8_t alarm_h = 7, alarm_m = 30; // 默认闹钟 07:30
uint8_t alarm_select = 0;          // 0:调时, 1:调分, 2:确认
uint8_t is_alarm_active = 0;       // 闹钟开关
uint8_t is_alarming = 0;   // 闹钟触发标志位
// 4. 新增一个闹钟的小图标 (16x16 铃铛)
const uint8_t ICON_ALM[] = {0x00,0x00,0x38,0x44,0x44,0x44,0x82,0x82,0x82,0x82,0x82,0x44,0x7C,0x00,0x00,0x00,
                            0x00,0x00,0x00,0x00,0x00,0x08,0x10,0x10,0x10,0x10,0x08,0x00,0x00,0x00,0x00,0x00};
// 5. 绘制四角正方形选中框的函数 (极客科技感)
void OLED_DrawSelectionBox(uint8_t x, uint8_t y, uint8_t w, uint8_t h) {
    // 左上角
    OLED_DrawLine(x, y, x + 4, y);
    OLED_DrawLine(x, y, x, y + 4);
    // 右上角
    OLED_DrawLine(x + w, y, x + w - 4, y);
    OLED_DrawLine(x + w, y, x + w, y + 4);
    // 左下角
    OLED_DrawLine(x, y + h, x + 4, y + h);
    OLED_DrawLine(x, y + h, x, y + h - 4);
    // 右下角
    OLED_DrawLine(x + w, y + h, x + w - 4, y + h);
    OLED_DrawLine(x + w, y + h, x + w, y + h - 4);
}
typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT,
    KEY_EVENT_LONG
} Key_Event_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId Task_LEDHandle;
osThreadId Task_SensorHandle;
osThreadId Task_DisplayHandle;
osMessageQId Queue_DataHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartTask_LED(void const * argument);
void StartTask_Sensor(void const * argument);
void StartTask_Display(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of Queue_Data */
  osMessageQDef(Queue_Data, 16, uint32_t);
  Queue_DataHandle = osMessageCreate(osMessageQ(Queue_Data), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of Task_LED */
  osThreadDef(Task_LED, StartTask_LED, osPriorityNormal, 0, 128);
  Task_LEDHandle = osThreadCreate(osThread(Task_LED), NULL);

  /* definition and creation of Task_Sensor */
  osThreadDef(Task_Sensor, StartTask_Sensor, osPriorityIdle, 0, 128);
  Task_SensorHandle = osThreadCreate(osThread(Task_Sensor), NULL);

  /* definition and creation of Task_Display */
  osThreadDef(Task_Display, StartTask_Display, osPriorityIdle, 0, 256);
  Task_DisplayHandle = osThreadCreate(osThread(Task_Display), NULL);

  /* USER CODE BEGIN RTOS_THREADS */

  /* add threads, ... */
	// 人工创建网络任务 (分配 512 字的栈内存，处理字符串足够了)
  void StartTask_Network(void const * argument); // 声明函数
  osThreadId Task_NetworkHandle;
  osThreadDef(Task_Network, StartTask_Network, osPriorityNormal, 0, 512);
  Task_NetworkHandle = osThreadCreate(osThread(Task_Network), NULL);
	// 【新增】：这叫“强制类型转换消除警告法”，告诉编译器“我已经用过它了”，让它闭嘴。
  (void)Task_NetworkHandle;
	
	// --- 【核心修复】：注册并启动按键扫描任务 ---
  extern void StartTask_Key(void const * argument);
  osThreadId Task_KeyHandle;
  // 分配 128 字内存，优先级设为 Normal
  osThreadDef(Task_Key, StartTask_Key, osPriorityNormal, 0, 128);
  Task_KeyHandle = osThreadCreate(osThread(Task_Key), NULL);
  (void)Task_KeyHandle;
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartTask_LED */
/**
  * @brief  Function implementing the Task_LED thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask_LED */
void StartTask_LED(void const * argument)
{
  /* USER CODE BEGIN StartTask_LED */
/* Infinite loop */
  for(;;)
  {
     // 检查闹钟状态 (需确保 is_alarming 是全局变量)
      if (is_alarming) {
          // 闹钟触发：蓝灯每 250ms 翻转一次，实现极客风爆闪！
          HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
          osDelay(250); 
      } else {
          // 平常状态：蓝灯常亮 (PC13 低电平亮，设为 RESET)
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
          osDelay(500); // 没闹钟的时候，睡半秒钟再检查，绝不抢占 CPU
      }
  }
  /* USER CODE END StartTask_LED */
}

/* USER CODE BEGIN Header_StartTask_Sensor */
/**
* @brief Function implementing the Task_Sensor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask_Sensor */
void StartTask_Sensor(void const * argument)
{
  /* USER CODE BEGIN StartTask_Sensor */
  osDelay(500);
  
  // 1. 硬件外设与计步缓存初始化
  DHT11_Init();
  DHT11_CacheInit();
  MPU6050_Init();
  
  // 从备份寄存器 BKP_DR1 读取历史步数，实现断电不丢步
  step_count = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);
  
  static uint8_t step_flag = 0;
  static uint32_t last_step_time = 0;

  for(;;)
  {
			SmartWatchData_t my_watch_data;
      // 2. 温湿度读取 (缓存机制)
      DHT11_CacheUpdate(); 
      DHT11_CacheGet(&my_watch_data.temperature, &my_watch_data.humidity);

   // 3. 姿态传感器读取 (加速度与陀螺仪)
      MPU6050_GetData(&my_watch_data.accel_x, &my_watch_data.accel_y, &my_watch_data.accel_z,
                      &my_watch_data.gyro_x,  &my_watch_data.gyro_y,  &my_watch_data.gyro_z);
      
      float ax = my_watch_data.accel_x;
      float ay = my_watch_data.accel_y;
      float az = my_watch_data.accel_z;
      float mag = sqrt(ax*ax + ay*ay + az*az);
      uint32_t current_time = xTaskGetTickCount();

      // ================= 【核心修复：高灵敏独立唤醒】 =================
      // 静止基准是 1900。只要稍微偏离静止状态 (比如大于 2100，或小于 1700)，
      // 不管算不算一步，立刻点亮屏幕！
      if (mag > 2300 || mag < 1700) {
          last_active_time = current_time; 
      }
      // ================================================================
      
      // --- 终极精准计步算法 (严格过滤，防止误判) ---
      if (mag > 2400 && step_flag == 0 && (current_time - last_step_time > 300))
      {
          step_count++;
          step_flag = 1;
          last_step_time = current_time;
          HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, step_count);
      }
      else if (mag < 2000)
      {
          step_flag = 0;
      }

// 4. 将最新数据包推送到显示队列 (队列满则直接丢弃，绝不死等！)
      osMessagePut(Queue_DataHandle, (uint32_t)&my_watch_data, 0); // <--- 这里改成 0
      

      osDelay(50); // 采样率控制在 20Hz 左右
  }
  /* USER CODE END StartTask_Sensor */
}

/* USER CODE BEGIN Header_StartTask_Display */
/** 
* @brief Function implementing the Task_Display thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask_Display */

void StartTask_Display(void const * argument)
{
  /* USER CODE BEGIN StartTask_Display */
    OLED_Init();
    OLED_ShowString(0, 0, "System Boot...", OLED_8X16);
    OLED_Update(); 
    osDelay(1000);

    osEvent event;
    SmartWatchData_t *received_data = &my_watch_data;
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
  
    // 菜单加入了 ALARM，总数变为 6 个
    char *menu_names[] = {"STOPWATCH", "ENVIRONMENT", "MOTION", "SYSTEM", "ALARM", "RETURN"};
    const uint8_t* menu_icons_img[] = {ICON_SW, ICON_ENV, ICON_MOT, ICON_SYS, ICON_ALM, ICON_RTN};
    uint8_t menu_count = 6;

    // 动画核心变量
    float current_anim_index = 0.0f; 
    float target_anim_index = 0.0f;  

    for(;;)
    {       
			  // 1. 获取传感器数据
        event = osMessageGet(Queue_DataHandle, 10);
        if(event.status == osEventMessage) {
            received_data = (SmartWatchData_t *)event.value.v;
        } 
			// ====== 企业级电源管理：无操作 30 秒后自动息屏 ======
        if ((xTaskGetTickCount() - last_active_time) > 30000) { 
            // 超过 10 秒没动静
            if (!is_screen_off) {
                OLED_WriteCommand(0xAE); // 关屏幕 (功耗瞬间降至极低)
                is_screen_off = 1;
            }
            
            // 喂狗保命，并放慢刷新率让出 CPU (假休眠)
            if (hiwdg.Instance == IWDG) HAL_IWDG_Refresh(&hiwdg);
            osDelay(200); // 息屏状态下不需要 40 帧刷新，200ms 醒一次就够了
            continue;     // 跳过后面的所有 UI 渲染，极大地节省 CPU 算力和电量！
        } 
        else {
            // 10 秒内有操作，保持屏幕唤醒
            if (is_screen_off) {
                OLED_WriteCommand(0xAF); // 开屏幕
                is_screen_off = 0;
            }
        }
        // ===================================================
				// === 【核心修复：防空指针崩溃】 ===
        // 只有当网络任务把看门狗成功初始化 (Instance被赋值) 之后，才允许喂狗！
        if (hiwdg.Instance == IWDG) {
            HAL_IWDG_Refresh(&hiwdg); 
        }

        // 2. 核心状态机调度 (适配三按键)
        if (key_event != KEY_NONE)
        {
            switch (current_ui_state) {
                case PAGE_MAIN:
                    if (key_event == KEY_ENTER) {
                        current_ui_state = PAGE_MENU;
                        target_anim_index = (float)menu_select_index;
                        current_anim_index = target_anim_index; 
                    }
                    break;

                case PAGE_MENU:
                    if (key_event == KEY_RIGHT) {
                        menu_select_index = (menu_select_index + 1) % menu_count;
                        target_anim_index += 1.0f; 
                    } 
                    else if (key_event == KEY_LEFT) {
                        menu_select_index = (menu_select_index - 1 + menu_count) % menu_count;
                        target_anim_index -= 1.0f; 
                    }
                    else if (key_event == KEY_ENTER) {
                        if (menu_select_index == 5) { // 选中了 RETURN
                            current_ui_state = PAGE_MAIN;
                            menu_select_index = 0;
                        } 
                        else if (menu_select_index == 4) { // 选中了 ALARM
                            current_ui_state = PAGE_ALARM_SET;
                            alarm_select = 0;
                        }
                        else {
                            current_ui_state = (UI_Page_t)(PAGE_APP_STOPWATCH + menu_select_index);
                        }
                    }
                    break;

                case PAGE_ALARM_SET:
                    // 闹钟专属按键逻辑
                    if (key_event == KEY_RIGHT) {
                        if(alarm_select == 0) alarm_h = (alarm_h + 1) % 24;
                        else if(alarm_select == 1) alarm_m = (alarm_m + 1) % 60;
                    }
                    else if (key_event == KEY_LEFT) {
                        if(alarm_select == 0) alarm_h = (alarm_h - 1 + 24) % 24;
                        else if(alarm_select == 1) alarm_m = (alarm_m - 1 + 60) % 60;
                    }
                    else if (key_event == KEY_ENTER) {
                        alarm_select++;
                        if (alarm_select > 2) {
                            current_ui_state = PAGE_MAIN; // 保存并退回桌面
                        }
                    }
                    break;

                case PAGE_APP_STOPWATCH:
                    if (key_event == KEY_ENTER) {
                        stopwatch_running = !stopwatch_running;
                        if (stopwatch_running) stopwatch_start_tick = xTaskGetTickCount() - stopwatch_elapsed_ms;
                    }
                    else if (key_event == KEY_LEFT) {
                        stopwatch_elapsed_ms = 0; stopwatch_running = 0; // 左键清零
                    }
                    else if (key_event == KEY_RIGHT) {
                        current_ui_state = PAGE_MENU; // 右键返回
                    }
                    break;

                default: // 其他 APP 页面，按确认或右键返回
                    if (key_event == KEY_ENTER || key_event == KEY_RIGHT) {
                        current_ui_state = PAGE_MENU;
                    }
                    break;
            }
            key_event = KEY_NONE; 
        }

        // 3. 秒表更新
        if (stopwatch_running) stopwatch_elapsed_ms = xTaskGetTickCount() - stopwatch_start_tick;

        // 4. 闹钟触发逻辑 (无蜂鸣器，使用屏幕高频反色闪烁替代震动)
        HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
        HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
        
        if (sTime.Hours == alarm_h && sTime.Minutes == alarm_m && sTime.Seconds < 15) {
            is_alarming = 1; // 响铃15秒
        } else {
            is_alarming = 0;
        }

        // 5. 渲染页面
        OLED_Clear();
        switch (current_ui_state) 
        {
            case PAGE_MAIN:			
                OLED_Printf(0, 0, OLED_6X8, "%02d/%02d/%02d", sDate.Year, sDate.Month, sDate.Date);
                OLED_ShowString(80, 0, net_tips, OLED_6X8);
                OLED_Printf(16, 16, OLED_12X24, "%02d:%02d:%02d", sTime.Hours, sTime.Minutes, sTime.Seconds);
                OLED_Printf(28, 48, OLED_8X16, "Steps: %d", step_count);
                break;

            case PAGE_MENU:
                current_anim_index = current_anim_index + (target_anim_index - current_anim_index) * 0.45f;
                // 渲染无限滚动画卷
                for (int i = 0; i < menu_count; i++) {
                    float distance = (float)i - current_anim_index;
                    // 空间折叠 (保证首尾相连)
                    while (distance > (menu_count/2.0f))  distance -= menu_count;
                    while (distance < -(menu_count/2.0f)) distance += menu_count;

                    int draw_x = 56 + (int)(distance * 45.0f);
                    if (draw_x > -16 && draw_x < 128) {
                        OLED_ShowImage(draw_x, 16, 16, 16, menu_icons_img[i]); 
                    }
                }
                
                // 【精细化UI】在中心图标位置画一个科技感的四角边框
                OLED_DrawSelectionBox(54, 14, 20, 20);

                OLED_ShowString((128 - strlen(menu_names[menu_select_index]) * 8) / 2, 48, menu_names[menu_select_index], OLED_8X16); 
                break;

            case PAGE_ALARM_SET:
                OLED_ShowString(28, 0, "ALARM SETUP", OLED_8X16);
                OLED_Printf(30, 24, OLED_12X24, "%02d:%02d", alarm_h, alarm_m);
                // 绘制当前修改项的指示下划线
                if(alarm_select == 0) OLED_DrawLine(30, 48, 52, 48);
                if(alarm_select == 1) OLED_DrawLine(66, 48, 88, 48);
                if(alarm_select == 2) OLED_ShowString(40, 50, "[ SAVE ]", OLED_8X16);
                break;

            case PAGE_APP_STOPWATCH:
                {
                    uint32_t total_s = stopwatch_elapsed_ms / 1000;
                    OLED_ShowImage(56, 2, 16, 16, ICON_SW); 
                    OLED_Printf(12, 20, OLED_12X24, "%02d:%02d.%03d", total_s / 60, total_s % 60, stopwatch_elapsed_ms % 1000);
                }
                OLED_ShowString(28, 48, "STOPWATCH", OLED_8X16);
                break;

            case PAGE_APP_ENV:
                OLED_ShowImage(8, 20, 16, 16, ICON_ENV); 
                OLED_Printf(32, 16, OLED_8X16, "Temp: %d C", received_data->temperature);
                OLED_Printf(32, 32, OLED_8X16, "Humi: %d %%", received_data->humidity);
                OLED_ShowString(20, 48, "ENVIRONMENT", OLED_8X16);
                break;

            case PAGE_APP_SYS:
                OLED_ShowImage(56, 2, 16, 16, ICON_SYS);
                // 【企业级监控】：高水位线检测！如果这个数值掉到 10 以内，说明系统随时会崩溃
                OLED_Printf(0, 20, OLED_6X8, "Stack Left:%lu W", uxTaskGetStackHighWaterMark(NULL));
                OLED_Printf(0, 32, OLED_6X8, "Heap: %d B", xPortGetFreeHeapSize());
                OLED_ShowString(40, 48, "SYSTEM", OLED_8X16);
                break;
                
            default: break;
        }
				// 2. 【屏幕视觉反馈】
        if (is_alarming) {
            // 闹钟状态：仅屏幕闪烁！(250ms切换一次)
            if (xTaskGetTickCount() % 500 < 250) {
                OLED_WriteCommand(0xAE); // 关屏幕
            } else {
                OLED_WriteCommand(0xAF); // 开屏幕
            }
        } else {
            // 正常状态：屏幕常亮！
            OLED_WriteCommand(0xAF); // 确保屏幕常亮
        }

        OLED_Update();
        osDelay(25);
    }
  /* USER CODE END StartTask_Display */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

// ================= 辅助函数：发送 AT 指令 =================
uint8_t ESP8266_SendCmd(char *cmd, char *ack, uint32_t timeout)
{
    rx_index = 0; 
    memset(rx_buffer, 0, sizeof(rx_buffer));
    
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd, strlen(cmd), HAL_MAX_DELAY);
    
    uint32_t start_time = HAL_GetTick();
    while (HAL_GetTick() - start_time < timeout)
    {
        if (strstr(rx_buffer, ack) != NULL) {
            return 1; 
        }
        osDelay(10); 
    }
    return 0; 
}

// ================= 网络任务 (时序同步 + 巴法云 IoT 上报) =================
void StartTask_Network(void const * argument)
{
    HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    osDelay(3000); 
    
	// 基础配置
    ESP8266_SendCmd("AT\r\n", "OK", 1000);
    ESP8266_SendCmd("AT+CWMODE=1\r\n", "OK", 1000);
    
    strcpy(net_tips, "Checking..."); 
    
    // 【终极秒连探测：最稳定版】
    // 仅发送一条指令询问当前连接的 WiFi，只要返回的字符串里包含你的 WIFI_SSID，秒进！
    if (ESP8266_SendCmd("AT+CWJAP?\r\n", WIFI_SSID, 3000))
    {
        strcpy(net_tips, "WiFi Auto OK"); 
    }
    else
    {
        // 没连上才去连，并使用 _DEF 永久保存，下一次开机就不用等了
        strcpy(net_tips, "Connecting..."); 
        char wifi_cmd[100];
        sprintf(wifi_cmd, "AT+CWJAP_DEF=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PWD);
        while (!ESP8266_SendCmd(wifi_cmd, "WIFI GOT IP", 15000)) osDelay(2000);
        strcpy(net_tips, "WiFi OK"); 
    }
    
    // ====== 核心修改：死磕时间同步，必须成功才进入下一步 ======
    uint8_t time_sync_ok = 0;
    while (time_sync_ok == 0)
    {
        if (ESP8266_SendCmd("AT+CIPSTART=\"TCP\",\"api.k780.com\",80\r\n", "CONNECT", 10000))
        {
            char *http_req = "GET /?app=life.time&appkey=10003&sign=b59bc3ef6191eb9f747dd4e83c99f2a4&format=json HTTP/1.0\r\nHost: api.k780.com\r\n\r\n";
            char send_cmd[32];
            sprintf(send_cmd, "AT+CIPSEND=%d\r\n", strlen(http_req));
            
            if (ESP8266_SendCmd(send_cmd, ">", 3000))
            {
                rx_index = 0; memset(rx_buffer, 0, sizeof(rx_buffer));
                HAL_UART_Transmit(&huart1, (uint8_t *)http_req, strlen(http_req), 1000);
                osDelay(2000);
                char *time_str = strstr(rx_buffer, "datetime_1\":\"");
                if (time_str)
                {
                    int year, month, day, hour, minute, second;
                    if (sscanf(time_str + 13, "%d-%d-%d %d:%d:%d", &year, &month, &day, &hour, &minute, &second) == 6)
                    {
                        RTC_TimeTypeDef sTime = {hour, minute, second};
                        RTC_DateTypeDef sDate = {0, month, day, (uint8_t)(year % 100)};
                        HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
                        HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
                        strcpy(net_tips, "Sync OK"); 
                        
                        // 标记时间同步成功，跳出 while 循环！
                        time_sync_ok = 1; 
                    }
                }
            }
            ESP8266_SendCmd("AT+CIPCLOSE\r\n", "OK", 1000);
        }
        
        // 如果失败，只等 2 秒立刻重试
        if (!time_sync_ok) {
            osDelay(2000); 
        }
    }
		// ================== 【优雅地放狗】 ==================
		// 此时最耗时的连网动作已经彻底完成，系统安全，可以开启看门狗了！
		MX_IWDG_Init();                 // 直接调用 CubeMX 生成的初始化代码，一键放狗！
		// ====================================================
    // ====== 时间获取成功后，进入巴法云专属的 60 秒上传循环 ======
    for(;;)
    {
        if (ESP8266_SendCmd("AT+CIPSTART=\"TCP\",\"apis.bemfa.com\",80\r\n", "CONNECT", 10000))
        {
            char http_req[256];
            sprintf(http_req, "GET /va/sendMessage?uid=%s&topic=%s&type=3&msg=%%23%d%%23%d HTTP/1.1\r\nHost: apis.bemfa.com\r\n\r\n", 
                    BEMFA_UID, BEMFA_TOPIC, my_watch_data.temperature, my_watch_data.humidity);
            
            char send_cmd[32];
            sprintf(send_cmd, "AT+CIPSEND=%d\r\n", strlen(http_req));
            
            if (ESP8266_SendCmd(send_cmd, ">", 3000))
            {
                HAL_UART_Transmit(&huart1, (uint8_t *)http_req, strlen(http_req), 1000);
                osDelay(1000); 
            }
            ESP8266_SendCmd("AT+CIPCLOSE\r\n", "OK", 1000);
        }
        
        osDelay(30000); // 30秒周期上报
    }
}

// ================= 串口通信回调函数 (支持溢出自动恢复) =================
// ================= 按键扫描任务 =================
void StartTask_Key(void const * argument)
{
    for(;;)
    {
        // 1. 左键 / 减键 (PB12)
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) {
            osDelay(20); // 软件消抖
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) {
                key_event = KEY_LEFT;last_active_time = xTaskGetTickCount(); // 只要有按键按下，就重置倒计时
                while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) osDelay(10); 
            }
        }
        // 2. 右键 / 加键 (PB13)
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) {
            osDelay(20);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) {
                key_event = KEY_RIGHT;last_active_time = xTaskGetTickCount(); // 只要有按键按下，就重置倒计时
                while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) osDelay(10);
            }
        }
        // 3. 确认键 (PB14)
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET) {
            osDelay(20);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET) {
                key_event = KEY_ENTER;last_active_time = xTaskGetTickCount(); // 只要有按键按下，就重置倒计时
                while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET) osDelay(10);
            }
        }
        osDelay(20); // 释放CPU
    }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 将接收到的字节存入缓冲区
        if (rx_index < 1023) {
            rx_buffer[rx_index++] = rx_data;
            rx_buffer[rx_index] = '\0'; 
        }
        // 重新开启中断接收，实现连续通信
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 处理溢出错误 (ORE)，强制重启串口接收
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}
/* USER CODE END Application */

