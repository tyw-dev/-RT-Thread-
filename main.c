/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-09-10     RT-Thread    first version
 * 2025-09-11     Qwen         Improved version for better stability
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <stdio.h>
#include <drivers/adc.h>
#include <rtdef.h>
#include "rgbled.h"
#include "fan.h"
#include "pump.h"
#include "sg90.h"
#include "jq6500.h"
#include "esp32_comm.h"
#include "onenet.h"
#include "paho_mqtt.h"
#include <string.h>
#include <rtdbg.h>
#include "sensor.h"
#include "../packages/dht11-latest/sensor_dallas_dht11.h"
#include <drv_common.h>
#include "ssd1306.h"
#include "bh1750.h"
#include <at_device_esp8266.h>
#include <netdev.h>
#include "control.h"
#include "ST7789.h"
#include "drv_spi.h"
#include "lcd_time_display.h"
#include <sys/time.h>
#include <ntp.h>
#include <time.h>
#include <at_log.h>
#define DBG_TAG "lcd.time"
#define DBG_LVL DBG_LOG
/* JQ6500 音频文件索引定义 */
#define JQ6500_SONG_FAN_ON      2   /* 第二段音频：温度过高开启风扇 */
#define JQ6500_SONG_LIGHT_ON    3   /* 第三段音频：灯光过暗开启补光灯 */
#define JQ6500_SONG_INDEX_4    4   /* 第四段音频索引 */
#define LOG_TAG                        "at.sample.esp"
#define ESP8266_SAMPLE_DEIVCE_NAME     "esp0"
#define DHT11_DATA_PIN    GET_PIN(A, 7)
#define SOIL_MOISTURE_ADC_DEV_NAME     "adc1"      // ADC 设备名称
#define SOIL_MOISTURE_ADC_CHANNEL      6           // ADC 通道(PA1对应ADC1_IN6)
// 雨滴传感器配置
#define RAINDROP_ADC_DEV_NAME         "adc2"      // 雨滴传感器ADC设备名称
#define RAINDROP_ADC_CHANNEL          9           // ADC 通道(PA4对应ADC2_IN9)
// 雨滴传感器校准参数
#define RAINDROP_ADC_DRY_VALUE        4095        // 干燥时的ADC值（无水状态）
#define RAINDROP_ADC_WET_VALUE        0        // 湿润时的ADC值（有水状态）
// ADC参考电压
#define ADC_REF_VOLTAGE                3300        // 单位：mV
// ADC分辨率
#define ADC_RESOLUTION                 4095        // 12-bit ADC
#define LIGHT_THRESHOLD_ON   60   // 开启LED的阈值
#define LIGHT_THRESHOLD_OFF  500  // 关闭LED的阈值
#define SOIL_MOISTURE_THRESHOLD    20  // 土壤湿度阈值（%）
#define RESET_WATERED_THRESHOLD    30  // 重置浇水标志的湿度（%）
#define ANOMALY_MIN_DURATION_MS 2000  // 异常至少持续2秒才认为是真实异常
#define NORMAL_MIN_DURATION_MS  5000  // 正常至少持续5秒才重置状态
// 事件标志定义
#define EVENT_LIGHT_TOO_DARK    (1 << 0)  // 光照过暗事件
#define EVENT_LIGHT_NORMAL      (1 << 1)  // 光照恢复正常事件
// 温度过高事件
#define EVENT_TEMP_TOO_HIGH    (1 << 2)  // 光照用了 bit0/bit1，这里用 bit2
#define EVENT_TEMP_NORMAL      (1 << 3)  // 温度恢复正常
//浇水下雨事件
#define EVENT_PUMP_WATER_NEEDED   (1 << 4)  // 需要浇水事件
#define EVENT_PUMP_WATER_STOP     (1 << 5)  // 停止浇水事件
#define EVENT_RAIN_START          (1 << 6)  // 开始下雨事件
#define EVENT_RAIN_STOP           (1 << 7)  // 停止下雨事件
// SG90事件
#define EVENT_SG90_OPEN     (1 << 8)   // 开启舵机（旋转到90度）
#define EVENT_SG90_CLOSE    (1 << 9)   // 关闭舵机（返回0度）

#define ONENET_TOPIC_DP "$sys/Xbr70vaVv9/DB01/thing/property/post"
#define LED_PIN   GET_PIN(A, 5)
#define DBG_TAG "main"
#define DBG_LVL DBG_LOG
// === 引脚定义 ===
#define BUZZER_PIN GET_PIN(B, 1)  // PB1
// === 冷却期定义 ===
#define ALERT_COOLDOWN_MS (30 * 1000)  // 30秒冷却期

rt_mq_t fan_cmd_mq = RT_NULL;  // 风扇控制消息队列

static volatile rt_bool_t is_led_on = RT_FALSE;  // 补光灯状态标志
static rt_mq_t ONENET_CMD_mq = RT_NULL;
static rt_mq_t RGB_LED_mq = RT_NULL;
// SG90舵机设备实例
static sg90_dev_t sg90_dev;
// 定义消息队列控制块 - 用于OneNET上传线程和OLED显示线程获取最新数据
static rt_mq_t HUMI_mq = RT_NULL;
static rt_mq_t TEMP_mq = RT_NULL;
static rt_mq_t LIGHT_mq = RT_NULL;
static rt_mq_t SOIL_mq = RT_NULL;  // 土壤湿度消息队列
static rt_mq_t RAINDROP_mq = RT_NULL;  // 雨滴传感器消息队列
static void sg90_control_entry(void *parameter);
// BH1750设备句柄
static bh1750_device_t bh1750_dev = RT_NULL;
// 创建水泵事件组句柄
static rt_event_t pump_event = RT_NULL;
// 全局事件组句柄
static rt_event_t light_event = RT_NULL;
static rt_event_t temp_event = RT_NULL;
static rt_event_t sg90_event = RT_NULL;

extern volatile rt_bool_t g_auto_led_is_on; // 声明
volatile rt_bool_t g_auto_led_is_on = RT_FALSE; // 定义
extern rt_bool_t init_ok;
extern MQTTClient mq_client;
extern volatile int ntp_synced;  // 外部NTP同步标志

/* 传感器数据类型枚举 */
typedef enum {
    SENSOR_DATA_TEMP = 0,     // DHT11温度
    SENSOR_DATA_HUMI,         // DHT11湿度
    SENSOR_DATA_LIGHT,        // BH1750光照
    SENSOR_DATA_SOIL,         // 土壤湿度
    SENSOR_DATA_RAINDROP      // 雨滴湿度
} sensor_data_type_t;

/* 传感器数据包结构体 */
typedef struct {
    sensor_data_type_t type;  // 数据类型
    int32_t value;            // 数据值
    rt_tick_t timestamp;      // 时间戳
} sensor_data_pkg_t;

/* 全局传感器邮箱句柄 */
static rt_mailbox_t sensor_mailbox = RT_NULL;

static void pump_timer_callback(void *param)
{
    pump_set_state(RT_FALSE);
    rt_kprintf("[PUMP EVT] Timer: Watering completed\n");
}

static rt_device_t uart4_dev = RT_NULL;
static char uart_recv_buffer[32];
static rt_mutex_t uart_mutex = RT_NULL;

// === 全局状态变量 ===
static uint8_t g_current_state = 0;          // 0=正常, 1=异常
static uint32_t g_last_alert_time_ms = 0;    // 上次报警时间（毫秒）

// === 蜂鸣器定时器（0.5秒后自动关闭）===
static rt_timer_t g_buzzer_timer = RT_NULL;

// 定时器回调：0.5秒后自动关闭蜂鸣器
static void buzzer_off_timeout(void *parameter)
{
    rt_pin_write(BUZZER_PIN, PIN_LOW);
    rt_kprintf("[BUZZER] Auto turned off.\n");
}


// 全局NTP同步标志
volatile int ntp_synced = 0;

// 全局消息队列声明
rt_mq_t PIPE_STATUS_mq = RT_NULL;  // 管道状态消息队列

#include <time.h>

/* RTC初始化函数 */
static void rtc_init_with_default(void)
{
    rt_device_t rtc_dev = rt_device_find("rtc");
    if (rtc_dev == RT_NULL)
    {
        LOG_E("RTC device not found!");
        return;
    }

    /* 获取当前RTC时间 */
    time_t now = 0;
    if (rt_device_control(rtc_dev, RT_DEVICE_CTRL_RTC_GET_TIME, &now) == RT_EOK)
    {
        struct tm *tm_now = localtime(&now);

        /* 如果RTC时间无效（年份<2024或>2050），设置为编译时间 */
        if (tm_now == NULL || tm_now->tm_year < 124 || tm_now->tm_year > 150)
        {
            /* 设置为一个合理的默认时间（例如：2025-01-01 00:00:00）*/
            struct tm default_tm = {
                .tm_year = 125,     /* 2025年 (2025-1900) */
                .tm_mon = 0,        /* 1月 */
                .tm_mday = 1,       /* 1日 */
                .tm_hour = 0,
                .tm_min = 0,
                .tm_sec = 0
            };

            time_t default_time = mktime(&default_tm);
            rt_device_control(rtc_dev, RT_DEVICE_CTRL_RTC_SET_TIME, &default_time);
            LOG_I("RTC set to default time: 2025-01-01 00:00:00");
        }
        else
        {
            LOG_I("RTC has valid time: %04d-%02d-%02d %02d:%02d:%02d",
                  tm_now->tm_year + 1900, tm_now->tm_mon + 1, tm_now->tm_mday,
                  tm_now->tm_hour, tm_now->tm_min, tm_now->tm_sec);
        }
    }
}

extern void lcd_show_object_result(const char* result);
void my_result_handler(const char* result)
{

    // 只取第一个物体 ---
        char first_object[32];
        strcpy(first_object, result);

        // 查找第一个逗号
        char *comma = strchr(first_object, ',');
        if (comma != NULL) {
            *comma = '\0';  // 把逗号变成字符串结束符，只保留第一个物体
        }


    if (rt_strcmp(result, "none") == 0)
    {
        // 没检测到物体
        rt_kprintf(">> there is nothing\n");
    }
    else
    {
        // 检测到了物体
        rt_kprintf(">> things: %s\n", result);
    }
    lcd_show_object_result(first_object);
}


#define NTP_RETRY_INTERVAL_MS    (30 * 1000)
#define NTP_SYNC_PERIOD_MS       (60 * 60 * 1000)
#define NETWORK_WAIT_TIMEOUT_SEC 30

static rt_bool_t network_is_ready(void)
{
#ifdef RT_USING_NETDEV
    struct netdev *dev = netdev_default;

    if (dev && netdev_is_up(dev) && netdev_is_link_up(dev))
    {
        return RT_TRUE;
    }
#endif
    return RT_FALSE;
}

static rt_bool_t network_wait_ready(int timeout_sec)
{
    int i;

    for (i = 0; i < timeout_sec; i++)
    {
        if (network_is_ready())
        {
            LOG_I("Network ready (%d s)", i);
            return RT_TRUE;
        }
        rt_thread_mdelay(1000);
    }

    LOG_W("Network wait timeout (%d s)", timeout_sec);
    return RT_FALSE;
}

/* NTP 同步线程：等链路就绪后再校时，失败 30s 重试，成功 1h 再同步 */
static void ntp_thread_entry(void *parameter)
{

    // 接收传入的信号量指针
        rt_sem_t sync_sem = (rt_sem_t)parameter;
    time_t ret;

    LOG_I("NTP thread started, waiting for network...");

    while (!network_is_ready())
    {
        rt_thread_mdelay(1000);
    }

    while (1)
    {
        if (!network_is_ready())
        {
            ntp_synced = 0;
            LOG_W("Network lost, waiting for link...");
            while (!network_is_ready())
            {
                rt_thread_mdelay(1000);
            }
        }

        LOG_I("Starting NTP sync...");
        ret = ntp_sync_to_rtc(NULL);

        if (ret > 0)
        {
            ntp_synced = 1;
            LOG_I("NTP sync success! Time updated: %s", ctime(&ret));
            // 释放信号量，通知 LCD 线程 ---
                        if (sync_sem != RT_NULL) {
                            rt_sem_release(sync_sem);
                        }
            rt_thread_mdelay(NTP_SYNC_PERIOD_MS);
        }
        else
        {
            LOG_E("NTP sync failed, ret=%d, retry in %d s", (int)ret, NTP_RETRY_INTERVAL_MS / 1000);
            rt_thread_mdelay(NTP_RETRY_INTERVAL_MS);
        }
    }
}


/* SPI设备挂载函数 */
static int rt_hw_spi_device_init(void)
{
    rt_err_t ret;

    /* 挂载SPI设备：将spi20挂载到spi2总线上，使用PB12作为片选 */
    ret = rt_hw_spi_device_attach("spi2", "spi20", GPIOB, GPIO_PIN_12);

    if (ret != RT_EOK)
    {
        LOG_E("spi20 device attach failed, err: %d", ret);
        return ret;
    }

    LOG_I("spi20 device attached successfully");
    return RT_EOK;
}
/* 使用INIT_DEVICE_EXPORT让系统在启动时自动初始化 */
INIT_DEVICE_EXPORT(rt_hw_spi_device_init);


// === LPUART1 接收线程 ===
static void lpuart1_rx_thread_entry(void *parameter)
{
    rt_device_t serial;
    rt_uint8_t rx_buffer[32];
    static char line_buffer[64];
    static int line_len = 0;

    // 状态记录（用于防刷屏）
    static uint8_t last_print_state = 2; // 2=初始状态

    // 打开 LPUART1
    serial = rt_device_find("lpuart1");
    if (!serial)
    {
        rt_kprintf("[LPUART] Error: lpuart1 not found!\n");
        return;
    }

    if (rt_device_open(serial, RT_DEVICE_FLAG_RDONLY | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
    {
        rt_kprintf("[LPUART] Error: Failed to open lpuart1!\n");
        return;
    }

    rt_kprintf("[LPUART] Listening for ALARM/OK signals...\n");

    while (1)
    {
        rt_size_t bytes_read = rt_device_read(serial, 0, rx_buffer, sizeof(rx_buffer));
        if (bytes_read > 0)
        {
            // 逐字节处理，按行解析
            for (int i = 0; i < bytes_read; i++)
            {
                char c = rx_buffer[i];

                // 遇到换行符或缓冲区满，处理完整的一行
                if (c == '\n' || c == '\r' || line_len >= 63)
                {
                    line_buffer[line_len] = '\0';

                    if (line_len > 0)
                    {
                        uint32_t now = rt_tick_get_millisecond();

                        // 判断收到的消息类型
                        if (rt_strcmp(line_buffer, "ALARM") == 0)
                        {
                            // ========== 收到异常信号 ==========
                            if (g_current_state != 1)
                            { // 状态变化：正常→异常
                                g_current_state = 1;
                                rt_kprintf("[PIPE ALERT] 🚨 LEAK DETECTED!\n");

                                // --- 发送异常状态到消息队列 ---
                                int pipe_status = 1; // 1 代表异常
                                if (PIPE_STATUS_mq != RT_NULL)
                                {
                                    rt_mq_send(PIPE_STATUS_mq, &pipe_status, sizeof(pipe_status));
                                    rt_kprintf("[PIPE] Sent status to MQTT: ANOMALY (1)\n");
                                }
                            }

                            // 检查冷却期
                            if ((now - g_last_alert_time_ms) >= ALERT_COOLDOWN_MS)
                            {
                                rt_kprintf("[BUZZER] Triggering 0.5s beep\n");
                                rt_pin_write(BUZZER_PIN, PIN_HIGH);

                                // 启动定时器，0.5秒后自动关闭
                                if (g_buzzer_timer != RT_NULL)
                                {
                                    rt_timer_stop(g_buzzer_timer);
                                    rt_timer_start(g_buzzer_timer);
                                }

                                g_last_alert_time_ms = now;
                            }

                        }
                        else if (rt_strcmp(line_buffer, "OK") == 0)
                        {
                            // ========== 收到正常信号 ==========
                            if (g_current_state != 0)
                            { // 状态变化：异常→正常
                                g_current_state = 0;
                                rt_kprintf("[PIPE] Back to normal.\n");

                                // 立即关闭蜂鸣器
                                rt_pin_write(BUZZER_PIN, PIN_LOW);

                                // --- 发送正常状态到消息队列 ---
                                int pipe_status = 0; // 0 代表正常
                                if (PIPE_STATUS_mq != RT_NULL)
                                {
                                    rt_mq_send(PIPE_STATUS_mq, &pipe_status, sizeof(pipe_status));
                                    rt_kprintf("[PIPE] Sent status to MQTT: NORMAL (0)\n");
                                }
                            }
                        }

                        // 定期打印当前状态（每5秒）
                        if (rt_tick_get_millisecond() - g_last_alert_time_ms > 5000 ||
                            last_print_state != g_current_state)
                        {
                            rt_kprintf("[PIPE] Current status: %s\n",
                                       g_current_state ? "ANOMALY" : "NORMAL");
                            last_print_state = g_current_state;
                        }
                    }

                    // 清空行缓冲区
                    line_len = 0;
                }
                else
                {
                    // 普通字符，存入缓冲区
                    line_buffer[line_len++] = c;
                }
            }
        }
    }
}


static void uart4_receive_entry(void *parameter)
{
    rt_size_t recv_len;
    uint8_t cmd_data = 0;
    rt_err_t result;

    extern rt_timer_t loop_timer;

    // 查找UART4设备
    uart4_dev = rt_device_find("uart4");
    if (uart4_dev == RT_NULL)
    {
        rt_kprintf("[UART4] Device not found!\n");
        return;
    }

    // 以中断接收和轮询发送模式打开设备
    result = rt_device_open(uart4_dev, RT_DEVICE_FLAG_INT_RX);
    if (result != RT_EOK)
    {
        rt_kprintf("[UART4] Open failed: %d\n", result);
        return;
    }

    // 配置串口参数：9600波特率，8数据位，1停止位，无校验
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = BAUD_RATE_9600;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity    = PARITY_NONE;
    config.bufsz     = 64;

    rt_device_control(uart4_dev, RT_DEVICE_CTRL_CONFIG, &config);

    rt_kprintf("[UART4] Initialized successfully (9600bps)\n");
    rt_kprintf("[UART4] Ready to receive commands from ASRPRO...\n");

    while (1)
    {
        // 清空缓冲区
        memset(uart_recv_buffer, 0, sizeof(uart_recv_buffer));

        // 接收数据（阻塞方式）
        recv_len = rt_device_read(uart4_dev, 0, uart_recv_buffer, sizeof(uart_recv_buffer));

        if (recv_len > 0)
        {
            // 处理接收到的数据
            for (int i = 0; i < recv_len; i++)
            {
                cmd_data = uart_recv_buffer[i];
                rt_kprintf("[UART4] Received HEX: 0x%02X\n", cmd_data);

                // 根据命令控制RGB LED
                rt_mutex_take(uart_mutex, RT_WAITING_FOREVER);

                switch (cmd_data)
                {
                    case 0x01:  // 开启紫光灯（红色+蓝色）
                        rt_kprintf("[UART4] Command: Turn on Purple LED\n");
                        rgb_led_set_color(255, 0, 255);  // 红+蓝=紫
                        break;

                    case 0x02:  // 开启蓝灯
                        rt_kprintf("[UART4] Command: Turn on Blue LED\n");
                        rgb_led_set_color(0, 0, 255);  // 蓝色
                        break;

                    case 0x03:  // 开启红灯
                        rt_kprintf("[UART4] Command: Turn on Red LED\n");
                        rgb_led_set_color(255, 0, 0);  // 红色
                        break;

                    case 0x04:  // 关闭有色灯
                        rt_kprintf("[UART4] Command: Turn off colored LED\n");
                        rgb_led_turn_off();
                        break;

                    case 0x05:  // 放音乐
                        rt_kprintf("[UART4] Command: Play music (ignored, voice module removed)\n");
                        jq6500_play(JQ6500_SONG_INDEX_4);  // 播放第四段音频
                        break;

                    case 0x06:  // 停止播放音乐
                        rt_kprintf("[UART4] Command: Stop music (ignored, voice module removed)\n");
                        jq6500_reset();
                        break;

                    default:
                        rt_kprintf("[UART4] Unknown command: 0x%02X\n", cmd_data);
                        break;
                }

                rt_mutex_release(uart_mutex);
            }
        }

        rt_thread_mdelay(10);
    }
}

/* 新增：统一的传感器数据发送函数 */
/* 新增：统一的传感器数据发送函数 */
static rt_err_t send_data_via_mailbox(sensor_data_type_t type, int32_t value)
{
    rt_err_t result;
    sensor_data_pkg_t *pkg_ptr;

    /* 检查邮箱是否已创建 */
    if (sensor_mailbox == RT_NULL) {
        rt_kprintf("[SENSOR MB] ERROR: Mailbox not initialized!\n");
        return -RT_ERROR;
    }

    /* 1. 动态申请内存包 */
    pkg_ptr = (sensor_data_pkg_t *)rt_malloc(sizeof(sensor_data_pkg_t));
    if (pkg_ptr == RT_NULL) {
        rt_kprintf("[SENSOR MB] No memory for data package!\n");
        return -RT_ENOMEM;
    }

    /* 2. 填充数据包 */
    pkg_ptr->type = type;
    pkg_ptr->value = value;
    pkg_ptr->timestamp = rt_tick_get();

    /* 3. 发送数据包指针到邮箱 */
    result = rt_mb_send(sensor_mailbox, (rt_uint32_t)pkg_ptr);
    if (result != RT_EOK) {
        rt_kprintf("[SENSOR MB] Send failed for type %d! Result: %d\n", type, result);
        rt_free(pkg_ptr); // 发送失败，记得释放内存
        return result;
    }

    return RT_EOK;
}

/* 修改后的传感器数据分发线程入口函数 */
static void sensor_dispatcher_entry(void *parameter)
{
    sensor_data_pkg_t *pkg_ptr;
    rt_err_t result;

    // ====== 声明静态变量======
    static int last_soil_value = 0;
    static int last_raindrop_value = 0;
    static rt_bool_t sg90_is_open = RT_FALSE;  // 记录SG90当前状态
    // =============================================

    rt_kprintf("[DISPATCHER] Sensor dispatcher started.\n");

    while (1) {
        /* 阻塞等待接收邮箱数据（数据包指针）*/
        result = rt_mb_recv(sensor_mailbox, (rt_ubase_t *)&pkg_ptr, RT_WAITING_FOREVER);

        if (result == RT_EOK && pkg_ptr != RT_NULL) {
            /* 根据数据类型分发到原有消息队列 */
            switch (pkg_ptr->type) {
                case SENSOR_DATA_TEMP:
                    // 仅发送到队列，事件判断在分发线程中完成
                    rt_mq_send(TEMP_mq, &(pkg_ptr->value), sizeof(pkg_ptr->value));

                    /* 温度事件判断逻辑 */
                    static rt_bool_t last_was_hot = RT_FALSE;
                    if (pkg_ptr->value > 20) {
                        if (!last_was_hot && temp_event != RT_NULL) {
                            rt_event_send(temp_event, EVENT_TEMP_TOO_HIGH);
                            last_was_hot = RT_TRUE;
                            rt_kprintf("[DISPATCHER]High temp (%d°C), event sent!\n", pkg_ptr->value);
                        }
                    } else if (pkg_ptr->value <= 19) {
                        if (last_was_hot && temp_event != RT_NULL) {
                            rt_event_send(temp_event, EVENT_TEMP_NORMAL);
                            last_was_hot = RT_FALSE;
                            rt_kprintf("[DISPATCHER] Normal temp (%d°C), event sent!\n", pkg_ptr->value);
                        }
                    }
                    break;

                case SENSOR_DATA_HUMI:
                    rt_mq_send(HUMI_mq, &(pkg_ptr->value), sizeof(pkg_ptr->value));
                    break;

                case SENSOR_DATA_LIGHT:
                    rt_mq_send(LIGHT_mq, &(pkg_ptr->value), sizeof(pkg_ptr->value));

                    /* 光照事件判断逻辑 */
                    static rt_bool_t last_was_dark = RT_FALSE;
                    if (pkg_ptr->value < LIGHT_THRESHOLD_ON) {
                        if (!last_was_dark && light_event != RT_NULL) {
                            rt_event_send(light_event, EVENT_LIGHT_TOO_DARK);
                            last_was_dark = RT_TRUE;
                            rt_kprintf("[DISPATCHER] Light too dark (%d lux), event sent!\n", pkg_ptr->value);
                        }
                    } else if (pkg_ptr->value > LIGHT_THRESHOLD_OFF) {
                        if (last_was_dark && light_event != RT_NULL) {
                            rt_event_send(light_event, EVENT_LIGHT_NORMAL);
                            last_was_dark = RT_FALSE;
                            rt_kprintf("[DISPATCHER] Light normal (%d lux), event sent!\n", pkg_ptr->value);
                        }
                    }
                    break;

                case SENSOR_DATA_SOIL:
                    rt_mq_send(SOIL_mq, &(pkg_ptr->value), sizeof(pkg_ptr->value));

                    /* 土壤湿度事件判断逻辑 */
                    static rt_bool_t last_was_dry = RT_FALSE;
                    if (pkg_ptr->value < SOIL_MOISTURE_THRESHOLD) {  // <20%
                        if (!last_was_dry && pump_event != RT_NULL) {
                            rt_event_send(pump_event, EVENT_PUMP_WATER_NEEDED);
                            last_was_dry = RT_TRUE;
                            rt_kprintf("[DISPATCHER] Soil dry: %d%% < 20%%, start pump\n", pkg_ptr->value);
                        }
                    } else if (pkg_ptr->value > RESET_WATERED_THRESHOLD) {  // >30%
                        if (last_was_dry && pump_event != RT_NULL) {
                            rt_event_send(pump_event, EVENT_PUMP_WATER_STOP);
                            last_was_dry = RT_FALSE;
                            rt_kprintf("[DISPATCHER]  Soil recovered: %d%% > 30%%, stop pump\n", pkg_ptr->value);
                        }
                    }

                    // ====== 存储土壤数据用于SG90判断 ======
                    last_soil_value = pkg_ptr->value;
                    break;

                case SENSOR_DATA_RAINDROP:
                    // 发送到队列，同时用于SG90判断
                    rt_mq_send(RAINDROP_mq, &(pkg_ptr->value), sizeof(pkg_ptr->value));
                    rt_kprintf("[RAINDROP] Humidity: %d%% (Rain control DISABLED)\n", pkg_ptr->value);

                    // ====== 存储雨滴数据用于SG90判断 ======
                    last_raindrop_value = pkg_ptr->value;
                    break;

                default:
                    rt_kprintf("[DISPATCHER] Unknown sensor data type!\n");
                    break;
            }

            /* 释放动态申请的内存 */
            rt_free(pkg_ptr);
            pkg_ptr = RT_NULL;

            /* ====== SG90事件触发逻辑====== */
            if (sg90_event != RT_NULL) {
                // 条件1：开启条件（土壤>50% 且 雨滴>50% 且 当前未开启）
                if (!sg90_is_open &&
                    last_soil_value > 50 &&
                    last_raindrop_value > 50) {

                    rt_event_send(sg90_event, EVENT_SG90_OPEN);
                    sg90_is_open = RT_TRUE;
                    rt_kprintf("[DISPATCHER] SG90 OPEN event sent (Soil:%d%%, Rain:%d%%)\n",
                              last_soil_value, last_raindrop_value);
                }
                // 条件2：关闭条件（雨滴<5% 且 当前已开启）
                else if (sg90_is_open && last_raindrop_value < 15) {

                    rt_event_send(sg90_event, EVENT_SG90_CLOSE);
                    sg90_is_open = RT_FALSE;
                    rt_kprintf("[DISPATCHER] ☀️ SG90 CLOSE event sent (Rain:%d%%)\n",
                              last_raindrop_value);
                }
            }

        } else {
            rt_kprintf("[DISPATCHER] Failed to receive from mailbox: %d\n", result);
        }
    }
}

// 水泵事件处理线程函数
static void pump_event_handler_entry(void *parameter)
{
    rt_uint32_t recved;
    rt_err_t result;
    static rt_bool_t is_watering = RT_FALSE;
    static rt_timer_t pump_timer = RT_NULL;

    // 初始化水泵
    pump_init();
    rt_kprintf("[PUMP EVT] Pump event handler started (Rain check DISABLED)\n");

    while (1)
    {
        // 等待水泵事件
        result = rt_event_recv(pump_event,
                               EVENT_PUMP_WATER_NEEDED | EVENT_PUMP_WATER_STOP,
                               RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                               RT_WAITING_FOREVER,
                               &recved);

        if (result == RT_EOK)
        {
            if (recved & EVENT_PUMP_WATER_NEEDED)
            {
                rt_kprintf("[PUMP EVT] Starting watering process (Soil<20%%)\n");

                // 开启水泵
                pump_set_state(RT_TRUE);
                is_watering = RT_TRUE;

                // 创建定时器，自动停止浇水
                if (pump_timer != RT_NULL)
                {
                    rt_timer_stop(pump_timer);
                    rt_timer_delete(pump_timer);
                }

                pump_timer = rt_timer_create("pump_timer", pump_timer_callback,
                                           RT_NULL,
                                           rt_tick_from_millisecond(2000),
                                           RT_TIMER_FLAG_ONE_SHOT);

                if (pump_timer != RT_NULL)
                {
                    rt_timer_start(pump_timer);
                    rt_kprintf("[PUMP EVT]  Watering started, will stop in 2s\n");
                }
            }
            else if (recved & EVENT_PUMP_WATER_STOP)
            {
                if (is_watering)
                {
                    pump_set_state(RT_FALSE);
                    is_watering = RT_FALSE;
                    rt_kprintf("[PUMP EVT] Watering stopped (soil>30%%)\n");

                    if (pump_timer != RT_NULL)
                    {
                        rt_timer_stop(pump_timer);
                        pump_timer = RT_NULL;
                    }
                }
            }
        }
    }
}

static void temp_event_handler_entry(void *parameter)
{
    rt_uint32_t recved;
    rt_err_t result;
    static rt_bool_t last_fan_voice_played = RT_FALSE;  /* 防止重复播放 */

    rt_kprintf("[TEMP EVT] Temperature event handler started\n");

    while (1)
    {
        result = rt_event_recv(temp_event,
                               EVENT_TEMP_TOO_HIGH | EVENT_TEMP_NORMAL,
                               RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                               RT_WAITING_FOREVER,
                               &recved);

        if (result == RT_EOK)
        {
            // 检查风扇是否为自动模式
            device_mode_t current_fan_mode = get_fan_mode();

            if (recved & EVENT_TEMP_TOO_HIGH)
            {
                // 只在风扇自动模式下才控制风扇
                if (current_fan_mode == DEVICE_MODE_AUTO)
                {
                    rt_kprintf("[TEMP EVT] 🌡️ Temp too high! Turning FAN ON (Auto mode)\n");
                    fan_set_state(RT_TRUE);

                    /* 播放第二段音频（温度过高开启风扇） */
                    if (!last_fan_voice_played)
                    {
                        jq6500_play(JQ6500_SONG_FAN_ON);
                        last_fan_voice_played = RT_TRUE;
                        rt_kprintf("[JQ6500] Playing fan alarm audio (index: %d)\n", JQ6500_SONG_FAN_ON);
                    }
                }
                else
                {
                    rt_kprintf("[TEMP EVT] 🌡️ Temp too high but fan in manual mode, skipping control and alert\n");
                }
            }
            else if (recved & EVENT_TEMP_NORMAL)
            {
                // 只在风扇自动模式下才控制风扇
                if (current_fan_mode == DEVICE_MODE_AUTO)
                {
                    rt_kprintf("[TEMP EVT] 🌡️ Temp normal! Turning FAN OFF (Auto mode)\n");
                    fan_set_state(RT_FALSE);

                    /* 重置语音播放标志 */
                    last_fan_voice_played = RT_FALSE;
                }
                else
                {
                    rt_kprintf("[TEMP EVT] 🌡️ Temp normal but fan in manual mode, skipping control\n");
                }
            }
        }
    }
}

static void light_event_handler_entry(void *parameter)
{
    rt_uint32_t recved;
    rt_err_t result;

    rt_kprintf("[LIGHT EVT] Light event handler started\n");

    // 添加防抖相关变量
    static int last_stable_light = -1;
    static rt_bool_t is_led_on_stable = RT_FALSE;
    static rt_tick_t last_event_time = 0;
    static rt_tick_t last_check_time = 0;
    static rt_bool_t last_light_voice_played = RT_FALSE;  /* 防止重复播放 */
    // 防抖阈值（避免小范围波动）
    #define LIGHT_HYSTERESIS 5  // 5 lux的滞回区间
    #define MIN_EVENT_INTERVAL 5000  // 事件最小间隔5秒
    #define MIN_CHECK_INTERVAL 1000  // 检查最小间隔1秒

    while (1)
    {
        rt_tick_t current_time = rt_tick_get();

        // 1. 首先处理事件（阻塞等待）
        result = rt_event_recv(light_event,
                               EVENT_LIGHT_TOO_DARK | EVENT_LIGHT_NORMAL,
                               RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                               RT_WAITING_FOREVER,
                               &recved);

        if (result == RT_EOK)
        {
            // 检查RGB LED的控制模式
            device_mode_t current_rgb_mode = get_rgb_led_mode();

            // 只在自动模式下响应事件
            if (current_rgb_mode != DEVICE_MODE_AUTO) {
                rt_kprintf("[LIGHT EVT] Skipping - RGB LED not in auto mode (mode: %s)\n",
                          current_rgb_mode == DEVICE_MODE_AUTO ? "AUTO" : "MANUAL");
                continue;
            }

            // 获取当前光照值
            int current_light = -1;
            if (rt_mq_recv(LIGHT_mq, &current_light, sizeof(current_light), 0) != RT_EOK) {
                // 如果没有新数据，使用上次稳定的值
                current_light = last_stable_light;
            }

            // 防抖检查：只有光照值变化足够大时才处理
            int light_diff = (last_stable_light == -1) ? 999 :
                           abs(current_light - last_stable_light);

            // 检查事件间隔
            rt_tick_t time_since_last_event = current_time - last_event_time;

            if (light_diff > LIGHT_HYSTERESIS || last_stable_light == -1)
            {
                if (recved & EVENT_LIGHT_TOO_DARK)
                {
                    if (!is_led_on_stable && time_since_last_event >= rt_tick_from_millisecond(MIN_EVENT_INTERVAL))
                    {
                        // 开启补光灯
                        rgb_led_set_white();
                        is_led_on_stable = RT_TRUE;
                        is_led_on = RT_TRUE;

                        last_stable_light = current_light;
                        last_event_time = current_time;
                        rt_kprintf("[LIGHT EVT] Auto ON (Light: %d lux, Stable)\n", current_light);

                        /* 播放第三段音频（灯光过暗开启补光灯） */
                        if (!last_light_voice_played)
                        {
                            jq6500_play(JQ6500_SONG_LIGHT_ON);
                            last_light_voice_played = RT_TRUE;
                            rt_kprintf("[JQ6500] Playing light alarm audio (index: %d)\n", JQ6500_SONG_LIGHT_ON);
                        }
                    }
                }
                else if (recved & EVENT_LIGHT_NORMAL)
                {
                    if (is_led_on_stable && time_since_last_event >= rt_tick_from_millisecond(MIN_EVENT_INTERVAL))
                    {
                        // 关闭补光灯
                        rgb_led_turn_off();
                        is_led_on_stable = RT_FALSE;
                        is_led_on = RT_FALSE;

                        last_stable_light = current_light;
                        last_event_time = current_time;
                        rt_kprintf("[LIGHT EVT] Auto OFF, light recovered (Light: %d lux, Stable)\n", current_light);

                        /* 重置语音播放标志 */
                        last_light_voice_played = RT_FALSE;
                    }
                }
            }
            else
            {
                rt_kprintf("[LIGHT EVT] ⚠️ Ignoring event: light change too small (%d < %d)\n",
                          light_diff, LIGHT_HYSTERESIS);
            }
        }

        // 2. 定期状态检查（非阻塞，更宽松的间隔）
        if (current_time - last_check_time >= rt_tick_from_millisecond(MIN_CHECK_INTERVAL))
        {
            // 检查RGB LED的控制模式
            device_mode_t current_rgb_mode = get_rgb_led_mode();

            if (current_rgb_mode == DEVICE_MODE_AUTO)
            {
                // 获取当前光照值
                int current_light = -1;
                if (rt_mq_recv(LIGHT_mq, &current_light, sizeof(current_light), 0) == RT_EOK)
                {
                    // 防抖检查：忽略小范围波动
                    int light_diff = (last_stable_light == -1) ? 999 :
                                   abs(current_light - last_stable_light);

                    if (light_diff > LIGHT_HYSTERESIS || last_stable_light == -1)
                    {
                        // 根据光照值决定LED状态（使用滞回区间）
                        if (current_light < LIGHT_THRESHOLD_ON)
                        {
                            // 需要开灯
                            if (!is_led_on_stable)
                            {
                                rgb_led_set_white();
                                is_led_on_stable = RT_TRUE;
                                is_led_on = RT_TRUE;
                                last_stable_light = current_light;
                                rt_kprintf("[LIGHT EVT] 💡 Check: Light=%d lux < %d, LED ON\n",
                                          current_light, LIGHT_THRESHOLD_ON);

                                /* 播放第三段音频（灯光过暗开启补光灯） */
                                if (!last_light_voice_played)
                                {
                                    jq6500_play(JQ6500_SONG_LIGHT_ON);
                                    last_light_voice_played = RT_TRUE;
                                }
                            }
                        }
                        else if (current_light > LIGHT_THRESHOLD_OFF)
                        {
                            // 需要关灯
                            if (is_led_on_stable)
                            {
                                rgb_led_turn_off();
                                is_led_on_stable = RT_FALSE;
                                is_led_on = RT_FALSE;
                                last_stable_light = current_light;
                                rt_kprintf("[LIGHT EVT] 💡 Check: Light=%d lux > %d, LED OFF\n",
                                          current_light, LIGHT_THRESHOLD_OFF);

                                /* 重置语音播放标志 */
                                last_light_voice_played = RT_FALSE;
                            }
                        }
                        else
                        {
                            // 光照值在滞回区间内，保持原状
                            rt_kprintf("[LIGHT EVT] 💡 Check: Light=%d lux in zone, LED stays %s\n",
                                      current_light, is_led_on_stable ? "ON" : "OFF");
                        }
                    }
                }
            }

            last_check_time = current_time;
        }

        rt_thread_mdelay(100);
    }
}


static void onenet_cmd_process_entry(void *parameter)
{
    rt_err_t result;
    int cmd_value = -1;

    rt_kprintf("[OneNET CMD] Command processing thread started\n");

    while (1)
    {
        // Wait for OneNET command
        result = rt_mq_recv(ONENET_CMD_mq, &cmd_value, sizeof(cmd_value), RT_WAITING_FOREVER);

        if (result == RT_EOK)
        {
            rt_kprintf("[OneNET CMD] Processing command: %d\n", cmd_value);

            // Forward command to RGB LED control queue
            result = rt_mq_send(RGB_LED_mq, &cmd_value, sizeof(cmd_value));
            if (result != RT_EOK)
            {
                rt_kprintf("[OneNET CMD] Failed to send to RGB LED queue: %d\n", result);
            }
            else
            {
                rt_kprintf("[OneNET CMD] Command forwarded to RGB LED: %d\n", cmd_value);
            }
        }
    }
}

static void onenet_cmd_rsp_cb(uint8_t *recv_data, size_t recv_size, uint8_t **resp_data, size_t *resp_size)
{
    rt_kprintf("[OneNET CMD] ======= Received Command Data =======\n");
    rt_kprintf("[OneNET CMD] Data size: %d\n", recv_size);

    int cmd_value = -1;
    int fan_cmd = -1;
    rt_bool_t command_processed = RT_FALSE;

    cJSON *json = cJSON_Parse((char *)recv_data);
    if (json != NULL) {
        cJSON *params = cJSON_GetObjectItem(json, "params");
        if (params != NULL) {

            // RGB LED控制 - 只发送到RGB LED队列
                cJSON *rgb_control = cJSON_GetObjectItem(params, "rgb_led_control");
                // 直接控制底层状态
                if (rgb_control != NULL && cJSON_IsNumber(rgb_control)) {
                    cmd_value = rgb_control->valueint;
                    rt_kprintf("[OneNET CMD] RGB LED control command: %d\n", cmd_value);

                    // 1. 直接设置 RGB LED 的模式和状态
                    if (cmd_value == 2) {
                        // 强制切换到自动模式
                        set_rgb_led_mode(DEVICE_MODE_AUTO);
                        rt_kprintf("[OneNET CMD] Force Set Mode: AUTO\n");

                        // 额外触发一次光照检查，确保自动逻辑立即生效
                        int current_light = -1;
                        if (rt_mq_recv(LIGHT_mq, &current_light, sizeof(current_light), 0) == RT_EOK) {
                            if (current_light < LIGHT_THRESHOLD_ON) {
                                rt_event_send(light_event, EVENT_LIGHT_TOO_DARK);
                            } else {
                                rt_event_send(light_event, EVENT_LIGHT_NORMAL);
                            }
                        }
                    } else {
                        // 强制切换到手动模式并设置状态
                        set_rgb_led_mode(DEVICE_MODE_MANUAL);
                        manual_set_led((cmd_value == 1) ? RT_TRUE : RT_FALSE);
                        rt_kprintf("[OneNET CMD] Force Set Mode: MANUAL, State: %d\n", cmd_value);
                    }

                    // 2. 依然保留发送到队列，用于同步状态显示
                    if (RGB_LED_mq != RT_NULL) {
                        rt_err_t result = rt_mq_send(RGB_LED_mq, &cmd_value, sizeof(cmd_value));
                        if (result == RT_EOK) {
                            rt_kprintf("[OneNET CMD] RGB command sent to queue: %d\n", cmd_value);
                            command_processed = RT_TRUE;
                        }
                    }
                }
                // 风扇控制 - 直接调用风扇控制函数，使用独立的设备模式
                cJSON *fan_control = cJSON_GetObjectItem(params, "fan_control");
                if (fan_control != NULL && cJSON_IsNumber(fan_control)) {
                    fan_cmd = fan_control->valueint;
                    rt_kprintf("[OneNET CMD] Fan control command: %d\n", fan_cmd);

                    // 确保只设置风扇自己的模式
                    app_set_fan_control(fan_cmd);
                    command_processed = RT_TRUE;
                }
        }
        cJSON_Delete(json);
    }

    // 设置响应
    if (resp_data && resp_size) {
        const char *response;
        if (command_processed) {
            response = "{\"code\":200,\"msg\":\"success\"}";
        } else {
            response = "{\"code\":500,\"msg\":\"command processing failed\"}";
        }

        *resp_data = (uint8_t *)rt_malloc(strlen(response) + 1);
        if (*resp_data) {
            strcpy((char *)*resp_data, response);
            *resp_size = strlen(response);
            rt_kprintf("[OneNET CMD] Response set: %s\n", command_processed ? "SUCCESS" : "FAILED");
        }
    }

    rt_kprintf("[OneNET CMD] ======= Command Processing End =======\n");
}




static void onenet_publish_entry(void *parameter)
{
    // 使用独立的数据缓存
    static int32_t last_temp = -1;
    static int32_t last_humi = -1;
    static int32_t last_light = -1;
    static int32_t last_soil_moisture = -1;
    static int32_t last_raindrop_humidity = -1;
    static int last_rgb_led_mode = 2; // RGB LED模式
    // ========== 管道异常状态缓存 ==========
    static int last_pipe_status = -1;
    static rt_tick_t last_upload_time = 0;

    rt_err_t result1, result2, result3, result4, result5, result6, result7, result8; //
    int upload_interval = 2000; // 10秒

        static int last_fan_control_mode = 2;  // 风扇控制模式（默认自动）
        static rt_bool_t last_fan_state = RT_FALSE;  // 风扇实际状态
    rt_kprintf("[OneNET] Data upload thread started\n");

    // 等待OneNET连接
    int connect_wait_cnt = 0;
    while (!onenet_mqtt_is_connected() && connect_wait_cnt < 60)
    {
        rt_kprintf("[OneNET] Waiting for connection...(%d/60)\n", connect_wait_cnt);
        rt_thread_mdelay(1000);
        connect_wait_cnt++;
    }

    if (onenet_mqtt_is_connected())
    {
        rt_kprintf("[OneNET] ✅ Connected successfully\n");

        // 连接成功后立即上报一次RGB LED状态
        onenet_mqtt_upload_digit("rgb_led_control", 2);
        rt_kprintf("[OneNET] Initial RGB LED status report: Auto mode\n");
    }

    while (1)
    {
        // 非阻塞获取最新数据
        rt_mq_recv(LIGHT_mq, &last_light, sizeof(last_light), 0);
        rt_mq_recv(TEMP_mq, &last_temp, sizeof(last_temp), 0);
        rt_mq_recv(HUMI_mq, &last_humi, sizeof(last_humi), 0);
        rt_mq_recv(SOIL_mq, &last_soil_moisture, sizeof(last_soil_moisture), 0);
        rt_mq_recv(RAINDROP_mq, &last_raindrop_humidity, sizeof(last_raindrop_humidity), 0);

        rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
        control_mode_t current_mode = control_mode;
        rt_bool_t led_manual_state = manual_control.led_state;
        rt_mutex_release(control_mutex);

        // 根据模式决定上报值
        int rgb_status_to_upload;
        if (current_mode == CONTROL_MODE_MANUAL) {
            // 手动模式：上传用户设置的状态
            rgb_status_to_upload = led_manual_state ? 1 : 0;
            rt_kprintf("[OneNET]  Manual mode: LED=%s\n",
                      led_manual_state ? "ON(1)" : "OFF(0)");
        } else {
            // 自动模式：上传自动模式标识
            rgb_status_to_upload = 2;
            rt_kprintf("[OneNET]  Auto mode: LED status=%d (auto)\n", rgb_status_to_upload);
        }

        // ========== 非阻塞获取管道异常状态 ==========
        int current_pipe_status;
        if (rt_mq_recv(PIPE_STATUS_mq, &current_pipe_status, sizeof(current_pipe_status), 0) == RT_EOK) {
            last_pipe_status = current_pipe_status;
        }

        // 获取风扇APP控制模式
                last_fan_control_mode = (int)get_fan_app_control_mode();

                // 获取风扇实际状态
                last_fan_state = get_fan_actual_state();



                // 获取当前控制模式和手动状态
                        rt_mutex_take(control_mutex, RT_WAITING_FOREVER);

                        rt_bool_t fan_manual = manual_control.fan_state;
                        rt_bool_t led_manual = manual_control.led_state;
                        rt_mutex_release(control_mutex);

                        // 根据模式决定上报值
                        if (current_mode == CONTROL_MODE_MANUAL) {
                            // 手动模式：上报用户设置的状态
                            last_fan_control_mode = fan_manual ? FAN_MODE_ON : FAN_MODE_OFF;
                            last_rgb_led_mode = led_manual ? 1 : 0;
                            rt_kprintf("[OneNET] 📱 Reporting manual state: Fan=%d, LED=%d\n",
                                      last_fan_control_mode, last_rgb_led_mode);
                        } else {
                            // 自动模式
                            last_fan_control_mode = FAN_MODE_AUTO;
                            last_rgb_led_mode = 2;
                            rt_kprintf("[OneNET] 🤖 Reporting auto mode\n");
                        }



        // 检查上传间隔
        rt_tick_t current_time = rt_tick_get();
        if (current_time - last_upload_time >= rt_tick_from_millisecond(upload_interval))
        {
            // 上传数据
            result1 = result2 = result3 = result4 = result5 = result6 = result7 = RT_ERROR;

            if (last_light != -1 && last_light <= 65535)
            {
                result3 = onenet_mqtt_upload_digit("light", last_light);
            }
            rt_thread_mdelay(1000);


            if (last_temp != -1)
            {
                result1 = onenet_mqtt_upload_digit("temp", last_temp);
            }
            rt_thread_mdelay(1000);

            if (last_humi != -1)
            {
                result2 = onenet_mqtt_upload_digit("humi", last_humi);
            }
            rt_thread_mdelay(1000);

            if (last_soil_moisture != -1 && last_soil_moisture >= 0 && last_soil_moisture <= 100)
            {
                result4 = onenet_mqtt_upload_digit("soil_moisture", last_soil_moisture);
            }
            rt_thread_mdelay(1000);

            if (last_raindrop_humidity != -1 && last_raindrop_humidity >= 0 && last_raindrop_humidity <= 100)
            {
                result5 = onenet_mqtt_upload_digit("rainfall", last_raindrop_humidity);
            }
            rt_thread_mdelay(1000);

            // 定期上报RGB LED状态
            result6 = onenet_mqtt_upload_digit("rgb_led_control", last_rgb_led_mode);

            // ========== 上报管道异常状态 ==========
            if (last_pipe_status != -1)
            {
                result7 = onenet_mqtt_upload_digit("pipe_status", last_pipe_status);
            }
            rt_thread_mdelay(1000);


            // 上传风扇控制模式
                       result8 = onenet_mqtt_upload_digit("fan_control", last_fan_control_mode);
                       rt_thread_mdelay(500);

                       // 上传风扇实际状态
                       result8 = onenet_mqtt_upload_digit("fan_status", last_fan_state ? 1 : 0);

            // 打印上传结果
            rt_kprintf("[OneNET] Upload - Temp:%s, Humi:%s, Light:%s, RGB:%s, Pipe:%s\n",
                      (result1 == RT_EOK) ? "✅" : "❌",
                      (result2 == RT_EOK) ? "✅" : "❌",
                      (result3 == RT_EOK) ? "✅" : "❌",
                      (result6 == RT_EOK) ? "✅" : "❌",
                      (result7 == RT_EOK) ? "✅" : "❌"); // 新增Pipe状态打印

            last_upload_time = current_time;
        }

        rt_thread_mdelay(1000);
    }
}

// 添加PWM设备详细检查
static void pwm_detailed_check(void)
{
    rt_device_t pwm_dev = rt_device_find("pwm3");
    if (pwm_dev == RT_NULL)
    {
        rt_kprintf("[PWM CHECK]  PWM3 device not found!\n");
        return;
    }

    rt_kprintf("[PWM CHECK] Found PWM3 device\n");

    // 检查设备信息
    rt_kprintf("[PWM CHECK] Device name: %s\n", pwm_dev->parent.name);
    rt_kprintf("[PWM CHECK] Device type: %d\n", pwm_dev->type);

    // 测试持续输出
    rt_kprintf("[PWM CHECK] Testing continuous PWM output...\n");
    rt_pwm_set(pwm_dev, 1, 20000000, 1500000);
    rt_pwm_enable(pwm_dev, 1);
    rt_kprintf("[PWM CHECK] PWM3 CH1 enabled with 1.5ms pulse - should output continuously\n");
}

/* 修改：SG90事件驱动控制线程 */
static void sg90_event_handler_entry(void *parameter)
{
    rt_uint32_t recved;
    rt_err_t result;

    // 初始化SG90舵机
    if (sg90_init(&sg90_dev, SG90_PWM_DEVICE, SG90_PWM_CHANNEL) != RT_EOK) {
        rt_kprintf("[SG90 EVT]  Initialization failed!\n");
        return;
    }

    // 设置初始位置为0度
    sg90_set_angle(&sg90_dev, 0);
    rt_kprintf("[SG90 EVT]  Event handler started (Soil>50%% & Rain>50%% -> OPEN, Rain<5%% -> CLOSE)\n");

    while (1)
    {
        // 等待SG90相关事件（阻塞）
        result = rt_event_recv(sg90_event,
                               EVENT_SG90_OPEN | EVENT_SG90_CLOSE,
                               RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                               RT_WAITING_FOREVER,
                               &recved);

        if (result == RT_EOK)
        {
            if (recved & EVENT_SG90_OPEN)
            {
                rt_kprintf("[SG90 EVT]  Opening to 90° (Soil>50%% & Rain>50%%)\n");

                // 使用平滑旋转到90度
                sg90_set_angle_slow(&sg90_dev, 90, 50);

                // 添加延迟确保舵机到位
                rt_thread_mdelay(200);
                rt_kprintf("[SG90 EVT]  Opened to 90°\n");
            }
            else if (recved & EVENT_SG90_CLOSE)
            {
                rt_kprintf("[SG90 EVT]  Closing to 0° (Rain<5%%)\n");

                // 使用平滑旋转回0度
                sg90_set_angle_slow(&sg90_dev, 0, 50);

                // 添加延迟确保舵机到位
                rt_thread_mdelay(200);
                rt_kprintf("[SG90 EVT]  Closed to 0°\n");
            }
        }
        else
        {
            rt_kprintf("[SG90 EVT]  Event receive error: %d\n", result);
        }
    }
}

// 新增：简化的雨滴传感器读取线程
static void read_raindrop_entry(void *parameter)
{
    rt_device_t adc_dev = RT_NULL;
        rt_uint32_t adc_raw = 0;
        rt_err_t result;
        int humidity_percent = 0;  // 湿度百分比
        int adc_voltage = 0;

        // 添加启动延迟，确保系统完全初始化
        rt_thread_mdelay(2000);
        rt_kprintf("[RAINDROP] Thread starting after 2s delay...\n");

    // 1. 查找ADC设备
    adc_dev = rt_device_find(RAINDROP_ADC_DEV_NAME);
    if (adc_dev == RT_NULL)
    {
        rt_kprintf("[RAINDROP] ADC device %s not found!\n", RAINDROP_ADC_DEV_NAME);
        return;
    }

    // 2. 打开ADC设备
    result = rt_device_open(adc_dev, RT_DEVICE_FLAG_RDWR);
    if (result != RT_EOK)
    {
        rt_kprintf("[RAINDROP] Failed to open ADC device! Error: %d\n", result);
        return;
    }

    rt_kprintf("[RAINDROP] Sensor started (ADC2 Channel9 - PA4)\n");
    rt_kprintf("[RAINDROP] Calibration: Dry=%d, Wet=%d\n", RAINDROP_ADC_DRY_VALUE, RAINDROP_ADC_WET_VALUE);

    while (1)
    {
        // 3. 读取ADC值
        result = rt_device_read(adc_dev, RAINDROP_ADC_CHANNEL, &adc_raw, sizeof(adc_raw));
        if (result > 0)
        {
            // 计算电压值
            adc_voltage = (adc_raw * 3300) / 4095;  // 3.3V参考电压

            // 计算湿度百分比（湿润程度）
            // 原理：ADC值越小表示越湿润，ADC值越大表示越干燥
            if (adc_raw >= RAINDROP_ADC_DRY_VALUE)
            {
                humidity_percent = 0;      // 完全干燥
            }
            else if (adc_raw <= RAINDROP_ADC_WET_VALUE)
            {
                humidity_percent = 100;    // 完全湿润
            }
            else
            {
                // 线性映射：ADC值从DRY到WET，湿度从0%到100%
                humidity_percent = 100 - ((adc_raw - RAINDROP_ADC_WET_VALUE) * 100) /
                                  (RAINDROP_ADC_DRY_VALUE - RAINDROP_ADC_WET_VALUE);
            }

            // 确保百分比在0-100范围内
            if (humidity_percent < 0) humidity_percent = 0;
            if (humidity_percent > 100) humidity_percent = 100;

            // === 使用邮箱发送 ===
            send_data_via_mailbox(SENSOR_DATA_RAINDROP, humidity_percent);

            // 打印详细信息
            rt_kprintf("[RAINDROP] ADC: %d, Voltage: %d.%03dV, Humidity: %d%%\n",
                       adc_raw, adc_voltage/1000, adc_voltage%1000, humidity_percent);

            // 根据湿度百分比显示状态
            if (humidity_percent < 10) {
                rt_kprintf("[RAINDROP] Status: Dry\n");
            } else if (humidity_percent < 50) {
                rt_kprintf("[RAINDROP] Status: Normal\n");
            } else if (humidity_percent < 80) {
                rt_kprintf("[RAINDROP] Status: Moist\n");
            } else {
                rt_kprintf("[RAINDROP] Status: Wet (Rain detected!)\n");
            }
        }
        else
        {
            rt_kprintf("[RAINDROP] Read error: %d\n", result);
        }

        rt_bool_t is_raining = (humidity_percent > 50);

        static rt_bool_t last_raining_state = RT_FALSE;

        // 发送下雨/停止下雨事件
        if (is_raining != last_raining_state && pump_event != RT_NULL)
        {
            if (is_raining)
            {
                rt_event_send(pump_event, EVENT_RAIN_START);
                rt_kprintf("[EVENT]  Rain detected (%d%%), send rain start event\n",
                          humidity_percent);
            }
            else
            {
                rt_event_send(pump_event, EVENT_RAIN_STOP);
                rt_kprintf("[EVENT] Rain stopped (%d%%), send rain stop event\n",
                          humidity_percent);
            }
            last_raining_state = is_raining;
        }

        rt_thread_mdelay(2000);
    }
}


static void rgb_led_control_entry(void *parameter)
{
    int led_control_cmd = -1;
    rt_err_t result;

    // 初始化
    rgb_led_init();
    rt_kprintf("[RGB LED] Control thread started\n");

    // 初始状态设为自动模式
    set_rgb_led_mode(DEVICE_MODE_AUTO);

    while (1)
    {
        result = rt_mq_recv(RGB_LED_mq, &led_control_cmd, sizeof(led_control_cmd), RT_WAITING_FOREVER);
        if (result == RT_EOK && led_control_cmd >= 0 && led_control_cmd <= 2)
        {
            rt_kprintf("[RGB LED] Received command: %d\n", led_control_cmd);

            if (led_control_cmd == 2)
            {
                // 1. 切换模式为自动
                set_rgb_led_mode(DEVICE_MODE_AUTO);
                rt_kprintf("[RGB LED] Switching to AUTO mode\n");

                // 2. 强制关闭 LED 灯并重置状态
                rgb_led_turn_off();
                is_led_on = RT_FALSE;
                rt_kprintf("[RGB LED] Forced LED OFF when entering Auto mode\n");

                // 3. 强制触发一次光照检查，让自动逻辑接管
                int current_light = -1;
                if (rt_mq_recv(LIGHT_mq, &current_light, sizeof(current_light), 0) == RT_EOK)
                {
                    rt_kprintf("[RGB LED] Triggering light check on Auto switch. Current Light: %d\n", current_light);
                    if (current_light < LIGHT_THRESHOLD_ON)
                    {
                        rt_event_send(light_event, EVENT_LIGHT_TOO_DARK);
                        rt_kprintf("[RGB LED] Sent DARK event\n");
                    }
                    else if (current_light > LIGHT_THRESHOLD_OFF)
                    {
                        rt_event_send(light_event, EVENT_LIGHT_NORMAL);
                        rt_kprintf("[RGB LED] Sent NORMAL event\n");
                    }
                }
                else
                {
                    rt_kprintf("[RGB LED] Failed to get light value for initial check\n");
                }
            }
            else if (led_control_cmd == 0 || led_control_cmd == 1)
            {
                // 手动模式处理保持不变
                set_rgb_led_mode(DEVICE_MODE_MANUAL);
                manual_set_led((led_control_cmd == 1) ? RT_TRUE : RT_FALSE);
                rt_kprintf("[RGB LED] Switching to MANUAL mode, LED: %s\n",
                          manual_control.led_state ? "ON" : "OFF");

                // 手动模式下，直接控制灯
                if (manual_control.led_state)
                {
                    rgb_led_set_white();
                    is_led_on = RT_TRUE;
                }
                else
                {
                    rgb_led_turn_off();
                    is_led_on = RT_FALSE;
                }
            }
        }
        rt_thread_mdelay(50);
    }
}


static void read_soil_moisture_entry(void *parameter)
{
    rt_device_t adc_dev = RT_NULL;
    rt_uint32_t adc_raw = 0;
    rt_err_t result;
    int soil_moisture = 0;
    int adc_voltage = 0;

    // ====== 静态变量声明区域 ======
    static rt_bool_t last_was_dry = RT_FALSE;

    // 1. 查找ADC设备
    adc_dev = rt_device_find(SOIL_MOISTURE_ADC_DEV_NAME);
    if (adc_dev == RT_NULL)
    {
        rt_kprintf("[SOIL] ADC device %s not found!\n", SOIL_MOISTURE_ADC_DEV_NAME);
        return;
    }
    rt_kprintf("[SOIL] Found ADC device: %s\n", SOIL_MOISTURE_ADC_DEV_NAME);

    // 2. 打开ADC设备
    result = rt_device_open(adc_dev, RT_DEVICE_FLAG_RDWR);
    if (result != RT_EOK)
    {
        rt_kprintf("[SOIL] Failed to open ADC device! Error code: %d\n", result);
        return;
    }
    rt_kprintf("[SOIL] ADC device opened (channel: %d)\n", SOIL_MOISTURE_ADC_CHANNEL);

    // 3. 校准参数
    #define ADC_MAX_DRY     3962
    #define ADC_MAX_WET     2126

    while (1)
    {
        // 4. 多次采样取平均
        const int samples = 10;
        rt_uint32_t sum = 0;
        int valid_samples = 0;
        for (int i = 0; i < samples; i++)
        {
            result = rt_device_read(adc_dev, SOIL_MOISTURE_ADC_CHANNEL, &adc_raw, sizeof(adc_raw));
            if (result > 0 && adc_raw < 4085 && adc_raw > 10)
            {
                sum += adc_raw;
                valid_samples++;
            }
            rt_thread_mdelay(2);
        }

        // 5. 计算湿度并发送
        if (valid_samples >= samples / 2)
        {
            adc_raw = sum / valid_samples;
            adc_voltage = (adc_raw * 3300) / 4095;  // 3.3V参考电压

            // 计算湿度百分比
            if (adc_raw >= ADC_MAX_DRY) soil_moisture = 0;
            else if (adc_raw <= ADC_MAX_WET) soil_moisture = 100;
            else soil_moisture = 100 - ((rt_int64_t)(adc_raw - ADC_MAX_WET) * 100) / (ADC_MAX_DRY - ADC_MAX_WET);

            // 手动限制范围
            if (soil_moisture < 0) soil_moisture = 0;
            if (soil_moisture > 100) soil_moisture = 100;

            rt_kprintf("[SOIL] Moisture: %d%%, ADC: %d, Voltage: %d.%03dV\n",
                       soil_moisture, adc_raw, adc_voltage/1000, adc_voltage%1000);

            // 发送到消息队列（保持兼容性）
            send_data_via_mailbox(SENSOR_DATA_SOIL, soil_moisture);

            // ====== 发送水泵相关事件 ======
            if (soil_moisture < SOIL_MOISTURE_THRESHOLD)  // SOIL_MOISTURE_THRESHOLD 应该是20
            {
                if (!last_was_dry && pump_event != RT_NULL)
                {
                    rt_event_send(pump_event, EVENT_PUMP_WATER_NEEDED);
                    last_was_dry = RT_TRUE;
                    rt_kprintf("[EVENT] Soil too dry (%d%% < %d%%), send water needed event\n",
                              soil_moisture, SOIL_MOISTURE_THRESHOLD);
                }
            }
            else if (soil_moisture > RESET_WATERED_THRESHOLD)  // RESET_WATERED_THRESHOLD 应该是30
            {
                if (last_was_dry && pump_event != RT_NULL)
                {
                    rt_event_send(pump_event, EVENT_PUMP_WATER_STOP);
                    last_was_dry = RT_FALSE;
                    rt_kprintf("[EVENT]  Soil moisture recovered (%d%%), send water stop event\n",
                              soil_moisture);
                }
            }
        }
        else
        {
            rt_kprintf("[SOIL] ADC read failed! Valid samples: %d/%d\n", valid_samples, samples);
        }

        rt_thread_mdelay(2000);
    }
}

// 优化后的OLED显示线程
static void oled_display_entry(void *parameter)
{
    // 数据缓存 - 使用独立变量存储最新值
    static int32_t humidity = -1;
    static int32_t temperature = -1;
    static int light = -1;
    char temp_str[16];
    char humi_str[16];
    char light_str[16];
    rt_err_t result;

    // 添加刷新频率控制
    static rt_tick_t last_refresh_time = 0;
    const int refresh_interval = 500; // 500ms刷新一次，比1秒更灵敏

    // 初始化OLED
    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_UpdateScreen();
    rt_kprintf("[OLED] ✅ Initialized successfully\n");

    // 显示启动界面
    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString("Smart Garden", Font_11x18, White);
    ssd1306_SetCursor(0, 25);
    ssd1306_WriteString("System Start", Font_11x18, White);
    ssd1306_SetCursor(0, 45);
    ssd1306_WriteString("Loading...", Font_11x18, White);
    ssd1306_UpdateScreen();

    rt_thread_mdelay(2000); // 显示启动界面2秒

    while (1)
    {
        rt_tick_t current_time = rt_tick_get();

        // 持续非阻塞接收所有传感器数据
        int32_t temp_new = temperature;
        int32_t humi_new = humidity;
        int light_new = light;

        int data_updated = 0; // 标记数据是否更新

        // 温度数据接收
        result = rt_mq_recv(TEMP_mq, &temp_new, sizeof(temp_new), 0);
        if (result == RT_EOK && temp_new != temperature) {
            temperature = temp_new;
            data_updated = 1;
        }

        // 湿度数据接收
        result = rt_mq_recv(HUMI_mq, &humi_new, sizeof(humi_new), 0);
        if (result == RT_EOK && humi_new != humidity) {
            humidity = humi_new;
            data_updated = 1;
        }

        // 光照数据接收
        result = rt_mq_recv(LIGHT_mq, &light_new, sizeof(light_new), 0);
        if (result == RT_EOK && light_new != light) {
            light = light_new;
            data_updated = 1;
        }

        // 检查是否需要刷新显示（数据更新或达到刷新间隔）
        if (data_updated || (current_time - last_refresh_time >= rt_tick_from_millisecond(refresh_interval)))
        {
            // 更新显示
            ssd1306_Fill(Black);

            // 显示温度
            ssd1306_SetCursor(0, 0);
            ssd1306_WriteString("T:", Font_11x18, White);
            if (temperature != -1) {
                snprintf(temp_str, sizeof(temp_str), "%d C", temperature);
            } else {
                snprintf(temp_str, sizeof(temp_str), "-- C");
            }
            ssd1306_SetCursor(25, 0);
            ssd1306_WriteString(temp_str, Font_11x18, White);

            // 显示湿度
            ssd1306_SetCursor(0, 20);
            ssd1306_WriteString("H:", Font_11x18, White);
            if (humidity != -1) {
                snprintf(humi_str, sizeof(humi_str), "%d %%", humidity);
            } else {
                snprintf(humi_str, sizeof(humi_str), "-- %%");
            }
            ssd1306_SetCursor(25, 20);
            ssd1306_WriteString(humi_str, Font_11x18, White);

            // 显示光照强度
            ssd1306_SetCursor(0, 40);
            ssd1306_WriteString("L:", Font_11x18, White);
            if (light != -1) {
                snprintf(light_str, sizeof(light_str), "%d lux", light);
            } else {
                snprintf(light_str, sizeof(light_str), "-- lux");
            }
            ssd1306_SetCursor(25, 40);
            ssd1306_WriteString(light_str, Font_11x18, White);

            ssd1306_UpdateScreen();
            last_refresh_time = current_time;

            // 调试信息
            static int refresh_count = 0;
            if (++refresh_count % 10 == 0) {
                rt_kprintf("[OLED] Refreshed #%d - T:%d H:%d L:%d\n",
                          refresh_count, temperature, humidity, light);
            }
        }

        rt_thread_mdelay(100); // 100ms检查一次，更灵敏的响应
    }
}

static void read_temp_entry(void *parameter)
{
    rt_device_t dev = RT_NULL;
    struct rt_sensor_data sensor_data;
    rt_size_t res;
    rt_uint8_t get_data_freq = 1;
    int32_t temp = -1;
    int32_t humi = -1;
    rt_err_t result;

    dev = rt_device_find("temp_dht11");
    if (dev == RT_NULL)
    {
        rt_kprintf("DHT11 device not found!\n");
        return;
    }

    if (rt_device_open(dev, RT_DEVICE_FLAG_RDWR) != RT_EOK)
    {
        rt_kprintf("open DHT11 device failed!\n");
        return;
    }

    rt_device_control(dev, RT_SENSOR_CTRL_SET_ODR, (void *)(&get_data_freq));
    rt_kprintf("DHT11 sensor initialized successfully\n");

    while (1)
    {
        // 添加读取超时保护
        res = rt_device_read(dev, 0, &sensor_data, 1);

        if (res == 1 && sensor_data.data.temp >= 0)
        {
            temp = (sensor_data.data.temp & 0xffff) >> 0;
            humi = (sensor_data.data.temp & 0xffff0000) >> 16;

            rt_kprintf("temp:%d C, humi:%d%%\n", temp, humi);

            // === 通过邮箱发送 ===
            send_data_via_mailbox(SENSOR_DATA_TEMP, temp);
            send_data_via_mailbox(SENSOR_DATA_HUMI, humi);
        }
        else
        {
            rt_kprintf("DHT11 read failed or invalid data\n");
        }

        static rt_bool_t last_was_hot = RT_FALSE; // 避免重复发事件

        // ====== 温度事件触发逻辑 ======
        if (temp > 20)  // 触发阈值（可改为 TEMP_THRESHOLD_ON）
        {
            if (!last_was_hot && temp_event != RT_NULL)
            {
                rt_event_send(temp_event, EVENT_TEMP_TOO_HIGH);
                last_was_hot = RT_TRUE;
                rt_kprintf("[EVENT] High temp (%d°C), event sent!\n", temp);
            }
        }
        else if (temp <= 19)  // 恢复阈值
        {
            if (last_was_hot && temp_event != RT_NULL)
            {
                rt_event_send(temp_event, EVENT_TEMP_NORMAL);
                last_was_hot = RT_FALSE;
                rt_kprintf("[EVENT]  Normal temp (%d°C), event sent!\n", temp);
            }
        }

        // 确保每次循环都有延迟
        rt_thread_mdelay(3000);
    }
}


static void read_light_entry(void *parameter)
{
    int light = -1;
    rt_err_t result;
    bh1750_device_t bh1750_dev;
    int read_errors = 0;
    const int max_errors = 5;

    // ====== 缓存机制变量 ======
    static int last_valid_light = -1;     // 最后有效的读数值
    static rt_tick_t last_read_time = 0;  // 上次读取时间
    static rt_tick_t last_send_time = 0;  // 上次发送时间（用于限流）

    // ====== 读取间隔控制（使用 tick 转换） ======
    const int read_interval_ms = 500;     // 每500ms读取一次传感器
    const int send_interval_ms = 200;     // 每200ms发送一次数据
    const rt_tick_t read_interval_ticks = read_interval_ms * RT_TICK_PER_SECOND / 1000;
    const rt_tick_t send_interval_ticks = send_interval_ms * RT_TICK_PER_SECOND / 1000;

    bh1750_dev = (bh1750_device_t)rt_malloc(sizeof(struct bh1750_device));
    if (bh1750_dev == RT_NULL)
    {
        rt_kprintf("[BH1750] Memory allocation failed!\n");
        return;
    }

    result = bh1750_init(bh1750_dev, "i2c2");
    if (result != RT_EOK)
    {
        rt_kprintf("[BH1750]  Initialization failed: %d\n", result);
        rt_free(bh1750_dev);
        return;
    }
    bh1750_power_on(bh1750_dev);
    rt_thread_mdelay(300);
    rt_kprintf("[BH1750] Initialized successfully\n");

    static rt_bool_t last_was_dark = RT_FALSE;
    static int last_sent_light = -1;
    static control_mode_t last_checked_mode = CONTROL_MODE_AUTO;

    while (1)
    {
        rt_tick_t current_time = rt_tick_get();
        rt_bool_t should_read_sensor = RT_FALSE;
        rt_bool_t should_send_data = RT_FALSE;

        // ====== 1. 根据时间决定是否读取传感器 ======
        if (current_time - last_read_time >= read_interval_ticks)
        {
            should_read_sensor = RT_TRUE;
            last_read_time = current_time;
        }

        // ====== 2. 决定是否发送数据 ======
        if (current_time - last_send_time >= send_interval_ticks)
        {
            should_send_data = RT_TRUE;
            last_send_time = current_time;
        }

        // ====== 3. 读取传感器 ======
        if (should_read_sensor)
        {
            rt_tick_t read_start = rt_tick_get();

            // 读取传感器
            float light_float = bh1750_read_light(bh1750_dev);
            light = (int)(light_float + 0.5f);

            rt_tick_t read_end = rt_tick_get();
            rt_tick_t read_duration = read_end - read_start;

            // 计算实际耗时（毫秒）
            int duration_ms = (read_duration * 1000) / RT_TICK_PER_SECOND;

            // 如果读取时间过长，打印警告
            if (duration_ms > 100)
            {
                rt_kprintf("[BH1750] Read took %d ms\n", duration_ms);
            }

            if (light >= 0 && light <= 65535)
            {
                // 读取成功，更新有效值
                last_valid_light = light;
                read_errors = 0;
                if (duration_ms > 50)  // 只在耗时较长时打印
                {
                    rt_kprintf("[BH1750] Read: %d lux (took %d ms)\n", light, duration_ms);
                }
            }
            else
            {
                // 读取失败，使用上一次的有效值
                read_errors++;
                rt_kprintf("[BH1750] Read error #%d: value=%.1f\n", read_errors, light_float);

                if (read_errors >= max_errors)
                {
                    // 连续失败，重新初始化传感器
                    bh1750_power_on(bh1750_dev);
                    rt_thread_mdelay(200);
                    read_errors = 0;
                }

                // 如果有缓存值，使用缓存值
                if (last_valid_light != -1)
                {
                    light = last_valid_light;
                }
                else
                {
                    // 没有缓存值，跳过本次发送
                    should_send_data = RT_FALSE;
                }
            }
        }
        else
        {
            // 不需要读取传感器时，使用上一次的有效值
            if (last_valid_light != -1)
            {
                light = last_valid_light;
            }
            else
            {
                // 还没有有效数据，跳过发送
                should_send_data = RT_FALSE;
            }
        }

        // ====== 4. 发送数据到邮箱和事件处理 ======
        if (should_send_data && light >= 0 && light <= 65535)
        {
            // 发送到邮箱
            send_data_via_mailbox(SENSOR_DATA_LIGHT, light);

            // 处理控制模式相关逻辑
            rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
            control_mode_t current_mode = control_mode;
            rt_mutex_release(control_mutex);

            // 自动模式下的事件处理
            if (current_mode == CONTROL_MODE_AUTO)
            {
                // 仅在光照值变化或模式切换时发送事件
                if (last_sent_light == -1 || light != last_sent_light || last_checked_mode != current_mode)
                {
                    if (light < LIGHT_THRESHOLD_ON)
                    {
                        rt_event_send(light_event, EVENT_LIGHT_TOO_DARK);
                        last_was_dark = RT_TRUE;
                        rt_kprintf("[EVENT] Light too dark (%d lux)\n", light);
                    }
                    else if (light > LIGHT_THRESHOLD_OFF)
                    {
                        rt_event_send(light_event, EVENT_LIGHT_NORMAL);
                        last_was_dark = RT_FALSE;
                        rt_kprintf("[EVENT] Light normal (%d lux)\n", light);
                    }

                    last_sent_light = light;
                }
                last_checked_mode = current_mode;
            }
            else
            {
                // 不在自动模式，重置状态
                last_checked_mode = current_mode;
                last_sent_light = -1;
            }
        }

        // ====== 5. 主动让出CPU，避免长时间占用 ======
        rt_thread_mdelay(50);
    }

    rt_free(bh1750_dev);
}

static int rt_hw_dht11_port(void)
{
    struct rt_sensor_config cfg;

    cfg.intf.user_data = (void *)DHT11_DATA_PIN;
    rt_hw_dht11_init("dht11", &cfg);

    return RT_EOK;
}
INIT_COMPONENT_EXPORT(rt_hw_dht11_port);

static struct at_device_esp8266 esp0 =
{
    ESP8266_SAMPLE_DEIVCE_NAME,
    ESP8266_SAMPLE_CLIENT_NAME,

    ESP8266_SAMPLE_WIFI_SSID,
    ESP8266_SAMPLE_WIFI_PASSWORD,
    ESP8266_SAMPLE_RECV_BUFF_LEN,
};

static int esp8266_device_register(void)
{
    struct at_device_esp8266 *esp8266 = &esp0;

    int ret = at_device_register(&(esp8266->device),
                                 esp8266->device_name,
                                 esp8266->client_name,
                                 AT_DEVICE_CLASS_ESP8266,
                                 (void *) esp8266);
    return ret; // Return the result of registration
}


int main(void)
{

    // 显示系统内存信息
       rt_size_t total, used, max_used;
       rt_memory_info(&total, &used, &max_used);
       rt_kprintf("[MEMORY] Total: %d, Used: %d, Max used: %d\n", total, used, max_used);

       // 1. 定义 NTP 同步信号量
           rt_sem_t ntp_sem = RT_NULL;
           ntp_sem = rt_sem_create("ntp_sync", 0, RT_IPC_FLAG_FIFO);
           if (ntp_sem == RT_NULL) {
               LOG_E("Create ntp_sem failed!");
           }

    // 1. 硬件检查
    pwm_detailed_check();



    // 1. 初始化 ESP32 通信模块
        esp32_comm_init();

        // 2. 注册你的处理函数
        esp32_register_callback(my_result_handler);

        esp8266_device_register();
        rtc_init_with_default();
           network_wait_ready(NETWORK_WAIT_TIMEOUT_SEC);

           if (st7789_register("lcd") != RT_EOK)
           {
               LOG_E("Failed to register ST7789 LCD!");
           }
           else
           {
               LOG_I("ST7789 LCD registered successfully");
           }

           rt_thread_t ntp_thread = rt_thread_create("ntp_sync", ntp_thread_entry, ntp_sem, 2048, 15, 10);
           if (ntp_thread != RT_NULL)
           {
               rt_thread_startup(ntp_thread);
               LOG_I("NTP sync thread created");
           }
           else
           {
               LOG_E("Failed to create NTP thread");
           }

           rt_thread_t lcd_time_thread = rt_thread_create("lcd_time",
                                                          lcd_time_display_thread_entry,
                                                          RT_NULL,
                                                          1536,
                                                          20,
                                                          10);
           if (lcd_time_thread != RT_NULL)
           {
               rt_thread_startup(lcd_time_thread);
               LOG_I("LCD time display thread created");
           }




    // 2. 创建邮箱和队列
        #define SENSOR_MB_SIZE  20  // 邮箱容量，可根据需要调整
        sensor_mailbox = rt_mb_create("sensor_mb", SENSOR_MB_SIZE, RT_IPC_FLAG_FIFO);
        if (sensor_mailbox == RT_NULL) {
            rt_kprintf("[MAIN] CRITICAL: Failed to create sensor mailbox!\n");
            // 尝试系统重启
            rt_thread_mdelay(1000);
            rt_hw_cpu_reset();
            return RT_ERROR;
        } else {
            rt_kprintf("[MAIN]  Sensor mailbox created (size: %d)\n", SENSOR_MB_SIZE);
        }

    // 为OneNET上传和OLED显示创建队列
    HUMI_mq = rt_mq_create("HUMI_mq", sizeof(int32_t), 5, RT_IPC_FLAG_FIFO);
    TEMP_mq = rt_mq_create("TEMP_mq", sizeof(int32_t), 5, RT_IPC_FLAG_FIFO);
    LIGHT_mq = rt_mq_create("LIGHT_mq", sizeof(int32_t), 5, RT_IPC_FLAG_FIFO);
    SOIL_mq = rt_mq_create("SOIL_mq", sizeof(int32_t), 5, RT_IPC_FLAG_FIFO);
    RAINDROP_mq = rt_mq_create("RAINDROP_mq", sizeof(int32_t), 5, RT_IPC_FLAG_FIFO);
    // 创建OneNET命令消息队列
    ONENET_CMD_mq = rt_mq_create("ONENET_CMD_mq", sizeof(int), 10, RT_IPC_FLAG_FIFO);
    if (ONENET_CMD_mq == RT_NULL)
    {
        rt_kprintf("OneNET command message queue creation failed!\n");
    }
    else
    {
        rt_kprintf("OneNET command message queue created successfully\n");
    }

    // 创建RGB LED控制消息队列
    RGB_LED_mq = rt_mq_create("RGB_LED_mq", sizeof(int), 10, RT_IPC_FLAG_FIFO);
    if (RGB_LED_mq == RT_NULL)
    {
        rt_kprintf("RGB LED message queue creation failed!\n");
    }
    else
    {
        rt_kprintf("RGB LED message queue created successfully\n");
    }

    // 创建风扇控制消息队列（直接使用全局变量）
       fan_cmd_mq = rt_mq_create("fan_cmd_mq", sizeof(int), 10, RT_IPC_FLAG_FIFO);
       if (fan_cmd_mq == RT_NULL)
       {
           rt_kprintf("[FAN] Failed to create command queue!\n");
       }
       else
       {
           rt_kprintf("[FAN]  Command message queue created successfully\n");
       }

        // 2. 设置风扇的温度消息队列
           fan_set_temp_mq(TEMP_mq);

    // ========== 新增：创建管道状态消息队列 ==========
    PIPE_STATUS_mq = rt_mq_create("PIPE_mq", sizeof(int), 10, RT_IPC_FLAG_FIFO);
    if (PIPE_STATUS_mq == RT_NULL)
    {
        rt_kprintf("[PIPE]  Pipe status message queue creation failed!\n");
    }
    else
    {
        rt_kprintf("[PIPE] Pipe status message queue created successfully\n");
    }

    // 3. 创建事件组
    light_event = rt_event_create("light_evt", RT_IPC_FLAG_FIFO);
    temp_event = rt_event_create("temp_evt", RT_IPC_FLAG_FIFO);
    pump_event = rt_event_create("pump_evt", RT_IPC_FLAG_FIFO);
    sg90_event = rt_event_create("sg90_evt", RT_IPC_FLAG_FIFO);

    // 4. 创建互斥量
    uart_mutex = rt_mutex_create("uart_mutex", RT_IPC_FLAG_FIFO);

    // 1. 初始化蜂鸣器引脚
        rt_pin_mode(BUZZER_PIN, PIN_MODE_OUTPUT);
        rt_pin_write(BUZZER_PIN, PIN_LOW);
        rt_kprintf("[MAIN] Buzzer pin (PB1) initialized.\n");

        // 2. 创建蜂鸣器关闭定时器 (单次触发, 500ms)
        g_buzzer_timer = rt_timer_create("buzzer_off",
                                         buzzer_off_timeout,
                                         RT_NULL,
                                         rt_tick_from_millisecond(500),
                                         RT_TIMER_FLAG_ONE_SHOT);
        if (g_buzzer_timer == RT_NULL) {
            rt_kprintf("[MAIN] ERROR: Failed to create buzzer timer!\n");
        } else {
            rt_kprintf("[MAIN] Buzzer timer created successfully.\n");
        }



    /* 初始化 JQ6500 语音模块 */
    if (jq6500_init("uart5") != RT_EOK)
    {
        rt_kprintf("[MAIN] JQ6500 initialization failed!\n");
    }
    else
    {
        rt_kprintf("[MAIN] JQ6500 initialized successfully\n");
        /* 设置音量*/
        jq6500_set_volume(30);
    }


    // 中高优先级：事件处理、网络
    rt_thread_t sensor_dispatcher_thread = rt_thread_create("sensor_disp",
                                                            sensor_dispatcher_entry,
                                                            RT_NULL,
                                                            2048,
                                                            RT_THREAD_PRIORITY_MAX / 3 - 2, // 略低于默认
                                                            20);
    if (sensor_dispatcher_thread != RT_NULL) rt_thread_startup(sensor_dispatcher_thread);

    rt_thread_t temp_evt_thread = rt_thread_create("temp_evt",
                                                   temp_event_handler_entry,
                                                   RT_NULL,
                                                   1024,
                                                   RT_THREAD_PRIORITY_MAX / 2 - 2, // 略低于默认
                                                   20);
    if (temp_evt_thread != RT_NULL) rt_thread_startup(temp_evt_thread);

    rt_thread_t light_evt_thread = rt_thread_create("light_evt",
                                                    light_event_handler_entry,
                                                    RT_NULL,
                                                    1024,
                                                    RT_THREAD_PRIORITY_MAX / 2 - 2, // 略低于默认
                                                    20);
    if (light_evt_thread != RT_NULL) rt_thread_startup(light_evt_thread);

    rt_thread_t pump_evt_thread = rt_thread_create("pump_evt",
                                                   pump_event_handler_entry,
                                                   RT_NULL,
                                                   1024,
                                                   RT_THREAD_PRIORITY_MAX / 2 - 2, // 略低于默认
                                                   20);
    if (pump_evt_thread != RT_NULL) rt_thread_startup(pump_evt_thread);

    rt_thread_t sg90_evt_thread = rt_thread_create("sg90_evt",
                                                   sg90_event_handler_entry,
                                                   RT_NULL,
                                                   1024,
                                                   RT_THREAD_PRIORITY_MAX / 2 - 2, // 略低于默认
                                                   20);
    if (sg90_evt_thread != RT_NULL) rt_thread_startup(sg90_evt_thread);

    // 中优先级：传感器读取、控制、显示
    rt_thread_t dht11_thread = rt_thread_create("dht_tem",
                                                read_temp_entry,
                                                RT_NULL,
                                                1024,
                                                RT_THREAD_PRIORITY_MAX / 2,
                                                20);
    if (dht11_thread != RT_NULL) rt_thread_startup(dht11_thread);

    rt_thread_t bh1750_thread = rt_thread_create("bh1750",
                                                 read_light_entry,
                                                 RT_NULL,
                                                 1024,
                                                 RT_THREAD_PRIORITY_MAX / 2,
                                                 20);
    if (bh1750_thread != RT_NULL) rt_thread_startup(bh1750_thread);

    rt_thread_t soil_thread = rt_thread_create("soil_moisture",
                                               read_soil_moisture_entry,
                                               RT_NULL,
                                               1024,
                                               RT_THREAD_PRIORITY_MAX / 2,
                                               20);
    if (soil_thread != RT_NULL) rt_thread_startup(soil_thread);

    rt_thread_t raindrop_thread = rt_thread_create("raindrop",
                                                   read_raindrop_entry,
                                                   RT_NULL,
                                                   1024,
                                                   RT_THREAD_PRIORITY_MAX / 2,
                                                   20);
    if (raindrop_thread != RT_NULL) rt_thread_startup(raindrop_thread);

    rt_thread_t oled_thread = rt_thread_create("oled_disp",
                                               oled_display_entry,
                                               RT_NULL,
                                               1024,
                                               RT_THREAD_PRIORITY_MAX / 2 + 2, // 略高于默认
                                               20);
    if (oled_thread != RT_NULL) rt_thread_startup(oled_thread);

    rt_thread_t fan_thread = rt_thread_create("fan_ctrl",
                                              fan_control_thread_entry,
                                              RT_NULL,
                                              1024,
                                              RT_THREAD_PRIORITY_MAX / 2,
                                              20);
    if (fan_thread != RT_NULL) rt_thread_startup(fan_thread);

    rt_thread_t rgb_led_thread = rt_thread_create("rgb_led",
                                                  rgb_led_control_entry,
                                                  RT_NULL,
                                                  1024,
                                                  RT_THREAD_PRIORITY_MAX / 2,
                                                  20);
    if (rgb_led_thread != RT_NULL) rt_thread_startup(rgb_led_thread);

    // 低优先级：网络上传、串口接收
    rt_thread_t onenet_thread = rt_thread_create("onenet_pub",
                                                 onenet_publish_entry,
                                                 RT_NULL,
                                                 2048,
                                                 RT_THREAD_PRIORITY_MAX / 2 + 4, // 降低优先级
                                                 20);
    if (onenet_thread) rt_thread_startup(onenet_thread);

    rt_thread_t uart4_thread = rt_thread_create("uart4_rcv",
                                                uart4_receive_entry,
                                                RT_NULL,
                                                1024,
                                                RT_THREAD_PRIORITY_MAX / 2 + 4, // 降低优先级
                                                20);
    if (uart4_thread != RT_NULL) rt_thread_startup(uart4_thread);

    rt_thread_t onenet_cmd_thread = rt_thread_create("onenet_cmd",
                                                     onenet_cmd_process_entry,
                                                     RT_NULL,
                                                     1024,
                                                     RT_THREAD_PRIORITY_MAX / 2 + 4, // 降低优先级
                                                     20);
    if (onenet_cmd_thread != RT_NULL) rt_thread_startup(onenet_cmd_thread);


          //创建 LPUART1 接收线程
        rt_thread_t tid_lpuart = rt_thread_create("lpu6art_rx",
                                           lpuart1_rx_thread_entry,
                                           RT_NULL,
                                           2048,
                                           25,
                                           10);
        if (tid_lpuart != RT_NULL) {
            rt_thread_startup(tid_lpuart);
            rt_kprintf("[MAIN] LPUART1 anomaly detection thread started.\n");
        } else {
            rt_kprintf("[MAIN] ERROR: Failed to create lpuart_rx thread!\n");
        }


    onenet_mqtt_init();
    onenet_set_cmd_rsp_cb(onenet_cmd_rsp_cb);

    rt_kprintf("System initialization completed. Starting main loop...\n");

    return RT_EOK;
}
