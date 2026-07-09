#include "lcd_time_display.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <time.h>
#include <weather.h>


#define DBG_TAG "lcd.time"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

extern volatile int ntp_synced;

#define LCD_TIME_WAIT_MAX_SEC  60

// 添加信号量句柄定义
static rt_sem_t ntp_sync_sem = RT_NULL;

static int lcd_time_is_valid(struct tm *tm)
{
    /* tm_year 为自 1900 起的年数，>=100 表示 2000 年及以后 */
    return (tm != RT_NULL && tm->tm_year >= 120);
}

static void lcd_draw_static_ui(void)
{
    st7789_clear(BLACK);
    ST7789_ShowString(10, 10, "=== SMART GARDEN ===", YELLOW, BLACK, 16);
    ST7789_ShowString(10, 50, "Time:", WHITE, BLACK, 16);
    ST7789_ShowString(10, 85, "Date:", WHITE, BLACK, 16);
    ST7789_ShowString(10, 130, "TOD:", WHITE, BLACK, 16);
    ST7789_ShowString(10, 165, "TOM:", WHITE, BLACK, 16);
    ST7789_ShowString(10, 200, "DAT:", WHITE, BLACK, 16);
}

static void lcd_refresh_time_date(const char *time_str, const char *date_str,
                                   char *last_time_str, char *last_date_str)
{
    if (strcmp(date_str, last_date_str) != 0)
    {
        st7789_fill_rect(80, 85, 150, 16, BLACK);
        ST7789_ShowString(80, 85, date_str, CYAN, BLACK, 16);
        strcpy(last_date_str, date_str);
    }

    if (strcmp(time_str, last_time_str) != 0)
    {
        st7789_fill_rect(80, 50, 100, 16, BLACK);
        ST7789_ShowString(80, 50, time_str, GREEN, BLACK, 16);
        strcpy(last_time_str, time_str);
    }
}

/**
 * 获取当前时间字符串
 */
void lcd_get_time_string(char *date_str, char *time_str, int len)
{
    time_t now = 0;
    struct tm *tm_now;

    /* 查找RTC设备 */
    rt_device_t rtc_dev = rt_device_find("rtc");
    if (!rtc_dev)
    {
        LOG_E("RTC device not found!");
        rt_snprintf(date_str, len, "2024-01-01 Mon");
        rt_snprintf(time_str, len, "00:00");
        return;
    }

    /* 从硬件RTC获取时间戳 */
    if (rt_device_control(rtc_dev, RT_DEVICE_CTRL_RTC_GET_TIME, &now) == RT_EOK)
    {
        tm_now = localtime(&now);
        if (tm_now)
        {
            static const char *week_str[] = {
                "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"
            };

            rt_snprintf(date_str, len, "%04d-%02d-%02d %s",
                        tm_now->tm_year + 1900,
                        tm_now->tm_mon + 1,
                        tm_now->tm_mday,
                        week_str[tm_now->tm_wday]);

            rt_snprintf(time_str, len, "%02d:%02d",
                        tm_now->tm_hour, tm_now->tm_min);
        }
    }
    else
    {
        LOG_E("Failed to get time from RTC");
        rt_snprintf(date_str, len, "2024-01-01 Mon");
        rt_snprintf(time_str, len, "00:00");
    }
}

/**
 * LCD时间显示初始化
 */
void lcd_time_display_init(void)
{
    /* 清屏 */
    st7789_clear(WHITE);

    /* 显示标题 - 使用正确的函数名 */
    ST7789_ShowString(10, 10, "Date & Time", BLUE, WHITE, 16);

    /* 画一条分隔线 */
    for (int i = 0; i < 240; i++) {
        st7789_draw_pixel(i, 45, BLACK);
    }
}

/**
 * LCD时间显示线程
 */


// 外部NTP同步标志
extern volatile int ntp_synced;



void lcd_time_display_thread_entry(void *parameter)
{
    char time_str[16];
    char last_time_str[16] = "";
    char date_str[32];
    char last_date_str[32] = "";
    struct weather_info *weather = RT_NULL;

    char last_city[20] = "";
    char last_daily_weather[3][20] = {{0}};
    char last_temp_range[3][24] = {{0}};

    time_t now;
    struct tm *tm_now;
    rt_bool_t need_refresh_time = RT_TRUE; // 强制首次刷新

    LOG_I("LCD time thread started");

    // 1. 尝试初始化天气
    weather_init();

    // 2. 创建信号量 (如果尚未创建)
    if (ntp_sync_sem == RT_NULL) {
        ntp_sync_sem = rt_sem_create("ntp_sync", 0, RT_IPC_FLAG_FIFO);
        if (ntp_sync_sem == RT_NULL) {
            LOG_E("Create ntp_sync semaphore failed!");
        }
    }

    // 3. 初始化 UI (清屏或绘制静态背景)
    // 如果有静态背景绘制函数，请在这里调用，例如 lcd_draw_static_ui();
    lcd_draw_static_ui();

    // 4. 主循环
    while (1)
    {
        // --- 获取当前时间数据 ---
        now = time(RT_NULL);
        tm_now = localtime(&now);

        // --- 处理时间显示逻辑 ---
        if (tm_now && lcd_time_is_valid(tm_now))
        {
            static const char *week_str[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};

            // 格式化日期和时间
            rt_snprintf(date_str, sizeof(date_str), "%04d-%02d-%02d %s",
                        tm_now->tm_year + 1900, tm_now->tm_mon + 1, tm_now->tm_mday,
                        week_str[tm_now->tm_wday]);

            rt_snprintf(time_str, sizeof(time_str), "%02d:%02d:%02d",
                        tm_now->tm_hour, tm_now->tm_min, tm_now->tm_sec);

            // 只有变化了才刷新，或者需要强制刷新时
            if (need_refresh_time ||
                strcmp(date_str, last_date_str) != 0 ||
                strcmp(time_str, last_time_str) != 0)
            {
                lcd_refresh_time_date(time_str, date_str, last_time_str, last_date_str);
                strcpy(last_date_str, date_str);
                strcpy(last_time_str, time_str);
                need_refresh_time = RT_FALSE; // 重置标志
            }
        }
        else
        {
            // RTC 时间无效，显示提示 (非阻塞闪烁)
            static int blink_timer = 0;
            if (++blink_timer % 10 == 0) {
                st7789_fill_rect(80, 50, 120, 16, BLACK);
                ST7789_ShowString(80, 50, "No Time", RED, BLACK, 16);
            }
        }

        // --- 处理天气显示逻辑 ---
        weather = weather_get();
        if (weather && strlen(weather->city) > 0)
        {
            int need_update = 0;

            // 检查城市是否变化
            if (strcmp(weather->city, last_city) != 0) {
                need_update = 1;
            }

            // 检查每天的天气是否有变化
            for (int i = 0; i < 3; i++) {
                if (strcmp(weather->daily[i].weather, last_daily_weather[i]) != 0) {
                    need_update = 1;
                }

                char temp_range[24];
                rt_snprintf(temp_range, sizeof(temp_range), "%s~%s C",
                           weather->daily[i].temp_low, weather->daily[i].temp_high);
                if (strcmp(temp_range, last_temp_range[i]) != 0) {
                    need_update = 1;
                }
            }

            if (need_update)
            {
                // 【新增】强制清除 "Fetching weather..." 提示语所在的区域
                    st7789_fill_rect(70, 130, 150, 80, BLACK);
                // 更新城市名（可选，显示在第一行）
                if (strcmp(weather->city, last_city) != 0) {
                    st7789_fill_rect(10, 110, 200, 16, BLACK);
                    ST7789_ShowString(10, 110, weather->city, YELLOW, BLACK, 16);
                    strcpy(last_city, weather->city);
                }

                // 更新每天的天气
                for (int i = 0; i < 3; i++) {
                    int y_pos = 130 + i * 35;  // 每行间隔35像素

                    // 显示天气状况
                    char weather_text[20];
                    rt_snprintf(weather_text, sizeof(weather_text), "%-13s",
                               weather->daily[i].weather);
                    st7789_fill_rect(60, y_pos, 80, 16, BLACK);
                    ST7789_ShowString(60, y_pos, weather_text, CYAN, BLACK, 16);

                    // 显示温度范围
                    char temp_text[24];
                    rt_snprintf(temp_text, sizeof(temp_text), "%s~%s C",
                               weather->daily[i].temp_low, weather->daily[i].temp_high);
                    st7789_fill_rect(170, y_pos, 100, 16, BLACK);
                    ST7789_ShowString(170, y_pos, temp_text, RED, BLACK, 16);

                    // 保存到缓存
                    strcpy(last_daily_weather[i], weather->daily[i].weather);
                    rt_snprintf(last_temp_range[i], sizeof(last_temp_range[i]), "%s", temp_text);
                }

                LOG_D("Weather UI Updated for 3 days");
            }
        }
        else if (weather && strlen(weather->city) == 0)
        {
            // 首次获取或未获取到数据时显示等待提示
            static int first_time = 1;
            if (first_time) {
                st7789_fill_rect(70, 130, 150, 80, BLACK);
                ST7789_ShowString(70, 150, "Fetching weather...", YELLOW, BLACK, 16);
                first_time = 0;
            }
        }

        // --- 关键：等待 NTP 信号或超时 ---
        // rt_sem_take 会让线程挂起，直到信号量被释放 或 超时
        // 这样既不会占用 CPU 死循环，又能及时响应 NTP 完成事件
        rt_err_t result = rt_sem_take(ntp_sync_sem, rt_tick_from_millisecond(1000));

        // 如果收到信号 (RT_EOK)，说明 NTP 同步完成了，下一次循环会读取到新时间
        // 为了确保界面立即刷新，我们设置一个标志
        if (result == RT_EOK) {
            LOG_I("Received NTP sync signal, will refresh time");
            need_refresh_time = RT_TRUE;
        }
        // 如果超时 (RT_ETIMEOUT)，继续循环显示旧时间，不执行任何操作
    }
}


/*
 * 新增：专门用来显示物体检测结果的函数
 * 注意：这里的 static 去掉了，为了让 main.c 能调用它
 */
void lcd_show_object_result(const char* label) {
    // 如果是 "none"，显示无物体
    if (rt_strcmp(label, "none") == 0) {
        st7789_fill_rect(10, 260, 240, 20, BLACK); // 清除旧字 (x=10, y=180)
        ST7789_ShowString(10, 260, "Status: Empty", GREEN, BLACK, 16);
    }
    // 如果是具体物体，比如 "cup"
    else {
        char buf[32];
        rt_snprintf(buf, sizeof(buf), "Object: %s", label);
        st7789_fill_rect(10, 260, 240, 20, BLACK); // 清除旧字
        ST7789_ShowString(10, 260, buf, GREEN, BLACK, 16); // 用红色显示，醒目
    }
}
