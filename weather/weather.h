#ifndef __WEATHER_H__
#define __WEATHER_H__

// 单日天气信息
struct daily_weather {
    char date[12];          // 日期 YYYY-MM-DD
    char weather[20];       // 白天天气状况
    char temp_high[8];      // 最高温度
    char temp_low[8];       // 最低温度
    char humidity[8];       // 湿度
};

// 多日天气信息
struct weather_info {
    char city[20];
    char update_time[32];
    struct daily_weather daily[3];  // 3天的天气
};

void weather_init(void);
struct weather_info* weather_get(void);

#endif
