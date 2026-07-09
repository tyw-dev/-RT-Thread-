#include <rtthread.h>
#include <webclient.h>
#include <cJSON.h>
#include <string.h>
#include <time.h>

#define DBG_TAG "weather"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
#include <stdlib.h>
#include <weather.h>

// 使用 daily API 获取3天天气
#define WEATHER_URL "http://api.seniverse.com/v3/weather/daily.json?key=SpV_dDYOcPBSqdLdX&location=shanghai&language=en&unit=c&days=3"

struct weather_info current_weather = {0};

// 解析天气数据（支持多日）
static int parse_weather(const char *data)
{
    cJSON *root = RT_NULL;
    cJSON *results = RT_NULL;
    cJSON *result_item = RT_NULL;
    cJSON *location = RT_NULL;
    cJSON *daily = RT_NULL;
    cJSON *daily_item = RT_NULL;
    int daily_count = 0;

    // 清空旧数据
    rt_memset(&current_weather, 0, sizeof(struct weather_info));

    LOG_D("Raw data: %s", data);

    root = cJSON_Parse(data);
    if (!root) {
        LOG_E("Parse JSON failed");
        return -1;
    }

    // 获取 "results" 数组
    results = cJSON_GetObjectItem(root, "results");
    if (!results || !cJSON_IsArray(results) || cJSON_GetArraySize(results) == 0) {
        LOG_E("No results found in JSON");
        cJSON_Delete(root);
        return -1;
    }

    // 获取第一个结果
    result_item = cJSON_GetArrayItem(results, 0);
    if (!result_item) {
        LOG_E("Failed to get first result item");
        cJSON_Delete(root);
        return -1;
    }

    // 获取位置信息
    location = cJSON_GetObjectItem(result_item, "location");
    if (location) {
        cJSON *city = cJSON_GetObjectItem(location, "name");
        if (city && city->valuestring) {
            rt_strncpy(current_weather.city, city->valuestring, sizeof(current_weather.city) - 1);
        }
    }

    // 获取更新时间和每日预报
    cJSON *last_update = cJSON_GetObjectItem(result_item, "last_update");
    if (last_update && last_update->valuestring) {
        rt_strncpy(current_weather.update_time, last_update->valuestring, sizeof(current_weather.update_time) - 1);
    }

    // 获取 daily 数组
    daily = cJSON_GetObjectItem(result_item, "daily");
    if (!daily || !cJSON_IsArray(daily)) {
        LOG_E("Daily forecast not found");
        cJSON_Delete(root);
        return -1;
    }

    daily_count = cJSON_GetArraySize(daily);
    if (daily_count > 3) daily_count = 3;

    // 解析每天的天气
    for (int i = 0; i < daily_count; i++) {
        daily_item = cJSON_GetArrayItem(daily, i);
        if (!daily_item) continue;

        cJSON *date = cJSON_GetObjectItem(daily_item, "date");
        cJSON *text_day = cJSON_GetObjectItem(daily_item, "text_day");
        cJSON *high = cJSON_GetObjectItem(daily_item, "high");
        cJSON *low = cJSON_GetObjectItem(daily_item, "low");
        cJSON *humidity = cJSON_GetObjectItem(daily_item, "humidity");

        if (date && date->valuestring) {
            rt_strncpy(current_weather.daily[i].date, date->valuestring,
                      sizeof(current_weather.daily[i].date) - 1);
        }
        if (text_day && text_day->valuestring) {
            rt_strncpy(current_weather.daily[i].weather, text_day->valuestring,
                      sizeof(current_weather.daily[i].weather) - 1);
        }
        if (high && high->valuestring) {
            rt_strncpy(current_weather.daily[i].temp_high, high->valuestring,
                      sizeof(current_weather.daily[i].temp_high) - 1);
        }
        if (low && low->valuestring) {
            rt_strncpy(current_weather.daily[i].temp_low, low->valuestring,
                      sizeof(current_weather.daily[i].temp_low) - 1);
        }
        if (humidity && humidity->valuestring) {
            rt_strncpy(current_weather.daily[i].humidity, humidity->valuestring,
                      sizeof(current_weather.daily[i].humidity) - 1);
        }

        LOG_I("Day %d: %s, %s, %s/%s℃, %s%%",
              i + 1,
              current_weather.daily[i].date,
              current_weather.daily[i].weather,
              current_weather.daily[i].temp_high,
              current_weather.daily[i].temp_low,
              current_weather.daily[i].humidity);
    }

    cJSON_Delete(root);
    return 0;
}

// 获取天气（使用 webclient）
static void weather_fetch(void)
{
    char *response = RT_NULL;
    size_t resp_len = 0;
    int ret = -1;

    LOG_I("Fetching 3-day weather (HTTP)...");

    ret = webclient_request(WEATHER_URL,
                            RT_NULL,
                            RT_NULL,
                            0,
                            (void **)&response,
                            &resp_len);

    // webclient_request 返回的是接收到的数据长度，不是HTTP状态码
    if (ret >= 0 && response != RT_NULL) {
        LOG_D("Received %d bytes, Response len: %d", ret, (int)resp_len);

        // 确保有数据且能正常结束
        if (resp_len > 0) {
            response[resp_len] = '\0';
        }

        // 打印完整的原始数据用于调试
        LOG_D("Raw data: %s", response);

        // 尝试解析
        if (parse_weather(response) == 0) {
            LOG_I("Weather parse success!");
        } else {
            LOG_E("Parse JSON failed!");
        }

        free(response);
    } else {
        LOG_E("Network error, ret=%d", ret);
        if (response) free(response);
    }
}

// 天气线程
static void weather_thread_entry(void *parameter)
{
    while (1) {
        weather_fetch();
        rt_thread_mdelay(30 * 60 * 1000);  // 30分钟更新一次
    }
}

// 初始化天气
void weather_init(void)
{
    rt_thread_t tid = rt_thread_create("weather",
                                       weather_thread_entry,
                                       RT_NULL,
                                       4096,
                                       18,
                                       10);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("Weather thread created");
    } else {
        LOG_E("Failed to create weather thread");
    }
}

// 获取天气信息
struct weather_info* weather_get(void)
{
    return &current_weather;
}
