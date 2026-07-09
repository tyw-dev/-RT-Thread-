#include "pump.h"
#include <rtdbg.h>

#define DBG_TAG "PUMP"
#define DBG_LVL DBG_LOG

// 原有全局变量
static rt_bool_t pump_current_state = RT_FALSE;  // 水泵当前状态
static rt_bool_t pump_auto_mode = RT_TRUE;       // 自动控制模式
static rt_mq_t soil_mq = RT_NULL;                // 土壤湿度消息队列句柄
static rt_bool_t is_raining = RT_FALSE;          // 雨滴传感器状态

// 新增：高级控制所需全局状态变量（static确保仅本文件可见）
static rt_bool_t pump_running = RT_FALSE;        // 标记水泵是否正在运行（避免重复启动）
static rt_bool_t has_watered = RT_FALSE;         // 标记是否已完成一次浇水（防重复）
static rt_timer_t pump_timer = RT_NULL;          // 水泵关闭定时器（全局统一管理）

/**
 * @brief 设置土壤湿度消息队列
 * @param soil_mq_ptr 土壤湿度消息队列指针
 */
//void pump_set_soil_mq(rt_mq_t soil_mq_ptr)
//{
//    soil_mq = soil_mq_ptr;
//    LOG_I("Soil moisture message queue set for pump control");
//}

/**
 * @brief 设置雨滴传感器状态
 * @param raining RT_TRUE: 下雨, RT_FALSE: 干燥
 */
void pump_set_rain_status(rt_bool_t raining)
{
    is_raining = raining;
    LOG_D("Rain status updated: %s", raining ? "RAINING" : "DRY");
}

/**
 * @brief 初始化水泵控制引脚
 */
void pump_init(void)
{
    // 设置引脚为输出模式 - 使用推挽输出
    rt_pin_mode(PUMP_PIN, PIN_MODE_OUTPUT);

    // 初始状态关闭水泵
    pump_set_state(RT_FALSE);

    LOG_I("Water pump initialized (Pin: PA%d, Mode: OUTPUT)", 8);
}

/**
 * @brief 设置水泵状态
 * @param state RT_TRUE: 开启水泵, RT_FALSE: 关闭水泵
 */
void pump_set_state(rt_bool_t state)
{
    if (state)
    {
        rt_pin_write(PUMP_PIN, PUMP_ON_LEVEL);
        pump_current_state = RT_TRUE;
        pump_running = RT_TRUE;  // 联动更新运行状态标志
        LOG_I("Water pump turned ON");
    }
    else
    {
        rt_pin_write(PUMP_PIN, PUMP_OFF_LEVEL);
        pump_current_state = RT_FALSE;
        pump_running = RT_FALSE;  // 联动更新运行状态标志
        LOG_I("Water pump turned OFF");
    }
}

/**
 * @brief 获取水泵当前状态
 * @return RT_TRUE: 水泵开启, RT_FALSE: 水泵关闭
 */
rt_bool_t pump_get_state(void)
{
    return pump_current_state;
}

/**
 * @brief 定时器回调函数：浇水时长到后关闭水泵（核心辅助函数）
 */
static void pump_timer_callback(void *parameter)
{
    pump_set_state(RT_FALSE);  // 关闭水泵
    has_watered = RT_TRUE;     // 标记为"已完成一次浇水"，触发防重复逻辑
    LOG_I("Pump stopped after %dms, watering completed", PUMP_RUN_TIME);
}

/**
 * @brief 高级水泵控制函数（定时器+防重复浇水）
 * @param soil_moisture 当前土壤湿度百分比
 * @param is_raining 是否在下雨
 * 核心逻辑：定时器精确控制浇水时长，防重复标志避免短时间反复浇水
 */
//void pump_advanced_control(int soil_moisture, rt_bool_t is_raining)
//{
//    if (!pump_auto_mode)  // 非自动模式直接返回
//        return;
//
//    // 1. 重置浇水标志：土壤湿度恢复到30%以上（阈值+10），允许下次浇水
//    if (has_watered && soil_moisture > RESET_WATERED_THRESHOLD)
//    {
//        has_watered = RT_FALSE;
//        LOG_I("Soil moisture recovered to %d%%, reset watering flag", soil_moisture);
//    }
//
//    // 2. 启动条件：自动模式+土壤干燥+不下雨+水泵未运行+未浇过水（四重保障）
//    if (soil_moisture < SOIL_MOISTURE_THRESHOLD &&  // 土壤湿度<20%
//        !is_raining &&                              // 不下雨
//        !pump_running &&                            // 水泵未运行
//        !has_watered)                               // 未完成过浇水（防重复核心）
//    {
//        // 启动水泵
//        pump_set_state(RT_TRUE);
//        LOG_I("Pump STARTED - Soil: %d%% < %d%%, No rain, First watering",
//              soil_moisture, SOIL_MOISTURE_THRESHOLD);
//
//        // 3. 定时器管理：先删除旧定时器（避免冲突），再创建新定时器
//        if (pump_timer != RT_NULL)
//        {
//            rt_timer_stop(pump_timer);
//            rt_timer_delete(pump_timer);
//            pump_timer = RT_NULL;  // 置空避免野指针
//        }
//
//        // 创建一次性定时器：PUMP_RUN_TIME后触发回调关闭水泵
//        pump_timer = rt_timer_create("pump_timer",
//                                    pump_timer_callback,  // 回调函数
//                                    RT_NULL,              // 回调参数（无）
//                                    rt_tick_from_millisecond(PUMP_RUN_TIME),  // 浇水时长（转系统滴答数）
//                                    RT_TIMER_FLAG_ONE_SHOT);  // 一次性触发
//
//        if (pump_timer != RT_NULL)
//        {
//            rt_timer_start(pump_timer);  // 启动定时器
//            LOG_D("Pump timer created, will stop after %dms", PUMP_RUN_TIME);
//        }
//        else
//        {
//            LOG_E("Failed to create pump timer! Emergency stop pump.");
//            pump_set_state(RT_FALSE);  // 定时器创建失败，紧急关闭水泵
//        }
//    }
//
//    // 调试日志：输出当前所有状态，方便问题排查
//    LOG_D("Advanced Ctrl - Soil: %d%%, Rain: %s, Pump: %s, Watered: %s",
//          soil_moisture,
//          is_raining ? "RAINING" : "DRY",
//          pump_running ? "RUNNING" : "STOPPED",
//          has_watered ? "YES" : "NO");
//}


/**
 * @brief 水泵控制线程入口函数（核心执行线程）
 * @param parameter 线程参数
 */
//void pump_control_thread_entry(void *parameter)
//{
//    int soil_moisture = -1;
//    rt_err_t result;
//
//    // 初始化水泵
//    pump_init();
//
//    LOG_I("Pump control thread started (Auto mode: ON, Threshold: %d%%, Advanced Ctrl Enabled)",
//          SOIL_MOISTURE_THRESHOLD);
//
//    // 等待消息队列初始化完成
//    rt_thread_mdelay(1000);
//
//    while (1)
//    {
//        // 检查土壤湿度消息队列是否就绪
//        if (soil_mq == RT_NULL)
//        {
//            LOG_W("Soil moisture message queue not set, waiting...");
//            rt_thread_mdelay(2000);
//            continue;
//        }
//
//        // 非阻塞读取土壤湿度数据（超时10ms，避免线程卡死）
//        result = rt_mq_recv(soil_mq, &soil_moisture, sizeof(soil_moisture), 10);
//
//        if (result == RT_EOK && soil_moisture != -1)
//        {
//            // 执行高级控制逻辑（定时器+防重复，替换原有简化版）
//            pump_advanced_control(soil_moisture, is_raining);
//
//            // 保留原有调试信息，优化输出格式
//            LOG_D("Thread Ctrl - Soil: %d%%, Rain: %s, Pump: %s",
//                  soil_moisture,
//                  is_raining ? "RAINING" : "DRY",
//                  pump_current_state ? "ON" : "OFF");
//        }
//        else if (result == -RT_ETIMEOUT)
//        {
//            // 超时为正常情况（无新数据），不输出日志避免冗余
//        }
//        else
//        {
//            LOG_W("Failed to read soil moisture data, result: %d", result);
//        }
//
//        // 按照配置间隔循环检查
//        rt_thread_mdelay(PUMP_CHECK_INTERVAL);
//    }
//}
