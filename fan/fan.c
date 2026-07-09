/*
 * Copyright (c) 2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-09-10     RT-Thread    first version
 */

#include "fan.h"
#include <rtdbg.h>
#include "control.h"

#define DBG_TAG "FAN"
#define DBG_LVL DBG_LOG

// 新增：外部声明（在main.c中定义的消息队列）
// 修改外部声明
extern rt_mq_t fan_cmd_mq;  // 注意变量名改为小写

static rt_mutex_t fan_mutex = RT_NULL;
static rt_bool_t fan_current_state = RT_FALSE;
static rt_mq_t temp_mq = RT_NULL;

void fan_set_temp_mq(rt_mq_t temp_mq_ptr)
{
    temp_mq = temp_mq_ptr;
    LOG_I("Temperature message queue set for fan control");
}

void fan_init(void)
{
    if (fan_mutex == RT_NULL)
    {
        fan_mutex = rt_mutex_create("fan_mutex", RT_IPC_FLAG_FIFO);
        if (fan_mutex == RT_NULL)
        {
            LOG_E("Failed to create fan mutex!");
        }
    }

    rt_pin_mode(FAN_PIN, PIN_MODE_OUTPUT);
    fan_set_state(RT_FALSE);
    LOG_I("Fan initialized (Pin: PC%d)", 8);
}

static void _fan_set_state(rt_bool_t state)
{
    if (state)
    {
        rt_pin_write(FAN_PIN, FAN_ON_LEVEL);
        fan_current_state = RT_TRUE;
        LOG_I("Fan turned ON");
    }
    else
    {
        rt_pin_write(FAN_PIN, FAN_OFF_LEVEL);
        fan_current_state = RT_FALSE;
        LOG_I("Fan turned OFF");
    }
}

void fan_set_state(rt_bool_t state)
{
    if (fan_mutex)
    {
        rt_mutex_take(fan_mutex, RT_WAITING_FOREVER);
        _fan_set_state(state);
        rt_mutex_release(fan_mutex);
    }
    else
    {
        _fan_set_state(state);
    }
}

rt_bool_t fan_get_state(void)
{
    return fan_current_state;
}

// 修改这个函数，不再依赖全局模式
void fan_auto_control(int temperature)
{
    // 修改：检查风扇自己的模式
    device_mode_t current_fan_mode = get_fan_mode();

    // 只在自动模式下执行自动控制
    if (current_fan_mode != DEVICE_MODE_AUTO)
        return;

    // 滞回控制逻辑
    if (temperature > TEMP_THRESHOLD_ON && !fan_current_state)
    {
        fan_set_state(RT_TRUE);
        LOG_I("🌡️ Temperature %dC > %dC, turning FAN ON", temperature, TEMP_THRESHOLD_ON);
    }
    else if (temperature < TEMP_THRESHOLD_OFF && fan_current_state)
    {
        fan_set_state(RT_FALSE);
        LOG_I("🌡️ Temperature %dC < %dC, turning FAN OFF", temperature, TEMP_THRESHOLD_OFF);
    }
}

void fan_control_thread_entry(void *parameter)
{
    int temperature = -1;
    rt_err_t result;
    int fan_cmd = -1;

    fan_init();
    LOG_I("Fan control thread started (Threshold: %dC)", TEMP_THRESHOLD_ON);

    // 等待温度消息队列初始化
    while (temp_mq == RT_NULL)
    {
        LOG_W("Temperature message queue not set, waiting...");
        rt_thread_mdelay(1000);
    }

    while (1)
    {
        // 1. 处理来自APP的风扇控制命令（非阻塞）
        if (fan_cmd_mq != RT_NULL)  // 使用fan_cmd_mq
        {
            result = rt_mq_recv(fan_cmd_mq, &fan_cmd, sizeof(fan_cmd), 0);
            if (result == RT_EOK)
            {
                LOG_I("Received fan control command: %d", fan_cmd);
                app_set_fan_control(fan_cmd);
            }
        }

        // 2. 根据当前风扇控制模式执行相应操作
        // 修改这里：使用独立的设备模式，而不是全局模式
        device_mode_t current_fan_mode = get_fan_mode();  // 获取风扇自己的模式
        rt_bool_t manual_state;

        // 手动模式
        if (current_fan_mode == DEVICE_MODE_MANUAL)
        {
            // 获取手动状态
            rt_mutex_take(control_mutex, RT_WAITING_FOREVER);
            manual_state = manual_control.fan_state;
            rt_mutex_release(control_mutex);

            if (manual_state != fan_current_state)
            {
                fan_set_state(manual_state);
                LOG_D("FAN MANUAL - Fan state set to %s", manual_state ? "ON" : "OFF");
            }
        }
        // 自动模式
        else if (current_fan_mode == DEVICE_MODE_AUTO)
        {
            // 非阻塞读取温度值
            result = rt_mq_recv(temp_mq, &temperature, sizeof(temperature), 0);
            if (result == RT_EOK && temperature != -1)
            {
                // 自动控制逻辑
                if (temperature > TEMP_THRESHOLD_ON && !fan_current_state)
                {
                    fan_set_state(RT_TRUE);
                    LOG_D("FAN AUTO - Temperature %dC > %dC, turning ON",
                          temperature, TEMP_THRESHOLD_ON);
                }
                else if (temperature < TEMP_THRESHOLD_OFF && fan_current_state)
                {
                    fan_set_state(RT_FALSE);
                    LOG_D("FAN AUTO - Temperature %dC < %dC, turning OFF",
                          temperature, TEMP_THRESHOLD_OFF);
                }
            }
        }

        rt_thread_mdelay(200);
    }
}
