/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-09-10     RT-Thread    first version
 */

#include "sg90.h"
#include <stdio.h>

#define DBG_TAG "SG90"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* SG90舵机参数定义 */
#define SG90_PERIOD_NS       20000000   // 20ms周期
#define SG90_PULSE_MIN_NS     500000    // 0.5ms最小脉冲
#define SG90_PULSE_MAX_NS    2500000    // 2.5ms最大脉冲

/**
 * @brief 初始化SG90舵机
 */
rt_err_t sg90_init(sg90_dev_t *dev, const char *pwm_name, rt_uint32_t channel)
{
    rt_err_t result = RT_EOK;

    // 参数检查
    if (dev == RT_NULL || pwm_name == RT_NULL)
    {
        LOG_E("Invalid parameters: dev=%p, pwm_name=%p", dev, pwm_name);
        return -RT_ERROR;
    }

    // 查找PWM设备
    dev->pwm_dev = rt_device_find(pwm_name);
    if (dev->pwm_dev == RT_NULL)
    {
        LOG_E("PWM device %s not found!", pwm_name);
        return -RT_ERROR;
    }

    // 初始化设备参数
    dev->channel = channel;
    dev->period = SG90_PERIOD_NS;
    dev->pulse_min = SG90_PULSE_MIN_NS;
    dev->pulse_max = SG90_PULSE_MAX_NS;
    dev->current_angle = 90;  // 默认90度位置

    LOG_I("SG90 initialized: PWM=%s, channel=%d", pwm_name, channel);
    LOG_I("Period: %dns, Pulse range: %dns-%dns",
          dev->period, dev->pulse_min, dev->pulse_max);

    return RT_EOK;
}

/**
 * @brief 设置SG90舵机角度
 */
rt_err_t sg90_set_angle(sg90_dev_t *dev, rt_uint32_t angle)
{
    rt_err_t result = RT_EOK;
    rt_uint32_t pulse_width;

    // 参数检查
    if (dev == RT_NULL || dev->pwm_dev == RT_NULL)
    {
        LOG_E("SG90 device not initialized!");
        return -RT_ERROR;
    }

    // 角度范围限制
    if (angle > 180)
    {
        angle = 180;
        LOG_W("Angle clamped to 180 degrees");
    }

    // 计算脉冲宽度
    pulse_width = dev->pulse_min + (angle * (dev->pulse_max - dev->pulse_min)) / 180;

    LOG_D("Set angle: %d°, Pulse width: %dns", angle, pulse_width);

    // 先禁用（确保重新设置参数）
    rt_pwm_disable(dev->pwm_dev, dev->channel);

    // 设置PWM参数
    result = rt_pwm_set(dev->pwm_dev, dev->channel, dev->period, pulse_width);
    if (result != RT_EOK)
    {
        LOG_E("Failed to set PWM: result=%d", result);
        return result;
    }

    // 使能PWM输出
    result = rt_pwm_enable(dev->pwm_dev, dev->channel);
    if (result != RT_EOK)
    {
        LOG_E("Failed to enable PWM: result=%d", result);
        return result;
    }

    // 更新当前角度
    dev->current_angle = angle;

    LOG_I("SG90 set to %d degrees", angle);
    return RT_EOK;
}

/**
 * @brief 缓慢转动到目标角度
 * @param dev 舵机设备
 * @param target_angle 目标角度
 * @param step_delay 每步延迟(ms)
 * @return RT_EOK 成功，其他 错误码
 */
/**
 * @brief 缓慢转动到目标角度（修复版）
 */
rt_err_t sg90_set_angle_slow(sg90_dev_t *dev, rt_uint32_t target_angle, rt_uint32_t step_delay)
{
    rt_err_t result = RT_EOK;

    if (dev == RT_NULL || dev->pwm_dev == RT_NULL)
    {
        LOG_E("SG90 device not initialized!");
        return -RT_ERROR;
    }

    // 角度范围限制
    if (target_angle > 180) target_angle = 180;

    rt_uint32_t current_angle = dev->current_angle;

    // 如果已经在目标位置，直接返回
    if (current_angle == target_angle)
    {
        LOG_I("Already at target angle: %d°", target_angle);
        return RT_EOK;
    }

    LOG_I("Slow moving: %d° -> %d° (delay: %dms)", current_angle, target_angle, step_delay);

    // 判断转动方向
    if (target_angle > current_angle)
    {
        // 正向转动
        for (rt_uint32_t angle = current_angle; angle <= target_angle; angle++)
        {
            result = sg90_set_angle(dev, angle);
            if (result != RT_EOK) return result;
            rt_thread_mdelay(step_delay);
        }
    }
    else // target_angle < current_angle
    {
        // 反向转动 - 关键修复：使用有符号循环避免下溢
        for (rt_int32_t angle = (rt_int32_t)current_angle; angle >= (rt_int32_t)target_angle; angle--)
        {
            result = sg90_set_angle(dev, (rt_uint32_t)angle);
            if (result != RT_EOK) return result;
            rt_thread_mdelay(step_delay);
        }
    }

    LOG_I("Slow move completed: now at %d°", target_angle);
    return RT_EOK;
}
/**
 * @brief 获取当前角度
 */
rt_uint32_t sg90_get_current_angle(sg90_dev_t *dev)
{
    if (dev == RT_NULL) return 0;
    return dev->current_angle;
}

/**
 * @brief 清理SG90舵机资源
 */
rt_err_t sg90_cleanup(sg90_dev_t *dev)
{
    if (dev == RT_NULL || dev->pwm_dev == RT_NULL)
    {
        return -RT_ERROR;
    }

    // 禁用PWM输出
    rt_pwm_disable(dev->pwm_dev, dev->channel);

    LOG_I("SG90 cleanup completed");
    return RT_EOK;
}
