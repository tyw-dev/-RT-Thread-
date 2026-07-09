/*
 * Copyright (c) 2006-2025, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-09-10     RT-Thread    first version
 */

#ifndef __SG90_H__
#define __SG90_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

/* SG90配置宏定义 */
#define SG90_PWM_DEVICE      "pwm3"     // PWM设备名称
#define SG90_PWM_CHANNEL     1          // PWM通道

/* SG90舵机设备结构体 */
typedef struct sg90_device
{
    rt_device_t pwm_dev;      // PWM设备句柄
    rt_uint32_t channel;      // PWM通道
    rt_uint32_t period;       // PWM周期(20ms = 20000000ns)
    rt_uint32_t pulse_min;    // 最小脉冲宽度(0.5ms)
    rt_uint32_t pulse_max;    // 最大脉冲宽度(2.5ms)
    rt_uint32_t current_angle; // 当前角度
} sg90_dev_t;

/* 函数声明 */
rt_err_t sg90_init(sg90_dev_t *dev, const char *pwm_name, rt_uint32_t channel);
rt_err_t sg90_set_angle(sg90_dev_t *dev, rt_uint32_t angle);
rt_err_t sg90_set_angle_slow(sg90_dev_t *dev, rt_uint32_t target_angle, rt_uint32_t step_delay);
rt_err_t sg90_cleanup(sg90_dev_t *dev);
rt_uint32_t sg90_get_current_angle(sg90_dev_t *dev);

#endif /* __SG90_H__ */
