

#ifndef __FAN_H__
#define __FAN_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

// 风扇控制引脚定义
#define FAN_PIN        GET_PIN(C, 8)  // PC8引脚控制继电器
#define FAN_ON_LEVEL   PIN_HIGH       // 高电平打开风扇
#define FAN_OFF_LEVEL  PIN_LOW        // 低电平关闭风扇

// 温度阈值定义
#define TEMP_THRESHOLD_ON   20        // 温度大于等于25度时开启风扇
#define TEMP_THRESHOLD_OFF  19        // 温度小于23度时关闭风扇（提供 hysteresis）

// 风扇控制函数声明
void fan_init(void);
void fan_set_state(rt_bool_t state);
rt_bool_t fan_get_state(void);
void fan_control_thread_entry(void *parameter);
void fan_auto_control(int temperature);

// 设置温度消息队列的函数
void fan_set_temp_mq(rt_mq_t temp_mq);

#endif /* __FAN_H__ */
