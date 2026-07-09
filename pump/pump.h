#ifndef __PUMP_H__
#define __PUMP_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

// 水泵控制引脚定义
#define PUMP_PIN        GET_PIN(A, 8)  // PA8引脚控制继电器
#define PUMP_ON_LEVEL   PIN_HIGH       // 高电平打开水泵
#define PUMP_OFF_LEVEL  PIN_LOW        // 低电平关闭水泵

// 控制参数定义（优化配置，适配实际场景）
#define SOIL_MOISTURE_THRESHOLD    20  // 启动浇水的土壤湿度阈值（%）
#define PUMP_RUN_TIME              2000  // 浇水时长
#define PUMP_CHECK_INTERVAL        2000  // 检查间隔（毫秒）
#define RESET_WATERED_THRESHOLD    (SOIL_MOISTURE_THRESHOLD + 10)  // 重置浇水标志的湿度（30%）

// 水泵控制函数声明
void pump_init(void);
void pump_set_state(rt_bool_t state);
rt_bool_t pump_get_state(void);
//void pump_control_thread_entry(void *parameter);
//void pump_advanced_control(int soil_moisture, rt_bool_t is_raining);  // 新增：高级控制函数

// 辅助函数声明

void pump_set_rain_status(rt_bool_t raining);

#endif /* __PUMP_H__ */
