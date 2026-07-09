#ifndef __LCD_TIME_DISPLAY_H__
#define __LCD_TIME_DISPLAY_H__

#include <rtthread.h>
#include "ST7789.h"

/* LCD时间显示初始化函数 */
void lcd_time_display_init(void);

/* LCD时间显示线程入口 */
void lcd_time_display_thread_entry(void *parameter);

/* 获取当前时间字符串 */
void lcd_get_time_string(char *date_str, char *time_str, int len);
// 在 ST7789.h 中添加以下函数声明

void lcd_show_object_result(const char* label);

#endif
