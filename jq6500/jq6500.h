/**
 * @file    jq6500.h
 * @brief   JQ6500语音模块简化驱动头文件
 */

#ifndef __JQ6500_H__
#define __JQ6500_H__

#include <rtthread.h>
#include <rtdevice.h>

/* JQ6500命令定义 */
#define JQ6500_CMD_PLAY_INDEX   0x03  /* 指定索引播放 */
#define JQ6500_CMD_SET_VOLUME   0x06  /* 设置音量 */
#define JQ6500_CMD_RESET        0x0C  /* 芯片复位 */

/* 音频文件索引定义 */
#define JQ6500_SONG_INDEX_MAX   30    /* 最大支持30首歌曲 */
#define JQ6500_DEFAULT_VOLUME   20    /* 默认音量(0-30) */

/* JQ6500设备结构体 */
typedef struct jq6500_device
{
    rt_device_t uart_dev;           /* 串口设备句柄 */
    uint8_t volume;                 /* 当前音量 */
    struct rt_mutex *mutex;         /* 互斥锁，防止命令冲突 */
} jq6500_device_t;

/* API函数声明 */
rt_err_t jq6500_init(const char *uart_name);
rt_err_t jq6500_play(uint16_t song_index);
rt_err_t jq6500_set_volume(uint8_t volume);
rt_err_t jq6500_stop(void);
rt_err_t jq6500_reset(void);        /* 新增：芯片复位函数 */

#endif /* __JQ6500_H__ */
