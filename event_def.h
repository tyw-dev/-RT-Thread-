// event_def.h
#ifndef __EVENT_DEF_H__
#define __EVENT_DEF_H__

#include <rtthread.h>

// 水泵相关事件（建议使用高位 bit，避免与其他模块冲突）
#define EVENT_PUMP_NEED_WATER   (1 << 10)  // 需要浇水


#endif /* __EVENT_DEF_H__ */
