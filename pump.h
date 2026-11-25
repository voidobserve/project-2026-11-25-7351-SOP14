// encoding UTF-8
/******************************************************************************
;  *       @模块                 : pump（气泵/气阀，对外接口）
;  *       @职责                 : 开机充气 12s、关机放气 15s、超时自动关闭
;  *       @说明                 : 内部用 tick 计时，非阻塞；主循环每轮调用 pump_task()
******************************************************************************/
#ifndef PUMP_H
#define PUMP_H

#include "user.h"

/* 气路状态：空闲 / 充气中 / 放气中 */
enum pump_state {
    PUMP_IDLE = 0,
    PUMP_INFLATING,
    PUMP_DEFLATING,
};

void pump_inflate(void); /* 开气泵、关气阀，并开始 12s 充气计时 */
void pump_deflate(void); /* 关气泵、开气阀，并开始 15s 放气计时 */
void pump_stop(void);    /* 气泵、气阀全关 */
void pump_task(void);    /* 超时处理，主循环每轮调用 */
uint8_t pump_busy(void); /* 1=充气/放气进行中（此时不允许休眠） */

#endif
