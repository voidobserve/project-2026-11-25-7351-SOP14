// encoding UTF-8
/******************************************************************************
;  *       @模块                 : pump（气泵/气阀）
;  *       @职责                 : 复刻原工程的气路时序：开机充气 12s、关机放气 15s
;  *       @上下文               : 全部在主循环里调用；计时用 tick，不阻塞
;  *       @依赖                 : bsp.h（P03/P13 引脚宏）、tick.h（计时）
;  *
;  *       原工程实现：Timer3 中断里的状态机（INFLATION/DEFLATION 及 HANDLING 状态），
;  *                 充气 12s、放气 15s，任意状态最长 15s。
;  *       本工程实现：主循环里的非阻塞任务，时序与原工程一致；
;  *                 气路未空闲时禁止进入 HOLD2（否则气泵/气阀会停在半路）。
******************************************************************************/
#include "pump.h"
#include "bsp.h"
#include "tick.h"

static uint8_t pump_status;       /* 当前气路状态（PUMP_IDLE/...） */
static uint16_t pump_start_ms;    /* 本次充气/放气的起始时刻 */

/************************************************
;  *    @函数名    : pump_inflate
;  *    @说明      : 开机时充气：气泵开、气阀关，12s 后由 pump_task 关闭
;  *    @上下文    : 主循环（按键事件处理里，开机动作）
;  ***********************************************/
void pump_inflate(void)
{
    pump_switch(1);
    valve_switch(0);
    pump_status = PUMP_INFLATING;
    pump_start_ms = tick_now_ms();
}

/************************************************
;  *    @函数名    : pump_deflate
;  *    @说明      : 关机时放气：气泵关、气阀开，15s 后由 pump_task 关闭
;  *    @上下文    : 主循环（power_off 内，所有关机路径共用）
;  ***********************************************/
void pump_deflate(void)
{
    pump_switch(0);
    valve_switch(1);
    pump_status = PUMP_DEFLATING;
    pump_start_ms = tick_now_ms();
}

/************************************************
;  *    @函数名    : pump_stop
;  *    @说明      : 气泵、气阀全关并回到空闲态（超时/休眠前）
;  ***********************************************/
void pump_stop(void)
{
    pump_switch(0);
    valve_switch(0);
    pump_status = PUMP_IDLE;
}

/************************************************
;  *    @函数名    : pump_task
;  *    @说明      : 非阻塞超时处理：充气 12s、放气 15s，到点自动关闭
;  *    @上下文    : 主循环每轮调用
;  ***********************************************/
void pump_task(void)
{
    if (PUMP_INFLATING == pump_status) {
        if (elapsed_ms(pump_start_ms) >= PUMP_INFLATE_MS) {
            pump_stop();
        }
    } else if (PUMP_DEFLATING == pump_status) {
        if (elapsed_ms(pump_start_ms) >= PUMP_DEFLATE_MS) {
            pump_stop();
        }
    }
}

/************************************************
;  *    @函数名    : pump_busy
;  *    @返回        : 1 = 充气或放气进行中；0 = 空闲
;  *    @说明      : 休眠前必须为空闲，否则气泵/气阀会被 STOP 停在半路
;  ***********************************************/
uint8_t pump_busy(void)
{
    return (PUMP_IDLE != pump_status) ? 1 : 0;
}
