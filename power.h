// encoding UTF-8
/******************************************************************************
;  *       @模块                 : power（电源管理，对外接口）
;  *       @职责                 : 电池采样判定、充电器检测、统一关机、空闲休眠
;  *       @说明                 : 五个 volatile 状态变量是整机的核心状态，
;  *                               主循环/其它模块都读它们决定行为
******************************************************************************/
#ifndef POWER_H
#define POWER_H

#include "user.h"

extern volatile uint8_t device_on;  /* 1=运行中 */
extern volatile uint8_t heater_on;  /* 1=加热开启 */
extern volatile uint8_t charger_in; /* 1=充电器已插入（插入即强制关机、且不允许开机） */
extern volatile uint8_t low_battery; /* 1=低电量报警中（红灯闪，直到关机） */
extern volatile uint8_t charging;   /* 1=充电器插入且充电芯片正在充电（P15 为低） */
extern volatile uint8_t charge_full_forced; /* 1=充电累计满 2h5min，强制显示充满 */

void battery_scan(void);  /* 采一次电池电压并做平均/判定（关机态直接返回） */
void charger_scan(void);  /* 充电器插拔消抖（插入 → power_off）+ 充电状态滤波 */
void power_task(void);    /* 15min 自动关机 + 执行低压关机请求 */
void power_off(void);     /* 统一关机入口（按键/低压/充电器/自动关机共用） */
void sleep_if_idle(void); /* 空闲则进入 HOLD2，直到按键或充电器事件 */

#endif
