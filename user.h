// encoding UTF-8
/******************************************************************************
;  *       @型号                 : MC32P7351
;  *       @模块                 : user（工程公共配置）
;  *       @职责                 : 类型定义、时间基准、按键/电机/电池/充电/气泵等全部常量
;  *       @约束                 : 程序存储器 2K×16 位 / SRAM 256 字节
;  *       @注意                 : 本文件只放宏和类型，禁止定义变量或函数
;  *                               （变量定义在各模块 .c 中，头文件只做 extern 声明）
******************************************************************************/
#ifndef USER_H
#define USER_H

#include "mc32-common.h"
#include "MC32P7351.h"

/* 该工具链不带 stdint.h，这里给出等价的定长类型 */
typedef unsigned char uint8_t;
typedef unsigned int uint16_t;  /* 16 位 */
typedef unsigned long uint32_t; /* 32 位 */

/* ===================================================
 * 时间基准
 * T3：FCPU(8MHz) / 32 = 250kHz，250 个计数 = 1ms
 * 若实测节拍不对，说明配置字 FCPUS 不是 /4，按比例改 T3_COUNT_1MS 即可
 * =================================================== */
#define T3_PRESCALER_32 (0x05)    /* T3PRS[2:0]=101 → 1:32 预分频 */
#define T3_COUNT_1MS    (250 - 1) /* 重载值：250 次计数溢出 → 1ms 中断 */

#define KEY_SCAN_MS    (10)  /* 10 × 1ms = 10ms 按键扫描周期 */
#define TICK_100MS_DIV (100) /* 100 × 1ms = 100ms（长计时用节拍） */

/* ===================================================
 * 按键（扫描周期 10ms，因此用"扫描次数"计时，避免中断与主循环
 *       同时读写 1ms 计数器带来的非原子问题）
 * =================================================== */
#define KEY_DEBOUNCE_COUNT (3)   /* 3 × 10ms = 30ms 消抖 */
#define KEY_SHORT_COUNT    (75)  /* 75 × 10ms = 750ms 短按上限 */
#define KEY_HOLD_COUNT     (200) /* 200 × 10ms = 2000ms 长按（开机/关机一致） */

/* 休眠唤醒补偿：从休眠被按键唤醒时，按键其实已经按了"至少一个唤醒周期"，
 * 把这段时间直接预置进长按计数，避免"按住 2s 却因为唤醒晚而没数够"。
 * 单位是 10ms 扫描次数：WDT 1.024s → 100。 */
#define KEY_WAKE_CREDIT_COUNT (100)

/* ===================================================
 * 电机
 * PWM 频率 = FCPU / (预分频 × PWM_PERIOD) = 8MHz / (2 × 172) ≈ 23.3kHz
 * 档位与原工程一致：150/172 ≈ 87% → 160/172 ≈ 93% → 255（100%）→ 回到 87%
 * =================================================== */
#define PWM_PERIOD          (172)  /* T0LOAD/T1LOAD = 171，即 172 个计数一周期 */
#define PWM_GEAR_1          (150)  /* 档位 1：150/172 ≈ 87% */
#define PWM_GEAR_2          (160)  /* 档位 2：160/172 ≈ 93% */
#define PWM_GEAR_3          (255)  /* 档位 3：大于周期即 100% */
#define MOTOR_DEAD_MS       (1000) /* 换向死区 1s：等电机绕组放电，防止刹车 */
#define MOTOR_REVERSE_100MS (1200) /* 1200 × 100ms = 2min 自动换向周期 */

/* ===================================================
 * 电池电压检测（P02/AN1）
 * 分压：BAT+ --1M-- P02 --470K-- GND（按实物实测标定，原图纸 70K 有误）
 * ADC：12 位、内部 3V 参考
 *   raw = Vbat(mV) × Rbottom/(Rtop+Rbottom) / Vref(mV) × 4096
 * 例：6.5V → 6500×470/(1470×3000)×4096 = 2837
 * 若换分压电阻，只改下面两个电阻宏，阈值会自动重算
 * =================================================== */
#define BAT_DIVIDER_TOP_KOHM    (1000UL) /* 上拉电阻 1M */
#define BAT_DIVIDER_BOTTOM_KOHM (470UL)  /* 下拉电阻 470K（实测标定值） */
#define ADC_VREF_MV             (3000UL) /* ADC 内部参考电压 3V */
#define ADC_FULL_SCALE          (4096UL) /* 12 位满量程 */

/* 电池电压(mV) → ADC 期望码值（编译期常量表达式，不占运行时间）
 * 先除以分压比、再乘满量程，避免 mV×Ω×4096 在 32 位里溢出 */
#define BAT_MV_TO_RAW(vbat_mv)                                                  \
    ((uint16_t)((((uint32_t)(vbat_mv) * BAT_DIVIDER_BOTTOM_KOHM)               \
                  / (BAT_DIVIDER_TOP_KOHM + BAT_DIVIDER_BOTTOM_KOHM))          \
                 * ADC_FULL_SCALE / ADC_VREF_MV))

#define LOW_BATTERY_MV         (6500)                        /* 低电量电压 6.5V */
#define SHUTDOWN_MV            (6300)                        /* 关机电压 6.3V */
#define LOW_BATTERY_RAW        BAT_MV_TO_RAW(LOW_BATTERY_MV) /* 6.5V → 2837 */
#define SHUTDOWN_RAW           BAT_MV_TO_RAW(SHUTDOWN_MV)    /* 6.2V → 2706 */
#define LOW_BATTERY_CONFIRM_MS (5000) /* 低于 6.5V 持续 5s 才报警（防瞬时压降误报） */
#define SHUTDOWN_CONFIRM_MS    (1000) /* 低于 6.2V 持续 1s 才关机 */
#define AUTO_OFF_100MS         (9000) /* 9000 × 100ms = 15min 自动关机 */

/* ===================================================
 * 充电器插拔检测（P00 数字输入，插入为高电平）
 * =================================================== */
#define CHARGER_STABLE_MS (30) /* 充电器插入/拔出电平需稳定 30ms 才认（时间型去抖） */

/* ---------------------------------------------------------------
 * 充电状态（P15）滤波
 * 充电芯片状态脚是开漏输出（充电时拉低/脉冲，充满后高阻），且带毛刺，
 * 必须按"一段时间内的电平占比"判断，不能看单次电平。
 * 做法：每 10ms 采一次，300ms 为一个投票窗口（30 个采样）：
 *   窗口内低电平次数 ≥ 10（≈33%）→ 正在充电
 *   窗口内低电平次数 ≤ 2          → 本窗视为"高"
 *   其余                          → 保持上次判断（回差）
 * 充满需连续 CHARGE_FULL_WINDOWS 个"高"窗口（2 个 ≈ 600ms）确认。
 * --------------------------------------------------------------- */
#define CHARGE_SAMPLE_MS         (10)  /* P15 采样周期 */
#define CHARGE_FILTER_MS         (300) /* 投票窗口长度（300ms） */
#define CHARGE_VOTE_CHARGING_MIN (10)  /* 窗口内低电平 ≥10 次 → 判为充电中 */
#define CHARGE_VOTE_FULL_MAX     (2)   /* 窗口内低电平 ≤2 次 → 认为这一窗是'高' */
#define CHARGE_FULL_WINDOWS      (2)   /* 连续 2 个'高'窗口（约 600ms）才判已充满 */

/* 计时兜底：充电累计满 CHARGE_FORCE_FULL_SEC 秒后，强制按"充满"显示。
 * 用于 P15 一直报充电中的情况（没装电池、状态脚卡在低电平），到点也能提示充满。
 * 计时从"确认插入充电器"开始，拔掉充电器清零。2h5min = 2×3600 + 5×60 = 7500s */
#define CHARGE_FORCE_FULL_SEC (7500) /* 2h5min */
#define CHARGE_SEC_MS         (1000) /* 1s = 1000ms，用于秒计数 */

/* ===================================================
 * 气泵 / 气阀（P03 气泵、P13 气阀，高电平有效）
 * 原工程时序：开机充气 12s；关机放气 15s
 * =================================================== */
#define PUMP_INFLATE_MS (12000) /* 充气时长 12s */
#define PUMP_DEFLATE_MS (15000) /* 放气时长 15s */

/* ===================================================
 * LED（P14 绿灯、P04 红灯，低电平点亮）
 * =================================================== */
#define LED_BLINK_MS          (200) /* 低电量报警：红灯 200ms 亮 / 200ms 灭 */
#define LED_BREATH_LEVELS     (100) /* 呼吸灯亮度级数（100 级 = 1% 占空比分辨率） */
#define LED_BREATH_T2_LOAD    (99)  /* T2 重载：FCPU/8=1MHz，100 计数=100us（10kHz） */
#define LED_BREATH_STEP_TICKS (200) /* 每 200 次中断（20ms）变一级 → 2s 渐亮 + 2s 渐暗 */

/* ===================================================
 * ADC
 * =================================================== */
#define BATTERY_SAMPLES (8)   /* 采样次数，必须是 2 的幂（代码里用 >>3 求平均） */
#define ADC_WAIT_LOOP   (200) /* 等待 ADEOC 的轮询上限，防 ADC 异常时死等 */

#define ADCR0_CONFIG       (0x0A) /* ADRSEL=1（12 位）、ADEOC=1（未启动） */
#define ADCR0_CHANNEL_AIN1 (0x01 << 4) /* 通道 AN1--P02（电池分压） */
#define ADCR1_CONFIG       (0xE1)      /* ADCKS=111(FHIRC/256≈125kHz)、ADVRS=001(内部3V) */
#define ADCR2_CONFIG       (0xFF)      /* ADSPS=1111（采样 15 个 ADCLK，最稳） */

/* ===================================================
 * 休眠唤醒源（编译期二选一）
 * WAKE_SOURCE_T2 ：Timer2 + FLOSC 32kHz，约 32ms 唤醒一次（响应快，静态电流略高）
 * WAKE_SOURCE_WDT：只靠配置字 WDTT（1024ms）溢出唤醒（响应慢，静态电流最低）
 * 实测：LOSCS=内部 LIRC 时 Timer2(FLOSC) 在 HOLD2 下不唤醒，实际只有 WDT
 * 在起作用（1.024s 一次），所以这里选 WDT，让代码与硬件行为一致。
 * =================================================== */
#define WAKE_SOURCE_T2  (1)
#define WAKE_SOURCE_WDT (0)
#define WAKE_SOURCE     (WAKE_SOURCE_WDT)
#define WAKE_T2_LOAD    (7) /* (7+1) / (32kHz/128) = 32ms */

#endif
