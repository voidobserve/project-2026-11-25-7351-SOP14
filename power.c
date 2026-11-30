// encoding UTF-8
/******************************************************************************
;  *       @模块                 : power（电源管理）
;  *       @职责                 : 电池电压采样与判定（低电量报警 / 低压关机）、
;  *                               充电器插拔检测、充电状态滤波、统一关机、空闲休眠
;  *       @上下文               : 全部在主循环里调用；sleep_if_idle() 会进入 HOLD2
;  *       @依赖                 : bsp.h（ADC/引脚/灯）、tick.h（计时）、motor.h（停机）、
;  *                               pump.h（放气）、key.h（休眠前按键状态确认）
;  *
;  *       电池采样：每轮主循环采 1 次，累计 8 次求平均（约 8~16ms 更新一次），
;  *                 再与阈值比较；阈值由 user.h 的 BAT_MV_TO_RAW() 按分压比算出：
;  *                 6.5V → 2837、6.2V → 2706
;  *
;  *       判定策略（与原工程一致）：
;  *         低于 6.2V 连续 1s   → 关机
;  *         低于 6.5V 连续 5s   → 低电量报警（红灯闪，一直保持到关机）
;  *         电压恢复            → 取消"待确认"计时（但报警一旦触发不自动取消）
;  *
;  *       充电显示（充电芯片 2 脚接 P15，开漏）：
;  *         充电中 → P15 被拉低/脉冲 → charging=1 → 红灯呼吸
;  *         充满   → P15 高阻，被内部上拉读成高 → charging=0 → 绿灯常亮
;  *         兜底   → 充电累计满 2h5min（从插入充电器起算）→ charge_full_forced=1
;  *                  → 即使 P15 一直报充电中，也按绿灯常亮显示
;  *
;  *       休眠策略（HOLD2 + WDT）：
;  *         条件：已关机 + 无充电器 + 充电器去抖完成 + 按键已松开并消抖完成 + 气路空闲
;  *         唤醒：配置字 WDTT=1024ms 的看门狗溢出唤醒（Timer2+FLOSC 在 HOLD2 下实测不唤醒）
******************************************************************************/
#include "power.h"
#include "bsp.h"
#include "tick.h"
#include "motor.h"
#include "pump.h"
#include "key.h"

volatile uint8_t device_on;   /* 1=设备运行中（电机可输出） */
volatile uint8_t heater_on;   /* 1=加热开启 */
volatile uint8_t charger_in;  /* 1=充电器已插入 */
volatile uint8_t low_battery; /* 1=低电量报警中（红灯闪） */
volatile uint8_t charging;    /* 1=充电芯片正在充电（P15 为低） */
volatile uint8_t charge_full_forced; /* 1=充电累计满 2h5min，强制显示充满 */

static uint16_t battery_sum;  /* 8 次采样的累加和 */
static uint8_t battery_count; /* 已累计的采样次数 */
static uint16_t battery_raw;  /* 8 次平均后的电池 ADC 值 */

static uint8_t low_active;    /* 1=正在累计"低电量持续时间" */
static uint16_t low_start_ms; /* 低电量计时起点 */
static uint8_t shut_active;   /* 1=正在累计"关机电压持续时间" */
static uint16_t shut_start_ms; /* 关机计时起点 */
static uint8_t shut_request;  /* 1=已确认需要关机，等 power_task 执行 */

static uint8_t charger_raw;           /* P00 本次采到的原始电平 */
static uint16_t charger_raw_since_ms; /* 原始电平开始保持的时刻（时间型去抖） */
static uint8_t charger_state;         /* 去抖确认后的稳定状态 */

static uint8_t charge_low_cnt;      /* 充电状态滤波窗口内读到低电平的次数 */
static uint16_t charge_sample_ms;   /* 上次采样 P15 的时刻 */
static uint16_t charge_window_ms;   /* 当前投票窗口的起始时刻 */
static uint8_t charge_full_windows; /* 连续判为'高'的窗口数（用于确认充满） */
static uint16_t charge_elapsed_sec; /* 本次充电累计秒数（7500s 用 uint16 足够） */
static uint16_t charge_sec_mark_ms; /* 秒计数的 1ms 时间戳（相位对齐，防累计漂移） */

static uint8_t was_on;         /* 上一轮的运行状态（用于捕捉开机瞬间） */
static uint16_t on_mark_100ms; /* 本次开机的时刻（100ms 计数） */

/************************************************
;  *    @函数名    : evaluate_battery
;  *    @说明      : 用平均后的电池值做阈值判定（只在 device_on 时有效）
;  *    @流程      : 1) 关机状态：清所有判定状态，直接返回
;  *                 2) < 关机阈值：累计 1s → 置关机请求（此区间不再报低电量）
;  *                 3) < 低电阈值：累计 5s → 置低电量报警
;  *                 4) 电压回升：清"待确认"计时
;  *    @注意      : 报警标志 low_battery 一旦置 1 不自动清除，
;  *                 只能由 power_off() 清（与原工程行为一致）
;  ***********************************************/
static void evaluate_battery(void)
{
    if (0 == device_on) {
        low_active = 0;
        shut_active = 0;
        low_battery = 0;
        return;
    }

    if (battery_raw < SHUTDOWN_RAW) {
        /* 低于关机电压：优先判关机，不再点亮低电量报警 */
        low_active = 0;

        if (0 == shut_active) {
            shut_active = 1; /* 开始计时 */
            shut_start_ms = tick_now_ms();
        } else if (elapsed_ms(shut_start_ms) >= SHUTDOWN_CONFIRM_MS) {
            shut_request = 1; /* 持续 1s，确认关机 */
        }
        return;
    }

    shut_active = 0; /* 电压回到关机阈值以上，取消关机计时 */

    if (battery_raw < LOW_BATTERY_RAW) {
        if (0 == low_active) {
            low_active = 1;
            low_start_ms = tick_now_ms();
        } else if (elapsed_ms(low_start_ms) >= LOW_BATTERY_CONFIRM_MS) {
            low_battery = 1; /* 持续 5s，确认低电量 */
        }
    } else {
        low_active = 0; /* 电压恢复，取消低电量计时 */
    }
}

/************************************************
;  *    @函数名    : battery_scan
;  *    @说明      : 电池采样 + 8 次滑动平均 + 触发判定
;  *    @上下文    : 主循环每轮调用一次（关机态直接返回，省电）
;  *    @注意      : 采样值 0 或 ≥4095 视为异常（引脚浮空/短路），直接丢弃；
;  *                 累加用 uint16：8 × 4095 = 32760，不会溢出
;  ***********************************************/
void battery_scan(void)
{
    uint16_t raw;

    if (0 == device_on) {
        return; /* 关机态不采样，降低功耗 */
    }

    raw = adc_read_battery();

    if ((0 == raw) || (raw >= 0x0FFF)) {
        return; /* 采样异常丢弃 */
    }

    battery_sum += raw;

    if (++battery_count < BATTERY_SAMPLES) {
        return; /* 还没采够 8 次 */
    }

    battery_count = 0;
    battery_raw = battery_sum >> 3; /* 除以 8（BATTERY_SAMPLES 固定为 8） */
    battery_sum = 0;

    evaluate_battery();
}

/************************************************
;  *    @函数名    : charger_scan
;  *    @说明      : 充电器插拔检测（P00，插入为高电平）+ 充电状态检测（P15）
;  *    @流程      : 1) P15 每 10ms 采样，300ms 窗口投票判断"正在充电 / 已充满"
;  *                 2) P00 原始电平需稳定 30ms 才确认插拔；插入 → 立即关机
;  *    @注意      : 充电芯片状态脚是开漏输出，充电时是脉冲/低电平，
;  *                 绝不能按单次电平判断，否则呼吸灯/充满指示会来回跳；
;  *                 插着充电器时不允许开机（见 handle_key_event），也不会休眠
;  ***********************************************/
void charger_scan(void)
{
    uint8_t level = (0 != PIN_CHARGER_IN) ? 1 : 0;
    uint16_t now_ms;

    /* ---- 充电状态（P15）：300ms 窗口投票滤波 ---- */
    if (0 == charger_in) {
        charging = 0; /* 没插充电器，充电芯片不工作 */
        charge_low_cnt = 0;
        charge_sample_ms = 0;
        charge_window_ms = 0;
        charge_full_windows = 0;
        charge_elapsed_sec = 0; /* 拔掉充电器：充电计时清零 */
        charge_sec_mark_ms = 0;
        charge_full_forced = 0;
    } else {
        now_ms = tick_now_ms();

        if ((uint16_t)(now_ms - charge_sample_ms) >= CHARGE_SAMPLE_MS) {
            charge_sample_ms = now_ms;

            /* 充电累计计时：从"确认插入充电器"起算，每满 1s 加 1；
             * 到 2h5min 后锁存"强制充满"，即使 P15 一直报充电中也会显示绿灯。
             * 用 +=1000 对齐秒相位，避免 10ms 采样抖动累积成误差。 */
            if ((uint16_t)(now_ms - charge_sec_mark_ms) >= CHARGE_SEC_MS) {
                charge_sec_mark_ms += CHARGE_SEC_MS;

                if (charge_elapsed_sec < 0xFFFF) {
                    charge_elapsed_sec++;
                }
                if (charge_elapsed_sec >= CHARGE_FORCE_FULL_SEC) {
                    charge_full_forced = 1;
                }
            }

            if (CHARGE_STATUS_CHARGING == PIN_CHARGE_STATUS) {
                if (charge_low_cnt < 0xFF) {
                    charge_low_cnt++; /* 统计窗口内的低电平次数 */
                }
            }

            /* 窗口结束：投票出结果后再清计数，形成 300ms 的判决周期 */
            if ((uint16_t)(now_ms - charge_window_ms) >= CHARGE_FILTER_MS) {
                if (charge_low_cnt >= CHARGE_VOTE_CHARGING_MIN) {
                    /* 有足够的低电平（充电芯片在拉低/脉冲）→ 正在充电 */
                    charging = 1;
                    charge_full_windows = 0;
                } else if (charge_low_cnt <= CHARGE_VOTE_FULL_MAX) {
                    /* 整窗几乎没有低电平：连续若干个窗口都如此才判"充满"，
                     * 避免充电芯片偶发的短暂停脉冲被误判成充满 */
                    if (charge_full_windows < 0xFF) {
                        charge_full_windows++;
                    }
                    if (charge_full_windows >= CHARGE_FULL_WINDOWS) {
                        charging = 0;
                    }
                } else {
                    /* 中间地带（部分低电平）：维持原判断，重新计数 */
                    charge_full_windows = 0;
                }

                charge_low_cnt = 0;
                charge_window_ms = now_ms;
            }
        }
    }

    /* ---- 充电器插拔（P00）：时间型去抖 ----
     * 原始电平必须稳定保持 CHARGER_STABLE_MS 才认，避免毛刺误判；
     * 计时用 tick_ms，所以"去抖进行中"不允许休眠（见 sleep_if_idle），
     * 否则节拍停走会让去抖永远完不成。 */
    if (level != charger_raw) {
        charger_raw = level; /* 电平变化：重新开始计时 */
        charger_raw_since_ms = tick_now_ms();
        return;
    }

    if (level == charger_state) {
        return; /* 已经是确认过的稳定状态 */
    }

    if (elapsed_ms(charger_raw_since_ms) < CHARGER_STABLE_MS) {
        return; /* 还没稳定够时间 */
    }

    /* 稳定时间到：正式确认插拔 */
    charger_state = level;
    charger_in = level;

    if (0 != level) {
        /* 刚插入充电器：先按"正在充电"处理（呼吸灯立刻开始），
         * 之后由 300ms 窗口投票给出真实状态，避免插入瞬间误显绿灯 */
        charging = 1;
        charge_low_cnt = 0;
        charge_full_windows = 0;
        charge_window_ms = tick_now_ms();
        charge_sample_ms = charge_window_ms;
        charge_elapsed_sec = 0; /* 新的一次充电：2h5min 计时从头开始 */
        charge_sec_mark_ms = charge_window_ms;
        charge_full_forced = 0;

        power_off(); /* 插入充电器：无论处于什么状态都关机 */
    }
}

/************************************************
;  *    @函数名    : power_task
;  *    @说明      : 运行态的电源相关任务：15min 自动关机 + 执行电池关机请求
;  *    @流程      : 1) 捕捉 device_on 的上升沿，记下开机时刻
;  *                 2) 关机状态：清关机请求，返回
;  *                 3) 有电池关机请求 → 关机
;  *                 4) 开机满 15min → 关机
;  ***********************************************/
void power_task(void)
{
    if (device_on != was_on) {
        was_on = device_on;
        on_mark_100ms = tick_now_100ms(); /* 以运行状态的变化时刻重新计时 */
    }

    if (0 == device_on) {
        shut_request = 0;
        return;
    }

    if (0 != shut_request) {
        shut_request = 0;
        power_off(); /* 低压关机 */
        return;
    }

    if (elapsed_100ms(on_mark_100ms) >= AUTO_OFF_100MS) {
        power_off(); /* 15min 自动关机 */
    }
}

/************************************************
;  *    @函数名    : power_off
;  *    @说明      : 统一关机入口（按键长按/低压/充电器插入/自动关机都走这里）
;  *    @动作      : 清所有运行状态 → 关加热 → 停电机 → 灭灯 → 开气阀放气 15s
;  *    @注意      : 不改变 charger_in（充电器状态由 charger_scan 维护）；
;  *                 关机后 gear 复位到 1 档，下次开机从 150 占空比起步
;  ***********************************************/
void power_off(void)
{
    device_on = 0;
    heater_on = 0;
    low_battery = 0;
    low_active = 0;
    shut_active = 0;
    shut_request = 0;
    was_on = 0;

    heater_switch(0);
    motor_stop();
    led_green_off();
    led_red_off();
    pump_deflate(); /* 与原工程一致：关机后开气阀放气，15s 自动关闭 */
}

/************************************************
;  *    @函数名    : sleep_if_idle
;  *    @说明      : 空闲休眠：关机 + 无充电器 + 按键未按下 → HOLD2，直到有事件
;  *    @休眠配置  : HFEN=0（停高频）、LFEN=1（保低频）→ HOLD2 模式；
;  *                 唤醒源为配置字 WDTT（1.024s）的看门狗溢出
;  *    @唤醒判断  : 醒来只读 P01（按键）与 P00（充电器），都没有就回主循环再睡
;  *    @恢复      : 重新初始化 ADC、重启 1ms 节拍、开总中断后返回主循环
;  *    @注意      : GIE=0 期间 tick_ms 不走，醒来后计时从原值继续（不影响按键计数）
;  ***********************************************/
void sleep_if_idle(void)
{
    if (0 != device_on) {
        return;
    }
    if (0 != charger_in) {
        return;
    }
    /* 充电器插拔正在去抖（原始电平与已确认状态不一致）时不要休眠：
     * 休眠会停掉 1ms 节拍，时间型去抖就无法在几十毫秒内完成。 */
    if (charger_raw != charger_state) {
        return;
    }
    if (0 == PIN_KEY_MODE) {
        return; /* 按键仍按着，交给主循环处理 */
    }
    /* 引脚已经是高电平还不够：机械按键松手后还要 30ms 消抖，
     * 若立刻休眠，定时器停走、key_scan 不再执行，这次"松开"就永远处理不到，
     * 按键状态机会卡在"按着"（hold_fired 一直为 1），之后长按再也开不了机。
     * 因此必须等按键模块确认"已松开"后才能休眠。 */
    if (0 == key_mode_released()) {
        return;
    }
    /* 气泵/气阀还在动作时不能休眠，否则会被 STOP 停在半路 */
    if (0 != pump_busy()) {
        return;
    }

    GIE = 0; /* 休眠期间不响应中断 */
    tick_stop();
    pwm_channel_disable_all();
    heater_switch(0);
    pump_stop();
    led_green_off();
    led_red_off();
    ADEN = 0; /* 关闭 ADC */

    /* 充电芯片状态脚 P15：休眠时一定没有充电器，关掉内部上拉并改下拉，
     * 给引脚一个确定电平（避免向未上电的充电芯片经 ESD 二极管漏电）；
     * 唤醒后 adc_init() 会重新打开上拉。 */
    P15PU = 0;
    P15PD = 1;

#if (WAKE_SOURCE == WAKE_SOURCE_T2)
    /* 唤醒定时器：Timer2 用低频时钟，休眠中仍可工作 */
    T2CKS0 = 0; /* T2CKS[1:0] = 10：时钟源 FLOSC */
    T2CKS1 = 1;
    T2PRS0 = 1; /* T2PRS[2:0] = 111：1:128 预分频 */
    T2PRS1 = 1;
    T2PRS2 = 1;
    T2LOAD = WAKE_T2_LOAD; /* (7+1) / 250Hz = 32ms */
    T2IF = 0;
    T2IE = 1; /* 只使能"唤醒"，GIE=0 所以不会进中断 */
    T2EN = 1;
#endif

    HFEN = 0; /* HOLD2：高频停止、低频继续工作 */
    LFEN = 1;

#if (WAKE_SOURCE == WAKE_SOURCE_T2)
    /* T2（FLOSC 32ms）：一觉睡到"按键按下"或"充电器插入"才醒 */
    for (;;) {
        T2IF = 0; /* 清唤醒源标志，否则 STOP 会立刻返回 */
        Nop();
        Nop();
        Stop(); /* 执行 STOP 会同时清零看门狗 */
        Nop();
        Nop();

        if (0 == PIN_KEY_MODE) {
            /* 按键按下 → 回主循环处理开机。
             * 唤醒有延迟（WDT 最长 1.024s），这段时间按键其实已经按住了，
             * 预置进长按计数，否则"按住 2s"可能只数到 1s 而开不了机。 */
            key_preload_hold(KEY_WAKE_CREDIT_COUNT);
            break;
        }
        if (0 != PIN_CHARGER_IN) {
            break; /* 插入了充电器 → 回主循环消抖后关机 */
        }
    }
#else
    /* WDT 唤醒（WDTT 1.024s）：每次只睡一个周期，醒来交回主循环判断一次，
     * 避免"按键已松开但还在睡"导致松开事件被漏掉。 */
    Nop();
    Nop();
    Stop(); /* 执行 STOP 会同时清零看门狗 */
    Nop();
    Nop();

    if (0 == PIN_KEY_MODE) {
        /* 醒来时按键还按着：说明按下发生在这次唤醒之前，补上这段按住时间 */
        key_preload_hold(KEY_WAKE_CREDIT_COUNT);
    }
#endif

#if (WAKE_SOURCE == WAKE_SOURCE_T2)
    /* 退出休眠前必须关掉 T2 中断，否则开 GIE 后会反复进中断 */
    T2EN = 0;
    T2IE = 0;
    T2IF = 0;
#endif

    HFEN = 1;     /* 恢复高频时钟 */
    adc_init();   /* ADC 已关闭过，重新配置并等稳定 */
    tick_start(); /* 重启 1ms 节拍 */
    GIE = 1;
}
