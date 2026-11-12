#include "appinc.h"
#include "Driver_GPT_TIMER.h"
#include "Driver_GPIO.h"
#include "IOMuxManager.h"
#include "PowerManager.h"
#include "ClockManager.h"
#include "lisa_log.h"
#include "WS2812B.h"

#define TIMER_PERIOD_COUNT       (1484375U)
#define TIMER_POLL_INTERVAL_MS   (5U)

static volatile uint32_t cnt = 0;
static uint32_t handled_cnt = 0;
static uint8_t send_state_flag = 0;
static uint8_t last_cmd_flag = 0;
static x_task_t timer_task_handle = NULL;

extern volatile uint8_t Cmd_flag;

void timer_callback(uint32_t event, void *param) {
    if (event & CSK_GPT_EVENT_OVERFLOW) {
        cnt++;
    }
}

static int32_t timer_check_ret(const char *step, int32_t ret)
{
    if (ret != 0) {
        printk("Timer %s failed: %d\r\n", step, ret);
    }
    return ret;
}

static void timer_reset_light_state(uint8_t cmd_flag)
{
    if (cmd_flag != last_cmd_flag) {
        last_cmd_flag = cmd_flag;
        send_state_flag = 0;
    }
}

static void timer_run_turn_light(uint8_t cmd_flag)
{
    if (send_state_flag == 0) {
        send_state_flag++;
        if (cmd_flag == 1) {
            WS2812B_Straight();
        } else if (cmd_flag == 2) {
            WS2812B_Left();
        } else {
            WS2812B_Right();
        }
    } else if (send_state_flag == 1) {
        send_state_flag++;
        WS2812B_yellow_Light();
    } else {
        send_state_flag = 0;
        WS2812B_Red_Light();
    }
}

static void timer_run_light_state(void)
{
    uint8_t cmd_flag = Cmd_flag;

    timer_reset_light_state(cmd_flag);

    if (cmd_flag == 1 || cmd_flag == 2 || cmd_flag == 3) {
        timer_run_turn_light(cmd_flag);
    } else if (cmd_flag == 4) {
        WS2812B_Red_Light();
    } else if (cmd_flag == 5) {
        WS2812B_OFF();
    }
}

void Timer_Process(void)
{
    uint8_t cmd_flag = Cmd_flag;

    if (cmd_flag != last_cmd_flag) {
        printk("Timer cmd: %d\r\n", cmd_flag);
        timer_reset_light_state(cmd_flag);
        timer_run_light_state();
    }

    while (handled_cnt != cnt) {
        handled_cnt++;
        //printk("Timer tick: %d\r\n", handled_cnt);
        timer_run_light_state();
    }
}

static void timer_process_task(void *param)
{
    (void)param;

    while (1) {
        Timer_Process();
        x_task_sleep(TIMER_POLL_INTERVAL_MS);
    }
}

void Timer_Init(void)
{
    int32_t ret;

    if (timer_task_handle != NULL) {
        return;
    }

    __HAL_PMU_GPT_RST_ENABLE();
    __HAL_CRM_GPT_S_CLK_ENABLE();
    __HAL_CRM_GPT_T0_CLK_ENABLE();
    __HAL_CRM_GPT_CLK_ENABLE();    
    void *timer_handler = GPT0_TIMER();

    ret = HAL_GPT_TimerInitialize(timer_handler, NULL);
    if (timer_check_ret("initialize", ret) != 0) return;

    ret = HAL_GPT_TimerPowerControl(timer_handler, CSK_POWER_FULL);
    if (timer_check_ret("power", ret) != 0) return;

    uint32_t control = CSK_GPT_TIMER_32_BIT_TIMER |
                    CSK_GPT_TIMER_CLKSRC_PCLK |
                    CSK_GPT_TIMER_CLKDIV_128 |
                    CSK_GPT_TIMER_RUNMODE_REPEAT |
                    CSK_GPT_TIMER_COUNTER_UP;

    ret = HAL_GPT_TimerControl(timer_handler, control, GPT_CHANNEL0);
    if (timer_check_ret("control", ret) != 0) return;

    ret = HAL_GPT_RegisterTimerCallback(timer_handler, GPT_CHANNEL0, timer_callback);
    if (timer_check_ret("callback", ret) != 0) return;

    ret = HAL_GPT_SetTimerPeriodByCount(timer_handler, GPT_CHANNEL0, TIMER_PERIOD_COUNT);
    if (timer_check_ret("period", ret) != 0) return;

    ret = HAL_GPT_StartTimer(timer_handler, GPT_CHANNEL0);
    if (timer_check_ret("start", ret) != 0) return;

    timer_task_handle = x_task_new("timer_proc", timer_process_task, OS_STACK_DEF * 2, OS_PRIO_DEF, NULL);
    if (timer_task_handle == NULL) {
        printk("Timer task create failed\r\n");
        return;
    }

    printk("Timer Init Ok\r\n");
}
