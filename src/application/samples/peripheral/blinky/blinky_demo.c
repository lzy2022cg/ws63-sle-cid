/**
 * 步进电机串口控制
 * 外接ULN2003驱动板：IN1->GPIO_14, IN2->GPIO_13, IN3->GPIO_12, IN4->GPIO_11
 * 串口命令：F<角度> 正转  R<角度> 反转  例如 F90 或 R45
 */

#include "pinctrl.h"
#include "gpio.h"
#include "uart.h"
#include "soc_osal.h"
#include "app_init.h"

#define MOTOR_IN1  GPIO_14
#define MOTOR_IN2  GPIO_13
#define MOTOR_IN3  GPIO_12
#define MOTOR_IN4  GPIO_11

#define STEP_DELAY_MS         2
#define STEPS_PER_REV         2048
#define MOTOR_TASK_PRIO       24
#define MOTOR_TASK_STACK_SIZE 0x1000

static const gpio_level_t g_step_tbl[4][4] = {
    {GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH},
};

static void motor_init(void)
{
    uapi_pin_set_mode(MOTOR_IN1, HAL_PIO_FUNC_GPIO);
    uapi_pin_set_mode(MOTOR_IN2, HAL_PIO_FUNC_GPIO);
    uapi_pin_set_mode(MOTOR_IN3, HAL_PIO_FUNC_GPIO);
    uapi_pin_set_mode(MOTOR_IN4, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(MOTOR_IN1, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_dir(MOTOR_IN2, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_dir(MOTOR_IN3, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_dir(MOTOR_IN4, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_val(MOTOR_IN1, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN2, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN3, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN4, GPIO_LEVEL_LOW);
}

static void motor_run(uint8_t dir, uint16_t steps)
{
    for (uint16_t i = 0; i < steps; i++) {
        int idx = (dir == 1) ? (int)(i % 4) : (3 - (int)(i % 4));
        uapi_gpio_set_val(MOTOR_IN1, g_step_tbl[idx][0]);
        uapi_gpio_set_val(MOTOR_IN2, g_step_tbl[idx][1]);
        uapi_gpio_set_val(MOTOR_IN3, g_step_tbl[idx][2]);
        uapi_gpio_set_val(MOTOR_IN4, g_step_tbl[idx][3]);
        osal_msleep(STEP_DELAY_MS);
    }
    uapi_gpio_set_val(MOTOR_IN1, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN2, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN3, GPIO_LEVEL_LOW);
    uapi_gpio_set_val(MOTOR_IN4, GPIO_LEVEL_LOW);
}

static int motor_task(const char *arg)
{
    unused(arg);
    uint8_t buf[32];

    motor_init();
    osal_printk("==== 步进电机就绪 ====\r\n");
    osal_printk("发送 F<角度> 正转，R<角度> 反转\r\n");
    osal_printk("示例：F90 正转90度    R45 反转45度\r\n");

    while (1) {
        int32_t len = uapi_uart_read(UART_BUS_0, buf, sizeof(buf) - 1, 200);
        if (len <= 0) { continue; }

        uint8_t dir = 0;
        if (buf[0] == 'F' || buf[0] == 'f') {
            dir = 1;
        } else if (buf[0] == 'R' || buf[0] == 'r') {
            dir = 2;
        } else {
            osal_printk("格式错误，请发送 F<角度> 或 R<角度>\r\n");
            continue;
        }

        uint16_t degrees = 0;
        for (int32_t i = 1; i < len; i++) {
            if (buf[i] >= '0' && buf[i] <= '9') {
                degrees = (uint16_t)(degrees * 10 + (uint16_t)(buf[i] - '0'));
            } else {
                break;
            }
        }

        if (degrees == 0 || degrees > 360) {
            osal_printk("角度无效，请输入 1~360 之间的整数\r\n");
            continue;
        }

        uint16_t steps = (uint16_t)((uint32_t)degrees * STEPS_PER_REV / 360);
        osal_printk("%s %u 度，共 %u 步，转动中...\r\n",
                    dir == 1 ? "正转" : "反转", degrees, steps);
        motor_run(dir, steps);
        osal_printk("完成！\r\n");
    }

    return 0;
}

static void motor_entry(void)
{
    osal_task *task_handle = NULL;
    osal_kthread_lock();
    task_handle = osal_kthread_create((osal_kthread_handler)motor_task, 0, "MotorTask", MOTOR_TASK_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, MOTOR_TASK_PRIO);
        osal_kfree(task_handle);
    }
    osal_kthread_unlock();
}

app_run(motor_entry);
