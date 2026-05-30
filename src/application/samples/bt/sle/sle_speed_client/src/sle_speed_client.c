/**
 * Copyright (c) HiSilicon (Shanghai) Technologies Co., Ltd. 2022. All rights reserved.
 *
 * Description: SLE private service register sample of client.
 */
#include "app_init.h"
#include "systick.h"
#include "los_memory.h"
#include "securec.h"
#include "soc_osal.h"
#include "common_def.h"
#include "gpio.h"
#include "pinctrl.h"

#include "sle_device_discovery.h"
#include "sle_connection_manager.h"
#include "sle_errcode.h"
#include "sle_ssap_client.h"

#include "sle_speed_client.h"

#undef THIS_FILE_ID
#define THIS_FILE_ID BTH_GLE_SAMPLE_UUID_CLIENT

#define SLE_MTU_SIZE_DEFAULT        1500
#define SLE_SEEK_INTERVAL_DEFAULT   100
#define SLE_SEEK_WINDOW_DEFAULT     100
#define UUID_16BIT_LEN 2
#define UUID_128BIT_LEN 16
#define SLE_SPEED_HUNDRED   100        /* 100  */
#define SPEED_DEFAULT_CONN_INTERVAL 0x14
#define SPEED_DEFAULT_TIMEOUT_MULTIPLIER 0x1f4
#define SPEED_DEFAULT_SCAN_INTERVAL 400
#define SPEED_DEFAULT_SCAN_WINDOW 20

/* 外接ULN2003驱动板: IN1->GPIO_14, IN2->GPIO_13, IN3->GPIO_12, IN4->GPIO_11 */
#define MOTOR_IN1             GPIO_14
#define MOTOR_IN2             GPIO_13
#define MOTOR_IN3             GPIO_12
#define MOTOR_IN4             GPIO_11
#define STEPS_PER_REV         2048        /* 28BYJ-48 full-step, 360° */
#define STEP_DELAY_MS         2
#define MOTOR_TASK_PRIO       27
#define MOTOR_TASK_STACK_SIZE 0x800

static int g_recv_pkt_num = 0;

#ifdef CONFIG_LARGE_THROUGHPUT_CLIENT
#define RECV_PKT_CNT 1000
#else
#define RECV_PKT_CNT 1
#endif

static osal_semaphore    g_motor_sem;
static volatile uint8_t  g_motor_dir   = 0;
static volatile uint16_t g_motor_steps = 0;

static sle_announce_seek_callbacks_t g_seek_cbk = {0};
static sle_connection_callbacks_t    g_connect_cbk = {0};
static ssapc_callbacks_t             g_ssapc_cbk = {0};
static sle_addr_t                    g_remote_addr = {0};
static uint16_t                      g_conn_id = 0;
static ssapc_find_service_result_t   g_find_service_result = {0};
static uint16_t                      g_property_hdl = 0;

void sle_speed_connect_param_init(void)
{
    sle_default_connect_param_t param = {0};
    param.enable_filter_policy = 0;
    param.gt_negotiate = SLE_ANNOUNCE_ROLE_G_CAN_NEGO;
    param.initiate_phys = 1;
    param.max_interval = SPEED_DEFAULT_CONN_INTERVAL;
    param.min_interval = SPEED_DEFAULT_CONN_INTERVAL;
    param.scan_interval = SPEED_DEFAULT_SCAN_INTERVAL;
    param.scan_window = SPEED_DEFAULT_SCAN_WINDOW;
    param.timeout = SPEED_DEFAULT_TIMEOUT_MULTIPLIER;
    sle_default_connection_param_set(&param);
}

void sle_start_scan(void)
{
    sle_seek_param_t param = {0};
    param.own_addr_type = 0;
    param.filter_duplicates = 0;
    param.seek_filter_policy = 0;
    param.seek_phys = 1;
    param.seek_type[0] = 0;
    param.seek_interval[0] = SLE_SEEK_INTERVAL_DEFAULT;
    param.seek_window[0] = SLE_SEEK_WINDOW_DEFAULT;
    sle_set_seek_param(&param);
    sle_start_seek();
}

void sle_sample_sle_enable_cbk(errcode_t status)
{
    if (status == 0) {
        uint8_t local_addr[SLE_ADDR_LEN] = {0x13, 0x67, 0x5c, 0x07, 0x00, 0x51};
        sle_addr_t local_address;
        local_address.type = 0;
        (void)memcpy_s(local_address.addr, SLE_ADDR_LEN, local_addr, SLE_ADDR_LEN);
        sle_set_local_addr(&local_address);
        sle_speed_connect_param_init();
        sle_start_scan();
    }
}

void sle_sample_seek_enable_cbk(errcode_t status)
{
    if (status == 0) {
        return;
    }
}

void sle_sample_seek_disable_cbk(errcode_t status)
{
    if (status == 0) {
        sle_connect_remote_device(&g_remote_addr);
    }
}

void sle_sample_seek_result_info_cbk(sle_seek_result_info_t *seek_result_data)
{
    if (seek_result_data != NULL) {
        uint8_t mac[SLE_ADDR_LEN] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
        if (memcmp(seek_result_data->addr.addr, mac, SLE_ADDR_LEN) == 0) {
            (void)memcpy_s(&g_remote_addr, sizeof(sle_addr_t), &seek_result_data->addr, sizeof(sle_addr_t));
            sle_stop_seek();
        }
    }
}


/* 4-step full-step sequence: IN1 IN2 IN3 IN4 */
static const gpio_level_t g_step_tbl[4][4] = {
    {GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH, GPIO_LEVEL_LOW},
    {GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_LOW,  GPIO_LEVEL_HIGH},
};

static void stepper_init(void)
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

static void stepper_run(uint8_t dir, uint16_t steps)
{
    for (uint16_t i = 0; i < steps; i++) {
        int idx = (dir == 0x01) ? (int)(i % 4) : (3 - (int)(i % 4));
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
    stepper_init();
    while (1) {
        osal_sem_down(&g_motor_sem);
        stepper_run(g_motor_dir, g_motor_steps);
    }
    return 0;
}

static void sle_speed_notification_cb(uint8_t client_id, uint16_t conn_id, ssapc_handle_value_t *data,
    errcode_t status)
{
    unused(client_id);
    unused(conn_id);
    unused(status);
    if (data == NULL || data->data == NULL || data->data_len < 4) { return; }

    /* 电机命令：[0x01, dir, steps_h, steps_l] */
    g_motor_dir   = data->data[1];
    g_motor_steps = ((uint16_t)data->data[2] << 8) | data->data[3];
    osal_sem_up(&g_motor_sem);
}

static void sle_speed_indication_cb(uint8_t client_id, uint16_t conn_id, ssapc_handle_value_t *data,
    errcode_t status)
{
    unused(client_id); unused(conn_id); unused(data); unused(status);
}

void sle_sample_seek_cbk_register(void)
{
    g_seek_cbk.sle_enable_cb = sle_sample_sle_enable_cbk;
    g_seek_cbk.seek_enable_cb = sle_sample_seek_enable_cbk;
    g_seek_cbk.seek_disable_cb = sle_sample_seek_disable_cbk;
    g_seek_cbk.seek_result_cb = sle_sample_seek_result_info_cbk;
}

void sle_sample_connect_state_changed_cbk(uint16_t conn_id, const sle_addr_t *addr,
    sle_acb_state_t conn_state, sle_pair_state_t pair_state, sle_disc_reason_t disc_reason)
{
    unused(addr); unused(disc_reason);
    if (conn_state == SLE_ACB_STATE_CONNECTED) {
        if (pair_state == SLE_PAIR_NONE) {
            sle_pair_remote_device(&g_remote_addr);
        }
        g_conn_id = conn_id;
    } else if (conn_state == SLE_ACB_STATE_DISCONNECTED) {
        sle_start_scan();
        g_recv_pkt_num = 0;
    }
}

void sle_sample_auth_complete_cbk(uint16_t conn_id, const sle_addr_t *addr, errcode_t status,
    const sle_auth_info_evt_t* evt)
{
    unused(conn_id); unused(evt);
    if (status == ERRCODE_SLE_SUCCESS) { return; }
    sle_remove_paired_remote_device(addr);
    sle_start_scan();
}

void sle_sample_pair_complete_cbk(uint16_t conn_id, const sle_addr_t *addr, errcode_t status)
{
    unused(conn_id);
    if (status == ERRCODE_SLE_SUCCESS) {
        ssap_exchange_info_t info = {0};
        info.mtu_size = SLE_MTU_SIZE_DEFAULT;
        info.version = 1;
        ssapc_exchange_info_req(1, g_conn_id, &info);
        return;
    }
    sle_remove_paired_remote_device(addr);
    sle_start_scan();
}

void sle_sample_update_cbk(uint16_t conn_id, errcode_t status, const sle_connection_param_update_evt_t *param)
{
    unused(conn_id); unused(status); unused(param);
}

void sle_sample_update_req_cbk(uint16_t conn_id, errcode_t status, const sle_connection_param_update_req_t *param)
{
    unused(conn_id); unused(status); unused(param);
}

void sle_sample_read_rssi_cbk(uint16_t conn_id, int8_t rssi, errcode_t status)
{
    unused(conn_id); unused(rssi); unused(status);
}

void sle_sample_connect_cbk_register(void)
{
    g_connect_cbk.connect_state_changed_cb = sle_sample_connect_state_changed_cbk;
    g_connect_cbk.auth_complete_cb = sle_sample_auth_complete_cbk;
    g_connect_cbk.pair_complete_cb = sle_sample_pair_complete_cbk;
    g_connect_cbk.connect_param_update_req_cb = sle_sample_update_req_cbk;
    g_connect_cbk.connect_param_update_cb = sle_sample_update_cbk;
    g_connect_cbk.read_rssi_cb = sle_sample_read_rssi_cbk;
}

void sle_sample_exchange_info_cbk(uint8_t client_id, uint16_t conn_id, ssap_exchange_info_t *param,
    errcode_t status)
{
    unused(client_id); unused(param); unused(status);
    ssapc_find_structure_param_t find_param = {0};
    find_param.type = SSAP_FIND_TYPE_PRIMARY_SERVICE;
    find_param.start_hdl = 1;
    find_param.end_hdl = 0xFFFF;
    ssapc_find_structure(0, conn_id, &find_param);
}

void sle_sample_find_structure_cbk(uint8_t client_id, uint16_t conn_id, ssapc_find_service_result_t *service,
    errcode_t status)
{
    unused(client_id); unused(conn_id); unused(status);
    g_find_service_result.start_hdl = service->start_hdl;
    g_find_service_result.end_hdl = service->end_hdl;
    (void)memcpy_s(&g_find_service_result.uuid, sizeof(sle_uuid_t), &service->uuid, sizeof(sle_uuid_t));
}

void sle_sample_find_structure_cmp_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_find_structure_result_t *structure_result, errcode_t status)
{
    unused(client_id); unused(structure_result); unused(status);
    if (g_property_hdl == 0) {
        ssapc_find_structure_param_t fp = {0};
        fp.type      = SSAP_FIND_TYPE_PROPERTY;
        fp.start_hdl = g_find_service_result.start_hdl;
        fp.end_hdl   = g_find_service_result.end_hdl;
        ssapc_find_structure(0, conn_id, &fp);
    } else {
        uint8_t data[] = {0x11, 0x22, 0x33, 0x44};
        ssapc_write_param_t param = {0};
        param.handle   = g_property_hdl;
        param.type     = SSAP_PROPERTY_TYPE_VALUE;
        param.data_len = sizeof(data);
        param.data     = data;
        ssapc_write_req(0, conn_id, &param);
    }
}

void sle_sample_find_property_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_find_property_result_t *property, errcode_t status)
{
    unused(client_id); unused(conn_id); unused(status);
    if (property != NULL) { g_property_hdl = property->handle; }
}

void sle_sample_write_cfm_cbk(uint8_t client_id, uint16_t conn_id, ssapc_write_result_t *write_result,
    errcode_t status)
{
    unused(client_id); unused(status);
    ssapc_read_req(0, conn_id, write_result->handle, write_result->type);
}

void sle_sample_read_cfm_cbk(uint8_t client_id, uint16_t conn_id, ssapc_handle_value_t *read_data,
    errcode_t status)
{
    unused(client_id); unused(conn_id); unused(read_data); unused(status);
}

void sle_sample_ssapc_cbk_register(ssapc_notification_callback notification_cb,
    ssapc_notification_callback indication_cb)
{
    g_ssapc_cbk.exchange_info_cb = sle_sample_exchange_info_cbk;
    g_ssapc_cbk.find_structure_cb = sle_sample_find_structure_cbk;
    g_ssapc_cbk.find_structure_cmp_cb = sle_sample_find_structure_cmp_cbk;
    g_ssapc_cbk.ssapc_find_property_cbk = sle_sample_find_property_cbk;
    g_ssapc_cbk.write_cfm_cb = sle_sample_write_cfm_cbk;
    g_ssapc_cbk.read_cfm_cb = sle_sample_read_cfm_cbk;
    g_ssapc_cbk.notification_cb = notification_cb;
    g_ssapc_cbk.indication_cb = indication_cb;
}

void sle_client_init(ssapc_notification_callback notification_cb, ssapc_indication_callback indication_cb)
{
    sle_sample_seek_cbk_register();
    sle_sample_connect_cbk_register();
    sle_sample_ssapc_cbk_register(notification_cb, indication_cb);
    sle_announce_seek_register_callbacks(&g_seek_cbk);
    sle_connection_register_callbacks(&g_connect_cbk);
    ssapc_register_callbacks(&g_ssapc_cbk);
    enable_sle();
}

int sle_speed_init(void)
{
    osal_msleep(1000);  /* sleep 1000ms */
    sle_client_init(sle_speed_notification_cb, sle_speed_indication_cb);
    return 0;
}

#define SLE_SPEED_TASK_PRIO 26
#define SLE_SPEED_STACK_SIZE 0x2000
static void sle_speed_entry(void)
{
    osal_sem_init(&g_motor_sem, 0);
    osal_task *task_handle = NULL;
    osal_kthread_lock();
    task_handle = osal_kthread_create((osal_kthread_handler)sle_speed_init, 0, "ThroughputTask", SLE_SPEED_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, SLE_SPEED_TASK_PRIO);
        osal_kfree(task_handle);
    }
    task_handle = osal_kthread_create((osal_kthread_handler)motor_task, 0, "MotorTask", MOTOR_TASK_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, MOTOR_TASK_PRIO);
        osal_kfree(task_handle);
    }
    osal_kthread_unlock();
}

/* Run the blinky_entry. */
app_run(sle_speed_entry);