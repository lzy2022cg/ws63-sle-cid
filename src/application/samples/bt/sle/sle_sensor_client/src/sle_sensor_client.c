/**
 * SLE传感器从节点（二号节点）
 * SHT30: SDA=GPIO_14, SCL=GPIO_13 (软件I2C)
 * MQ-135: AO=GPIO_09 (ADC, ADC_CHANNEL_3), DO=GPIO_10 (数字输入)
 * 功能：读取温湿度和空气质量，定期通过SLE上报主节点
 */

#include "app_init.h"
#include "los_memory.h"
#include "securec.h"
#include "soc_osal.h"
#include "common_def.h"
#include "gpio.h"
#include "pinctrl.h"
#include "adc.h"
#include "adc_porting.h"

#include "sle_device_discovery.h"
#include "sle_connection_manager.h"
#include "sle_errcode.h"
#include "sle_ssap_client.h"

/* ===== 引脚定义 ===== */
#define SHT30_SDA_PIN    GPIO_14
#define SHT30_SCL_PIN    GPIO_13
#define SHT30_ADDR       0x44U

/* MQ-135 AO接GPIO_09，对应ADC_CHANNEL_3（如读数不对可尝试0~5其他通道） */
#define MQ135_ADC_CH     ADC_CHANNEL_3
#define MQ135_DO_PIN     GPIO_10

/* ===== SLE参数 ===== */
#define SLE_MTU_SIZE_DEFAULT             1500
#define SLE_SEEK_INTERVAL_DEFAULT        100
#define SLE_SEEK_WINDOW_DEFAULT          100
#define UUID_16BIT_LEN                   2
#define SPEED_DEFAULT_CONN_INTERVAL      0x14
#define SPEED_DEFAULT_TIMEOUT_MULTIPLIER 0x1f4
#define SPEED_DEFAULT_SCAN_INTERVAL      400
#define SPEED_DEFAULT_SCAN_WINDOW        20

#define SENSOR_TASK_PRIO       27
#define SENSOR_TASK_STACK_SIZE 0x1000
#define SENSOR_INTERVAL_MS     2000    /* 每2秒上报一次 */

/* ===== SLE全局状态 ===== */
static sle_announce_seek_callbacks_t g_seek_cbk     = {0};
static sle_connection_callbacks_t    g_connect_cbk  = {0};
static ssapc_callbacks_t             g_ssapc_cbk    = {0};
static sle_addr_t                    g_remote_addr  = {0};
static uint16_t                      g_conn_id      = 0;
static ssapc_find_service_result_t   g_find_service = {0};
static uint16_t                      g_property_hdl = 0;  /* 属性句柄（写入目标） */
static volatile uint8_t              g_sle_ready    = 0;

/* 传感器数据缓存（由回调链维护） */
static volatile int32_t  g_snsr_temp_x10 = 0;
static volatile int32_t  g_snsr_hum_x10  = 0;
static volatile uint16_t g_snsr_mq_mv    = 0;
static volatile uint8_t  g_snsr_mq_dig   = 0;

/* =====================================================================
 * 软件I2C实现（开漏模拟）
 * SDA: GPIO_14  SCL: GPIO_13
 * ===================================================================== */

static void swi2c_sda_release(void)
{
    /* 释放SDA（配置为输入，外部上拉为高） */
    uapi_gpio_set_dir(SHT30_SDA_PIN, GPIO_DIRECTION_INPUT);
}

static void swi2c_sda_low(void)
{
    uapi_gpio_set_dir(SHT30_SDA_PIN, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_val(SHT30_SDA_PIN, GPIO_LEVEL_LOW);
}

static void swi2c_scl_high(void) { uapi_gpio_set_val(SHT30_SCL_PIN, GPIO_LEVEL_HIGH); }
static void swi2c_scl_low(void)  { uapi_gpio_set_val(SHT30_SCL_PIN, GPIO_LEVEL_LOW); }

static uint8_t swi2c_sda_read(void)
{
    gpio_level_t level = uapi_gpio_get_val(SHT30_SDA_PIN);
    return (level == GPIO_LEVEL_HIGH) ? 1U : 0U;
}

static void swi2c_init(void)
{
    uapi_pin_set_mode(SHT30_SDA_PIN, HAL_PIO_FUNC_GPIO);
    uapi_pin_set_mode(SHT30_SCL_PIN, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(SHT30_SCL_PIN, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_val(SHT30_SCL_PIN, GPIO_LEVEL_HIGH);
    swi2c_sda_release();  /* SDA初始为输入（高） */
}

static void swi2c_start(void)
{
    swi2c_sda_release();
    swi2c_scl_high();
    swi2c_sda_low();   /* SDA在SCL高时下降 = START */
    swi2c_scl_low();
}

static void swi2c_stop(void)
{
    swi2c_sda_low();
    swi2c_scl_high();
    swi2c_sda_release();  /* SDA在SCL高时上升 = STOP */
}

/* 发送一个字节，返回0=ACK，1=NACK */
static uint8_t swi2c_write_byte(uint8_t byte)
{
    for (int i = 7; i >= 0; i--) {
        if ((byte >> i) & 1U) { swi2c_sda_release(); }
        else { swi2c_sda_low(); }
        swi2c_scl_high();
        swi2c_scl_low();
    }
    swi2c_sda_release();  /* 释放SDA，读ACK */
    swi2c_scl_high();
    uint8_t ack = swi2c_sda_read();
    swi2c_scl_low();
    return ack;  /* 0=ACK(成功) */
}

/* 读取一个字节，send_ack=0发ACK，send_ack=1发NACK（最后一字节） */
static uint8_t swi2c_read_byte(uint8_t send_nack)
{
    uint8_t data = 0;
    swi2c_sda_release();
    for (int i = 7; i >= 0; i--) {
        swi2c_scl_high();
        if (swi2c_sda_read()) { data |= (uint8_t)(1U << i); }
        swi2c_scl_low();
    }
    if (send_nack) { swi2c_sda_release(); }  /* NACK */
    else           { swi2c_sda_low(); }       /* ACK */
    swi2c_scl_high();
    swi2c_scl_low();
    swi2c_sda_release();
    return data;
}

/* =====================================================================
 * SHT30驱动
 * 单次测量（高重复性模式：0x2400）
 * 返回 0=成功，-1=失败
 * temp_x10: 温度×10（整数），例如235表示23.5°C
 * hum_x10:  湿度×10（整数），例如605表示60.5%
 * ===================================================================== */
static int sht30_read(int32_t *temp_x10, int32_t *hum_x10)
{
    /* 发送测量命令 */
    swi2c_start();
    if (swi2c_write_byte((uint8_t)(SHT30_ADDR << 1U)) != 0) { swi2c_stop(); return -1; }
    if (swi2c_write_byte(0x24U) != 0) { swi2c_stop(); return -1; }
    if (swi2c_write_byte(0x00U) != 0) { swi2c_stop(); return -1; }
    swi2c_stop();

    osal_msleep(20);  /* 等待测量完成（高重复性约15ms，留余量） */

    /* 读取6字节结果 */
    swi2c_start();
    if (swi2c_write_byte((uint8_t)((SHT30_ADDR << 1U) | 1U)) != 0) { swi2c_stop(); return -1; }
    uint8_t t_msb = swi2c_read_byte(0);
    uint8_t t_lsb = swi2c_read_byte(0);
    (void)swi2c_read_byte(0);  /* 温度CRC（忽略） */
    uint8_t h_msb = swi2c_read_byte(0);
    uint8_t h_lsb = swi2c_read_byte(0);
    (void)swi2c_read_byte(1);  /* 湿度CRC + NACK */
    swi2c_stop();

    uint16_t raw_t = ((uint16_t)t_msb << 8) | t_lsb;
    uint16_t raw_h = ((uint16_t)h_msb << 8) | h_lsb;

    /* T[°C×10] = -450 + 1750 * raw_t / 65535 */
    *temp_x10 = -450 + (int32_t)1750 * (int32_t)raw_t / 65535;
    /* RH[%×10] = 1000 * raw_h / 65535 */
    *hum_x10  = (int32_t)1000 * (int32_t)raw_h / 65535;
    return 0;
}

/* =====================================================================
 * MQ-135驱动
 * AO → ADC读模拟值（单位mV）
 * DO → GPIO读数字阈值（LOW=超标）
 * ===================================================================== */
static void mq135_init(void)
{
    uapi_adc_init(ADC_CLOCK_500KHZ);
    uapi_pin_set_mode(MQ135_DO_PIN, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(MQ135_DO_PIN, GPIO_DIRECTION_INPUT);
}

static uint16_t mq135_read_adc(void)
{
    uint16_t voltage = 0;
    adc_port_read(MQ135_ADC_CH, &voltage);
    return voltage;  /* 单位：mV */
}

static uint8_t mq135_read_digital(void)
{
    gpio_level_t level = uapi_gpio_get_val(MQ135_DO_PIN);
    return (level == GPIO_LEVEL_LOW) ? 1U : 0U;  /* 1=超标，0=正常 */
}

/* =====================================================================
 * 辅助：打包并发送传感器数据（在SLE回调链中调用）
 * ===================================================================== */
static void do_sensor_write(uint16_t conn_id)
{
    uint8_t pkt[8];
    int16_t  t16 = (int16_t)g_snsr_temp_x10;
    uint16_t h16 = (uint16_t)g_snsr_hum_x10;
    pkt[0] = 0x02U;
    pkt[1] = (uint8_t)((uint16_t)t16 >> 8);
    pkt[2] = (uint8_t)((uint16_t)t16 & 0xFFU);
    pkt[3] = (uint8_t)(h16 >> 8);
    pkt[4] = (uint8_t)(h16 & 0xFFU);
    pkt[5] = (uint8_t)(g_snsr_mq_mv >> 8);
    pkt[6] = (uint8_t)(g_snsr_mq_mv & 0xFFU);
    pkt[7] = g_snsr_mq_dig;
    ssapc_write_param_t param = {0};
    /* 必须写属性句柄，写服务句柄不触发服务端write回调 */
    param.handle   = g_property_hdl;
    param.type     = SSAP_PROPERTY_TYPE_VALUE;
    param.data_len = sizeof(pkt);
    param.data     = pkt;
    ssapc_write_req(0, conn_id, &param);
}

/* =====================================================================
 * 硬件初始化任务（仅做初始化，写入由回调链负责）
 * ===================================================================== */
static int sensor_task(const char *arg)
{
    unused(arg);
    swi2c_init();
    mq135_init();
    osal_printk("[二号节点] 传感器初始化完成，等待SLE连接主节点...\r\n");
    return 0;
}

/* =====================================================================
 * SLE扫描与连接回调
 * ===================================================================== */
static void sensor_sle_enable_cbk(errcode_t status)
{
    if (status != 0) { return; }

    /* 设置本节点MAC（与一号从节点不同） */
    uint8_t local_mac[SLE_ADDR_LEN] = {0x14, 0x67, 0x5c, 0x07, 0x00, 0x52};
    sle_addr_t local_addr = {0};
    local_addr.type = 0;
    (void)memcpy_s(local_addr.addr, SLE_ADDR_LEN, local_mac, SLE_ADDR_LEN);
    sle_set_local_addr(&local_addr);

    /* 连接参数 */
    sle_default_connect_param_t cparam = {0};
    cparam.enable_filter_policy = 0;
    cparam.gt_negotiate         = SLE_ANNOUNCE_ROLE_G_CAN_NEGO;
    cparam.initiate_phys        = 1;
    cparam.max_interval         = SPEED_DEFAULT_CONN_INTERVAL;
    cparam.min_interval         = SPEED_DEFAULT_CONN_INTERVAL;
    cparam.scan_interval        = SPEED_DEFAULT_SCAN_INTERVAL;
    cparam.scan_window          = SPEED_DEFAULT_SCAN_WINDOW;
    cparam.timeout              = SPEED_DEFAULT_TIMEOUT_MULTIPLIER;
    sle_default_connection_param_set(&cparam);

    /* 开始扫描 */
    sle_seek_param_t seek = {0};
    seek.own_addr_type      = 0;
    seek.filter_duplicates  = 0;
    seek.seek_filter_policy = 0;
    seek.seek_phys          = 1;
    seek.seek_type[0]       = 0;
    seek.seek_interval[0]   = SLE_SEEK_INTERVAL_DEFAULT;
    seek.seek_window[0]     = SLE_SEEK_WINDOW_DEFAULT;
    sle_set_seek_param(&seek);
    sle_start_seek();
}

static void sensor_seek_enable_cbk(errcode_t status)
{
    unused(status);
}

static void sensor_seek_disable_cbk(errcode_t status)
{
    if (status == 0) { sle_connect_remote_device(&g_remote_addr); }
}

static void sensor_seek_result_cbk(sle_seek_result_info_t *result)
{
    if (result == NULL) { return; }
    /* 主节点MAC地址 */
    uint8_t server_mac[SLE_ADDR_LEN] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    if (memcmp(result->addr.addr, server_mac, SLE_ADDR_LEN) == 0) {
        (void)memcpy_s(&g_remote_addr, sizeof(sle_addr_t), &result->addr, sizeof(sle_addr_t));
        sle_stop_seek();
    }
}

static void sensor_connect_state_cbk(uint16_t conn_id, const sle_addr_t *addr,
    sle_acb_state_t conn_state, sle_pair_state_t pair_state, sle_disc_reason_t disc_reason)
{
    unused(addr);
    unused(disc_reason);
    osal_printk("[二号节点] 连接状态变化 conn_id=%d, state=%d\r\n", conn_id, conn_state);
    if (conn_state == SLE_ACB_STATE_CONNECTED) {
        if (pair_state == SLE_PAIR_NONE) {
            sle_pair_remote_device(&g_remote_addr);
        }
        g_conn_id = conn_id;
    } else if (conn_state == SLE_ACB_STATE_DISCONNECTED) {
        g_sle_ready = 0;
        sle_start_seek();  /* 断开后自动重连 */
    }
}

static void sensor_auth_complete_cbk(uint16_t conn_id, const sle_addr_t *addr,
    errcode_t status, const sle_auth_info_evt_t *evt)
{
    unused(conn_id);
    unused(evt);
    if (status == ERRCODE_SLE_SUCCESS) { return; }
    sle_remove_paired_remote_device(addr);
    sle_start_seek();
}

static void sensor_pair_complete_cbk(uint16_t conn_id, const sle_addr_t *addr, errcode_t status)
{
    unused(addr);
    if (status == ERRCODE_SLE_SUCCESS) {
        ssap_exchange_info_t info = {0};
        info.mtu_size = SLE_MTU_SIZE_DEFAULT;
        info.version  = 1;
        ssapc_exchange_info_req(1, conn_id, &info);
        return;
    }
    sle_remove_paired_remote_device(addr);
    sle_start_seek();
}

/* =====================================================================
 * SSAP客户端回调
 * ===================================================================== */
static void sensor_exchange_info_cbk(uint8_t client_id, uint16_t conn_id,
    ssap_exchange_info_t *param, errcode_t status)
{
    unused(client_id); unused(param); unused(status);
    ssapc_find_structure_param_t fp = {0};
    fp.type      = SSAP_FIND_TYPE_PRIMARY_SERVICE;
    fp.start_hdl = 1;
    fp.end_hdl   = 0xFFFF;
    ssapc_find_structure(0, conn_id, &fp);
}

static void sensor_find_structure_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_find_service_result_t *service, errcode_t status)
{
    unused(client_id); unused(conn_id); unused(status);
    g_find_service.start_hdl = service->start_hdl;
    g_find_service.end_hdl   = service->end_hdl;
    (void)memcpy_s(&g_find_service.uuid, sizeof(sle_uuid_t), &service->uuid, sizeof(sle_uuid_t));
}

static void sensor_find_structure_cmp_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_find_structure_result_t *result, errcode_t status)
{
    unused(client_id); unused(result); unused(status);
    if (g_property_hdl == 0) {
        /* 第一阶段：服务发现完成，触发属性发现获取属性句柄 */
        ssapc_find_structure_param_t fp = {0};
        fp.type      = SSAP_FIND_TYPE_PROPERTY;
        fp.start_hdl = g_find_service.start_hdl;
        fp.end_hdl   = g_find_service.end_hdl;
        ssapc_find_structure(0, conn_id, &fp);
    } else {
        /* 第二阶段：属性发现完成，开始发送传感器数据 */
        g_sle_ready = 1;
        osal_printk("[二号节点] SLE已就绪，开始上报数据\r\n");
        int32_t t = 0, h = 0;
        if (sht30_read(&t, &h) == 0) {
            g_snsr_temp_x10 = t;
            g_snsr_hum_x10  = h;
        }
        g_snsr_mq_mv  = mq135_read_adc();
        g_snsr_mq_dig = mq135_read_digital();
        do_sensor_write(conn_id);
    }
}

static void sensor_find_property_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_find_property_result_t *property, errcode_t status)
{
    unused(client_id); unused(conn_id); unused(status);
    if (property != NULL) {
        g_property_hdl = property->handle;
    }
}

static void sensor_write_cfm_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_write_result_t *write_result, errcode_t status)
{
    unused(client_id); unused(write_result); unused(status);
    /* 等待2秒后读取传感器、打印本地输出、再发下一包（回调链循环） */
    osal_msleep(SENSOR_INTERVAL_MS);
    int32_t t = 0, h = 0;
    if (sht30_read(&t, &h) == 0) {
        g_snsr_temp_x10 = t;
        g_snsr_hum_x10  = h;
        int t_int = (int)(t / 10);
        int t_dec = (int)((t >= 0 ? t : -t) % 10);
        g_snsr_mq_mv  = mq135_read_adc();
        g_snsr_mq_dig = mq135_read_digital();
        osal_printk("[二号节点] 温度:%d.%d°C  湿度:%d.%d%%  MQ-135:%dmV(%s)\r\n",
                    t_int, t_dec,
                    (int)(g_snsr_hum_x10 / 10), (int)(g_snsr_hum_x10 % 10),
                    (int)g_snsr_mq_mv, g_snsr_mq_dig ? "超标" : "正常");
    } else {
        g_snsr_mq_mv  = mq135_read_adc();
        g_snsr_mq_dig = mq135_read_digital();
        osal_printk("[二号节点] SHT30读取失败  MQ-135:%dmV(%s)\r\n",
                    (int)g_snsr_mq_mv, g_snsr_mq_dig ? "超标" : "正常");
    }
    do_sensor_write(conn_id);
}

static void sensor_notification_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_handle_value_t *data, errcode_t status)
{
    unused(client_id); unused(conn_id); unused(data); unused(status);
    /* 传感器节点不处理主节点下发的通知 */
}

static void sensor_indication_cbk(uint8_t client_id, uint16_t conn_id,
    ssapc_handle_value_t *data, errcode_t status)
{
    unused(client_id); unused(conn_id); unused(data); unused(status);
}

/* =====================================================================
 * 初始化入口
 * ===================================================================== */
static int sensor_sle_task(const char *arg)
{
    unused(arg);
    osal_msleep(1000);

    g_seek_cbk.sle_enable_cb    = sensor_sle_enable_cbk;
    g_seek_cbk.seek_enable_cb   = sensor_seek_enable_cbk;
    g_seek_cbk.seek_disable_cb  = sensor_seek_disable_cbk;
    g_seek_cbk.seek_result_cb   = sensor_seek_result_cbk;

    g_connect_cbk.connect_state_changed_cb = sensor_connect_state_cbk;
    g_connect_cbk.auth_complete_cb         = sensor_auth_complete_cbk;
    g_connect_cbk.pair_complete_cb         = sensor_pair_complete_cbk;

    g_ssapc_cbk.exchange_info_cb         = sensor_exchange_info_cbk;
    g_ssapc_cbk.find_structure_cb        = sensor_find_structure_cbk;
    g_ssapc_cbk.find_structure_cmp_cb    = sensor_find_structure_cmp_cbk;
    g_ssapc_cbk.ssapc_find_property_cbk = sensor_find_property_cbk;
    g_ssapc_cbk.write_cfm_cb            = sensor_write_cfm_cbk;
    g_ssapc_cbk.notification_cb         = sensor_notification_cbk;
    g_ssapc_cbk.indication_cb           = sensor_indication_cbk;

    sle_announce_seek_register_callbacks(&g_seek_cbk);
    sle_connection_register_callbacks(&g_connect_cbk);
    ssapc_register_callbacks(&g_ssapc_cbk);
    enable_sle();
    return 0;
}

static void sensor_entry(void)
{
    osal_task *task_handle = NULL;
    osal_kthread_lock();

    task_handle = osal_kthread_create((osal_kthread_handler)sensor_sle_task, 0,
                                      "SensorSleTask", 0x2000);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, 26);
        osal_kfree(task_handle);
    }

    task_handle = osal_kthread_create((osal_kthread_handler)sensor_task, 0,
                                      "SensorDataTask", SENSOR_TASK_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, SENSOR_TASK_PRIO);
        osal_kfree(task_handle);
    }

    osal_kthread_unlock();
}

app_run(sensor_entry);
