/*
 * Copyright (c) HiSilicon (Shanghai) Technologies Co., Ltd. 2023. All rights reserved.
 * Description: sle uuid server sample.
 */
#include "app_init.h"
#include "watchdog.h"
#include "tcxo.h"
#include "systick.h"
#include "los_memory.h"
#include "securec.h"
#include "errcode.h"
#include "osal_addr.h"
#include "soc_osal.h"
#include "common_def.h"
#include "nv.h"
#include "sle_common.h"
#include "sle_errcode.h"
#include "sle_ssap_server.h"
#include "sle_connection_manager.h"
#include "sle_device_discovery.h"
#include "sle_speed_server_adv.h"
#include "sle_transmition_manager.h"
#include "sle_speed_server.h"
#include "uart.h"

#define OCTET_BIT_LEN 8
#define UUID_LEN_2     2
#define BT_INDEX_4     4
#define BT_INDEX_5     5
#define BT_INDEX_0     0
extern void send_data_thread_function(void);
#define encode2byte_little(_ptr, data) \
    do { \
        *(uint8_t *)((_ptr) + 1) = (uint8_t)((data) >> 8); \
        *(uint8_t *)(_ptr) = (uint8_t)(data); \
    } while (0)

/* sle server app uuid for test */
static char g_sle_uuid_app_uuid[UUID_LEN_2] = {0x0, 0x0};
/* server notify property uuid for test */
static char g_sle_property_value[OCTET_BIT_LEN] = {0x0, 0x0, 0x0, 0x0, 0x0, 0x0};
/* sle connect acb handle */
static uint16_t g_sle_conn_hdl = 0;
/* sle server handle */
static uint8_t g_server_id = 0;
/* sle service handle */
static uint16_t g_service_handle = 0;
/* sle ntf property handle */
static uint16_t g_property_handle = 0;
osal_task *g_task_handle = NULL;
#ifdef SLE_QOS_FLOWCTRL_FUNCTION_SWITCH
static sle_link_qos_state_t g_sle_link_state = 0;  /* sle link state */
#endif

#ifdef CONFIG_LARGE_THROUGHPUT_SERVER
#define PKT_DATA_LEN 1200
#define SPEED_DEFAULT_CONN_INTERVAL 0x14
#else
#define PKT_DATA_LEN 600
#define SPEED_DEFAULT_CONN_INTERVAL 0xA0
#endif

#define SPEED_DEFAULT_KTHREAD_SIZE 0x2000
#define SPEED_DEFAULT_KTHREAD_PROI 26
#define DEFAULT_SLE_SPEED_DATA_LEN 1500
#define DEFAULT_SLE_SPEED_MTU_SIZE 1500
#define SPEED_DEFAULT_TIMEOUT_MULTIPLIER 0x1f4
#define DEFAULT_SLE_SPEED_MCS 10
#define WAIT_MCS_SET 2000
static unsigned char data[PKT_DATA_LEN];

static uint8_t sle_uuid_base[] = { 0x37, 0xBE, 0xA8, 0x80, 0xFC, 0x70, 0x11, 0xEA, \
    0xB7, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

static void sle_uuid_set_base(sle_uuid_t *out)
{
    (void)memcpy_s(out->uuid, SLE_UUID_LEN, sle_uuid_base, SLE_UUID_LEN);
    out->len = UUID_LEN_2;
}

static void sle_uuid_setu2(uint16_t u2, sle_uuid_t *out)
{
    sle_uuid_set_base(out);
    out->len = UUID_LEN_2;
    encode2byte_little(&out->uuid[14], u2);
}

static void destroy_send_data_thread(void)
{
    if (g_task_handle != NULL) {
        osal_kthread_destroy(g_task_handle, 1);
        osal_kfree(g_task_handle);
        g_task_handle = NULL;
    }
}

static void ssaps_read_request_cbk(uint8_t server_id, uint16_t conn_id, ssaps_req_read_cb_t *read_cb_para,
    errcode_t status)
{
    unused(server_id); unused(read_cb_para); unused(status);
    /* 记录发出READ请求的客户端（Board 2，电机从节点）的连接句柄 */
    g_sle_conn_hdl = conn_id;
    destroy_send_data_thread();
    osal_kthread_lock();
    g_task_handle = osal_kthread_create((osal_kthread_handler)send_data_thread_function,
        0, "ThroughputTask", SPEED_DEFAULT_KTHREAD_SIZE);
    if (g_task_handle != NULL) {
        osal_kthread_set_priority(g_task_handle, SPEED_DEFAULT_KTHREAD_PROI + 1);
    }
    osal_kthread_unlock();
    osal_printk("[主节点] Board 2 已就绪 conn_id=%d\r\n", conn_id);
}

static void ssaps_write_request_cbk(uint8_t server_id, uint16_t conn_id, ssaps_req_write_cb_t *write_cb_para,
    errcode_t status)
{
    unused(server_id);
    unused(conn_id);
    unused(status);
    if (write_cb_para->value == NULL || write_cb_para->length < 1) { return; }

    /* 检查是否为传感器节点（三号节点）上报的数据包：node_id=0x02，长度8字节 */
    if (write_cb_para->value[0] == 0x02U && write_cb_para->length >= 8) {
        int16_t  temp_x10 = (int16_t)(((uint16_t)write_cb_para->value[1] << 8) |
                                       write_cb_para->value[2]);
        uint16_t hum_x10  = ((uint16_t)write_cb_para->value[3] << 8) |
                              write_cb_para->value[4];
        uint16_t mq_mv    = ((uint16_t)write_cb_para->value[5] << 8) |
                              write_cb_para->value[6];
        uint8_t  mq_dig   = write_cb_para->value[7];
        int t_int = (int)(temp_x10 / 10);
        int t_dec = (int)((temp_x10 >= 0 ? temp_x10 : (int16_t)(-temp_x10)) % 10);
        osal_printk("[环境监测] 温度:%d.%d°C  湿度:%d.%d%%  MQ-135:%dmV(%s)\r\n",
                    t_int, t_dec,
                    (int)(hum_x10 / 10), (int)(hum_x10 % 10),
                    (int)mq_mv, mq_dig ? "超标" : "正常");

        /* 将传感器数据打包为11字节帧发送给GEC6818（通过UART_BUS_1→JP5引脚→ttySAC1）
         * 帧格式: AA 55 T_H T_L H_H H_L MQ_H MQ_L MQ_DIG XOR 0D
         * 温度: int16_t × 10; 湿度: uint16_t × 10; MQ电压: uint16_t mV */
        uint8_t uart_frame[11];
        uart_frame[0]  = 0xAA;
        uart_frame[1]  = 0x55;
        uart_frame[2]  = (uint8_t)((uint16_t)temp_x10 >> 8);
        uart_frame[3]  = (uint8_t)((uint16_t)temp_x10 & 0xFF);
        uart_frame[4]  = (uint8_t)(hum_x10 >> 8);
        uart_frame[5]  = (uint8_t)(hum_x10 & 0xFF);
        uart_frame[6]  = (uint8_t)(mq_mv >> 8);
        uart_frame[7]  = (uint8_t)(mq_mv & 0xFF);
        uart_frame[8]  = mq_dig;
        uart_frame[9]  = uart_frame[2] ^ uart_frame[3] ^ uart_frame[4] ^
                         uart_frame[5] ^ uart_frame[6] ^ uart_frame[7] ^ uart_frame[8];
        uart_frame[10] = 0x0D;
        uapi_uart_write(UART_BUS_1, uart_frame, sizeof(uart_frame), 0);
    }
    /* 电机从节点握手包（0x11开头）或其他写请求：忽略 */
}

static void ssaps_mtu_changed_cbk(uint8_t server_id, uint16_t conn_id, ssap_exchange_info_t *mtu_size,
    errcode_t status)
{
    unused(server_id); unused(conn_id); unused(mtu_size); unused(status);
}

static void ssaps_start_service_cbk(uint8_t server_id, uint16_t handle, errcode_t status)
{
    unused(server_id); unused(handle); unused(status);
}

static void sle_ssaps_register_cbks(void)
{
    ssaps_callbacks_t ssaps_cbk = {0};
    ssaps_cbk.start_service_cb = ssaps_start_service_cbk;
    ssaps_cbk.mtu_changed_cb = ssaps_mtu_changed_cbk;
    ssaps_cbk.read_request_cb = ssaps_read_request_cbk;
    ssaps_cbk.write_request_cb = ssaps_write_request_cbk;
    ssaps_register_callbacks(&ssaps_cbk);
}

errcode_t sle_uuid_server_send_report_by_handle_id(uint8_t *data, uint16_t len, uint16_t connect_id)
{
    ssaps_ntf_ind_t param = {0};
    param.handle = g_property_handle;
    param.type = SSAP_PROPERTY_TYPE_VALUE;
    param.value = data;
    param.value_len = len;
    errcode_t ret = ssaps_notify_indicate(g_server_id, connect_id, &param);
    if (ret != ERRCODE_SLE_SUCCESS) {
        osal_printk("[主节点] notify发送失败 ret=0x%x server=%d conn=%d handle=%d\r\n",
                    ret, g_server_id, connect_id, g_property_handle);
    }
    return ret;
}

#ifdef SLE_QOS_FLOWCTRL_FUNCTION_SWITCH
static void sle_send_data_cbk(uint16_t conn_id, sle_link_qos_state_t link_state)
{
    conn_id = conn_id;
    g_sle_link_state = link_state;
    printf("%s enter, gle_tx_acb_data_num_get:%d.\n", __FUNCTION__, link_state);
}

static void sle_transmission_register_cbks(void)
{
    sle_transmission_callbacks_t trans_cbk = {0};
    trans_cbk.send_data_cb = sle_send_data_cbk;
    sle_transmission_register_callbacks(&trans_cbk);
}
#else
extern uint8_t gle_tx_acb_data_num_get(void);
#endif

uint8_t sle_flow_ctrl_flag(void)
{
#ifdef SLE_QOS_FLOWCTRL_FUNCTION_SWITCH
    return (g_sle_link_state <= SLE_QOS_FLOWCTRL) ? 1 : 0;
#else
    return gle_tx_acb_data_num_get();
#endif
}

#define STEPS_PER_REV 2048  /* 28BYJ-48 full-step 360° */

static void parse_and_send_motor_cmd(const uint8_t *buf, int32_t len)
{
    if (len <= 0) { return; }

    uint8_t dir = 0;
    if      (buf[0] == 'F' || buf[0] == 'f') { dir = 0x01; }
    else if (buf[0] == 'R' || buf[0] == 'r') { dir = 0x02; }
    else { return; }

    uint16_t degrees = 0;
    for (int32_t i = 1; i < len; i++) {
        if (buf[i] >= '0' && buf[i] <= '9') {
            degrees = (uint16_t)(degrees * 10 + (uint16_t)(buf[i] - '0'));
        } else { break; }
    }
    if (degrees == 0 || degrees > 360) { return; }

    uint16_t steps = (uint16_t)((uint32_t)degrees * STEPS_PER_REV / 360);
    uint8_t cmd_pkt[4];
    cmd_pkt[0] = 0x01;
    cmd_pkt[1] = dir;
    cmd_pkt[2] = (uint8_t)((steps >> 8) & 0xFF);
    cmd_pkt[3] = (uint8_t)(steps & 0xFF);
    sle_uuid_server_send_report_by_handle_id(cmd_pkt, sizeof(cmd_pkt), g_sle_conn_hdl);
    osal_printk("[主节点] 已发送：%s %u 度 -> %u 步\r\n",
                dir == 0x01 ? "正转" : "反转", (unsigned)degrees, (unsigned)steps);
}

void send_data_thread_function(void)
{
    uint8_t buf[32];
    osal_printk("==== 主节点就绪 ====\r\n");
    osal_printk("发送 F<角度> 正转，R<角度> 反转\r\n");
    while (1) {
        /* 轮询 UART0（串口助手）和 UART1（GEC6818），各 50ms 超时（原版值）。
         * 50ms 能把整条 F5\r\n 读全，避免被拆成半截而丢命令。 */
        (void)memset_s(buf, sizeof(buf), 0, sizeof(buf));
        int32_t len = uapi_uart_read(UART_BUS_0, buf, sizeof(buf) - 1, 50);
        parse_and_send_motor_cmd(buf, len);

        (void)memset_s(buf, sizeof(buf), 0, sizeof(buf));
        len = uapi_uart_read(UART_BUS_1, buf, sizeof(buf) - 1, 50);
        parse_and_send_motor_cmd(buf, len);
    }
}

static errcode_t sle_uuid_server_service_add(void)
{
    errcode_t ret;
    sle_uuid_t service_uuid = {0};
    sle_uuid_setu2(SLE_UUID_SERVER_SERVICE, &service_uuid);
    ret = ssaps_add_service_sync(g_server_id, &service_uuid, 1, &g_service_handle);
    if (ret != ERRCODE_SLE_SUCCESS) {
        osal_printk("[speed server] sle uuid add service fail, ret:0x%x\r\n", ret);
        return ERRCODE_SLE_FAIL;
    }
    return ERRCODE_SLE_SUCCESS;
}

static errcode_t sle_uuid_server_property_add(void)
{
    errcode_t ret;
    ssaps_property_info_t property = {0};
    ssaps_desc_info_t descriptor = {0};
    uint8_t ntf_value[] = {0x01, 0x0};

    property.permissions = SLE_UUID_TEST_PROPERTIES;
    sle_uuid_setu2(SLE_UUID_SERVER_NTF_REPORT, &property.uuid);
    property.value = osal_vmalloc(sizeof(g_sle_property_value));
    property.operate_indication = SSAP_OPERATE_INDICATION_BIT_READ |
                                  SSAP_OPERATE_INDICATION_BIT_WRITE |
                                  SSAP_OPERATE_INDICATION_BIT_NOTIFY;
    if (property.value == NULL) {
        osal_printk("[speed server] sle property mem fail\r\n");
        return ERRCODE_SLE_FAIL;
    }
    if (memcpy_s(property.value, sizeof(g_sle_property_value), g_sle_property_value,
        sizeof(g_sle_property_value)) != EOK) {
        osal_vfree(property.value);
        osal_printk("[speed server] sle property mem cpy fail\r\n");
        return ERRCODE_SLE_FAIL;
    }
    ret = ssaps_add_property_sync(g_server_id, g_service_handle, &property,  &g_property_handle);
    if (ret != ERRCODE_SLE_SUCCESS) {
        osal_printk("[speed server] sle uuid add property fail, ret:0x%x\r\n", ret);
        osal_vfree(property.value);
        return ERRCODE_SLE_FAIL;
    }
    descriptor.permissions = SLE_UUID_TEST_DESCRIPTOR;
    descriptor.operate_indication = SSAP_OPERATE_INDICATION_BIT_READ | SSAP_OPERATE_INDICATION_BIT_WRITE;
    descriptor.type = SSAP_DESCRIPTOR_USER_DESCRIPTION;
    descriptor.value = ntf_value;
    descriptor.value_len = sizeof(ntf_value);

    ret = ssaps_add_descriptor_sync(g_server_id, g_service_handle, g_property_handle, &descriptor);
    if (ret != ERRCODE_SLE_SUCCESS) {
        osal_printk("[speed server] sle uuid add descriptor fail, ret:0x%x\r\n", ret);
        osal_vfree(property.value);
        return ERRCODE_SLE_FAIL;
    }
    osal_vfree(property.value);
    return ERRCODE_SLE_SUCCESS;
}

static errcode_t sle_uuid_server_add(void)
{
    errcode_t ret;
    sle_uuid_t app_uuid = {0};

    app_uuid.len = sizeof(g_sle_uuid_app_uuid);
    if (memcpy_s(app_uuid.uuid, app_uuid.len, g_sle_uuid_app_uuid, sizeof(g_sle_uuid_app_uuid)) != EOK) {
        return ERRCODE_SLE_FAIL;
    }
    ssaps_register_server(&app_uuid, &g_server_id);

    if (sle_uuid_server_service_add() != ERRCODE_SLE_SUCCESS) {
        ssaps_unregister_server(g_server_id);
        return ERRCODE_SLE_FAIL;
    }

    if (sle_uuid_server_property_add() != ERRCODE_SLE_SUCCESS) {
        ssaps_unregister_server(g_server_id);
        return ERRCODE_SLE_FAIL;
    }
    ret = ssaps_start_service(g_server_id, g_service_handle);
    if (ret != ERRCODE_SLE_SUCCESS) {
        osal_printk("[speed server] sle uuid add service fail, ret:0x%x\r\n", ret);
        return ERRCODE_SLE_FAIL;
    }
    return ERRCODE_SLE_SUCCESS;
}

static void sle_connect_state_changed_cbk(uint16_t conn_id, const sle_addr_t *addr,
    sle_acb_state_t conn_state, sle_pair_state_t pair_state, sle_disc_reason_t disc_reason)
{
    unused(pair_state); unused(disc_reason); unused(addr);
    sle_connection_param_update_t parame = {0};
    parame.conn_id = conn_id;
    parame.interval_min = SPEED_DEFAULT_CONN_INTERVAL;
    parame.interval_max = SPEED_DEFAULT_CONN_INTERVAL;
    parame.max_latency = 0;
    parame.supervision_timeout = SPEED_DEFAULT_TIMEOUT_MULTIPLIER;
    if (conn_state == SLE_ACB_STATE_CONNECTED) {
        sle_update_connect_param(&parame);
        /* 连接后继续广播，允许第二个从节点（传感器节点）也能连入 */
        sle_start_announce(SLE_ADV_HANDLE_DEFAULT);
    } else if (conn_state == SLE_ACB_STATE_DISCONNECTED) {
        /* 仅当电机从节点断开时才销毁发送线程 */
        if (conn_id == g_sle_conn_hdl) {
            destroy_send_data_thread();
        }
        sle_start_announce(SLE_ADV_HANDLE_DEFAULT);
    }
}

static void sle_auth_complete_cbk(uint16_t conn_id, const sle_addr_t *addr, errcode_t status,
    const sle_auth_info_evt_t* evt)
{
    unused(conn_id); unused(evt);
    if (status == ERRCODE_SLE_SUCCESS) { return; }
    sle_remove_paired_remote_device(addr);
    sle_start_announce(SLE_ADV_HANDLE_DEFAULT);
}

static void sle_pair_complete_cbk(uint16_t conn_id, const sle_addr_t *addr, errcode_t status)
{
    unused(conn_id);
    if (status == ERRCODE_SLE_SUCCESS) { return; }
    sle_remove_paired_remote_device(addr);
    sle_start_announce(SLE_ADV_HANDLE_DEFAULT);
}

void sle_sample_update_cbk(uint16_t conn_id, errcode_t status, const sle_connection_param_update_evt_t *param)
{
    unused(conn_id); unused(status); unused(param);
}

void sle_sample_update_req_cbk(uint16_t conn_id, errcode_t status, const sle_connection_param_update_req_t *param)
{
    unused(conn_id); unused(status); unused(param);
}

void sle_sample_rssi_cbk(uint16_t conn_id, int8_t rssi, errcode_t status)
{
    unused(conn_id); unused(rssi); unused(status);
}

#ifdef CONFIG_LARGE_THROUGHPUT_SERVER
void sle_set_phy_cbk(uint16_t conn_id, errcode_t status, const sle_set_phy_t *param)
{
    unused(conn_id); unused(status); unused(param);
    sle_set_mcs(g_sle_conn_hdl, DEFAULT_SLE_SPEED_MCS);
}
#endif

static void sle_conn_register_cbks(void)
{
    sle_connection_callbacks_t conn_cbks = {0};
    conn_cbks.connect_state_changed_cb = sle_connect_state_changed_cbk;
    conn_cbks.auth_complete_cb = sle_auth_complete_cbk;
    conn_cbks.pair_complete_cb = sle_pair_complete_cbk;
    conn_cbks.connect_param_update_req_cb = sle_sample_update_req_cbk;
    conn_cbks.connect_param_update_cb = sle_sample_update_cbk;
    conn_cbks.read_rssi_cb = sle_sample_rssi_cbk;
#ifdef CONFIG_LARGE_THROUGHPUT_SERVER
    conn_cbks.set_phy_cb = sle_set_phy_cbk;
#endif
    sle_connection_register_callbacks(&conn_cbks);
}

void sle_ssaps_set_info(void)
{
    ssap_exchange_info_t info = {0};
    info.mtu_size = DEFAULT_SLE_SPEED_MTU_SIZE;
    info.version = 1;
    ssaps_set_info(g_server_id, &info);
}

void sle_set_local_addr_init(void)
{
    sle_addr_t addr = {0};
    uint8_t mac[SLE_ADDR_LEN] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    addr.type = 0;
    memcpy_s(addr.addr, SLE_ADDR_LEN, mac, SLE_ADDR_LEN);
    sle_set_local_addr(&addr);
}

void sle_speed_server_set_nv(void)
{
    uint16_t nv_value_len = 0;
    uint8_t nv_value = 0;
    uapi_nv_read(0x20A0, sizeof(uint16_t), &nv_value_len, &nv_value);
    if (nv_value != 7) {
        nv_value = 7;
        uapi_nv_write(0x20A0, (uint8_t *)&(nv_value), sizeof(nv_value));
    }
}

void sle_enable_server_cbk(void)
{
    sle_speed_server_set_nv();
    sle_uuid_server_add();
    sle_ssaps_set_info();
#ifdef SLE_QOS_FLOWCTRL_FUNCTION_SWITCH
    sle_transmission_register_cbks();
#endif
    sle_set_local_addr_init();
    sle_uuid_server_adv_init();
}

/* 初始化speed server */
errcode_t sle_speed_server_init(void)
{
    uapi_watchdog_disable();

    /* UART1 由 SDK LOG模块（921600baud）初始化过，此处重新初始化为115200供应用使用。
     * SDK 内部 uart_port_config_pinmux(UART_BUS_1) 会自动配置 GPIO_15(TX)/GPIO_16(RX)
     * 的引脚复用，无需手动设置 pinmux。
     * UART0 保持不变，osal_printk 仍通过 UART0→USB串口 输出到笔记本串口助手。 */
    static uint8_t s_uart1_rx_buf[64];
    uart_buffer_config_t uart1_buf = { .rx_buffer = s_uart1_rx_buf,
                                       .rx_buffer_size = sizeof(s_uart1_rx_buf) };
    uart_attr_t uart1_attr = { .baud_rate = 115200,
                                .data_bits = UART_DATA_BIT_8,
                                .stop_bits = UART_STOP_BIT_1,
                                .parity = UART_PARITY_NONE };
    uart_pin_config_t uart1_pin = { .tx_pin = 0, .rx_pin = 0,
                                     .cts_pin = PIN_NONE, .rts_pin = PIN_NONE };
    uapi_uart_deinit(UART_BUS_1);
    uapi_uart_init(UART_BUS_1, &uart1_pin, &uart1_attr, NULL, &uart1_buf);

    osal_printk("[主节点] Board 1 启动，等待从节点连接...\r\n");
    sle_announce_register_cbks();
    sle_conn_register_cbks();
    sle_ssaps_register_cbks();
    enable_sle();
    return ERRCODE_SLE_SUCCESS;
}

int sle_speed_init(void)
{
    for (int i = 0; i < PKT_DATA_LEN; i++) {
        data[i] = 'A';
        data[PKT_DATA_LEN - 1] = '\0';
    }
    osal_msleep(1000);  /* sleep 1000ms */
    sle_speed_server_init();
    return 0;
}

static void sle_speed_entry(void)
{
    osal_task *task_handle1 = NULL;
    osal_kthread_lock();
    task_handle1= osal_kthread_create((osal_kthread_handler)sle_speed_init, 0, "speed", SPEED_DEFAULT_KTHREAD_SIZE);
    if (task_handle1 != NULL) {
        osal_kthread_set_priority(task_handle1, SPEED_DEFAULT_KTHREAD_PROI);
        osal_kfree(task_handle1);
    }
    osal_kthread_unlock();
}

/* Run the blinky_entry. */
app_run(sle_speed_entry);

