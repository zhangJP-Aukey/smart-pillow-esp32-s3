/**
 * @file ble_advertising.c
 * @brief BLE 广播实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "ble_profile.h"
#include "ota_service.h"
#include "ble_gatt.h"
#include "ble_security.h"
#include "device_state.h"
#include "task_manager.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/ble_store.h"
#include "host/ble_att.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* ESP-IDF 6.1 reference: examples/bluetooth/nimble/bleprph. */
static const char *TAG = "pillow_ble";       /* TAG：日志标签。 */
static uint8_t s_own_addr_type;              /* s_own_addr_type：own addr 类型。 */
static char s_name[sizeof("PILLOW-FFFFFF")]; /* s_name：名称。 */
static bool s_started;                       /* s_started：已启动。 */

/**
 * @brief 处理 BLE 连接、断开、广播结束、MTU 和订阅事件，更新链路状态并按需恢复广播。
 * @param[in,out] event 事件。
 * @param[in,out] arg 参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int gap_event(struct ble_gap_event *event, void *arg);

/**
 * @brief 设置 BLE 设备名称和可发现标志，以可连接模式启动广播；已有广播时不重复启动。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void advertise(void)
{
  if (ble_gap_adv_active())
  {
    return;
  }

  /* Complete name is in the advertising packet, so a scan response is not
   * required just to discover PILLOW-XXXXXX. Flags + name occupy 18 bytes. */
  struct ble_hs_adv_fields fields = { 0 }; /* fields：字段。 */
  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  fields.name = (uint8_t *)s_name;
  fields.name_len = strlen(s_name);
  fields.name_is_complete = 1;
  int rc = ble_gap_adv_set_fields(&fields); /* rc：返回码。 */
  if (rc != 0)
  {
    ESP_LOGE(TAG, "Advertising data setup failed: rc=%d", rc);
    return;
  }

  struct ble_gap_adv_params params = { 0 }; /* params：params。 */
  params.conn_mode = BLE_GAP_CONN_MODE_UND;
  params.disc_mode = BLE_GAP_DISC_MODE_GEN;
  /* 0.625 ms units: advertise every 100..150 ms. */
  params.itvl_min = 160;
  params.itvl_max = 240;
  rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
  if (rc != 0)
  {
    ESP_LOGE(TAG, "Advertising start failed: rc=%d", rc);
    return;
  }
  ESP_LOGI(TAG, "Connectable advertising started: name=%s interval=100..150 ms", s_name);
}

/**
 * @brief 处理 BLE 连接、断开、广播结束、MTU 和订阅事件，更新链路状态并按需恢复广播。
 * @param[in,out] event 事件。
 * @param[in,out] arg 参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int gap_event(struct ble_gap_event *event, void *arg)
{
  (void)arg;
  pillow_ble_security_event(event);
#if PILLOW_BLE_SECURITY_ENABLED
  if (event->type == BLE_GAP_EVENT_REPEAT_PAIRING)
  {
#if PILLOW_BLE_AUTO_REPAIR_ENABLED
    /* 仅删除本次连接对应的身份记录，失败时保留拒绝策略。 */
    uint16_t conn = event->repeat_pairing.conn_handle; /* 发起重复配对的连接。 */
    struct ble_gap_conn_desc desc;                     /* 当前连接的对端身份信息。 */
    int rc = ble_gap_conn_find(conn, &desc);           /* 查找连接及删除绑定的结果。 */
    if (rc != 0)
    {
      ESP_LOGW(TAG, "Repeat pairing: lookup failed conn=%u rc=%d", conn, rc);
      return BLE_GAP_REPEAT_PAIRING_IGNORE;
    }
    rc = ble_store_util_delete_peer(&desc.peer_id_addr);
    if (rc != 0)
    {
      ESP_LOGW(TAG, "Repeat pairing: bond removal failed conn=%u rc=%d", conn, rc);
      return BLE_GAP_REPEAT_PAIRING_IGNORE;
    }
    ESP_LOGW(TAG, "Repeat pairing: old bond removed, retrying conn=%u", conn);
    return BLE_GAP_REPEAT_PAIRING_RETRY;
#else
    ESP_LOGW(TAG, "Repeat pairing refused: conn=%u; local bond removal required",
      event->repeat_pairing.conn_handle);
    return BLE_GAP_REPEAT_PAIRING_IGNORE;
#endif
  }
#endif
  switch (event->type)
  {
  case BLE_GAP_EVENT_CONNECT:
    if (event->connect.status == 0)
    {
      device_state_set_ble_connected(true);
      ESP_LOGI(
        TAG, "BLE connected: handle=%u name=%s", (unsigned)event->connect.conn_handle, s_name);
      ESP_LOGI(TAG, "BLE current MTU: handle=%u mtu=%u (before MTU exchange)",
        (unsigned)event->connect.conn_handle, (unsigned)ble_att_mtu(event->connect.conn_handle));
    }
    else
    {
      ESP_LOGW(
        TAG, "BLE connection failed: status=%d; restarting advertising", event->connect.status);
      advertise();
    }
    break;
  case BLE_GAP_EVENT_DISCONNECT:
    device_state_set_ble_connected(false);
    pillow_ble_gatt_reset_link();
    ESP_LOGI(TAG, "BLE disconnected: reason=%d; restarting advertising", event->disconnect.reason);
    advertise();
    break;
  case BLE_GAP_EVENT_ADV_COMPLETE:
    ESP_LOGI(TAG, "Advertising ended: reason=%d; restarting", event->adv_complete.reason);
    advertise();
    break;
  case BLE_GAP_EVENT_MTU:
    ESP_LOGI(TAG, "BLE MTU updated: handle=%u mtu=%u", (unsigned)event->mtu.conn_handle,
      (unsigned)event->mtu.value);
    break;
  case BLE_GAP_EVENT_SUBSCRIBE:
    pillow_ble_gatt_on_subscribe(
      event->subscribe.conn_handle, event->subscribe.attr_handle, event->subscribe.cur_notify);
    break;
  default:
    break;
  }
  return 0;
}

/**
 * @brief 清除 BLE 连接、GATT 接收和安全状态，记录主机复位原因，等待协议栈重新同步。
 * @param[in] reason 原因。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void on_reset(int reason)
{
  device_state_set_ble_connected(false);
  pillow_ble_gatt_reset_link();
  pillow_ble_security_reset();
  ESP_LOGE(TAG, "NimBLE host reset: reason=%d; advertising resumes after sync", reason);
}

/**
 * @brief 建立 BLE 本机地址，根据地址生成设备名称，设置 GAP 名称并开始广播。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void on_sync(void)
{
  pillow_ble_security_log_bonds();
  int rc = ble_hs_util_ensure_addr(0); /* Prefer the controller public MAC. */
  if (rc == 0)
  {
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
  }
  if (rc != 0)
  {
    ESP_LOGE(TAG, "BLE identity setup failed: rc=%d", rc);
    return;
  }
  uint8_t address[6]; /* address：地址。 */
  rc = ble_hs_id_copy_addr(s_own_addr_type, address, NULL);
  if (rc != 0)
  {
    ESP_LOGE(TAG, "BLE identity read failed: rc=%d", rc);
    return;
  }
  /* NimBLE stores addresses least-significant byte first. Use the last three
   * bytes in the conventional printed MAC, not the last three array elements. */
  snprintf(s_name, sizeof(s_name), "PILLOW-%02X%02X%02X", address[2], address[1], address[0]);
  rc = ble_svc_gap_device_name_set(s_name);
  if (rc != 0)
  {
    ESP_LOGE(TAG, "BLE name setup failed: rc=%d", rc);
    return;
  }
  ESP_LOGI(TAG, "BLE MAC=%02X:%02X:%02X:%02X:%02X:%02X type=%s; name=%s", address[5], address[4],
    address[3], address[2], address[1], address[0],
    s_own_addr_type == BLE_OWN_ADDR_PUBLIC ? "public" : "random", s_name);
  advertise();
}

/**
 * @brief 运行 NimBLE 主机事件循环，循环退出后删除当前任务。
 * @param[in,out] arg 参数。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void host_task(void *arg)
{
  (void)arg;
  ESP_LOGI(TAG, "NimBLE host task started");
  nimble_port_run();
  vTaskDelete(NULL);
}

/**
 * @brief 初始化 NVS、NimBLE、安全及 GATT 服务，注册主机回调并创建 BLE 主机任务。
 * @return ESP_OK 表示成功；其他值为错误码，具体分支见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
esp_err_t pillow_ble_service_init(void)
{
  if (s_started)
  {
    return ESP_ERR_INVALID_STATE;
  }

  uint8_t factory_mac[6];                                 /* factory_mac：factory mac。 */
  esp_err_t err = esp_efuse_mac_get_default(factory_mac); /* err：错误码。 */
  if (err != ESP_OK)
  {
    return err;
  }
  ESP_LOGI(TAG, "Factory base MAC=" MACSTR, MAC2STR(factory_mac));
  uint8_t mac[6]; /* mac：mac。 */
  err = esp_read_mac(mac, ESP_MAC_BT);
  if (err != ESP_OK)
  {
    return err;
  }
  ESP_LOGI(TAG, "Bluetooth MAC (ESP_MAC_BT)=" MACSTR, MAC2STR(mac));

  /* PHY calibration uses NVS. Report errors without erasing persisted data. */
  err = nvs_flash_init();
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "NVS initialization failed: %s", esp_err_to_name(err));
    return err;
  }
  err = nimble_port_init();
  if (err != ESP_OK)
  {
    return err;
  }

  if (pillow_ble_security_init() != 0)
  {
    (void)nimble_port_deinit();
    return ESP_FAIL;
  }
  ble_hs_cfg.reset_cb = on_reset;
  ble_hs_cfg.sync_cb = on_sync;
  ble_svc_gap_init();
  ble_svc_gatt_init();
  err = pillow_ble_gatt_init(factory_mac);
  if (err != ESP_OK)
  {
    (void)nimble_port_deinit();
    return err;
  }

  /* Match the official port's task settings, checking task allocation so BLE
   * startup failure is returned without interrupting pressure acquisition. */
  if (task_manager_create(PILLOW_TASK_BLE, host_task, NULL) != ESP_OK)
  {
    ESP_LOGE(TAG, "NimBLE host task allocation failed");
    (void)nimble_port_deinit();
    return ESP_ERR_NO_MEM;
  }
  s_started = true;
  return ESP_OK;
}
