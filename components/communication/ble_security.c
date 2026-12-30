/**
 * @file ble_security.c
 * @brief BLE 安全实现。
 * @author zhang
 * @date 2026-12-08
 */
#include "ble_security.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "nimble/nimble_port.h"

#if PILLOW_BLE_SECURITY_ENABLED
#if !CONFIG_BT_NIMBLE_SECURITY_ENABLE || !CONFIG_BT_NIMBLE_SM_SC || !CONFIG_BT_NIMBLE_NVS_PERSIST
#error "BLE security requires NimBLE SM, SC and NVS persistence"
#endif
#if CONFIG_BT_NIMBLE_SM_SC_DEBUG_KEYS || CONFIG_BT_NIMBLE_HANDLE_REPEAT_PAIRING_DELETION
#error "Production security forbids debug keys and automatic bond deletion"
#endif
/* One request per connection; reconnect is the bounded manual retry policy. */
#define SECURITY_TIMEOUT_MS 30000
static const char *TAG = "pillow_security"; /* TAG：日志标签。 */

static struct
{
  uint16_t conn;                           /* conn：连接。 */
  pillow_ble_security_state_t state;       /* state：状态。 */
  int64_t deadline;                        /* deadline：截止时间。 */
  struct ble_npl_callout timer;            /* timer：定时器。 */
} s = { .conn = BLE_HS_CONN_HANDLE_NONE }; /* s：。 */

/**
 * @brief 在 BLE 安全状态发生变化时更新状态并记录连接及状态转换日志。
 * @param[in] state 状态。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void set_state(pillow_ble_security_state_t state)
{
  if (s.state != state)
  {
    ESP_LOGI(TAG, "BLE security state changed: conn=%u %d -> %d", s.conn, s.state, state);
    s.state = state;
  }
}

/**
 * @brief 停止 BLE 安全超时计时器，将连接标记为安全失败并请求断开连接。
 * @param[in] rc 返回码。
 * @param[in] reason 原因。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void fail(int rc, const char *reason)
{
  ble_npl_callout_stop(&s.timer);
  set_state(PILLOW_BLE_SECURITY_FAILED);
  ESP_LOGW(TAG, "BLE encryption failed: conn=%u rc=%d reason=%s", s.conn, rc, reason);
  int result = ble_gap_terminate(s.conn, BLE_ERR_REM_USER_CONN_TERM); /* result：结果。 */
  if (result)
  {
    ESP_LOGW(TAG, "Security disconnect request failed: conn=%u rc=%d", s.conn, result);
  }
}

/**
 * @brief 检查 BLE 配对或加密是否到达期限，超时后执行安全失败和断连处理。
 * @param[in,out] event 事件。
 * @return 无返回值。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static void timeout(struct ble_npl_event *event)
{
  (void)event;
  /* Ignore an already queued timer event from a previous connection. */
  if (s.state != PILLOW_BLE_SECURING || esp_timer_get_time() < s.deadline)
  {
    return;
  }
  ESP_LOGW(TAG, "BLE security timeout: conn=%u", s.conn);
  fail(BLE_HS_ETIMEOUT, "pairing/encryption timeout");
}

/**
 * @brief 处理绑定存储容量或写入异常，返回容量错误并拒绝自动淘汰已有绑定。
 * @param[in,out] event 事件。
 * @param[in,out] arg 参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static int store_status(struct ble_store_status_event *event, void *arg)
{
  (void)event;
  (void)arg;
  ESP_LOGW(TAG, "Bond store capacity/error: refusing automatic eviction");
  return BLE_HS_ESTORE_CAP;
}
#endif

/**
 * @brief 按编译配置初始化安全计时器和绑定存储，设置配对能力、密钥分发及安全参数。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_init(void)
{
#if PILLOW_BLE_SECURITY_ENABLED
  int rc =
    ble_npl_callout_init(&s.timer, nimble_port_get_dflt_eventq(), timeout, NULL); /* rc：返回码。 */
  if (rc)
  {
    return rc;
  }
#if !CONFIG_BT_NIMBLE_STATIC_TO_DYNAMIC
  /* The dynamic configuration initializes this in ble_hs_pvcy startup. */
  /**
   * @brief 初始化 NimBLE 绑定密钥存储；此处为外部函数声明，具体实现由协议栈提供。
   * @return 无返回值。
   * @note 调用前提及错误处理以当前实现和调用方约束为准。
   */
  extern void ble_store_config_init(void);
  ble_store_config_init();
#endif
  /* IDF 6.1 ble_hs_pvcy startup already initializes the official store. */
  ble_hs_cfg.store_status_cb = store_status;
  ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
  ble_hs_cfg.sm_bonding = 1;
  ble_hs_cfg.sm_mitm = 0;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_sc_only = 0;
  ble_hs_cfg.sm_sec_lvl = 0;
  ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
#endif
  return 0;
}

/**
 * @brief 停止安全计时器，清除连接句柄和期限，并恢复未连接状态。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_security_reset(void)
{
#if PILLOW_BLE_SECURITY_ENABLED
  ble_npl_callout_stop(&s.timer);
  set_state(PILLOW_BLE_DISCONNECTED);
  s.conn = BLE_HS_CONN_HANDLE_NONE;
  s.deadline = 0;
#endif
}

/**
 * @brief 枚举绑定身份并输出本端 LTK 存在标志及密钥长度，供断电恢复检查。
 * @return 无返回值。
 * @note 仅由同步后的 Host 任务调用；不写入存储、不输出密钥或对端地址。
 */
void pillow_ble_security_log_bonds(void)
{
#if PILLOW_BLE_SECURITY_ENABLED && CONFIG_BT_NIMBLE_MAX_BONDS > 0
  ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS]; /* 已恢复的绑定身份地址列表。 */
  int count = 0;                                /* 成功枚举的绑定数量。 */
  int rc = ble_store_util_bonded_peers(peers, &count, CONFIG_BT_NIMBLE_MAX_BONDS); /* 枚举结果。 */
  if (rc != 0)
  {
    ESP_LOGW(TAG, "BLE bond enumeration failed: rc=%d", rc);
    return;
  }
  ESP_LOGI(TAG, "BLE bond count=%d (host sync; restored store metadata)", count);
  for (int i = 0; i < count; ++i)
  {
    struct ble_store_key_sec key = { 0 };     /* 按对端身份查询本端安全记录。 */
    struct ble_store_value_sec value = { 0 }; /* 包含密钥的记录，仅打印非敏感元信息。 */
    key.peer_addr = peers[i];
    rc = ble_store_read_our_sec(&key, &value);
    if (rc != 0)
    {
      ESP_LOGW(TAG, "BLE bond[%d]: store=our_sec read_rc=%d (metadata unavailable)", i, rc);
      continue;
    }
    ESP_LOGI(TAG, "BLE bond[%d]: store=our_sec read_rc=0 ltk_present=%u key_size=%u", i,
      (unsigned)value.ltk_present, (unsigned)value.key_size);
  }
#endif
}

/**
 * @brief 按连接句柄查询当前 BLE 安全状态，对非当前连接返回未连接状态。
 * @param[in] conn 连接。
 * @return 返回 pillow_ble_security_state_t 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
pillow_ble_security_state_t pillow_ble_security_get_state(uint16_t conn)
{
#if PILLOW_BLE_SECURITY_ENABLED
  if (s.conn == conn)
  {
    return s.state;
  }
  else
  {
    return PILLOW_BLE_DISCONNECTED;
  }
#else
  struct ble_gap_conn_desc desc; /* desc：描述。 */
  if (ble_gap_conn_find(conn, &desc) == 0)
  {
    return PILLOW_BLE_CONNECTED;
  }
  else
  {
    return PILLOW_BLE_DISCONNECTED;
  }
#endif
}

/**
 * @brief 查询指定 BLE 连接描述，判断链路当前是否已加密。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_encrypted(uint16_t conn)
{
  struct ble_gap_conn_desc desc; /* desc：描述。 */
  return ble_gap_conn_find(conn, &desc) == 0 && desc.sec_state.encrypted;
}

/**
 * @brief 查询指定 BLE 连接描述，判断当前连接是否具有绑定状态。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_bonded(uint16_t conn)
{
  struct ble_gap_conn_desc desc; /* desc：描述。 */
  return ble_gap_conn_find(conn, &desc) == 0 && desc.sec_state.bonded;
}

/**
 * @brief 查询指定 BLE 连接描述，判断链路是否具有认证状态。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_authenticated(uint16_t conn)
{
  struct ble_gap_conn_desc desc; /* desc：描述。 */
  return ble_gap_conn_find(conn, &desc) == 0 && desc.sec_state.authenticated;
}
#if PILLOW_BLE_SECURITY_ENABLED
/**
 * @brief 检查 BLE 连接使用的加密密钥长度是否满足完整密钥要求。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 内部辅助函数，由本模块控制调用时序。
 */
static bool full_key(uint16_t conn)
{
  struct ble_gap_conn_desc desc; /* desc：描述。 */
  return ble_gap_conn_find(conn, &desc) == 0 && desc.sec_state.key_size == 16;
}
#endif
/**
 * @brief 按安全编译开关检查连接加密和密钥条件，判断是否允许传输业务数据。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_can_transfer(uint16_t conn)
{
#if PILLOW_BLE_SECURITY_ENABLED
  return s.conn == conn && s.state == PILLOW_BLE_ENCRYPTED &&
    pillow_ble_security_is_encrypted(conn) && full_key(conn);
#else
  (void)conn;
  return true;
#endif
}

/**
 * @brief 返回业务授权判定；当前授权机制未实现，所有连接均返回未授权。
 * @param[in] conn 连接。
 * @return true 表示条件成立或操作成功；false 表示不成立或失败。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
bool pillow_ble_security_is_authorized(uint16_t conn)
{
  (void)conn;
  return false; /* Encryption is not ownership authorization. */
}

/**
 * @brief 处理连接、配对及加密事件，推进安全状态、安排超时检查并拒绝不符合要求的链路。
 * @param[in,out] event 事件。
 * @return 无返回值。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
void pillow_ble_security_event(struct ble_gap_event *event)
{
#if PILLOW_BLE_SECURITY_ENABLED
  switch (event->type)
  {
  case BLE_GAP_EVENT_CONNECT:
    if (event->connect.status)
    {
      break;
    }
    if (s.conn != BLE_HS_CONN_HANDLE_NONE)
    {
      ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
      break;
    }
    s.conn = event->connect.conn_handle;
    set_state(PILLOW_BLE_CONNECTED);
    if (pillow_ble_security_is_encrypted(s.conn) && full_key(s.conn))
    {
      set_state(PILLOW_BLE_ENCRYPTED);
      break;
    }
    set_state(PILLOW_BLE_SECURING);
    s.deadline = esp_timer_get_time() + SECURITY_TIMEOUT_MS * 1000LL;
    int rc = ble_npl_callout_reset(
      &s.timer, ble_npl_time_ms_to_ticks32(SECURITY_TIMEOUT_MS)); /* rc：返回码。 */
    if (rc)
    {
      fail(rc, "timer setup");
      break;
    }
    rc = ble_gap_security_initiate(s.conn);
    ESP_LOGI(TAG, "BLE security initiated: conn=%u rc=%d", s.conn, rc);
    if (rc && rc != BLE_HS_EALREADY)
    {
      fail(rc, "security initiate");
    }
    break;
  case BLE_GAP_EVENT_ENC_CHANGE:
    if (event->enc_change.conn_handle != s.conn || s.state == PILLOW_BLE_SECURITY_FAILED)
    {
      break;
    }
    if (event->enc_change.status || !pillow_ble_security_is_encrypted(s.conn) || !full_key(s.conn))
    {
      fail(event->enc_change.status, "ENC_CHANGE");
      break;
    }
    ble_npl_callout_stop(&s.timer);
    set_state(PILLOW_BLE_ENCRYPTED);
    ESP_LOGI(TAG, "BLE encryption success: conn=%u bonded=%d authenticated=%d", s.conn,
      pillow_ble_security_is_bonded(s.conn), pillow_ble_security_is_authenticated(s.conn));
    if (pillow_ble_security_is_bonded(s.conn))
    {
      ESP_LOGI(TAG, "BLE bonded: conn=%u", s.conn);
    }
    break;
  case BLE_GAP_EVENT_DISCONNECT:
    if (event->disconnect.conn.conn_handle == s.conn)
    {
      pillow_ble_security_reset();
    }
    break;
  default:
    break;
  }
#else
  (void)event;
#endif
}

/*
pillow_ble_security_forget_peer() 和 pillow_ble_security_clear_bonds() 如何区分使用？

这两个函数的主要区别是删除指定一台手机，还是删除全部手机。
| 对比项目 | forget_peer() | clear_bonds() |
|---|---|---|
| 删除范围 | 指定一个绑定设备 | 全部 BLE 绑定记录 |
| 是否需要参数 | 需要手机身份地址 | 不需要 |
| 是否影响其他手机 | 不影响 | 全部影响 |
| 底层调用 | ble_gap_unpair() | ble_store_clear() |
| 是否清除 Wi-Fi 配置 | 否 | 否 |
| 是否清除 MQTT 配置 | 否 | 否 |
| 是否清除用户资料 | 否 | 否 |
| 是否要求 BLE 断开 | 是 | 是 |
*/
/**
 * @brief 删除指定对端的绑定记录，执行本地解除绑定操作。
 * @param[in] identity identity。  --这里传入的 identity 是对端的 BLE 身份地址
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_forget_peer(const ble_addr_t *identity)
{
#if PILLOW_BLE_SECURITY_ENABLED
  if (!identity)
  {
    return BLE_HS_EINVAL;
  }
  if (s.conn != BLE_HS_CONN_HANDLE_NONE)
  {
    return BLE_HS_EBUSY;
  }
  return ble_gap_unpair(identity);
#else
  (void)identity;
  return BLE_HS_ENOTSUP;
#endif
}

/**
 * @brief 清除本机保存的全部 BLE 绑定记录，返回绑定存储操作结果。
 * @return 返回 int 类型的计算或查询结果，具体取值见实现。
 * @note 调用前提及错误处理以当前实现和调用方约束为准。
 */
int pillow_ble_security_clear_bonds(void)
{
#if PILLOW_BLE_SECURITY_ENABLED
  if (s.conn != BLE_HS_CONN_HANDLE_NONE)
  {
    return BLE_HS_EBUSY;
  }
  return ble_store_clear();
#else
  return BLE_HS_ENOTSUP;
#endif
}
