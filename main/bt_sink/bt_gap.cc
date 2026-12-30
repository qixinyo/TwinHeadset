#include "bt_gap.h"

#include <inttypes.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <esp_bt.h>
#include <esp_bt_defs.h>
#include <esp_bt_device.h>
#include <esp_bt_main.h>
#include <esp_err.h>
#include <esp_gap_bt_api.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "audio/prompt/audio_prompt.h"

namespace twin_a2dp_sink {

constexpr char kTag[] = "BtGap";
constexpr int kMaxAclLinks = 2;
// Keep the same six-digit code across retries so the announced code stays
// valid. Each attempt restarts the window; successful pairing ends it.
constexpr int64_t kPasskeyHoldUs = 90LL * 1000000LL;
// One announcement takes about 8 seconds; do not queue the same code twice.
constexpr int64_t kRepeatSpeechUs = 10LL * 1000000LL;
// How long a bonded peer may take to use its stored link key before it counts
// as pairing again. Normal reconnects reach A2DP about 0.5 s after the ACL
// link.
constexpr TickType_t kBondedWaitTicks = pdMS_TO_TICKS(1500);
// Values Bluedroid uses for link roles and for a refused role switch.
constexpr uint8_t kRoleMaster = 0x00;     // HCI_ROLE_MASTER
constexpr uint8_t kRoleSlave = 0x01;      // HCI_ROLE_SLAVE
constexpr uint8_t kSwitchRefused = 0x04;  // BTM_MODE_UNSUPPORTED
// Wearable Headset minor class (0x01) under the Audio/Video major class.
constexpr uint8_t kMinorWearableHeadset = 0x01;

namespace {

bool stack_ready = false;
bool discovering = false;
esp_bd_addr_t acl_peers[kMaxAclLinks] = {};
bool acl_used[kMaxAclLinks] = {};
// True once the connected prompt was played for the link. Like the rest of
// the link table, used only on the BTC task while the stack runs.
bool acl_announced[kMaxAclLinks] = {};

// Pairing code state, shared by GapCb() on the BTC task and the pairing watch
// task. Guarded by passkey_mux.
portMUX_TYPE passkey_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t session_passkey = 0;
bool session_passkey_valid = false;
int64_t session_passkey_deadline_us = 0;
int64_t last_spoken_us = 0;

bool BdaEqual(const uint8_t* left, const uint8_t* right) {
  return left != nullptr && right != nullptr &&
         memcmp(left, right, sizeof(esp_bd_addr_t)) == 0;
}

int AclCount() {
  int count = 0;
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (acl_used[i]) {
      ++count;
    }
  }
  return count;
}

void AddAcl(const uint8_t* bda) {
  if (bda == nullptr) {
    return;
  }
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (acl_used[i] && BdaEqual(acl_peers[i], bda)) {
      return;
    }
  }
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (!acl_used[i]) {
      memcpy(acl_peers[i], bda, sizeof(esp_bd_addr_t));
      acl_used[i] = true;
      acl_announced[i] = false;
      return;
    }
  }
}

// Forgets the link to `bda`. Returns true if it was announced as connected.
bool RemoveAcl(const uint8_t* bda) {
  if (bda == nullptr) {
    return false;
  }
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (acl_used[i] && BdaEqual(acl_peers[i], bda)) {
      const bool announced = acl_announced[i];
      memset(acl_peers[i], 0, sizeof(esp_bd_addr_t));
      acl_used[i] = false;
      acl_announced[i] = false;
      return announced;
    }
  }
  return false;
}

void ClearAcl() {
  for (int i = 0; i < kMaxAclLinks; ++i) {
    memset(acl_peers[i], 0, sizeof(esp_bd_addr_t));
    acl_used[i] = false;
    acl_announced[i] = false;
  }
}

// Formats `bda` as a colon-separated address into `out`.
void BdaToStr(const uint8_t* bda, char* out, size_t out_size) {
  if (bda == nullptr || out == nullptr || out_size < 18) {
    return;
  }
  snprintf(out, out_size, "%02x:%02x:%02x:%02x:%02x:%02x", bda[0], bda[1],
           bda[2], bda[3], bda[4], bda[5]);
}

void LogRoleChange(const uint8_t* bda, uint8_t status, bool master) {
  char bda_str[18] = {0};
  BdaToStr(bda, bda_str, sizeof(bda_str));
  if (status != 0) {
    ESP_LOGW(kTag, "role switch with %s failed, status=0x%x", bda_str, status);
    return;
  }
  ESP_LOGI(kTag, "role with %s: %s", bda_str, master ? "master" : "slave");
}

uint32_t MakeRandomPasskey() { return esp_random() % 1000000u; }

void FillPinFromPasskey(uint32_t passkey, esp_bt_pin_code_t pin_code) {
  passkey %= 1000000u;
  for (int i = 5; i >= 0; --i) {
    pin_code[i] = static_cast<uint8_t>('0' + (passkey % 10u));
    passkey /= 10u;
  }
}

void ClearSessionPasskey() {
  portENTER_CRITICAL(&passkey_mux);
  session_passkey_valid = false;
  session_passkey = 0;
  session_passkey_deadline_us = 0;
  portEXIT_CRITICAL(&passkey_mux);
}

// Returns the session code, creating one if none is valid, and restarts its
// hold window. Prints it, and speaks it when it is new. With `repeat`, a kept
// code is spoken again unless it was spoken within kRepeatSpeechUs.
uint32_t PreparePasskey(const char* reason, bool repeat) {
  const int64_t now_us = esp_timer_get_time();
  const uint32_t candidate = MakeRandomPasskey();
  portENTER_CRITICAL(&passkey_mux);
  const bool fresh =
      !session_passkey_valid || now_us > session_passkey_deadline_us;
  if (fresh) {
    session_passkey = candidate;
    session_passkey_valid = true;
  }
  session_passkey_deadline_us = now_us + kPasskeyHoldUs;
  const bool speak =
      fresh || (repeat && now_us - last_spoken_us > kRepeatSpeechUs);
  if (speak) {
    last_spoken_us = now_us;
  }
  const uint32_t passkey = session_passkey;
  portEXIT_CRITICAL(&passkey_mux);

  ESP_LOGI(kTag, "pairing code %06" PRIu32 " (%s, %s)", passkey, reason,
           fresh ? "new" : "kept");
  if (speak) {
    AudioPromptAnnouncePasskey(passkey);
  }
  return passkey;
}

bool IsBonded(const uint8_t* bda) {
  constexpr int kMaxBonds = 16;
  int bond_num = esp_bt_gap_get_bond_device_num();
  if (bond_num <= 0) {
    return false;
  }
  if (bond_num > kMaxBonds) {
    bond_num = kMaxBonds;
  }
  esp_bd_addr_t bond_list[kMaxBonds] = {};
  if (esp_bt_gap_get_bond_device_list(&bond_num, bond_list) != ESP_OK) {
    return false;
  }
  for (int i = 0; i < bond_num; ++i) {
    if (BdaEqual(bond_list[i], bda)) {
      return true;
    }
  }
  return false;
}

// ---- Pairing watch ----
// The controller raises HCI Connection Request when a peer taps this device.
// Bluedroid does not pass that event to the GAP callback, and it raises
// ESP_BT_GAP_PIN_REQ_EVT only after the peer's user has typed the code. So
// the VHCI receive callback is wrapped to see the raw events. Packets are
// forwarded unchanged.
enum class LinkEventType : uint8_t {
  kRequest,        // Connection Request, carries bda
  kConnected,      // Connection Complete with success, carries bda and handle
  kConnectFailed,  // Connection Complete with an error, carries bda
  kKeyRequest,     // Link Key Request, carries bda
  kEncrypted,      // Encryption Change, carries handle
  kDisconnected,   // Disconnection Complete, carries handle
  kRoleChanged,    // Role Change, carries bda, status and master
};

struct LinkEvent {
  LinkEventType type;
  esp_bd_addr_t bda;
  uint16_t handle;
  uint8_t status;
  bool master;
};

constexpr uint16_t kNoHandle = 0xFFFF;

QueueHandle_t link_event_queue = nullptr;
const esp_vhci_host_callback_t* host_vhci_cb = nullptr;

// Announces the code for unknown peers at once. A bonded peer first gets
// kBondedWaitTicks to authenticate with its stored link key. If it does not,
// it has deleted the pairing and its user is looking at a PIN dialog. That
// holds both for phones, which keep the link pending meanwhile, and for PCs,
// which bring the link up before they ask for the PIN.
void PairingWatchTask(void* /*arg*/) {
  LinkEvent event;
  bool waiting = false;
  esp_bd_addr_t waiting_bda = {};
  uint16_t waiting_handle = kNoHandle;
  TickType_t wait_start = 0;

  while (true) {
    TickType_t timeout = portMAX_DELAY;
    if (waiting) {
      const TickType_t elapsed = xTaskGetTickCount() - wait_start;
      timeout = elapsed < kBondedWaitTicks ? kBondedWaitTicks - elapsed : 0;
    }
    if (xQueueReceive(link_event_queue, &event, timeout) != pdTRUE) {
      if (waiting) {
        waiting = false;
        PreparePasskey("bonded peer deleted its pairing", true);
      }
      continue;
    }

    if (event.type == LinkEventType::kRequest) {
      char bda_str[18] = {0};
      BdaToStr(event.bda, bda_str, sizeof(bda_str));
      const bool bonded = IsBonded(event.bda);
      ESP_LOGI(kTag, "connection request from %s (%s)", bda_str,
               bonded ? "bonded" : "not bonded");
      if (bonded) {
        memcpy(waiting_bda, event.bda, sizeof(waiting_bda));
        waiting_handle = kNoHandle;
        wait_start = xTaskGetTickCount();
        waiting = true;
      } else {
        PreparePasskey("connection request", true);
      }
      continue;
    }

    if (event.type == LinkEventType::kRoleChanged) {
      LogRoleChange(event.bda, event.status, event.master);
      continue;
    }

    if (!waiting) {
      continue;
    }
    switch (event.type) {
      case LinkEventType::kConnected:
        if (BdaEqual(waiting_bda, event.bda)) {
          waiting_handle = event.handle;
          wait_start = xTaskGetTickCount();
        }
        break;
      case LinkEventType::kConnectFailed:
      case LinkEventType::kKeyRequest:
        if (BdaEqual(waiting_bda, event.bda)) {
          waiting = false;
        }
        break;
      case LinkEventType::kEncrypted:
      case LinkEventType::kDisconnected:
        if (waiting_handle != kNoHandle && waiting_handle == event.handle) {
          waiting = false;
        }
        break;
      default:
        break;
    }
  }
}

// HCI carries addresses least significant byte first.
void CopyHciBda(const uint8_t* hci_bda, esp_bd_addr_t out) {
  for (int i = 0; i < 6; ++i) {
    out[i] = hci_bda[5 - i];
  }
}

uint16_t ReadHciHandle(const uint8_t* data) {
  return static_cast<uint16_t>((data[0] | (data[1] << 8)) & 0x0FFF);
}

// Fills `event` from an H4 packet. Returns false for packets of no interest.
bool ParseLinkEvent(const uint8_t* data, uint16_t len, LinkEvent* event) {
  constexpr uint8_t kH4Event = 0x04;
  constexpr uint8_t kLinkTypeAcl = 0x01;
  // H4 event packet: 0x04, event code, parameter length, parameters.
  if (data == nullptr || len < 3 || data[0] != kH4Event) {
    return false;
  }
  const uint8_t* param = data + 3;
  const int param_len = len - 3;
  event->handle = kNoHandle;
  switch (data[1]) {
    case 0x03:  // Connection Complete: status, handle, bda, link type, ...
      if (param_len < 10 || param[9] != kLinkTypeAcl) {
        return false;
      }
      event->type = param[0] == 0 ? LinkEventType::kConnected
                                  : LinkEventType::kConnectFailed;
      event->handle = ReadHciHandle(param + 1);
      CopyHciBda(param + 3, event->bda);
      return true;
    case 0x04:  // Connection Request: bda, class of device, link type
      if (param_len < 10 || param[9] != kLinkTypeAcl) {
        return false;
      }
      event->type = LinkEventType::kRequest;
      CopyHciBda(param, event->bda);
      return true;
    case 0x05:  // Disconnection Complete: status, handle, reason
      if (param_len < 4 || param[0] != 0) {
        return false;
      }
      event->type = LinkEventType::kDisconnected;
      event->handle = ReadHciHandle(param + 1);
      return true;
    case 0x08:  // Encryption Change: status, handle, enabled
      if (param_len < 4 || param[0] != 0 || param[3] == 0) {
        return false;
      }
      event->type = LinkEventType::kEncrypted;
      event->handle = ReadHciHandle(param + 1);
      return true;
    case 0x12:  // Role Change: status, bda, new role (0 is master)
      if (param_len < 8) {
        return false;
      }
      event->type = LinkEventType::kRoleChanged;
      event->status = param[0];
      CopyHciBda(param + 1, event->bda);
      event->master = param[7] == 0;
      return true;
    case 0x17:  // Link Key Request: bda
      if (param_len < 6) {
        return false;
      }
      event->type = LinkEventType::kKeyRequest;
      CopyHciBda(param, event->bda);
      return true;
    default:
      return false;
  }
}

// Runs on the controller task: copy, queue without blocking, forward.
int WatchVhciRecv(uint8_t* data, uint16_t len) {
  LinkEvent event = {};
  if (ParseLinkEvent(data, len, &event)) {
    xQueueSend(link_event_queue, &event, 0);
  }
  return host_vhci_cb->notify_host_recv(data, len);
}

void WatchVhciSendAvailable() { host_vhci_cb->notify_host_send_available(); }

const esp_vhci_host_callback_t kWatchVhciCb = {
    .notify_host_send_available = WatchVhciSendAvailable,
    .notify_host_recv = WatchVhciRecv,
};

// Must run before Bluedroid registers its VHCI callback.
void StartPairingWatch() {
  if (link_event_queue != nullptr) {
    return;
  }
  QueueHandle_t queue = xQueueCreate(16, sizeof(LinkEvent));
  if (queue == nullptr) {
    ESP_LOGE(kTag, "pairing watch queue create failed");
    return;
  }
  link_event_queue = queue;
  if (xTaskCreate(PairingWatchTask, "pair_watch", 3072, nullptr, 5, nullptr) !=
      pdPASS) {
    ESP_LOGE(kTag, "pairing watch task create failed");
    link_event_queue = nullptr;
    vQueueDelete(queue);
  }
}

// Handles GAP discovery, pairing, and ACL connection events.
void GapCb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
  char bda_str[18] = {0};

  switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
      BdaToStr(param->disc_res.bda, bda_str, sizeof(bda_str));
      char name[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = {0};
      for (int i = 0; i < param->disc_res.num_prop; ++i) {
        if (param->disc_res.prop[i].type == ESP_BT_GAP_DEV_PROP_BDNAME &&
            param->disc_res.prop[i].val != nullptr) {
          size_t name_len = static_cast<size_t>(param->disc_res.prop[i].len);
          if (name_len > ESP_BT_GAP_MAX_BDNAME_LEN) {
            name_len = ESP_BT_GAP_MAX_BDNAME_LEN;
          }
          memcpy(name, param->disc_res.prop[i].val, name_len);
          name[name_len] = '\0';
          break;
        }
      }
      ESP_LOGI(kTag, "discovered %s name=%s", bda_str, name);
      break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
      discovering = (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED);
      ESP_LOGI(kTag, "discovery %s", discovering ? "started" : "stopped");
      break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
      if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
        ESP_LOGI(kTag, "pairing success: %s", param->auth_cmpl.device_name);
        ClearSessionPasskey();
      } else {
        ESP_LOGE(kTag, "pairing failed, status=%d", param->auth_cmpl.stat);
      }
      break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
      // Normally the code already exists from the connection request, so this
      // only reuses it. A new code here means the watch missed the request.
      ESP_LOGI(kTag, "PIN request arrived, min_16_digit=%d",
               param->pin_req.min_16_digit ? 1 : 0);
      const uint32_t passkey = PreparePasskey("PIN request", false);
      if (param->pin_req.min_16_digit) {
        ESP_LOGE(kTag, "peer requires a 16-digit PIN, reject");
        esp_bt_pin_code_t unused_pin = {};
        esp_bt_gap_pin_reply(param->pin_req.bda, false, 0, unused_pin);
        break;
      }
      esp_bt_pin_code_t pin_code = {};
      FillPinFromPasskey(passkey, pin_code);
      const esp_err_t reply_err =
          esp_bt_gap_pin_reply(param->pin_req.bda, true, 6, pin_code);
      if (reply_err != ESP_OK) {
        ESP_LOGE(kTag, "pairing code reply failed: %s",
                 esp_err_to_name(reply_err));
      }
      break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:
      // Do not auto-confirm. A confirm dialog is not a phone PIN entry box,
      // and accepting it would let pairing finish without the user typing.
      ESP_LOGI(kTag, "pairing confirm request, code %06" PRIu32,
               param->cfm_req.num_val);
      AudioPromptAnnouncePasskey(param->cfm_req.num_val);
      break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
      // If SSP ever raises a passkey notification, print and announce the
      // stack-generated code. The phone has to type it; this event has no
      // confirm reply.
      ESP_LOGI(kTag, "pairing code %06" PRIu32, param->key_notif.passkey);
      AudioPromptAnnouncePasskey(param->key_notif.passkey);
      break;
    case ESP_BT_GAP_KEY_REQ_EVT:
      ESP_LOGW(kTag, "SSP passkey requested by peer, reject");
      break;
    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
      BdaToStr(param->acl_conn_cmpl_stat.bda, bda_str, sizeof(bda_str));
      ESP_LOGI(kTag, "ACL connected %s status=0x%x", bda_str,
               param->acl_conn_cmpl_stat.stat);
      if (param->acl_conn_cmpl_stat.stat == ESP_BT_STATUS_SUCCESS) {
        AddAcl(param->acl_conn_cmpl_stat.bda);
        BtGapRefreshScanMode();
      }
      break;
    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
      BdaToStr(param->acl_disconn_cmpl_stat.bda, bda_str, sizeof(bda_str));
      ESP_LOGI(kTag, "ACL disconnected %s reason=0x%x", bda_str,
               param->acl_disconn_cmpl_stat.reason);
      if (RemoveAcl(param->acl_disconn_cmpl_stat.bda)) {
        AudioPromptPlayDisconnected();
      }
      BtGapRefreshScanMode();
      break;
    case ESP_BT_GAP_MODE_CHG_EVT:
      ESP_LOGI(kTag, "mode change: %d", param->mode_chg.mode);
      break;
    default:
      ESP_LOGI(kTag, "GAP event %d", event);
      break;
  }
}

}  // namespace

// Linked in place of esp_vhci_host_register_callback() by the --wrap option
// in main/CMakeLists.txt. Puts the watch between controller and Bluedroid.
extern "C" esp_err_t __real_esp_vhci_host_register_callback(
    const esp_vhci_host_callback_t* callback);
extern "C" esp_err_t __wrap_esp_vhci_host_register_callback(
    const esp_vhci_host_callback_t* callback) {
  if (callback == nullptr || link_event_queue == nullptr) {
    return __real_esp_vhci_host_register_callback(callback);
  }
  host_vhci_cb = callback;
  ESP_LOGI(kTag, "pairing watch active");
  return __real_esp_vhci_host_register_callback(&kWatchVhciCb);
}

// ---- Stay slave ----
// With a second link up, Bluedroid makes this device master, and it does not
// switch back when one peer leaves. The PC stream loses packets while this
// device is its master. The three functions below are linked in place of the
// Bluedroid ones by --wrap, so every incoming link stays slave. They run on
// the Bluedroid host task. Types match the Bluedroid prototypes: BD_ADDR is
// uint8_t[6], BOOLEAN is bool, tBTM_STATUS is uint8_t.
extern "C" void l2c_link_role_changed(uint8_t* bda, uint8_t new_role,
                                      uint8_t hci_status);

extern "C" bool __real_btsnd_hcic_accept_conn(uint8_t* bda, uint8_t role);
extern "C" bool __wrap_btsnd_hcic_accept_conn(uint8_t* bda, uint8_t role) {
  if (role != kRoleSlave) {
    // L2CAP has already stored the master role for this link, and accepting as
    // slave raises no Role Change event to correct it.
    l2c_link_role_changed(bda, kRoleSlave, 0);
    ESP_LOGI(kTag, "accept as slave instead of master");
  }
  return __real_btsnd_hcic_accept_conn(bda, kRoleSlave);
}

extern "C" uint8_t __real_BTM_SwitchRole(uint8_t* bda, uint8_t new_role,
                                         void (*callback)(void*));
extern "C" uint8_t __wrap_BTM_SwitchRole(uint8_t* bda, uint8_t new_role,
                                         void (*callback)(void*)) {
  if (new_role != kRoleMaster) {
    return __real_BTM_SwitchRole(bda, new_role, callback);
  }
  char bda_str[18] = {0};
  BdaToStr(bda, bda_str, sizeof(bda_str));
  ESP_LOGI(kTag, "skip switch to master with %s", bda_str);
  return kSwitchRefused;
}

// The original wants master once two audio links are open. If not, it marks
// the stream as waiting for a role switch, which would now never complete.
extern "C" bool __wrap_bta_av_link_role_ok(void* /*scb*/, uint8_t /*bits*/) {
  return true;
}

esp_err_t BtGapInit(void) {
  if (stack_ready) {
    return ESP_OK;
  }

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "NVS init failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGW(kTag, "BLE mem release: %s", esp_err_to_name(err));
  }

  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  err = esp_bt_controller_init(&bt_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "controller init failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "controller enable failed: %s", esp_err_to_name(err));
    return err;
  }

  // Keep SSP off. With SSP on, this phone is treated as DisplayYesNo and
  // pairing becomes Just Works. Bluedroid then auto-confirms inside
  // btc_dm_sp_cfm_req_evt() and never calls the GAP callback, so no passkey
  // is printed or announced and the phone does not ask the user to type one.
  // Legacy pairing raises ESP_BT_GAP_PIN_REQ_EVT and the phone must enter
  // the PIN. Secure Connections stay off because this ESP32 controller does
  // not support the SC host feature.
  esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
  bluedroid_cfg.ssp_en = false;
  bluedroid_cfg.sc_en = false;
  StartPairingWatch();
  err = esp_bluedroid_init_with_cfg(&bluedroid_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "bluedroid init failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_bluedroid_enable();
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "bluedroid enable failed: %s", esp_err_to_name(err));
    return err;
  }

  err = esp_bt_gap_register_callback(GapCb);
  if (err != ESP_OK) {
    return err;
  }

  err = esp_bt_gap_set_device_name(kBtGapDeviceName);
  if (err != ESP_OK) {
    return err;
  }

  // Variable PIN: the stack asks the application on ESP_BT_GAP_PIN_REQ_EVT.
  // The reply uses the code prepared at the connection request. IO capability
  // is left unchanged; SSP is off, so this pairing does not use the SSP
  // IO-capability path.
  esp_bt_pin_code_t unused_pin = {};
  err = esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_VARIABLE, 0, unused_pin);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "set variable PIN failed: %s", esp_err_to_name(err));
    return err;
  }
  ESP_LOGI(kTag, "legacy PIN pairing enabled, SSP disabled");

  // Stay hidden until AVRCP and A2DP are initialized.
  err = BtGapSetDiscoverable(false);
  if (err != ESP_OK) {
    return err;
  }

  stack_ready = true;
  char bda_str[18] = {0};
  BdaToStr(esp_bt_dev_get_address(), bda_str, sizeof(bda_str));
  ESP_LOGI(kTag, "Classic BT ready, name=%s addr=%s", kBtGapDeviceName,
           bda_str);
  return ESP_OK;
}

esp_err_t BtGapDeinit(void) {
  if (!stack_ready) {
    return ESP_OK;
  }

  BtGapStopDiscovery();
  BtGapSetDiscoverable(false);
  esp_bluedroid_disable();
  esp_bluedroid_deinit();
  ClearSessionPasskey();
  esp_bt_controller_disable();
  esp_bt_controller_deinit();
  stack_ready = false;
  ClearAcl();
  return ESP_OK;
}

esp_err_t BtGapSetHeadsetClass(void) {
  // Audio/Video major, Wearable Headset minor. HFP needs a headset minor
  // class with a microphone; A2DP alone registers Loudspeaker.
  esp_bt_cod_t cod = {};
  cod.major = ESP_BT_COD_MAJOR_DEV_AV;
  cod.minor = kMinorWearableHeadset;
  const esp_err_t err = esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_MAJOR_MINOR);
  if (err != ESP_OK) {
    ESP_LOGW(kTag, "set device class failed: %s", esp_err_to_name(err));
    return err;
  }
  ESP_LOGI(kTag, "device class major=0x%02x minor=0x%02x",
           static_cast<unsigned>(ESP_BT_COD_MAJOR_DEV_AV),
           static_cast<unsigned>(kMinorWearableHeadset));
  return ESP_OK;
}

esp_err_t BtGapSetDiscoverable(bool enable) {
  if (enable) {
    return esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE,
                                    ESP_BT_GENERAL_DISCOVERABLE);
  }
  // Stay connectable so a paired second device can still reconnect.
  return esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
}

esp_err_t BtGapStartDiscovery(uint8_t inquiry_len) {
  if (inquiry_len == 0) {
    inquiry_len = 8;
  } else if (inquiry_len > 0x30) {
    inquiry_len = 0x30;
  }
  return esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY,
                                    inquiry_len, 0);
}

esp_err_t BtGapStopDiscovery(void) { return esp_bt_gap_cancel_discovery(); }

bool BtGapIsStackReady(void) { return stack_ready; }

bool BtGapIsConnected(void) { return AclCount() > 0; }

int BtGapAclCount(void) { return AclCount(); }

void BtGapGetPeerBda(esp_bd_addr_t out_bda) {
  if (out_bda == nullptr) {
    return;
  }
  memset(out_bda, 0, sizeof(esp_bd_addr_t));
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (acl_used[i]) {
      memcpy(out_bda, acl_peers[i], sizeof(esp_bd_addr_t));
      return;
    }
  }
}

void BtGapAnnounceConnected(const uint8_t* bda) {
  for (int i = 0; i < kMaxAclLinks; ++i) {
    if (!acl_used[i] || !BdaEqual(acl_peers[i], bda)) {
      continue;
    }
    if (!acl_announced[i]) {
      acl_announced[i] = true;
      AudioPromptPlayConnected();
    }
    return;
  }
  ESP_LOGW(kTag, "connected prompt skipped, no ACL link for this peer");
}

void BtGapRefreshScanMode(void) {
  if (!stack_ready) {
    return;
  }
  // Hide from new inquiries once any peer is connected. A paired second
  // device can still connect because the radio stays connectable.
  BtGapSetDiscoverable(AclCount() == 0);
}

}  // namespace twin_a2dp_sink
