// Monitoring over Bluetooth LE (one link, Nordic UART layout).
//
// Off unless a 6-digit PIN has been set over USB: without one the radio is never
// started. Everything needs an encrypted link paired with that PIN, and
// only the commands in bleAllowed() are accepted.
//
// The CAN task only touches two stream buffers here and never waits. Nothing
// in this file may be called from the CAN task if it takes the NimBLE lock.
#pragma once
#include "freertos/stream_buffer.h"
#include "esp_bt.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

// Bench builds only: no pairing, and USB stays usable during a Bluetooth link.
#ifndef BLE_BENCH
#define BLE_BENCH 0
#endif

extern "C" bool bleInUse(void) { return true; }      // the Arduino core keeps the radio's memory
extern "C" void ble_store_config_init(void);

#define NUS(x) BLE_UUID128_INIT(0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,0x93,0xF3,0xA3,0xB5,x,0x00,0x40,0x6E)
static const ble_uuid128_t uSvc = NUS(1), uRx = NUS(2), uTx = NUS(3);
static const uint8_t  BLE_MAX_PIN_FAILS   = 5;       // then no new pairing until a restart
static const uint32_t BLE_PAIR_LIMIT_MS   = 60000;   // a link that hasn't paired by then is closed
static StreamBufferHandle_t bleIn, bleOut;
static bool              bleOn = false;              // the radio is running
static volatile uint16_t bleConn = BLE_HS_CONN_HANDLE_NONE;
static volatile bool     bleSub = false, bleAuth = false, bleLocked = false;
static volatile uint8_t  bleFails = 0;
static volatile uint32_t bleGen = 0;                 // counts connections
static volatile uint32_t bleConnMs = 0, bleDrops = 0;
static volatile int      bleAdvErr = 0, bleLastDisc = 0;
static uint32_t blePasskey = 0;
static bool     bleForget = false;                   // PIN changed: drop the pairings
static uint16_t bleTxHandle;
static uint8_t  bleAddrType;
static char     bleAdvName[30];
static void bleAdvertise();

static inline bool bleReady() { return bleConn != BLE_HS_CONN_HANDLE_NONE && bleSub && (bleAuth || BLE_BENCH); }

static bool bleAllowed(const char *cmd) {
  static const char *const OK[] = { "hello", "get", "ev", "stat", "ping", "sniff", "mon",
#if BLE_BENCH
    "probe",
#endif
  };
  for (auto o : OK) if (!strcmp(o, cmd)) return true;
  return false;
}

static int bleAccess(uint16_t conn, uint16_t, struct ble_gatt_access_ctxt *c, void *) {
  if (c->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;
  if (conn != bleConn || !(bleAuth || BLE_BENCH)) return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
  static uint8_t b[512];                             // host task only
  uint16_t n = 0;
  if (ble_hs_mbuf_to_flat(c->om, b, sizeof(b), &n)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
  if (xStreamBufferSpacesAvailable(bleIn) < n) bleDrops = bleDrops + 1;
  else xStreamBufferSend(bleIn, b, n, 0);
  if (loopTaskHandle) xTaskNotifyGive(loopTaskHandle);
  return 0;
}

static void bleSetAuth(uint16_t h) {
  struct ble_gap_conn_desc d;
  bleAuth = !ble_gap_conn_find(h, &d) && d.sec_state.encrypted && d.sec_state.authenticated;
}

static void blePairFailed() {
  if (bleFails < 255) bleFails = bleFails + 1;
  // With no way to show a PIN, pairing can't be PIN-verified, so it is worth
  // nothing here. Devices that are already paired keep working.
  if (bleFails >= BLE_MAX_PIN_FAILS) { bleLocked = true; ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO; }
}

static int bleGap(struct ble_gap_event *e, void *) {
  switch (e->type) {
    case BLE_GAP_EVENT_CONNECT:
      if (e->connect.status) { bleAdvertise(); break; }
      if (bleConn != BLE_HS_CONN_HANDLE_NONE) { ble_gap_terminate(e->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM); break; }
      bleAuth = false; bleSub = false; bleGen = bleGen + 1; bleConnMs = millis();
      bleConn = e->connect.conn_handle;
      { struct ble_gap_upd_params u = {}; u.itvl_min = 12; u.itvl_max = 24; u.supervision_timeout = 400;   // 15-30 ms
        ble_gap_update_params(bleConn, &u); }
      ble_gap_set_prefered_le_phy(bleConn, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
      break;
    case BLE_GAP_EVENT_DISCONNECT:
      if (e->disconnect.conn.conn_handle != bleConn) break;
      bleLastDisc = e->disconnect.reason;
      bleSub = false; bleAuth = false; bleConn = BLE_HS_CONN_HANDLE_NONE;
      bleAdvertise();
      break;
    case BLE_GAP_EVENT_SUBSCRIBE:
      if (e->subscribe.attr_handle == bleTxHandle && e->subscribe.conn_handle == bleConn) bleSub = e->subscribe.cur_notify;
      break;
    case BLE_GAP_EVENT_ENC_CHANGE:
      if (e->enc_change.conn_handle == bleConn) bleSetAuth(bleConn);
      if (bleAuth) bleFails = bleLocked ? bleFails : 0;
      else if (e->enc_change.status != 0) blePairFailed();
      break;
    case BLE_GAP_EVENT_PASSKEY_ACTION: {             // the PIN the person has to type on their computer
      if (e->passkey.params.action != BLE_SM_IOACT_DISP || bleLocked) break;   // no answer: pairing fails
      struct ble_sm_io io = {};
      io.action = BLE_SM_IOACT_DISP; io.passkey = blePasskey;
      ble_sm_inject_io(e->passkey.conn_handle, &io);
      break;
    }
    case BLE_GAP_EVENT_REPEAT_PAIRING: {             // the computer forgot us: let it pair again (the PIN is still needed)
      struct ble_gap_conn_desc d;
      if (ble_gap_conn_find(e->repeat_pairing.conn_handle, &d) || bleLocked) return BLE_GAP_REPEAT_PAIRING_IGNORE;
      ble_store_util_delete_peer(&d.peer_id_addr);
      return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    default: break;
  }
  return 0;
}

static void bleAdvertise() {
  struct ble_gap_ext_adv_params p = {};
  p.connectable = 1; p.scannable = 1; p.legacy_pdu = 1; p.own_addr_type = bleAddrType;
  p.primary_phy = p.secondary_phy = BLE_HCI_LE_PHY_1M; p.tx_power = 127;
  p.itvl_min = 160; p.itvl_max = 240; p.sid = 0;     // 100-150 ms
  ble_gap_ext_adv_stop(0);
  int rc = ble_gap_ext_adv_configure(0, &p, nullptr, bleGap, nullptr);
  struct ble_hs_adv_fields f = {}, r = {};
  f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  f.uuids128 = &uSvc; f.num_uuids128 = 1; f.uuids128_is_complete = 1;
  r.name = (uint8_t *)bleAdvName; r.name_len = strlen(bleAdvName); r.name_is_complete = 1;
  struct os_mbuf *m;
  if (!rc) { m = os_msys_get_pkthdr(64, 0); rc = m ? ble_hs_adv_set_fields_mbuf(&f, m) : BLE_HS_ENOMEM; if (!rc) rc = ble_gap_ext_adv_set_data(0, m); }
  if (!rc) { m = os_msys_get_pkthdr(64, 0); rc = m ? ble_hs_adv_set_fields_mbuf(&r, m) : BLE_HS_ENOMEM; if (!rc) rc = ble_gap_ext_adv_rsp_set_data(0, m); }
  if (!rc) rc = ble_gap_ext_adv_start(0, 0, 0);
  bleAdvErr = rc;                                    // bleService() tries again
}

static void bleSync() {
  if (bleForget) { ble_store_clear(); bleForget = false; }
  ble_hs_util_ensure_addr(0); ble_hs_id_infer_auto(0, &bleAddrType);
  bleAdvertise();
}
static void bleHost(void *) { nimble_port_run(); vTaskDelete(nullptr); }

static void bleTx(void *) {
  static uint8_t b[500];
  for (;;) {
    size_t n = xStreamBufferReceive(bleOut, b, sizeof(b), portMAX_DELAY), at = 0;
    uint32_t tries = 0;
    while (at < n && bleReady()) {
      uint16_t mtu = ble_att_mtu(bleConn);
      if (mtu < 23) break;
      size_t k = n - at; if (k > (size_t)mtu - 3) k = mtu - 3;
      struct os_mbuf *m = ble_hs_mbuf_from_flat(b + at, k);
      int rc = m ? ble_gatts_notify_custom(bleConn, bleTxHandle, m) : BLE_HS_ENOMEM;   // consumes m
      if (rc == 0) { at += k; tries = 0; } else { if (++tries > 1000) break; vTaskDelay(3); }
    }
  }
}

// Arduino's loop task. Keeps the board reachable whatever happened.
static void bleService() {
  if (!bleOn) return;
  static uint32_t last = 0;
  if (millis() - last < 1000) return;
  last = millis();
  const uint16_t c = bleConn;
  if (c != BLE_HS_CONN_HANDLE_NONE) {
    if (!bleAuth && !BLE_BENCH && millis() - bleConnMs > BLE_PAIR_LIMIT_MS) ble_gap_terminate(c, BLE_ERR_REM_USER_CONN_TERM);
  } else if (ble_hs_synced() && (bleAdvErr || !ble_gap_ext_adv_active(0))) bleAdvertise();
}

static bool bleBegin(uint32_t pin, bool forget, const char *name, const char *mac) {
  bleIn = xStreamBufferCreate(2048, 1); bleOut = xStreamBufferCreate(4096, 1);
  if (!bleIn || !bleOut) return false;
  snprintf(bleAdvName, sizeof(bleAdvName), "%s %s", name[0] ? name : "CAN Isolator", mac + 8);
  bleForget = forget;
  if (nimble_port_init() != ESP_OK) return false;
  ble_hs_cfg.sync_cb = bleSync;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;   // full: the oldest pairing makes room
  ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;    // "the PIN is shown on the board"
  ble_hs_cfg.sm_bonding = 1; ble_hs_cfg.sm_mitm = 1; ble_hs_cfg.sm_sc = 1; ble_hs_cfg.sm_sc_only = 1;
  ble_hs_cfg.sm_our_key_dist = ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  blePasskey = pin;
  ble_att_set_preferred_mtu(512);
  ble_svc_gap_init(); ble_svc_gatt_init();
  static struct ble_gatt_chr_def chr[3]; static struct ble_gatt_svc_def svc[2];
  chr[0].uuid = &uRx.u; chr[0].access_cb = bleAccess;
  chr[0].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP;
  chr[1].uuid = &uTx.u; chr[1].access_cb = bleAccess; chr[1].val_handle = &bleTxHandle;
  chr[1].flags = BLE_GATT_CHR_F_NOTIFY;
#if !BLE_BENCH
  chr[0].flags |= BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN;
  chr[1].flags |= BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN;
#endif
  svc[0].type = BLE_GATT_SVC_TYPE_PRIMARY; svc[0].uuid = &uSvc.u; svc[0].characteristics = chr;
  if (ble_gatts_count_cfg(svc) || ble_gatts_add_svcs(svc)) return false;
  ble_svc_gap_device_name_set(bleAdvName);
  ble_store_config_init();
  if (xTaskCreate(bleTx, "bletx", 4096, nullptr, 2, nullptr) != pdPASS) return false;
  if (xTaskCreate(bleHost, "blehost", 4096, nullptr, 3, nullptr) != pdPASS) return false;
  bleOn = true;
  return true;
}
