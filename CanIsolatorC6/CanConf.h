// ---------------------------------------------------------------------------
// Configuration over CAN (AstoCAN protocol, version 1)
// ---------------------------------------------------------------------------
// The AstoCAN Config app (github.com/analoghan/AstoCAN-Config, docs/PROTOCOL.md)
// finds the board on the chassis side (Bus B) and sends it the same command
// lines as USB. All frames are 29-bit:
//   bits 28..16 prefix (default 0x1FFA), 15..12 function, 11..0 node address
//   function 0 discover (app -> all), 1 here I am (board -> app),
//            2 request (app -> board), 3 response (board -> app)
// Requests and responses are ISO-TP (ISO 15765-2) messages; the first byte is
// the service: 'C' command line -> 'R' + its output, 'I' -> 'I' + info JSON,
// 'E' + text: refused. These frames are never routed, cached or monitored.
// Monitoring over CAN (2.14.0): the tool's live views poll 'stat', 'mon' and
// 'sniff' through 'C' like over USB; each reply goes out at the app's gap
// (1 ms: about 7 KB/s; the frame monitor keeps up with about 100 frames a second).
//
// Wake-up: the chassis-side hardware filter can only pass 11-bit frames (its
// 11-bit layout rejects every 29-bit frame), so it always passes one 11-bit
// ID, default 0x7FE. The app sends D1 01 57 41 4B 45 00 00 ("WAKE") there
// first; the filter then stays open until CC_SESSION_MS after the app's last
// frame. A 0x7FE frame with any other data is routed like any other frame.
// 'U' firmware update (binary, below) -> 'U' + JSON.
// Runs in the CAN task (canLoopOnce), like the USB and Bluetooth commands.
// Included from CanIsolatorC6.ino after the command handler.

static const uint8_t  CC_PROTO      = 1;
static const uint8_t  CC_TYPE       = 1;          // 1 CANisolator, 2 Aston CAN BCM, 3 dash
static const uint16_t CC_DEF_PREFIX = 0x1FFA;
static const uint32_t CC_TIMEOUT_MS = 1000;       // ISO-TP N_Bs / N_Cr
static const uint8_t  CC_STMIN      = 1;          // gap we ask the app for between its frames, ms
static const uint8_t  CC_PAD        = 0xCC;       // ISO-TP padding byte
static const uint16_t CC_DEF_WAKE   = 0x7FE;
static const uint32_t CC_SESSION_MS = 60000;      // filter open this long after the app's last frame
static const uint8_t  CC_WAKE_DATA[8] = { 0xD1, CC_PROTO, 'W', 'A', 'K', 'E', 0, 0 };

static bool     ccOn = true;                      // board settings (key "ccon", "ccpfx", "ccnode")
// ccPrefix (13 bits, default CC_DEF_PREFIX) is declared with the frame monitor in CanIsolatorC6.ino.
static uint16_t ccNode = 0, ccNodeAuto = 0;       // 12 bits
static uint16_t ccWake = CC_DEF_WAKE;             // 11-bit wake-up ID (key "ccwake")
static uint32_t ccSessionMs = 0;                  // last frame from the app (0 = no session yet)
static uint32_t ccWakes = 0;
static const uint32_t CC_PROBATION_MS = 120000;   // after an update over CAN: no confirm by then = restart = rollback
static uint32_t ccRestartAt = 0;                  // 'U a': restart once the reply is out
static uint8_t  ccMac[6];
static uint32_t ccReq = 0, ccResp = 0, ccErr = 0; // messages in, responses out, problems
static uint32_t lastCanMs = 0;                    // last request from the app

static inline uint32_t ccId(uint8_t fn) { return ((uint32_t)ccPrefix << 16) | ((uint32_t)fn << 12) | ccNode; }

// The other app slot's firmware version (below, with the update steps)
static char ccOtherVer[16] = "";
static volatile bool ccOtherKnown = false;        // the boot scan has finished (or an update step set it)
static void ccOtherStart();

static void ccLoad() {
  esp_efuse_mac_get_default(ccMac);
  ccNodeAuto = esp_rom_crc32_le(0, ccMac, 6) & 0xFFF;
  ccNode = ccNodeAuto;
  Preferences p;
  if (!(cfgPartOk ? p.begin(NAME_NS, true, CFG_PART) : p.begin(NAME_NS, true))) return;
  ccOn = p.getULong("ccon", 1) != 0;
  const uint32_t pf = p.getULong("ccpfx", CC_DEF_PREFIX);
  if (pf <= 0x1FFF) ccPrefix = pf;
  const uint32_t nd = p.getULong("ccnode", 0xFFFFFFFF);   // missing = automatic
  if (nd <= 0xFFF) ccNode = nd;
  const uint32_t wk = p.getULong("ccwake", CC_DEF_WAKE);
  if (wk <= 0x7FF) ccWake = wk;
  const bool prob = p.getULong("ccprob", 0) != 0;
  p.end();
  // Started by 'U a': the new firmware runs on trial until the app confirms it.
  if (prob && fwPendingVerify) ccProbation = true;
  else if (prob) putBoardULong("ccprob", 0);
  ccOtherStart();                                 // the other slot's version, in the background
}

// The chassis-side hardware filter passes the wake-up ID while this is on.
static bool     ccFilterKeyWanted() { return ccOn; }
static uint16_t ccWakeId()          { return ccWake; }
static bool     ccSessionOpen(uint32_t now) { return ccOn && ccSessionMs && now - ccSessionMs < CC_SESSION_MS; }

// handleFrame: is this Bus A frame one of ours?
static bool ccMatch(const CAN_message_t &m, uint32_t now) {
  if (!ccOn) return false;
  if (!m.flags.extended) {
    if (m.id != ccWake || m.len != 8 || m.flags.remote || memcmp(m.buf, CC_WAKE_DATA, 6)) return false;
    ccSessionMs = now ? now : 1; ccWakes++;      // opens the filter (updateHwFilter)
    return true;                                  // ccOnFrame ignores it
  }
  if ((m.id >> 16) != ccPrefix) return false;
  ccSessionMs = now ? now : 1;
  return true;
}

// ---- sending --------------------------------------------------------------
// Output of a command run from CAN is collected in ccCap (lbSend), then sent
// as one ISO-TP message; ccTx* track a message being sent.
static const char *ccTxBuf = nullptr;
static uint32_t ccTxLen = 0, ccTxPos = 0;
static uint8_t  ccTxSeq = 0, ccTxBs = 0, ccTxBsLeft = 0;
static uint32_t ccTxGapUs = 1000, ccTxNextUs = 0, ccTxWaitSince = 0;
static bool     ccTxBusy = false, ccTxWaitFc = false;
static char     ccSmall[320];                    // short responses (info, errors)

static bool ccFrame(uint32_t id, const uint8_t *d, uint8_t n) {
  CAN_message_t m;
  m.id = id; m.flags.extended = 1; m.flags.remote = 0; m.len = 8;
  memcpy(m.buf, d, n);
  for (uint8_t i = n; i < 8; i++) m.buf[i] = CC_PAD;
  return queueTx(BUS_CHASSIS, m);
}

static void ccSend(const char *buf, uint32_t len) {
  ccResp++;
  ccTxBusy = false;
  if (len <= 7) {                                 // single frame
    uint8_t d[8] = { (uint8_t)len };
    memcpy(d + 1, buf, len);
    ccFrame(ccId(3), d, 1 + len);
    return;
  }
  uint8_t d[8];
  uint8_t k;
  if (len <= 4095) { d[0] = 0x10 | (len >> 8); d[1] = len & 0xFF; k = 2; }
  else { d[0] = 0x10; d[1] = 0; d[2] = len >> 24; d[3] = len >> 16; d[4] = len >> 8; d[5] = len; k = 6; }   // 32-bit length
  const uint8_t first = 8 - k;
  memcpy(d + k, buf, first);
  if (!ccFrame(ccId(3), d, 8)) { ccErr++; return; }
  ccTxBuf = buf; ccTxLen = len; ccTxPos = first; ccTxSeq = 1;
  ccTxBusy = true; ccTxWaitFc = true; ccTxWaitSince = millis();
}

static void ccSendText(char svc, const char *text) {
  int n = snprintf(ccSmall, sizeof(ccSmall), "%c%s", svc, text);
  if (n < 0) return;
  ccSend(ccSmall, (uint32_t)n < sizeof(ccSmall) ? (uint32_t)n : sizeof(ccSmall) - 1);
}

// Flow control from the app for the message we are sending.
static void ccOnFlowControl(const uint8_t *d) {
  if (!ccTxBusy || !ccTxWaitFc) return;
  const uint8_t fs = d[0] & 0x0F;
  if (fs == 1) { ccTxWaitSince = millis(); return; }     // wait
  if (fs != 0) { ccTxBusy = false; ccErr++; return; }    // overflow / invalid
  ccTxBs = d[1]; ccTxBsLeft = d[1];
  const uint8_t st = d[2];
  ccTxGapUs = st <= 0x7F ? st * 1000u : (st >= 0xF1 && st <= 0xF9) ? (st - 0xF0) * 100u : 127000u;
  ccTxWaitFc = false;
  ccTxNextUs = micros();
}

// Called every loop pass: next consecutive frame, when the gap allows and
// nothing else waits to go out on Bus A (our frames lose arbitration to the
// car's anyway; this keeps them from piling up in the TX ring and going stale).
static void ccTxService() {
  if (!ccTxBusy) return;
  if (ccTxWaitFc) {
    if (millis() - ccTxWaitSince > CC_TIMEOUT_MS) { ccTxBusy = false; ccErr++; }
    return;
  }
  if ((int32_t)(micros() - ccTxNextUs) < 0 || !txRing[BUS_CHASSIS].empty()) return;
  uint8_t d[8] = { (uint8_t)(0x20 | (ccTxSeq & 0x0F)) };
  uint32_t n = ccTxLen - ccTxPos;
  if (n > 7) n = 7;
  memcpy(d + 1, ccTxBuf + ccTxPos, n);
  if (!ccFrame(ccId(3), d, 1 + n)) return;        // ring full: next pass
  ccTxPos += n; ccTxSeq++;
  ccTxNextUs = micros() + ccTxGapUs;
  if (ccTxPos >= ccTxLen) { ccTxBusy = false; return; }
  if (ccTxBs && --ccTxBsLeft == 0) { ccTxWaitFc = true; ccTxWaitSince = millis(); }
}

// ---- requests -------------------------------------------------------------
static char     ccRx[4200];                       // one request (a command line; firmware blocks later)
static uint32_t ccRxLen = 0, ccRxPos = 0, ccRxMs = 0;
static uint8_t  ccRxSeq = 0;
static bool     ccRxBusy = false;

static const uint8_t CC_STMIN_UPDATE = 0xF5;      // 0.5 ms between frames for firmware blocks
static void ccFlowControl(uint8_t st = CC_STMIN) {
  const uint8_t d[3] = { 0x30, 0, st };           // continue, no block limit, gap
  ccFrame(ccId(3), d, 3);
}

static bool ccAllowed(const char *cmd) {
  static const char *const NO[] = { "rp", "rpa", "ota", "blepair" };
  for (const char *n : NO) if (!strcmp(cmd, n)) return false;
  return true;
}

static void ccInfo() {
  static const esp_partition_t *nxt = esp_ota_get_next_update_partition(nullptr);
  static const esp_partition_t *last = esp_ota_get_last_invalid_partition();
  int n = snprintf(ccSmall, sizeof(ccSmall),
      "I{\"type\":\"CANisolator\",\"hw\":\"%s\",\"name\":\"%s\",\"fw\":\"%s\",\"proto\":%u,\"node\":%u,"
      "\"slot\":\"%s\",\"slotMax\":%lu,\"pendingConfirm\":%u,\"probation\":%lu,\"rolledBack\":%u,\"other\":\"%s\",\"otherFw\":\"%s\",\"otherKnown\":%u}",
      boardMac, boardName, FW_VERSION, CC_PROTO, ccNode, esp_ota_get_running_partition()->label,
      nxt ? (unsigned long)nxt->size : 0UL, fwPendingVerify,
      ccProbation && millis() < CC_PROBATION_MS ? (unsigned long)((CC_PROBATION_MS - millis()) / 1000) : 0UL, last != nullptr, nxt ? nxt->label : "", ccOtherVer, (unsigned)ccOtherKnown);
  if (n > 0) ccSend(ccSmall, (uint32_t)n < sizeof(ccSmall) ? (uint32_t)n : sizeof(ccSmall) - 1);
}

// ---- firmware update ('U') --------------------------------------------------
// Requests (binary, big-endian):
//   U b <size:4> <sha256:32>          begin: writes the other app slot
//   U d <offset:4> <crc32:4> <data>   one block (up to 4096 bytes), in order
//   U e                               end: size, SHA-256, firmware tag, image check; becomes the boot slot
//   U a                               activate: restart into it, on trial (ccProbation)
//   U c                               confirm: the new firmware stays
//   U x                               abort
//   U r                               start the firmware in the other slot, on trial (as after U a)
// Responses: 'U' + JSON, or 'E' + text. Routing continues throughout (flash
// writes pause it briefly). After 'U a' the new firmware must be confirmed
// over CAN within CC_PROBATION_MS (and both CAN controllers must be up), or
// it restarts and the bootloader goes back to the previous firmware.
static psa_hash_operation_t ccSha = PSA_HASH_OPERATION_INIT;
static uint8_t  ccShaWant[32];
static uint8_t  ccTagPos = 0, ccVerLen = 0;      // firmware tag search (streamed)
static bool     ccTagFound = false;
static char     ccVer[16];
static const char CC_TAG_PREFIX[] = "CANISO-FW:CanIsolatorC6:";

static inline uint32_t ccBe32(const char *p) {
  const uint8_t *u = (const uint8_t *)p;
  return ((uint32_t)u[0] << 24) | ((uint32_t)u[1] << 16) | ((uint32_t)u[2] << 8) | u[3];
}

static void ccTagScan(const uint8_t *d, size_t n) {
  const uint8_t L = sizeof(CC_TAG_PREFIX) - 1;
  for (size_t i = 0; i < n && !ccTagFound; i++) {
    const char ch = (char)d[i];
    if (ccTagPos < L) {
      if (ch == CC_TAG_PREFIX[ccTagPos]) ccTagPos++;
      else ccTagPos = (ch == CC_TAG_PREFIX[0]) ? 1 : 0;
    } else if (ch == ':' && ccVerLen) { ccVer[ccVerLen] = 0; ccTagFound = true; }
    else if (ccVerLen < sizeof(ccVer) - 1 && ((ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || (ch >= 'a' && ch <= 'z'))) ccVer[ccVerLen++] = ch;
    else { ccTagPos = (ch == CC_TAG_PREFIX[0]) ? 1 : 0; ccVerLen = 0; }
  }
}

// ---- the firmware in the other app slot ('U r') --------------------------------------------------------------------
// After an update the other slot holds the previous firmware. 'U r' starts it, on the same trial as a new one (the app
// confirms it), so the app can go back (or forward again) without a file. Its version comes from its firmware tag,
// found by a low-priority task at boot (reading through the flash cache: it never holds up CAN), and kept up to date
// by the update steps. 'I' reports it as "otherFw" ("" when the slot holds nothing this device can start).
struct CcTag { uint8_t pos, len; bool found; char ver[16]; };
static void ccTagFeed(CcTag &t, const uint8_t *d, size_t n) {
  const uint8_t L = sizeof(CC_TAG_PREFIX) - 1;
  for (size_t i = 0; i < n && !t.found; i++) {
    const char ch = (char)d[i];
    if (t.pos < L) {
      if (ch == CC_TAG_PREFIX[t.pos]) t.pos++;
      else t.pos = (ch == CC_TAG_PREFIX[0]) ? 1 : 0;
    } else if (ch == ':' && t.len) { t.ver[t.len] = 0; t.found = true; }
    else if (t.len < sizeof(t.ver) - 1 && ((ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || (ch >= 'a' && ch <= 'z'))) t.ver[t.len++] = ch;
    else { t.pos = (ch == CC_TAG_PREFIX[0]) ? 1 : 0; t.len = 0; }
  }
}


// The other slot holds an image the bootloader would start (not marked invalid or aborted).
static bool ccOtherBootable(const esp_partition_t *p) {
  esp_app_desc_t desc;
  if (!p || esp_ota_get_partition_description(p, &desc) != ESP_OK) return false;
  esp_ota_img_states_t st;
  return !(esp_ota_get_state_partition(p, &st) == ESP_OK && (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED));
}

// The version in the other slot's firmware tag, or "" (not this device's firmware, or nothing there).
static void ccOtherFind(char *out, size_t n) {
  out[0] = 0;
  const esp_partition_t *p = esp_ota_get_next_update_partition(nullptr);
  if (!ccOtherBootable(p)) return;
  CcTag t = {};
  const void *map = nullptr;
  esp_partition_mmap_handle_t h;
  if (esp_partition_mmap(p, 0, p->size, ESP_PARTITION_MMAP_DATA, &map, &h) == ESP_OK) {
    const uint8_t *m = (const uint8_t *)map;
    for (uint32_t off = 0; off < p->size && !t.found; off += 4096) {
      ccTagFeed(t, m + off, p->size - off < 4096 ? p->size - off : 4096);
      if ((off & 0xFFFF) == 0) vTaskDelay(1);     // let everything else run
    }
    esp_partition_munmap(h);
  } else {
    static uint8_t buf[512];
    for (uint32_t off = 0; off < p->size && !t.found; off += sizeof(buf)) {
      if (esp_partition_read(p, off, buf, sizeof(buf)) != ESP_OK) break;
      ccTagFeed(t, buf, sizeof(buf));
      if ((off & 0x3FFF) == 0) vTaskDelay(1);
    }
  }
  if (t.found) strlcpy(out, t.ver, n);
}

static void ccOtherTask(void *) {
  char v[16];
  ccOtherFind(v, sizeof(v));
  if (!ccOtherKnown) { strlcpy(ccOtherVer, v, sizeof(ccOtherVer)); ccOtherKnown = true; }
  vTaskDelete(nullptr);
}

static void ccOtherStart() { xTaskCreate(ccOtherTask, "ccOther", 4096, nullptr, 1, nullptr); }

// An update step changed the other slot: v is what it holds now ("" = nothing to start).
static void ccOtherSet(const char *v) { strlcpy(ccOtherVer, v, sizeof(ccOtherVer)); ccOtherKnown = true; }
// USB "ota end": the other slot changed; find its version again.
static void ccOtherRescan() { ccOtherKnown = false; ccOtherStart(); }

static void ccUpdateAbort() {
  if (otaActive && otaByCan) { otaAbort(); psa_hash_abort(&ccSha); }
  otaByCan = false;
}

static void ccUpdate() {
  if (ccRxLen < 2) { ccSendText('E', "bad update request"); return; }
  const char op = ccRx[1];
  char *r = ccSmall;
  const size_t rn = sizeof(ccSmall);
  if (op == 'b') {
    if (ccRxLen != 2 + 4 + 32) { ccSendText('E', "bad begin"); return; }
    if (otaActive && !otaByCan) { ccSendText('E', "an update over USB is in progress"); return; }
    if (ccProbation) { ccSendText('E', "the new firmware is waiting for its confirm"); return; }
    const uint32_t size = ccBe32(ccRx + 2);
    ccUpdateAbort();
    otaReady = false;
    otaPart = esp_ota_get_next_update_partition(nullptr);
    if (!otaPart) { ccSendText('E', "no update slot"); return; }
    if (size < 1024 || size > otaPart->size) { ccSendText('E', "image size doesn't fit the update slot"); return; }
    psa_crypto_init();
    ccSha = psa_hash_operation_init();
    if (psa_hash_setup(&ccSha, PSA_ALG_SHA_256) != PSA_SUCCESS) { ccSendText('E', "SHA-256 unavailable"); return; }
    if (esp_ota_begin(otaPart, OTA_WITH_SEQUENTIAL_WRITES, &otaHandle) != ESP_OK) { psa_hash_abort(&ccSha); ccSendText('E', "could not start the update"); return; }
    memcpy(ccShaWant, ccRx + 6, 32);
    otaActive = true; otaByCan = true; otaSize = size; otaWritten = 0; otaCrc = 0; otaLastMs = millis();
    ccTagPos = 0; ccVerLen = 0; ccTagFound = false;
    ccOtherSet("");                                // being overwritten
    snprintf(r, rn, "U{\"ok\":1,\"slot\":\"%s\",\"max\":%lu,\"block\":4096}", otaPart->label, (unsigned long)otaPart->size);
    ccSend(r, strlen(r));
  } else if (op == 'd') {
    if (!otaActive || !otaByCan) { ccSendText('E', "no update in progress"); return; }
    if (ccRxLen < 2 + 8 + 1) { ccSendText('E', "bad block"); return; }
    const uint32_t off = ccBe32(ccRx + 2), crc = ccBe32(ccRx + 6);
    const uint8_t *d = (const uint8_t *)ccRx + 10;
    const uint32_t n = ccRxLen - 10;
    if (off != otaWritten) { snprintf(r, rn, "U{\"ok\":0,\"at\":%lu,\"msg\":\"wrong offset\"}", (unsigned long)otaWritten); ccSend(r, strlen(r)); return; }
    if (esp_rom_crc32_le(0, d, n) != crc) { snprintf(r, rn, "U{\"ok\":0,\"at\":%lu,\"msg\":\"block checksum mismatch\"}", (unsigned long)otaWritten); ccSend(r, strlen(r)); return; }
    if (otaWritten + n > otaSize) { ccUpdateAbort(); ccSendText('E', "more data than announced"); return; }
    const esp_err_t we = esp_ota_write(otaHandle, d, n);
    if (we != ESP_OK) { ccUpdateAbort(); ccSendText('E', we == ESP_ERR_OTA_VALIDATE_FAILED ? "not a valid ESP32-C6 firmware image" : "flash write failed"); return; }
    psa_hash_update(&ccSha, d, n);
    ccTagScan(d, n);
    otaWritten += n; otaLastMs = millis();
    snprintf(r, rn, "U{\"ok\":1,\"at\":%lu}", (unsigned long)otaWritten);
    ccSend(r, strlen(r));
  } else if (op == 'e') {
    if (!otaActive || !otaByCan) { ccSendText('E', "no update in progress"); return; }
    if (otaWritten != otaSize) { ccUpdateAbort(); ccSendText('E', "image incomplete"); return; }
    uint8_t got[32]; size_t gl = 0;
    const bool shaOk = psa_hash_finish(&ccSha, got, sizeof(got), &gl) == PSA_SUCCESS && gl == 32 && !memcmp(got, ccShaWant, 32);
    if (!shaOk) { ccUpdateAbort(); ccSendText('E', "SHA-256 mismatch: the image arrived damaged"); return; }
    if (!ccTagFound) { ccUpdateAbort(); ccSendText('E', "not CANisolator firmware (no CANISO-FW:CanIsolatorC6 tag)"); return; }
    otaActive = false;
    const esp_err_t e = esp_ota_end(otaHandle);   // image format, chip, its own checksum
    if (e != ESP_OK) { otaByCan = false; ccSendText('E', e == ESP_ERR_OTA_VALIDATE_FAILED ? "not a valid ESP32-C6 firmware image" : "could not finish the update"); return; }
    if (esp_ota_set_boot_partition(otaPart) != ESP_OK) { otaByCan = false; ccSendText('E', "could not select the new firmware"); return; }
    otaReady = true;
    ccOtherSet(ccVer);
    snprintf(r, rn, "U{\"ok\":1,\"ready\":1,\"version\":\"%s\"}", ccVer);
    ccSend(r, strlen(r));
  } else if (op == 'a') {
    if (!otaReady || !otaByCan) { ccSendText('E', "no verified update to start"); return; }
    if (!putBoardULong("ccprob", 1)) { ccSendText('E', "flash write failed"); return; }
    ccRestartAt = millis() + 300;
    snprintf(r, rn, "U{\"ok\":1,\"restarting\":1,\"trialSeconds\":%lu}", (unsigned long)(CC_PROBATION_MS / 1000));
    ccSend(r, strlen(r));
  } else if (op == 'c') {
    const bool was = ccProbation || fwPendingVerify;
    if (fwPendingVerify) esp_ota_mark_app_valid_cancel_rollback();
    fwPendingVerify = false;
    if (ccProbation) { ccProbation = false; putBoardULong("ccprob", 0); }
    snprintf(r, rn, "U{\"ok\":1,\"confirmed\":%u,\"fw\":\"%s\"}", was, FW_VERSION);
    ccSend(r, strlen(r));
  } else if (op == 'r') {                        // start the firmware in the other slot, on trial
    if (otaActive) { ccSendText('E', "an update is in progress"); return; }
    if (ccProbation) { ccSendText('E', "the new firmware is waiting for its confirm"); return; }
    const esp_partition_t *p = esp_ota_get_next_update_partition(nullptr);
    char v[16];
    ccOtherFind(v, sizeof(v));                      // again, now: the slot must hold this device's firmware
    ccOtherSet(v);
    if (!v[0]) { ccSendText('E', "the other slot has no firmware for this device"); return; }
    if (esp_ota_set_boot_partition(p) != ESP_OK) { ccSendText('E', "the firmware in the other slot failed its check"); return; }
    if (!putBoardULong("ccprob", 1)) { ccSendText('E', "flash write failed"); return; }
    ccRestartAt = millis() + 300;
    snprintf(r, rn, "U{\"ok\":1,\"restarting\":1,\"trialSeconds\":%lu,\"version\":\"%s\"}", (unsigned long)(CC_PROBATION_MS / 1000), v);
    ccSend(r, strlen(r));
  } else if (op == 'x') {
    ccUpdateAbort();
    ccSendText('U', "{\"ok\":1}");
  } else ccSendText('E', "unknown update step");
}

static void ccDispatch() {
  ccReq++;
  lastCanMs = millis();
  if (ccRxLen == 0) return;
  const char svc = ccRx[0];
  if (svc == 'I') { ccInfo(); return; }
  if (svc != 'C' && svc != 'U') { ccErr++; ccSendText('E', "unknown service"); return; }
  if (ccTxBusy) { ccErr++; ccSendText('E', "busy: previous response still being sent"); return; }
  if (lastUsbMs && millis() - lastUsbMs < 3000) { ccSendText('E', "the board is in use over USB"); return; }
  if (svc == 'U') { if (rpOn) ccSendText('E', "the board is busy with USB"); else ccUpdate(); return; }
  if (otaActive) { ccSendText('E', otaByCan ? "a firmware update is in progress" : "the board is busy with USB"); return; }
  if (rpOn) { ccSendText('E', "the board is busy with USB"); return; }
  // The command line: no line breaks, at most what USB accepts.
  uint32_t n = ccRxLen - 1;
  if (n >= sizeof(inLine)) { ccSendText('E', "line too long"); return; }
  char line[sizeof(inLine)];
  memcpy(line, ccRx + 1, n);
  line[n] = 0;
  for (uint32_t i = 0; i < n; i++) if (line[i] == '\r' || line[i] == '\n') line[i] = ' ';
  char cmd[12]; uint8_t k = 0;
  const char *p = line; while (*p == ' ') p++;
  while (k < sizeof(cmd) - 1 && p[k] && p[k] != ' ') { cmd[k] = p[k]; k++; }
  cmd[k] = 0;
  if (!ccAllowed(cmd)) { ccSendText('E', "not available over CAN: use USB"); return; }
  lastHostMs = millis();                          // keeps test frames alive, like USB
  ccCapLen = 1; ccCap[0] = 'R'; ccCapOver = false; ccCapturing = true;
  handleCommand(line);
  ccCapturing = false;
  if (ccCapOver) { ccSendText('E', "response too long"); return; }
  ccSend(ccCap, ccCapLen);
}

static uint32_t ccHereDueMs = 0;
static bool     ccHereDue = false;

// A chassis-side frame with our prefix (handleFrame, only while ccOn).
static void ccOnFrame(const CAN_message_t &m, uint32_t now) {
  if (!m.flags.extended) return;                  // the wake-up frame
  const uint8_t  fn   = (m.id >> 12) & 0x0F;
  const uint16_t node = m.id & 0xFFF;
  const uint8_t *d = m.buf;
  if (fn == 0) {                                  // discover: answer after 0-50 ms
    if (m.len >= 2 && d[0] == 0xD1) { ccHereDue = true; ccHereDueMs = now + (esp_random() % 51); }
    return;
  }
  if (fn != 2 || node != ccNode || m.len < 1) return;
  const uint8_t pci = d[0] >> 4;
  if (pci == 0) {                                 // single frame
    const uint8_t n = d[0] & 0x0F;
    if (n == 0 || n > 7 || n > m.len - 1) return;
    memcpy(ccRx, d + 1, n); ccRxLen = n; ccRxBusy = false;
    ccDispatch();
  } else if (pci == 1) {                          // first frame
    if (m.len < 8) return;
    uint32_t len = ((uint32_t)(d[0] & 0x0F) << 8) | d[1];
    uint8_t k = 2;
    if (len == 0) { len = ((uint32_t)d[2] << 24) | ((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 8) | d[5]; k = 6; }
    if (len < 8 || len > sizeof(ccRx)) {
      const uint8_t ov[3] = { 0x32, 0, 0 };       // overflow: too long for us
      ccFrame(ccId(3), ov, 3); ccErr++;
      return;
    }
    memcpy(ccRx, d + k, 8 - k);
    ccRxLen = len; ccRxPos = 8 - k; ccRxSeq = 1; ccRxBusy = true; ccRxMs = now;
    ccFlowControl(ccRx[0] == 'U' ? CC_STMIN_UPDATE : CC_STMIN);
  } else if (pci == 2) {                          // consecutive frame
    if (!ccRxBusy) return;
    if ((d[0] & 0x0F) != (ccRxSeq & 0x0F)) { ccRxBusy = false; ccErr++; return; }
    uint32_t n = ccRxLen - ccRxPos;
    if (n > 7) n = 7;
    if (n > (uint32_t)(m.len - 1)) { ccRxBusy = false; ccErr++; return; }
    memcpy(ccRx + ccRxPos, d + 1, n);
    ccRxPos += n; ccRxSeq++; ccRxMs = now;
    if (ccRxPos >= ccRxLen) { ccRxBusy = false; ccDispatch(); }
  } else if (pci == 3) {
    ccOnFlowControl(d);
  }
}

// Every loop pass.
static void ccService(uint32_t now) {
  if (ccRestartAt && (int32_t)(millis() - ccRestartAt) >= 0) rlRestart(RLW_UPDATE);    // 'U a'
  if (ccProbation && now >= CC_PROBATION_MS) rlRestart(RLW_ROLLBACK);   // not confirmed: the bootloader rolls back
  if (otaByCan && !otaActive && !otaReady) otaByCan = false;  // idle abort (otaService)
  if (!ccOn) return;
  if (ccHereDue && (int32_t)(now - ccHereDueMs) >= 0) {
    ccHereDue = false;
    const uint8_t d[8] = { CC_TYPE, CC_PROTO, ccMac[0], ccMac[1], ccMac[2], ccMac[3], ccMac[4], ccMac[5] };
    ccFrame(ccId(1), d, 8);
  }
  if (ccRxBusy && now - ccRxMs > CC_TIMEOUT_MS) { ccRxBusy = false; ccErr++; }
  ccTxService();
}

// USB: canconf | canconf on|off | canconf prefix <0..0x1FFF> | canconf node <0..0xFFF>|auto | canconf wake <0..0x7FF>
static void cmdCanConf(char *p) {
  p = skipSpaces(p);
  char *sub = p;
  while (*p && *p != ' ') p++;
  if (*p) *p++ = 0;
  bool ok = true, changed = false;
  if (!*sub) {
  } else if (!strcmp(sub, "on") || !strcmp(sub, "off")) {
    const bool on = !strcmp(sub, "on");
    if (on != ccOn) { ok = putBoardULong("ccon", on); if (ok) { ccOn = on; changed = true; } }
  } else if (!strcmp(sub, "prefix")) {
    uint32_t v;
    if (!nextNum(p, v) || v > 0x1FFF) { replyErr("canconf", "use: canconf prefix <0..0x1FFF>"); return; }
    ok = putBoardULong("ccpfx", v); if (ok) { ccPrefix = v; changed = true; }
  } else if (!strcmp(sub, "node")) {
    uint32_t v;
    if (!strcmp(skipSpaces(p), "auto")) { ok = putBoardULong("ccnode", 0xFFFFFFFF); if (ok) { ccNode = ccNodeAuto; changed = true; } }
    else if (!nextNum(p, v) || v > 0xFFF) { replyErr("canconf", "use: canconf node <0..0xFFF>|auto"); return; }
    else { ok = putBoardULong("ccnode", v); if (ok) { ccNode = v; changed = true; } }
  } else if (!strcmp(sub, "wake")) {
    uint32_t v;
    if (!nextNum(p, v) || v > 0x7FF) { replyErr("canconf", "use: canconf wake <0..0x7FF>"); return; }
    ok = putBoardULong("ccwake", v); if (ok) { ccWake = v; changed = true; }
  } else { replyErr("canconf", "use: canconf [on|off|prefix <n>|node <n>|auto|wake <n>]"); return; }
  if (!ok) { replyErr("canconf", "flash write failed"); return; }
  if (changed) { ccRxBusy = false; ccTxBusy = false; computeHwFilter(); }
  lbStart();
  lbf("{\"t\":\"canconf\",\"on\":%u,\"prefix\":%u,\"node\":%u,\"nodeAuto\":%u,\"wake\":%u,\"session\":%u,\"wakes\":%lu,\"req\":%lu,\"resp\":%lu,\"err\":%lu}",
      ccOn, ccPrefix, ccNode, ccNodeAuto, ccWake, ccSessionOpen(millis()), (unsigned long)ccWakes, (unsigned long)ccReq, (unsigned long)ccResp, (unsigned long)ccErr);
  lbSend();
}
