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
//
// Wake-up: the chassis-side hardware filter can only pass 11-bit frames (its
// 11-bit layout rejects every 29-bit frame), so it always passes one 11-bit
// ID, default 0x7FE. The app sends D1 01 57 41 4B 45 00 00 ("WAKE") there
// first; the filter then stays open until CC_SESSION_MS after the app's last
// frame. A 0x7FE frame with any other data is routed like any other frame.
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
static uint16_t ccPrefix = CC_DEF_PREFIX;         // 13 bits
static uint16_t ccNode = 0, ccNodeAuto = 0;       // 12 bits
static uint16_t ccWake = CC_DEF_WAKE;             // 11-bit wake-up ID (key "ccwake")
static uint32_t ccSessionMs = 0;                  // last frame from the app (0 = no session yet)
static uint32_t ccWakes = 0;
static uint8_t  ccMac[6];
static uint32_t ccReq = 0, ccResp = 0, ccErr = 0; // messages in, responses out, problems
static uint32_t lastCanMs = 0;                    // last request from the app

static inline uint32_t ccId(uint8_t fn) { return ((uint32_t)ccPrefix << 16) | ((uint32_t)fn << 12) | ccNode; }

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
  p.end();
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
static char     ccSmall[160];                    // short responses (info, errors)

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

static void ccFlowControl() {
  const uint8_t d[3] = { 0x30, 0, CC_STMIN };     // continue, no block limit, gap
  ccFrame(ccId(3), d, 3);
}

static bool ccAllowed(const char *cmd) {
  static const char *const NO[] = { "mon", "sniff", "rp", "rpa", "ota", "blepair" };
  for (const char *n : NO) if (!strcmp(cmd, n)) return false;
  return true;
}

static void ccInfo() {
  static const esp_partition_t *run = esp_ota_get_running_partition();
  static const esp_partition_t *nxt = esp_ota_get_next_update_partition(nullptr);
  static const esp_partition_t *last = esp_ota_get_last_invalid_partition();
  int n = snprintf(ccSmall, sizeof(ccSmall),
      "I{\"type\":\"CANisolator\",\"hw\":\"%s\",\"name\":\"%s\",\"fw\":\"%s\",\"proto\":%u,\"node\":%u,"
      "\"slot\":\"%s\",\"slotMax\":%lu,\"pendingConfirm\":%u,\"rolledBack\":%u}",
      boardMac, boardName, FW_VERSION, CC_PROTO, ccNode, run ? run->label : "?",
      nxt ? (unsigned long)nxt->size : 0UL, fwPendingVerify, last != nullptr);
  if (n > 0) ccSend(ccSmall, (uint32_t)n < sizeof(ccSmall) ? (uint32_t)n : sizeof(ccSmall) - 1);
}

static void ccDispatch() {
  ccReq++;
  lastCanMs = millis();
  if (ccRxLen == 0) return;
  const char svc = ccRx[0];
  if (svc == 'I') { ccInfo(); return; }
  if (svc != 'C') { ccErr++; ccSendText('E', "unknown service"); return; }
  if (ccTxBusy) { ccErr++; ccSendText('E', "busy: previous response still being sent"); return; }
  if (lastUsbMs && millis() - lastUsbMs < 3000) { ccSendText('E', "the board is in use over USB"); return; }
  if (otaActive || rpOn) { ccSendText('E', "the board is busy with USB"); return; }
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
    ccFlowControl();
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
