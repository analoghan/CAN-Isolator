// ---------------------------------------------------------------------------
// Restart log: why the board started, the last RL_MAX times (2.16.0)
// ---------------------------------------------------------------------------
// While it runs, the board notes once a second how long it has run and the state
// of both buses, in RTC memory: a reset leaves that alone, losing power doesn't.
// At the next start (setup(), before CAN) the notes and the chip's reset reason
// become an entry in flash. Nothing is written to flash while frames are being
// forwarded: a flash write stops the whole chip for a moment. So after a real
// loss of power the entry only says "power-on", not how long the board had run.
//
// Kept apart from the settings: 'erase', the BOOT-button reset and a restored
// backup leave it alone.
//   restarts        -> {"t":"restarts","up":ms,"e":[[reason,kept,why,upSeconds,stateA,stateB,"fw"],...]}  newest first
//   restarts clear  -> ok
// Included from CanIsolatorC6.ino.
#pragma once

static const uint8_t  RL_MAX   = 12;
static const uint32_t RL_MAGIC = 0x524C4731;       // bump when RlNotes changes
static const char    *RL_NS = "rlog", *RL_KEY = "log";

// Why the firmware restarted itself (0 = it didn't)
enum : uint8_t { RLW_NONE = 0, RLW_COMMAND = 1, RLW_UPDATE = 2, RLW_ROLLBACK = 3, RLW_BUTTON = 4 };

struct RlNotes {
  uint32_t up;                                     // seconds
  uint8_t  why;                                    // RLW_*
  uint8_t  bus[2];                                 // twai_error_state_t, 9 = not running
  char     fw[13];
};
struct RlEntry { uint8_t reason, kept; RlNotes n; };   // kept: the notes were still there

static RTC_NOINIT_ATTR struct RlRtc { uint32_t magic; RlNotes n; uint32_t sum; } rlRtc;
static RlEntry rlLog[RL_MAX];                      // newest first
static uint8_t rlCount = 0;

static uint32_t rlSum(const RlNotes &n) {
  uint32_t h = 2166136261u;
  const uint8_t *p = (const uint8_t *)&n;
  for (size_t i = 0; i < sizeof(n); i++) h = (h ^ p[i]) * 16777619u;
  return h;
}

static void rlNote(uint32_t upMs, uint8_t stA, uint8_t stB, uint8_t why = RLW_NONE) {
  RlNotes n;
  memset(&n, 0, sizeof(n));
  n.up = upMs / 1000; n.why = why; n.bus[0] = stA; n.bus[1] = stB;
  strlcpy(n.fw, FW_VERSION, sizeof(n.fw));
  rlRtc.magic = RL_MAGIC; rlRtc.n = n; rlRtc.sum = rlSum(n);
}

static bool rlOpen(Preferences &p, bool readOnly) {
  return cfgPartOk ? p.begin(RL_NS, readOnly, CFG_PART) : p.begin(RL_NS, readOnly);
}

// setup(), once the settings area is open and before the buses start.
static void rlInit() {
  const bool kept = rlRtc.magic == RL_MAGIC && rlRtc.sum == rlSum(rlRtc.n);
  RlEntry e;
  memset(&e, 0, sizeof(e));
  e.reason = (uint8_t)esp_reset_reason();
  e.kept = kept;
  if (kept) { e.n = rlRtc.n; e.n.fw[sizeof(e.n.fw) - 1] = 0; }
  Preferences p;
  if (rlOpen(p, true)) {
    const size_t n = p.isKey(RL_KEY) ? p.getBytesLength(RL_KEY) : 0;
    if (n && n <= sizeof(rlLog) && n % sizeof(RlEntry) == 0 && p.getBytes(RL_KEY, rlLog, n) == n) rlCount = n / sizeof(RlEntry);
    p.end();
  }
  if (rlCount == RL_MAX) rlCount--;
  memmove(rlLog + 1, rlLog, rlCount * sizeof(RlEntry));
  rlLog[0] = e; rlCount++;
  if (rlOpen(p, false)) { p.putBytes(RL_KEY, rlLog, rlCount * sizeof(RlEntry)); p.end(); }
  rlNote(0, 9, 9);                                 // this run's notes from here on
}

static uint8_t rlBus(uint8_t b) { return canOk[b] ? (uint8_t)busState[b] : 9; }

// CAN task, every tick: once a second.
static void rlService(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 1000) return;
  last = now;
  rlNote(now, rlBus(0), rlBus(1));
}

// Instead of esp_restart(): the log then says why.
static void rlRestart(uint8_t why) {
  rlNote(millis(), rlBus(0), rlBus(1), why);
  esp_restart();
}

static void cmdRestarts(char *p) {
  p = skipSpaces(p);
  if (!strcmp(p, "clear")) {
    Preferences f;
    const bool ok = rlOpen(f, false) && f.clear();
    f.end();
    if (!ok) { replyErr("restarts", "flash write failed"); return; }
    rlCount = 0;
    replyOk("restarts");
    return;
  }
  if (*p) { replyErr("restarts", "use: restarts | restarts clear"); return; }
  lbStart();
  lbf("{\"t\":\"restarts\",\"up\":%lu,\"e\":[", (unsigned long)millis());
  for (uint8_t i = 0; i < rlCount; i++) {
    canBreath();
    const RlEntry &e = rlLog[i];
    char fw[sizeof(e.n.fw)]; uint8_t k = 0;        // into JSON: version characters only
    for (; k < sizeof(fw) - 1 && (isalnum((uint8_t)e.n.fw[k]) || e.n.fw[k] == '.' || e.n.fw[k] == '-'); k++) fw[k] = e.n.fw[k];
    fw[k] = 0;
    lbf("%s[\"%s\",%u,%u,%lu,%u,%u,\"%s\"]", i ? "," : "", resetReasonName((esp_reset_reason_t)e.reason), e.kept, e.n.why,
        (unsigned long)e.n.up, e.n.bus[0], e.n.bus[1], fw);
  }
  lbf("]}");
  lbSend();
}
