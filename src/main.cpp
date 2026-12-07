// rig-responder v1.25 — board B (ESP32-S3-DevKitC-1) multi-protocol responder.
//
// v1.25: SPI SLAVE ROLE (plan 2026-12-06_spi-tier-design) — console-activated
// "SPI on"/"SPI off" (RIGAP pattern). FSPI slave CS=10 SCK=12 MISO=13 MOSI=11,
// SPI_MODE0, queue 1, RDID preset protocol (0x9F -> 12 34 56, 1-round lag).
// The pins are WIRED (A GPIO9/8/7/4 <-> B 11/13/12/10), so the role is
// mutually exclusive with 1-Wire (GPIO11) + mirror-in (GPIO10): "SPI on"
// suspends both (ISR off, pull-ups off, mirror->UART1 restore); "SPI off"
// runs spiSlave.end() + a 20 ms settle (end() vs the task's 5 s queue-receive
// race) + spiRestoreRoles(). Service model: ESP32SPISlave 0.6.9 BACKGROUND
// arming — queue() + trigger(SPI_ARM_MS=500) re-armed every loop cycle,
// results harvested via numTransactionsCompleted()/numBytesReceived() (n==0 =
// arming timeout, ignored). loop() never blocks on SPI; bounded arming keeps
// end() responsive (~0.1 %/burst re-arm gap accepted). A 20 ms settle after
// begin() covers the task's queue-creation race (trigger() peeks a mailbox the
// task creates). No per-word logging (console-spam discipline; the battery
// verifies via A-side rx_hex). Boot state = dormant (v1.24 behavior); DW and
// mirror-in are DOWN while the role is on.
//
// v1.24: RIGAP softAP moved to 192.168.5.1/24 (WiFi.softAPConfig before
// softAP) — subnet separation from A's own AP default 192.168.4.1. Kills
// the "ghost" class: A's lwIP keeps a poisoned 192.168.4.0/24 route after
// `ap stop`, which used to zero the r5 uplink ping when B-AP shared the
// subnet (plan §13.8 D5). r4/r5 parse B's confirm ip= dynamically.
// v1.23: RIGAP console command (B = softAP bench uplink; inline notes only).
//
// v1.22: ISR DURATION SAMPLING — v1.21 field test: readback 8/10, temps
// 1/10. Corruption signatures (9005... 0->1 late-sample, adjacent-bit
// slips, DW cmd=59 = corrupted 0x55 matchROM) prove INTERMITTENT main-loop
// lateness > 65us breaks the +20/+30us level sampling; A's onewire_temp
// runs a 64-position search (192 slots = 3x exposure), which is why temps
// failed far more often than readbacks. Fix: decode the slot DURATION in
// the ISR at the rising edge (write-1 ~10us low, write-0 ~65us, reset
// 480us; thresholds 40/300us) — hardware-stamped edges, immune to loop
// latency. ALL bit sampling, command dispatch and state advancement moved
// into dwGpioIsr/dwIsrDispatch; the main loop keeps logging (via s_evt*
// flags), probe autostart, watchdogs and the presence release. GPIO
// int_type NEGEDGE -> ANYEDGE; presence starts ISR-exact on reset release.
//
// v1.21: UART1 RX PULL-UP + NON-BURSTABLE ECHOES — v1.20 field test failed
// 0/20 with ping present=False while B's console showed DW presence/reset:
// B answered, ~150 ms late. Chain: A's GPIO43 floats outside uart mode ->
// the (perfectly conducting) wire is an antenna -> B's RX, with no pull-up,
// receives noise -> blocking ECHO bursts (delay(50)x3 = 150 ms each) -> a
// 1-Wire transaction starting mid-burst finds the loop deaf: the ISR latches
// the edge but dwSlavePoll cannot run, B misses the 480 us LOW window and
// issues presence ms late (A samples at +70 us -> present=False).
//  H1 internal pull-up on U1_RX after u1.begin(): floating RX rests at idle
//     HIGH; A's driven UART TX overrides it normally.
//  H2 PONG/ECHO bursts re-spaced to 1 ms granularity with an abort on
//     s_fallPend || s_state != DW_IDLE — bounds the damage if noise ever
//     returns and kills the self-sustaining echo loop. (A 50 ms-granular
//     abort cannot save the FIRST transaction; H1 is the primary fix.)
//
// v1.20: FLUSH-LOG NON-BLOCKING + QUIET DIAG — with v1.19 in place the t4
// repro still showed 1/10 corrupt readbacks and 5/10 "No DS18B20 device
// found" on temps. Both trace to flushLog: a 32-byte Serial.write blocks
// ~2.7 ms even when gated to idle; a flush started in a between-transaction
// gap kept blocking while the master's NEXT transaction began (write-slot
// sampling corrupted — repro iter 6), and on the temp flow (matchROM -> 0x44
// -> conversion wait -> reset) the flush landed on the post-wait reset, so B
// missed the 480 us LOW window and issued presence milliseconds late
// ("No DS18B20 device found"). Fixes:
//  G1 flushLog writes only Serial.availableForWrite() bytes — it can never
//     block the loop.
//  G2 STALE->IDLE / IRQ DEAD console logs moved to the diag ring (DUMP):
//     they fire on every normal quiet gap and were the buffer's main filler.
//
// v1.19: 1-WIRE SLAVE ROBUSTNESS — four defect classes fixed, all observed
// in the t4 spad write/readback corruption runs (B console "DW IRQ DEAD" /
// "DW STALE->IDLE" storms; corrupt readbacks 90050FFFFFFF0202 and
// 90010FFFFF7F0181; "No DS18B20 device found" on the follow-up transaction):
//  F1 stale watchdog abandoned an active read-0 pull: STALE->IDLE forced
//     DW_IDLE without releasing DQ, so B drove the line low through the
//     master's NEXT reset (sampled as absent). It now clears s_readPull /
//     s_writeEdge and calls dwRelease() on every stale recovery.
//  F2 read-pull release was main-loop-only: a late loop() left B driving
//     into the master's next slot edge; the ISR's own-edge guard dropped
//     that edge, s_outPos stalled, and the 5 ms watchdog killed the read
//     run mid-transaction. The ISR now releases any pull older than 25 us
//     at the NEXT edge, before the guard (own-edge latency is 1-5 us,
//     master slot spacing ~60 us, so only a master edge can be that stale).
//     The main-loop 25 us release stays as a backup.
//  F3 flushLog's quiet-guard used s_fallUs, which freezes while edges are
//     ignored (B driving): a frozen stamp unlocked a 2.7 ms blocking
//     Serial.write mid-transaction. New s_busActiveUs is stamped on EVERY
//     ISR entry (ignored edges included) and gates the flush instead.
//  F4 pollUart ran during active 1-Wire transactions: handleUartLine's
//     ECHO/PONG paths block 150-500 ms (delay(50) x N) and the 200 us
//     read budget alone can push a write-slot sample out of its window.
//     pollUart now returns immediately unless s_state == DW_IDLE.
//  F5 reset detection additionally requires !s_readPull, so an active
//     read-0 pull can never be mistaken for a master reset pulse.
//
// v1.18: SPWRITE ACCUMULATOR FIXED — s_spwBytes (static) was never cleared
// between 0x0F writes, so each new scratchpad write ORed its 8 bytes into
// the PREVIOUS write's contents (DW_SPWRITE samples into s_spwBytes via |=;
// DS18B20 scratchpad write REPLACES). Every write after the first was
// corrupted (old|new). First write after boot worked by luck (OR with the
// zero-initialized array). Fix: memset(s_spwBytes) in dwDispatch 0x0F.
//
// v1.10: WRITE-SP ROOT CAUSE FIXED — dwDispatch() never cleared the s_cmd
// accumulator, so each received byte was ORed into the previous byte
// (0xCC|0x0F=0xCF, then monotonically to 0xFF). Only the first byte after
// presence was ever correct. The DQ waveform + per-bit cb samples proved
// B's bit sampling was always correct; the fault was post-sample assembly.
// Also: s_matchRom now cleared on 0x55 (same stale-accumulator class).
//
// Protocols (all non-blocking, one loop):
//   UART1  RX=4  TX=15  @115200  PING->PONG x10, others->ECHO:<line> x3, "GPIO"->mirror
//   I2C    SDA=8 SCL=9  slave @0x50, 16-byte register file (pointer protocol)
//   1-Wire DQ=11        open-drain slave (raw-register pull/release, ISR-safe)
//   GPIO   MIRROR_IN=10 (A GPIO4 wire) -> MIRROR_OUT=15 (A GPIO44 wire)
//   SPI    CS=10 SCK=12 MISO=13 MOSI=11 slave @SPI_MODE0 (console "SPI on/off";
//          v1.25: mutually exclusive with DQ + mirror-in; RDID preset, 1-round lag)
//
// v1.6 changes (vs v1.5):
//  - I2C: Wire.begin(addr, sda, scl, freq) — the 4-arg SLAVE form. v1.5 used
//    Wire.begin(sda, scl) which is the MASTER form: B never was a slave, so
//    board A's scan/ping saw an empty bus.
//  - 1-Wire open drain via raw registers (ISR-safe, no pinMode in ISR):
//      dwPull()    = OUTEN=1 (enable_w1ts) + data 0 (out_w1tc)
//      dwRelease() = OUTEN=0 (enable_w1tc) -> line floats, pull-up raises it
//  - Presence: B pulls the moment it sees the master release the reset
//    (OneWire lib: 480us low, sample at +70us after release). v1.5 waited
//    80us after detection -> missed the sample. Hold 100us (spec 60-120us).
//  - Read bits are driven FROM THE ISR: the master pulses low only 3us and
//    samples at +13us, so main-loop latency (tens of us) is too slow.
//    The ISR pulls immediately for a 0 bit; the main loop releases at +25us.
//  - 0x55 match flow: 64 ROM write slots -> 64 ROM read slots (v1.5 went to
//    the command phase and decoded read slots as writes).
//  - AUDIT: single summary line "AUDIT end: p4=N p8=N p9=N p10=N p11=N p15=N".
//
// B console: UART0 via CH340 (/dev/ttyACM1), 115200. No USB-CDC.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_struct.h"
#include "soc/interrupts.h"
#include "hal/gpio_ll.h"
#include <ESP32SPISlave.h>   // v1.25: SPI slave role (single-TU statics: safe)

// ---- pin / address constants ----
static const uint8_t U1_RX = 4;
static const uint8_t U1_TX = 15;
static const uint8_t I2C_SDA = 8;
static const uint8_t I2C_SCL = 9;
static const uint8_t DW_PIN = 11;
static const uint8_t MIRROR_IN = 10;
static const uint8_t MIRROR_OUT = 15;
static const uint8_t SLAVE_ADDR = 0x50;

// ---- shared state ----
static HardwareSerial u1(1);
static uint8_t regs[16];            // I2C register file
static uint8_t s_regPtr = 0;        // I2C register pointer
static bool s_mirror = false;       // mirror mode active (UART1 ended)
static bool s_square = false;       // 1 kHz square wave on MIRROR_OUT (GPIO)
static uint32_t s_sqLast = 0;       // micros() of last square toggle
static bool s_sqHi = false;         // current square half-cycle state
static unsigned long s_lastT = 0;   // last mirror transition (ms)
static bool s_rigapOn = false;      // v1.23: RIGAP softAP active (Wi-Fi AP role)
static uint8_t s_rom[8] = {0x28, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00};
static volatile uint8_t s_spad[9] = {0x80, 0x00, 0x0F, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00};  // v1.22: ISR-written

// ---- deferred logging (no printf in ISR / 1-Wire hot path) ----
static char s_logBuf[300];
static int s_logLen = 0;
static void logAppend(const char* s) {
  while (*s && s_logLen < 290) s_logBuf[s_logLen++] = *s++;
  if (s_logLen < 295) s_logBuf[s_logLen++] = '\n';
}
static void logHex(uint8_t b) {
  static const char* hx = "0123456789ABCDEF";
  if (s_logLen < 293) { s_logBuf[s_logLen++] = hx[b >> 4]; s_logBuf[s_logLen++] = hx[b & 0x0F]; }
}
static void logUint(uint32_t v) {
  char t[12]; int n = 0;
  if (!v) t[n++] = '0';
  while (v && n < 11) { t[n++] = (char)('0' + (v % 10)); v /= 10; }
  while (n--) if (s_logLen < 294) s_logBuf[s_logLen++] = t[n];
}

// ---- ISR-safe diagnostic ring (dumped via console "DUMP") ----
static char s_diag[16384];
static volatile int s_diagLen = 0;
static inline void diag(const char* s) {
  while (*s && s_diagLen < 16360) s_diag[s_diagLen++] = *s++;
}
static inline void diagU(uint32_t v) {
  char t[12]; int n = 0;
  if (!v) t[n++] = '0';
  while (v && n < 11) { t[n++] = (char)('0' + (v % 10)); v /= 10; }
  while (n--) if (s_diagLen < 16370) s_diag[s_diagLen++] = t[n];
}

// ---- DQ waveform capture (Core-1 task, main loop stays free) ----
static volatile uint32_t s_probeUs = 0;
static volatile bool s_probeActive = false;
static volatile bool s_probeDone = false;
static volatile uint32_t s_irqTicks; // fwd (defined with 1-Wire state)
static volatile uint32_t s_isrIgnored = 0; // edges ignored because B was driving (OUTEN=1)
static volatile uint32_t s_mainTicks; // main-loop heartbeat (defined below)
static volatile uint32_t s_loopStage; // loop() milestone (0..7), for probe diag
static volatile uint32_t s_mainCore;  // core of the loop task (set in loop)
// dedicated DQ waveform buffer (separate from the 16KB diag ring so the
// probe's transitions don't compete with the per-bit cb markers). Each
// transition = 3 bytes: time_lo, time_hi (16-bit us offset), level (0/1).
static uint8_t s_wf[6144];
static volatile uint16_t s_wfLen = 0;   // number of transitions stored
static void dqProbeTask(void*) {
  uint32_t t0 = micros();
  uint32_t nowUs = 0;
  uint32_t iters = 0;
  bool last = ((GPIO.in >> DW_PIN) & 1) != 0;
  s_wfLen = 1;
  s_wf[0] = 0; s_wf[1] = 0; s_wf[2] = (uint8_t)(last ? 1 : 0);  // t=0 initial level
  diag("W0 ");
  diag(last ? "H" : "L");
  diag(" pc=");
  diagU((uint32_t)xTaskGetCoreID(xTaskGetCurrentTaskHandle()));
  diag(" lp=");
  diagU((uint32_t)uxTaskGetStackHighWaterMark(NULL));
  while (nowUs < s_probeUs) {
    nowUs = micros() - t0;
    bool lvl = ((GPIO.in >> DW_PIN) & 1) != 0;
    iters++;
    if (lvl != last) {
      last = lvl;
      if (s_wfLen < 2048) {
        uint32_t t = nowUs > 60000 ? 60000 : nowUs;
        s_wf[s_wfLen * 3]     = (uint8_t)(t & 0xFF);
        s_wf[s_wfLen * 3 + 1] = (uint8_t)((t >> 8) & 0xFF);
        s_wf[s_wfLen * 3 + 2] = (uint8_t)(lvl ? 1 : 0);
        s_wfLen++;
      }
      diag("W");
      diagU(nowUs);
      diag(" ");
      diag(lvl ? "H" : "L");
    }
    // heartbeat: every ~1ms record the ISR tick counter (low frequency so a
    // long capture doesn't overflow the 16KB diag ring)
    if ((iters % 10000) == 9999) {
      diag("T");
      diagU(nowUs);
      diag(" ");
      diagU(s_irqTicks);
      diag(",");
      diagU(s_mainTicks);
      diag(" st");
      diagU(s_loopStage);
      diag(" mc");
      diagU(s_mainCore);
    }
  }
  diag(" Wand iters=");
  diagU(iters);
  diag(" ticks=");
  diagU(s_irqTicks);
  diag(" mt=");
  diagU(s_mainTicks);
  s_probeActive = false;
  s_probeDone = true;
  vTaskDelete(NULL);
}

// ---- 1-Wire pin: raw-register open drain (ISR-safe) ----
static inline void dwPull() {
  GPIO.enable_w1ts = (1u << DW_PIN);   // OUTEN = 1
  GPIO.out_w1tc   = (1u << DW_PIN);    // output data 0 (atomic)
}
static inline void dwRelease() {
  GPIO.enable_w1tc = (1u << DW_PIN);   // OUTEN = 0 -> floats, pull-up raises
}
static inline int dwLevel() {
  return (int)((GPIO.in >> DW_PIN) & 1u);
}

// fwd: defined further down (used by the SPWRITE case before setup)
static uint8_t crc8(const volatile uint8_t* d, uint8_t n);

// ---- 1-Wire slave state machine (v1.8: A's actual command semantics) ----
// A's flows (OneWireController + lib OneWire v2.3.8):
//   ping   : reset -> presence
//   read   : reset -> 0x33 -> read 8 (ROM) ; reset -> 0xAA -> read 8 (scratchpad)
//   scan   : reset -> 0xF0 -> 64 x (read, read, write)   [normal search + defeat]
//   write sp: reset -> 0xCC -> 0x0F -> write 8 ; verify via 0xAA readback
// Slot timing (master side):
//   reset  : 480us low, release, presence sample @ +70us after release
//   write  : bit1 = 10us low + release; bit0 = 65us low. v1.22: the ISR
//            decodes the slot DURATION at the rising edge (<40us = 1, else
//            0) — the old main-loop +20us level sample lost bits whenever
//            the loop stalled past the slot window.
//   read   : 3us low pulse then tri-state; A samples @ +13us -> 0 bits are
//            pulled by the ISR, released by the main loop 25us after slot start.
enum DWState { DW_IDLE = 0, DW_RESET_WAIT, DW_PRESENCE, DW_CMD,
               DW_ROMWRITE, DW_SPWRITE, DW_OUT, DW_SEARCH };
// v1.22: DW_RESET_WAIT is no longer entered — the ISR issues presence
// directly on the reset-release rising edge. The enum value is KEPT so the
// state numbers in existing diag output stay stable.
static volatile int s_state = DW_IDLE;
static volatile uint32_t s_fallUs = 0;    // micros() of last falling edge (ISR)
static volatile bool s_fallPend = false;
// v1.19 F3: micros() of the last DQ ISR ENTRY (any edge, ignored ones
// included). Guards (flushLog) use this instead of s_fallUs, which freezes
// while the own-edge guard drops edges and could otherwise unlock a
// mid-transaction log flush. Written only by dwGpioIsr; read only by the
// main loop (32-bit volatile accesses are atomic on S3).
static volatile uint32_t s_busActiveUs = 0;
static volatile bool s_readPull = false;  // ISR is currently driving a read-0 bit
static volatile uint32_t s_readPullUs = 0;
static volatile uint32_t s_slotStart = 0;
static volatile bool s_inSlot = false;
static volatile uint32_t s_presenceT0 = 0;        // v1.22: ISR-written (presence pull)
static volatile uint32_t s_resetReleaseUs = 0;  // micros() of last reset release (presence window)
static volatile uint32_t s_isrGlitch = 0;       // glitch falling edges ignored in presence window
// v1.22 duration sampling: arm flag (a master falling edge was seen; the
// rising edge must decode dt and either fire presence or sample a write bit).
static volatile bool s_masterFall = false;
// v1.22 ISR->main event handoff (one flag per class; coalescing between
// loop passes is cosmetic — bits and state are ISR-exact).
static volatile bool s_evtCmd = false;
static volatile uint8_t s_lastCmd = 0;
static volatile bool s_evtPresence = false;
static volatile bool s_evtMatch = false;
static volatile bool s_matchOk = false;
static volatile bool s_evtSpad = false;
static volatile bool s_evtSearchDone = false;
static volatile uint8_t s_cmd = 0;
static volatile uint8_t s_cmdBits = 0;
static volatile uint8_t s_matchRom[8];
static volatile uint32_t s_matchBits = 0;
static volatile uint8_t s_spwBytes[8];
static volatile uint32_t s_spwBits = 0;
static volatile uint8_t s_outCmd = 0;       // 0x33 / 0xAA / 0xBE
static volatile uint32_t s_outPos = 0;   // bit position in current read run
static volatile uint32_t s_outTotal = 0;
static volatile uint32_t s_searchPos = 0;
static volatile bool s_searchMatched = true;
static volatile uint8_t s_searchPhase = 0;   // 0=read1 1=read2 2=write

static inline bool dwRomBit(uint32_t pos) {
  return (s_rom[pos / 8] >> (pos % 8)) & 0x01;
}

// bit to drive at position pos of the current DW_OUT run
static bool dwOutBit(uint32_t pos) {
  uint32_t byteIdx = pos / 8;
  uint8_t b;
  if (s_outCmd == 0xBE) b = s_spad[byteIdx];      // scratchpad (9 bytes)
  else if (s_outCmd == 0xAA) b = s_spad[byteIdx]; // scratchpad (8 bytes)
  else b = s_rom[byteIdx];                        // 0x33: ROM read
  return (b >> (pos % 8)) & 0x01;
}

// v1.22: ISR-side command dispatch — pure state advancement, NO logging /
// diag / String ops / task creation (those moved to the main loop via the
// s_evt* flags). memset is replaced by manual loops: the accumulators are
// volatile arrays and memset/memcmp would discard the qualifier.
static IRAM_ATTR void dwIsrDispatch(uint8_t cmd) {
  s_inSlot = false;
  s_fallPend = false;
  s_cmd = 0;   // v1.10: clear accumulator — v1.9 ORed each byte into the
               // previous byte's value (0xCC|0x0F=0xCF ... -> 0xFF), so
               // only the first byte after presence was ever correct.
  switch (cmd) {
    case 0x33: s_outCmd = 0x33; s_outPos = 0; s_outTotal = 64; s_state = DW_OUT; break; // read ROM
    case 0xAA: s_outCmd = 0xAA; s_outPos = 0; s_outTotal = 64; s_state = DW_OUT; break; // read scratchpad
    case 0xBE: s_outCmd = 0xBE; s_outPos = 0; s_outTotal = 72; s_state = DW_OUT; break; // read scratchpad 9
    case 0xCC: s_state = DW_CMD; break;    // skip ROM: function command follows
    case 0x44: s_state = DW_CMD; break;    // convert: no data
    case 0x55:                                     // match ROM: 8 bytes follow
      s_matchBits = 0;
      for (int i = 0; i < 8; i++) s_matchRom[i] = 0;
      s_state = DW_ROMWRITE;
      break;
    case 0x0F:                                     // write scratchpad: 8 bytes follow
      /* v1.18: clear the per-byte accumulator — s_spwBytes is static and
         was never cleared between writes, so each new 0x0F write ORed its
         bytes into the PREVIOUS write's contents (DS18B20 write replaces). */
      s_spwBits = 0;
      for (int i = 0; i < 8; i++) s_spwBytes[i] = 0;
      s_state = DW_SPWRITE;
      break;
    case 0xF0:
    case 0xF5:
      s_searchPos = 0; s_searchMatched = true; s_searchPhase = 0;
      s_state = DW_SEARCH;
      break;
    default:   s_state = DW_CMD; break;    // unknown: expect next command byte
  }
  s_lastCmd = cmd;
  s_evtCmd = true;
}

// Global GPIO ISR: raw ETS_GPIO_INTR_SOURCE wiring (driver bypass, v1.7+).
// S3 edge interrupts latch in pcpu_int until cleared.
// v1.9: MINIMAL ISR — the read-0 pull happens FIRST (latency-critical:
// A samples @ +13us after its 3us pulse; every us of ISR work before the
// pull risks a missed sample). No string ops, no diag/logAppend: those
// add microseconds and race with other writers of the diag buffer.
// s_irqTicks heartbeat defined in the probe section (fwd declaration there)
static volatile uint32_t s_lastDt = 0;     // dt of last falling edge (us)
void IRAM_ATTR dwGpioIsr(void *arg) {
  (void)arg;
  if (!(GPIO.pcpu_int & (1u << DW_PIN))) return;
  GPIO.status_w1tc = (1u << DW_PIN);
  s_irqTicks++;
  uint32_t now = (uint32_t)micros();
  s_busActiveUs = now;   // v1.19 F3: bus-activity stamp, even for ignored edges
  // v1.22b: stamp the LOW-period start on EVERY falling edge, ignored ones
  // included. The rising-edge reset decode (dt >= 300us) must never see a
  // stale stamp: a glitch-ignored slot edge used to leave s_fallUs at the
  // previous reset, so that slot's release decoded as a phantom reset
  // (field: presence storm + 0/10 readbacks).
  if (((GPIO.in >> DW_PIN) & 1u) == 0) {
    s_lastDt = now - s_fallUs;
    s_fallUs = now;
  }
  // v1.19 F2: release an expired read-0 pull at the NEXT edge instead of
  // waiting for the main loop. A late loop() used to leave B driving into
  // the master's next slot; that edge hit the own-edge guard below and was
  // dropped -> s_outPos stalled -> the stale watchdog killed the read run.
  // 25 us: own-pull edges reach the ISR 1-5 us after the pull, master slot
  // spacing is ~60 us, so only a genuine master edge can be this stale.
  // After dwRelease() the guard below reads OUTEN=0 and processes the edge.
  if (s_readPull && (int32_t)(now - s_readPullUs) >= 25) {
    s_readPull = false;
    dwRelease();
  }
  // v1.22: ANYEDGE — both edges fire this ISR; direction from GPIO.in.
  if (((GPIO.in >> DW_PIN) & 1u) == 0) {
    // ---- falling edge ----
    // Ignore edges caused by B's own pulls (presence / read-0 bits): while
    // B drives the line (OUTEN=1) the falling edge is B's own action.
    if ((GPIO.enable & (1u << DW_PIN)) != 0) { s_isrIgnored++; return; }
    // Ignore glitch falling edges in the post-reset presence window (v1.9:
    // a ~100us L-pulse ~3us after the release was sampled as a data bit and
    // shifted byte assembly by one position, 0x0F -> 0xCF).
    if (s_resetReleaseUs && (int32_t)(now - s_resetReleaseUs) < 150) { s_isrGlitch++; return; }
    // v1.22 ARM RULE (evaluated BEFORE the drive chain mutates phase):
    // arm rising-edge handling only where a master write slot or a reset
    // can start. Search read slots (phase 0/1 at entry) must NOT arm —
    // B's own read-0 release (25 us, dt < 40) would otherwise be decoded
    // as a phantom write bit once the phase machine reached 2. IDLE/OUT
    // arm so a reset release always yields presence, even if an OUT run
    // has not been terminated by the main loop yet.
    s_masterFall = (s_state == DW_IDLE || s_state == DW_OUT ||
                    s_state == DW_CMD || s_state == DW_ROMWRITE ||
                    s_state == DW_SPWRITE ||
                    (s_state == DW_SEARCH && s_searchPhase == 2));
    // 1) drive read-0 bits / search read pairs NOW (latency-critical:
    // A samples @ +13us after its 3us pulse; every us of ISR work before
    // the pull risks a missed sample)
    if (s_state == DW_OUT) {
      if (s_outPos < s_outTotal && !dwOutBit(s_outPos)) {
        dwPull();
        s_readPull = true;
        s_readPullUs = now;
      }
      s_outPos++;
    } else if (s_state == DW_SEARCH && s_searchPhase != 2) {
      bool bitOut;
      if (s_searchPhase == 0) {        // read1: ROM bit (or 1 when defeated)
        bitOut = s_searchMatched ? dwRomBit(s_searchPos) : true;
      } else {                         // read2: complement (or 1 when defeated)
        bitOut = s_searchMatched ? !dwRomBit(s_searchPos) : true;
      }
      if (!bitOut) {
        dwPull();
        s_readPull = true;
        s_readPullUs = now;
      }
      s_searchPhase++;
    }
    // 2) bookkeeping (not latency-critical; s_fallUs/s_lastDt are stamped
    //    at ISR entry on every falling edge — v1.22b)
    s_slotStart = now;
    s_fallPend = true;
    s_inSlot = true;
  } else {
    // ---- rising edge: v1.22 duration decode ----
    uint32_t dt = now - s_fallUs;
    if ((int32_t)dt >= 300) {
      // Reset release — line was low >= 300us: presence NOW, armed or not.
      // The armed-only check missed a real case (v1.22 field, run 2 temps):
      // the master's reset pull can land while B's read-0 pull still holds
      // the line low, so NO falling edge is seen; v1.21's level-based
      // detection caught it via the stale s_fallUs. Own releases are always
      // dt < 300 (presence hold ~100us, read-0 pull 25us), and a release
      // landing while already in PRESENCE (main-loop lateness) is guarded.
      s_masterFall = false;
      s_fallPend = false;
      s_inSlot = false;
      if (s_state != DW_PRESENCE) {
        dwPull();
        s_presenceT0 = now;
        s_resetReleaseUs = now;   // glitch window opens (falling edges ignored)
        s_state = DW_PRESENCE;
        s_evtPresence = true;
      }
      return;
    }
    if (!s_masterFall) return;   // own release / short untracked edge — ignore
    s_masterFall = false;
    s_fallPend = false;
    s_inSlot = false;
    // Slot release: write-1 ~ 10us low, write-0 ~ 65us low (v1.8 timing
    // doc; probe HW/LW spacing ~60-70us). 40us sits in the dead band:
    // ISR jitter is +-5us, master slot spacing ~60us.
    bool bit = ((int32_t)dt) < 40;
    switch (s_state) {
      case DW_CMD:
        s_cmd |= (uint8_t)(bit ? 1 : 0) << s_cmdBits;
        if (++s_cmdBits >= 8) { s_cmdBits = 0; dwIsrDispatch(s_cmd); }
        break;
      case DW_ROMWRITE:
        s_matchRom[s_matchBits / 8] |= (uint8_t)(bit ? 1 : 0) << (s_matchBits % 8);
        if (++s_matchBits >= 64) {
          bool ok = true;
          for (int i = 0; i < 8; i++) if (s_matchRom[i] != s_rom[i]) { ok = false; break; }
          s_matchOk = ok;
          s_evtMatch = true;
          s_state = ok ? DW_CMD : DW_IDLE;
        }
        break;
      case DW_SPWRITE:
        s_spwBytes[s_spwBits / 8] |= (uint8_t)(bit ? 1 : 0) << (s_spwBits % 8);
        if (++s_spwBits >= 64) {
          uint8_t tmp[8];
          for (int i = 0; i < 8; i++) tmp[i] = s_spwBytes[i];
          for (int i = 0; i < 8; i++) s_spad[i] = tmp[i];
          s_spad[8] = crc8(tmp, 8);   // 0xBE read: crc8(0..7) == byte 8
          s_state = DW_CMD;
          s_evtSpad = true;
        }
        break;
      case DW_SEARCH:
        if (s_searchPhase == 2) {
          if (bit != dwRomBit(s_searchPos)) s_searchMatched = false;
          s_searchPos++;
          s_searchPhase = 0;
          if (s_searchPos >= 64) {
            s_state = DW_IDLE;
            s_evtSearchDone = true;
          }
        }
        break;
      default:
        break;   // IDLE/OUT/PRESENCE: armed only for the reset branch above
    }
  }
}

static void flushLog() {
  if (s_logLen == 0) return;
  // v1.13: flush in small chunks (<=32 B ~= 2.7 ms at 115200) instead of the
  // whole 300-char buffer (26 ms block). A whole-buffer flush during a
  // 1-Wire retry storm starved loop(): the square degraded to ~20-50 Hz and
  // mirror transitions fell through the poll window. Chunking caps the
  // block at 2.7 ms and keeps it out of 1-Wire windows via the idle guard.
  // v1.19 F3: gate on s_busActiveUs (stamped on every ISR entry, ignored
  // edges included) — s_fallUs freezes while own-edge guards drop edges and
  // could unlock a blocking flush mid-transaction.
  // v1.20 G1: even gated, a 32-byte Serial.write blocks ~2.7 ms; a flush
  // started in an idle gap kept blocking while the master's NEXT transaction
  // began (repro iter 6: write-slot sampling corrupted; battery: the v1.13
  // starvation class re-armed). Write only what the TX buffer can take right
  // now — flushLog can never block the loop.
  if (s_state == DW_IDLE && !s_readPull && (uint32_t)micros() - s_busActiveUs > 2000) {
    int avail = Serial.availableForWrite();
    int n = s_logLen < 32 ? s_logLen : 32;
    if (n > avail) n = avail;
    if (n <= 0) return;
    Serial.write((const uint8_t*)s_logBuf, n);
    memmove(s_logBuf, s_logBuf + n, (size_t)(s_logLen - n));
    s_logLen -= n;
  }
}

// non-blocking slave loop; main loop period is a few us at 240 MHz
static volatile uint32_t s_lastTicks = 0;
static volatile uint32_t s_lastTickTime = 0;
static volatile uint32_t s_lastStaleLog = 0;  // v1.12 stale-recovery log rate limit
static volatile uint32_t s_lastDeadLog = 0;   // v1.12 dead-ISR log rate limit
static volatile uint32_t s_lastStuckLog = 0;  // v1.14 stuck-LOW reset log rate limit
static void dwSlavePoll() {
  // v1.9 fix: the ISR timestamps edges with a FRESH micros(); the main
  // loop's stale `now` (captured before the ISR ran) can be a few us BEHIND
  // those timestamps, and now - stamp then underflows uint32 to ~4e9 —
  // making every "elapsed >= N" check true instantly (premature pull
  // release, spurious reset fires). Each check therefore re-captures now
  // and compares SIGNED (a few us in the future -> negative -> safe).

  // release a read-0 pull 25us after the slot start (A samples @ +13us)
  {
    uint32_t now = (uint32_t)micros();
    if (s_readPull && (int32_t)(now - s_readPullUs) >= 25) {
      s_readPull = false;
      dwRelease();
    }
  }

  // diagnostic: ISR heartbeat (detects a dead GPIO interrupt)
  {
    uint32_t now = (uint32_t)micros();
    if (s_irqTicks != s_lastTicks) {
      s_lastTicks = s_irqTicks;
      s_lastTickTime = now;
    } else if (s_state != DW_IDLE) {
      if (now - s_lastTickTime > 5000) {
        // Stale transaction: no DQ edges for 5 ms while the state machine
        // is active. A real exchange never has that gap (bit slots 65 us,
        // reset 480 us), so force back to idle: a reset is the only way a
        // transaction starts, so this cannot disturb an in-flight one.
        // (v1.12: the 500 us watchdog alone appended a log line every
        // 500 us; the 300-char buffer filled and flushLog blocked loop()
        // ~26 ms at a time — the 1 kHz square degraded to ~20 Hz, 1-Wire
        // write-slot samples were missed (1-bit misreads), and mirror
        // transitions fell through the poll window.)
        s_state = DW_IDLE;
        s_inSlot = false;
        s_fallPend = false;
        // v1.19 F1: never abandon a read-0 pull into IDLE — B would drive DQ
        // low through the master's NEXT reset and be sampled as "no device".
        s_readPull = false;
        s_masterFall = false;   // v1.22: clear the ISR arm flag too
        dwRelease();
        if (now - s_lastStaleLog > 100000) {
          // v1.20 G2: diag-ring only — this fires on every normal quiet gap
          // after a transaction (e.g. a temp conversion wait); console-log
          // volume was the flush storm's fuel. DUMP shows them when needed.
          diag("\nSTALE->IDLE ticks="); diagU(s_irqTicks);
          s_lastStaleLog = now;
        }
      } else if (now - s_lastTickTime > 500 && now - s_lastDeadLog > 100000) {
        // Genuine mid-transaction ISR stall (v1.20 G2: diag-ring only,
        // rate-limited to 100 ms so logging can never starve the loop).
        diag("\nIRQ DEAD ticks="); diagU(s_irqTicks);
        s_lastDeadLog = now;
      }
    }
  }

  // v1.22: the main-loop reset-detection block is GONE — the ISR fires
  // presence directly on the reset-release rising edge (dt >= 300us), which
  // is both earlier and immune to loop latency. Stuck-LOW recovery is the
  // stale watchdog's job (s_irqTicks frozen > 5ms -> IDLE + F1 release).

  // one fresh timestamp for the state machine; ISR-derived comparisons
  // (s_slotStart) use signed math to survive a few-us-future ISR stamp.
  uint32_t now = (uint32_t)micros();
  switch (s_state) {
    case DW_IDLE:
      // v1.22: reset detection + presence happen in the ISR (rising edge,
      // dt >= 300us); nothing to absorb here.
      break;
    case DW_PRESENCE: {
      // hold ~100us (spec 60-120us); A's sample at +70us lands inside it.
      // v1.22: presence START is ISR-exact; only the release is main-loop.
      if (now - s_presenceT0 >= 100) {
        dwRelease();
        s_state = DW_CMD;
        s_cmd = 0; s_cmdBits = 0; s_inSlot = false; s_fallPend = false;
        s_resetReleaseUs = 0;     // presence window closed
      }
      break;
    }
    // v1.22: DW_CMD / DW_ROMWRITE / DW_SPWRITE bit accumulation, dispatch
    // and completion all happen in the ISR (duration sampling on the rising
    // edge); the main loop only processes the s_evt* flags after the switch.
    case DW_OUT: {
      // read slots: bits driven by the ISR; main loop terminates the run.
      if (s_outPos >= s_outTotal && !s_readPull) {
        dwRelease();
        s_fallPend = false;
        s_inSlot = false;
        diag("E ");
        s_state = DW_IDLE;
      }
      break;
    }
    // v1.22: DW_SEARCH write-slot sampling happens in the ISR (the falling-
    // edge phase machine is unchanged); DW_RESET_WAIT is no longer entered
    // (the enum value is kept so diag state numbers stay stable).
  }

  // v1.22: ISR-completed events — logging + probe autostart HERE, AFTER the
  // switch, so a logging stall can never delay the PRESENCE release. Main-
  // loop latency is no longer timing-critical: bits are ISR-sampled with
  // hardware edge stamps, so a slow pass only delays console text.
  if (s_evtCmd) {
    s_evtCmd = false;
    logAppend("DW cmd="); logHex(s_lastCmd);
    if (s_lastCmd == 0xCC) logAppend("DW cc");
    if (s_lastCmd == 0x0F) logAppend("DW 0f");
    // diagnostic: auto-start the DQ waveform probe at the start of every
    // search (captures the full 64-pair exchange on Core 0, main loop free).
    // NOTE: must be Core 0 — this framework runs the user loop on Core 1,
    // and a priority-2 probe on Core 1 starved the priority-1 loop task
    // for the whole probe window (v1.9 freeze: mt fixed, st=4).
    if ((s_lastCmd == 0xF0 || s_lastCmd == 0x33) && !s_probeActive) {
      s_probeUs = 60000;
      s_probeActive = true;
      s_probeDone = false;
      xTaskCreatePinnedToCore(dqProbeTask, "dqprobe", 2048, NULL, 2, NULL, 0);
    }
  }
  if (s_evtPresence) { s_evtPresence = false; logAppend("DW presence"); }
  if (s_evtMatch) {
    s_evtMatch = false;
    logAppend(s_matchOk ? "DW matchROM OK" : "DW matchROM no-match");
  }
  if (s_evtSpad) {
    s_evtSpad = false;
    logAppend("DW spad written: ");
    for (int i = 0; i < 8; i++) logHex(s_spwBytes[i]);
  }
  if (s_evtSearchDone) { s_evtSearchDone = false; logAppend("DW search done"); }
}

// ---- crc8 (DS18B20, poly 0x8C, LSB-first) ----
// v1.22: parameter is const volatile* — callers pass the volatile accumulators
// (s_spad / s_spwBytes) directly; qualifier-adding is implicit for all others.
static uint8_t crc8(const volatile uint8_t* d, uint8_t n) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t b = d[i];
    for (int k = 0; k < 8; k++) {
      if ((crc ^ b) & 0x01) crc = (crc >> 1) ^ 0x8C; else crc >>= 1;
      b >>= 1;
    }
  }
  return crc;
}

// ---- I2C master helpers (v1.17) ----
static void onI2cReceive(int count);   // fwd (defined below)
static void onI2cRequest(void);        // fwd (defined below)
// Token parse: 0x-prefixed = hex, bare numeric = decimal (A's parser convention).
static int bpTok(const String& t) {
  if (t.startsWith("0x") || t.startsWith("0X")) return (int)strtol(t.c_str(), nullptr, 16);
  return t.toInt();
}
// End the 0x50 slave, re-init on the same pins (8/9) as master @100 kHz.
static void i2cBeginMaster() {
  Wire.end();
  Wire.begin(I2C_SDA, I2C_SCL, 100000);
}
// Restore the 0x50 slave (callbacks survive end/begin; re-register defensively).
static void i2cRestoreSlave() {
  Wire.end();
  Wire.begin(SLAVE_ADDR, I2C_SDA, I2C_SCL, 400000);
  Wire.onReceive(onI2cReceive);
  Wire.onRequest(onI2cRequest);
}
// Split `line` from `off` into up to `max` space-separated tokens.
static int bpTokens(const String& line, int off, String* toks, int max) {
  String rest = line.substring(off);
  int skip = 0;  // tolerate a leading space (command + separator)
  while (rest.length() > (uint32_t)skip && rest[skip] == ' ') skip++;
  rest = rest.substring(skip);
  int nt = 0;
  int pos = rest.indexOf(' ');
  while (nt < max && pos >= 0) {
    toks[nt++] = rest.substring(0, pos);
    rest = rest.substring(pos + 1);
    pos = rest.indexOf(' ');
  }
  if (nt < max && rest.length() > 0) toks[nt++] = rest;
  return nt;
}

// ---- I2C slave (register pointer protocol; deferred log) ----
static void onI2cReceive(int count) {
  logAppend("I2C rx n="); logUint((uint32_t)count);
  for (int i = 0; i < count; i++) {
    uint8_t b = (uint8_t)Wire.read();
    logAppend(" "); logHex(b);
    if (i == 0) s_regPtr = b & 0x0F;
    else regs[(s_regPtr + (i - 1)) & 0x0F] = b;
  }
}
static void onI2cRequest() {
  logAppend("I2C req ptr="); logUint(s_regPtr & 0x0F);
  Wire.write(regs[s_regPtr & 0x0F]);
}

// ---- UART1 line handling (control from board A) ----
static void handleUartLine(String line) {
  if (line == "GPIO") {
    u1.end();
    s_mirror = true;
    s_square = false;
    pinMode(MIRROR_IN, INPUT_PULLUP);  // v1.15
    pinMode(MIRROR_OUT, OUTPUT);
    digitalWrite(MIRROR_OUT, LOW);
    logAppend("MODE=GPIO (mirror in=10 -> out=15)");
  } else if (line == "MODE") {
    logAppend(s_mirror ? "MODE=GPIO" : "MODE=UART");
  } else if (line == "PING") {
    // v1.21 H2: 1 ms-granular spacing, aborting on any 1-Wire activity.
    // The old delay(50) bursts were uninterruptible: a transaction starting
    // mid-burst found B deaf until the burst ended (present=False, v1.20
    // field test). Abort reuses the ISR-set s_fallPend / s_state — no new
    // symbols. Battery UART steps run with DW idle -> full bursts.
    for (int i = 0; i < 10 && !(s_fallPend || s_state != DW_IDLE); i++) {
      u1.println("PONG");
      for (int ms = 0; ms < 50 && !(s_fallPend || s_state != DW_IDLE); ms++) delay(1);
    }
    logAppend("UART tx PONG x10");
  } else {
    for (int i = 0; i < 3 && !(s_fallPend || s_state != DW_IDLE); i++) {
      u1.println("ECHO:" + line);
      for (int ms = 0; ms < 50 && !(s_fallPend || s_state != DW_IDLE); ms++) delay(1);
    }
    logAppend("UART tx ECHO x3");
  }
}
static void pollUart() {
  // v1.19 F4: never service UART1 during an active 1-Wire transaction —
  // handleUartLine's ECHO/PONG paths block 150-500 ms (delay(50) x N) and
  // the 200 us read budget alone can push a write-slot sample out of its
  // window. Lines arriving mid-transaction are dropped; the master retries
  // at a higher layer. Battery/MCP UART steps run with DW idle, unaffected.
  if (s_state != DW_IDLE) return;
  if (s_mirror || u1.available() == 0) return;
  // v1.9: static buffer + strict 200us budget. The old String-per-byte form
  // (heap churn + millis-based 50ms budget) blocked the main loop for ms
  // during 1-Wire transactions and broke search write-slot sampling.
  static char buf[128];
  int n = 0;
  uint32_t t0 = (uint32_t)micros();
  while (u1.available() > 0 && n < 127) {
    char c = (char)u1.read();
    if (c == '\n') break;
    if (c == '\r') continue;
    buf[n++] = c;
    if ((uint32_t)micros() - t0 > 200) break;
  }
  if (n > 0) {
    buf[n] = 0;
    String line(buf);
    logAppend("UART rx "); logAppend(line.c_str());
    handleUartLine(line);
  }
}

// ---- SPI slave role (v1.25): console-activated; mutually exclusive with ----
// ---- 1-Wire (GPIO11) + mirror-in (GPIO10) -- see the v1.25 header notes. ----
static const uint8_t SPI_CS = 10;
static const uint8_t SPI_SCK = 12;
static const uint8_t SPI_MISO = 13;
static const uint8_t SPI_MOSI = 11;
static const uint32_t SPI_ARM_MS = 500;        // bounded arming window (ms)
static const uint32_t SPI_INIT_SETTLE_MS = 20; // post-begin task settle (ms)
static const uint32_t SPI_END_SETTLE_MS = 20;  // post-end cleanup settle (ms)
static ESP32SPISlave spiSlave;
static bool s_spiOn = false;   // loop-context only; never ISR-touched
static uint8_t s_spiTx[4];     // response preset (tx_buffer of every arming)
static uint8_t s_spiRx[4];     // received word (rx_buffer; the library task
                               // writes it on completion, harvest reads it
                               // after the result-queue handoff -- the FreeRTOS
                               // queue ops order the write before the read)

// Prototype semantics verbatim: tx[0] = 0xFF (cmd-phase MISO the master
// ignores while writing); RDID 0x9F -> 12 34 56, anything else -> zeros.
// 1-round lag: this sets the response for the NEXT armed transaction.
static void spiPresetResponse(uint8_t cmd) {
  s_spiTx[0] = 0xFF;
  if (cmd == 0x9F) {
    s_spiTx[1] = 0x12; s_spiTx[2] = 0x34; s_spiTx[3] = 0x56;
  } else {
    s_spiTx[1] = 0x00; s_spiTx[2] = 0x00; s_spiTx[3] = 0x00;
  }
}

// Restore DW + mirror-in to their post-setup state. Shared by spiRoleOff and
// the spiRoleOn failure path. MIRROR_OUT/u1/square are untouched (pin 15 is
// not an SPI pin); the mirror-active UART1 restore happens in spiRoleOn's
// suspend step instead.
static void spiRestoreRoles() {
  // 1-Wire: open drain (OUTEN off, data 1, pull-up on) + ISR re-enabled.
  pinMode(DW_PIN, OUTPUT);
  GPIO.out_w1ts    = (1u << DW_PIN);
  GPIO.enable_w1tc = (1u << DW_PIN);
  gpio_ll_pullup_en(&GPIO, DW_PIN);
  // Defensive re-set of the setup() value (the SPI window must not have
  // disturbed the pin-mux interrupt config).
  GPIO.pin[DW_PIN].int_type = GPIO_INTR_ANYEDGE;
  GPIO.pin[DW_PIN].int_ena  = 1;
  GPIO.status_w1tc = (1u << DW_PIN);   // clear anything pending from the window
  // Mirror-in: INPUT_PULLUP (matches setup()).
  pinMode(MIRROR_IN, INPUT_PULLUP);
}

// Suspend DW + mirror-in, then begin the FSPI slave. Returns false when the
// library task cannot be created (roles are restored before returning).
static bool spiRoleOn() {
  if (s_spiOn) return true;   // caller guards; idempotent
  // a. Suspend 1-Wire (pin 11 = SPI MOSI): ISR off FIRST, then force idle.
  //    An ISR already in flight when int_ena clears could write state after
  //    the force (us-scale window; the bus is idle during battery SPI steps);
  //    dwSlavePoll's stale watchdog self-heals any residue.
  GPIO.pin[DW_PIN].int_ena = 0;
  s_state = DW_IDLE;
  s_readPull = false;
  s_masterFall = false;
  dwRelease();
  gpio_ll_pullup_dis(&GPIO, DW_PIN);
  // b. Suspend mirror-in (pin 10 = SPI CS). If the mirror was active, restore
  //    UART1 first (the console "UART" command's pattern: pin 15 back to TX).
  if (s_mirror) {
    s_mirror = false;
    digitalWrite(MIRROR_OUT, LOW);
    u1.begin(115200, SERIAL_8N1, U1_RX, U1_TX);
  }
  gpio_ll_pullup_dis(&GPIO, MIRROR_IN);
  // c. Begin the FSPI slave (task + driver init happen inside the library).
  spiSlave.setQueueSize(1);
  spiSlave.setDataMode(SPI_MODE0);
  if (!spiSlave.begin(FSPI, SPI_SCK, SPI_MISO, SPI_MOSI, SPI_CS)) {
    spiRestoreRoles();
    return false;
  }
  // d. Settle: the priority-5 library task creates the queues (trigger() peeks
  //    the in-flight mailbox); 20 ms guarantees they exist before the first
  //    spiServicePoll re-arm.
  vTaskDelay(pdMS_TO_TICKS(SPI_INIT_SETTLE_MS));
  // e. RDID default preset; role active.
  memset(s_spiTx, 0, sizeof(s_spiTx));
  memset(s_spiRx, 0, sizeof(s_spiRx));
  spiPresetResponse(0x9F);
  s_spiOn = true;
  return true;
}

// Stop the role: end() the library task (bounded arming keeps it responsive:
// the task checks the end notification after every <=SPI_ARM_MS cycle), settle
// for the end()-timeout/cleanup race, then restore DW + mirror-in.
static void spiRoleOff() {
  if (!s_spiOn) return;
  s_spiOn = false;
  spiSlave.end();
  vTaskDelay(pdMS_TO_TICKS(SPI_END_SETTLE_MS));
  spiRestoreRoles();
}

// Main-loop service (never blocks): harvest completed words, then re-arm.
// n == 0 from numBytesReceived() is the arming-timeout result (idle gap) --
// ignored. Phantom words (CS floating) harvest like any word: cmd=0x00 ->
// preset zeros, exactly what the lag-exact battery assertions expect.
static void spiServicePoll() {
  if (!s_spiOn) return;
  while (spiSlave.numTransactionsCompleted() > 0) {
    size_t n = spiSlave.numBytesReceived();
    if (n > 0) spiPresetResponse(s_spiRx[0]);
  }
  if (spiSlave.numTransactionsInFlight() == 0) {
    spiSlave.queue(s_spiTx, s_spiRx, 4);
    spiSlave.trigger(SPI_ARM_MS);
  }
}

// ---- console (CH340 UART0) control: SQUARE / STOP / GPIO / AUDIT ----
static bool s_audit = false;
static uint32_t s_auditEnd = 0;
static uint32_t s_auditTick = 0;
static uint32_t s_auditTrans[6] = {0};
static int s_auditLast[6] = {0, 0, 0, 0, 0, 0};
static const int auditPins[6] = {4, 8, 9, 10, 11, 15};

static void auditStart(uint32_t secs) {
  s_audit = true;
  s_auditEnd = millis() + secs * 1000UL;
  s_auditTick = 0;
  memset(s_auditTrans, 0, sizeof(s_auditTrans));
  for (int i = 0; i < 6; i++) s_auditLast[i] = digitalRead(auditPins[i]);
  logAppend("AUDIT start");
}

static void pollAudit() {
  if (!s_audit) return;
  uint32_t now = millis();
  if (now >= s_auditEnd) {
    s_audit = false;
    char line[80]; int n = 0;
    const char* head = "AUDIT end: ";
    while (*head && n < 76) line[n++] = *head++;
    for (int i = 0; i < 6; i++) {
      int p = auditPins[i];
      int v = (int)s_auditTrans[i];
      if (n < 76) line[n++] = ' ';
      if (n < 76) line[n++] = 'p';
      if (n < 76) line[n++] = (char)('0' + (p / 10));
      if (n < 76) line[n++] = (char)('0' + (p % 10));
      if (n < 76) line[n++] = '=';
      if (n < 76) line[n++] = (char)('0' + v);
    }
    line[n] = 0;
    logAppend(line);
    return;
  }
  if (now - s_auditTick >= 50) {
    s_auditTick = now;
    for (int i = 0; i < 6; i++) {
      int p = auditPins[i];
      int v = digitalRead(p);
      if (v != s_auditLast[i]) { s_auditLast[i] = v; s_auditTrans[i]++; }
    }
  }
}

static void pollConsole() {
  // v1.10: retain the command buffer across calls and process ONLY on EOL.
  // The old version reset n each call, so a command arriving across several
  // 200us budget windows was split and the first fragment was executed
  // prematurely (DQPROBE 120000 -> "DQPROBE 12" + "000").
  static char buf[64];
  static int n = 0;
  uint32_t t0 = (uint32_t)micros();
  bool eol = false;
  while (Serial.available() > 0 && n < 63) {
    char c = (char)Serial.read();
    if (c == '\n') { eol = true; break; }
    if (c == '\r') { eol = true; continue; }
    buf[n++] = c;
    if ((uint32_t)micros() - t0 > 200) break;
  }
  if (n >= 63) { n = 0; return; }  // command too long: drop it
  if (!eol) return;                 // still accumulating; process on EOL
  buf[n] = 0;
  n = 0;
  String line(buf);
  if (line == "SQUARE") {
    u1.end();  // frees pin 15 from UART1 TX so it can be GPIO-driven
    s_square = true;
    s_mirror = false;
    s_sqLast = (uint32_t)micros();
    s_sqHi = false;
    pinMode(MIRROR_OUT, OUTPUT);
    digitalWrite(MIRROR_OUT, LOW);
    logAppend("SQUARE 1kHz on 15 (u1 ended)");
  } else if (line == "STOP") {
    s_square = false;
    digitalWrite(MIRROR_OUT, LOW);
    u1.begin(115200, SERIAL_8N1, U1_RX, U1_TX);  // restore UART1
    logAppend("STOP (out=15 low, u1 restored)");
  } else if (line == "UART") {
    // Release GPIO mirror: pin 15 is wired to A's UART RX (GPIO 44);
    // mirror mode holds it LOW (A's UART1 RX reads a 0x00 stream).
    s_mirror = false;
    s_square = false;
    digitalWrite(MIRROR_OUT, LOW);
    u1.begin(115200, SERIAL_8N1, U1_RX, U1_TX);  // pin 15 back to UART1 TX
    logAppend("MODE=UART (pin15 restored to UART1 TX)");
  } else if (line == "GPIO") {
    u1.end();
    s_mirror = true;
    s_square = false;
    pinMode(MIRROR_IN, INPUT_PULLUP);  // v1.15
    pinMode(MIRROR_OUT, OUTPUT);
    digitalWrite(MIRROR_OUT, LOW);
    logAppend("MODE=GPIO (mirror in=10 -> out=15)");
  } else if (line.startsWith("AUDIT")) {
    uint32_t secs = 3;
    if (line.length() > 6) secs = line.substring(6).toInt();
    if (secs < 1) secs = 1;
    if (secs > 30) secs = 30;
    auditStart(secs);
  } else if (line.startsWith("MEASURE")) {
    // v1.16 bounded pin-frequency/duty measurement: MEASURE <pin> [ms]
    // Reads the pin (plain input) over ms (100..5000, default 2000),
    // counts rising/falling edges + cumulative HIGH time, then reports one
    // parse-friendly line and returns to the prompt (no state change).
    int pin = 10;
    uint32_t ms = 2000;
    String rest = line.substring(8);
    int sp = rest.indexOf(' ');
    String pinTok = (sp >= 0) ? rest.substring(0, sp) : rest;
    if (pinTok.length() > 0) pin = pinTok.toInt();
    if (sp >= 0) {
      String msTok = rest.substring(sp + 1);
      if (msTok.length() > 0) ms = msTok.toInt();
    }
    if (pin < 0 || pin > 48) { Serial.println("MEASURE: bad pin"); return; }
    if (ms < 100) ms = 100;
    if (ms > 5000) ms = 5000;
    pinMode(pin, INPUT_PULLUP);
    uint32_t rising = 0, falling = 0, hiTime = 0, hiStart = 0;
    int last = digitalRead(pin);
    if (last == 1) hiStart = (uint32_t)micros();
    uint32_t t0 = (uint32_t)micros();
    uint32_t tEnd = t0 + ms * 1000UL;
    while ((uint32_t)micros() < tEnd) {
      int cur = digitalRead(pin);
      if (cur != last) {
        uint32_t now = (uint32_t)micros();
        if (cur == 1) { rising++; hiStart = now; }
        else { falling++; if (hiStart) hiTime += (now - hiStart); hiStart = 0; }
        last = cur;
      }
    }
    if (last == 1 && hiStart) hiTime += ((uint32_t)micros() - hiStart);
    float freq = ((rising + falling) / 2.0f) / (ms / 1000.0f);
    float duty = (hiTime / (float)(ms * 1000UL)) * 100.0f;
    char mbuf[96];
    snprintf(mbuf, sizeof(mbuf), "MEASURE pin=%d rising=%lu falling=%lu freq=%.0fHz duty=%.1f%%",
             pin, (unsigned long)rising, (unsigned long)falling, freq, duty);
    Serial.println(mbuf);
  } else if (line.startsWith("IWRITE")) {
    // v1.17 I2C master write: IWRITE <addr> <b1..b8>. Temporarily ends the
    // 0x50 slave, master-transfers on the same pins (8/9 @100 kHz), restores
    // the slave, and reports one line.
    String toks[10];
    int nt = bpTokens(line, 7, toks, 10);
    if (nt < 2) { Serial.println("IWRITE: bad args"); return; }
    int addr = bpTok(toks[0]);
    uint8_t bytes[8];
    int nb = 0;
    for (int i = 1; i < nt && nb < 8; i++) bytes[nb++] = (uint8_t)bpTok(toks[i]);
    if (addr < 0x08 || addr > 0x77 || nb < 1) { Serial.println("IWRITE: bad args"); return; }
    i2cBeginMaster();
    Wire.beginTransmission(addr);
    for (int i = 0; i < nb; i++) Wire.write(bytes[i]);
    uint8_t err = Wire.endTransmission();
    i2cRestoreSlave();
    char ib[48];
    snprintf(ib, sizeof(ib), "IWRITE 0x%02X: %d bytes %s", addr, nb, err == 0 ? "ACK" : "NACK");
    Serial.println(ib);
  } else if (line.startsWith("IREAD")) {
    // v1.17 I2C master read: IREAD <addr> <n> (n 1..16).
    String toks[4];
    int nt = bpTokens(line, 6, toks, 4);
    if (nt < 2) { Serial.println("IREAD: bad args"); return; }
    int addr = bpTok(toks[0]);
    int n = bpTok(toks[1]);
    if (addr < 0x08 || addr > 0x77 || n < 1) { Serial.println("IREAD: bad args"); return; }
    if (n > 16) n = 16;
    i2cBeginMaster();
    uint8_t got = (uint8_t)Wire.requestFrom(addr, n);
    String hexs;
    for (int i = 0; i < got; i++) {
      uint8_t b = (uint8_t)Wire.read();
      char hb[3];
      snprintf(hb, sizeof(hb), "%02X", b);
      hexs += hb;
    }
    i2cRestoreSlave();
    char ir[72];
    snprintf(ir, sizeof(ir), "IREAD 0x%02X: %d bytes %s", addr, got, hexs.c_str());
    Serial.println(ir);
  } else if (line == "DUMP") {
    int len = s_diagLen;
    if (len == 0) {
      Serial.println("DUMP: (empty)");
    } else {
      Serial.println("DUMP:");
      Serial.write(s_diag, len);
      Serial.println();
      s_diagLen = 0;
    }
  } else if (line == "LDUMP") {
    // flush the deferred 1-Wire log buffer regardless of idle state
    Serial.println("LDUMP:");
    if (s_logLen == 0) Serial.println("(empty)");
    else Serial.write(s_logBuf, s_logLen);
    s_logLen = 0;
  } else if (line.startsWith("DQPROBE")) {
    // Core-1 waveform capture: records every DQ level change with a us
    // offset. Main loop stays free so 1-Wire timing is unaffected.
    uint32_t us = 20000;
    if (line.length() > 8) us = line.substring(8).toInt();
    if (us < 100) us = 100;
    if (us > 500000) us = 500000;
    if (s_probeActive) {
      Serial.println("DQPROBE: already running");
    } else {
      s_probeUs = us;
      s_probeActive = true;
      s_probeDone = false;
      xTaskCreatePinnedToCore(dqProbeTask, "dqprobe", 2048, NULL, 2, NULL, 0);
      Serial.println("DQPROBE: started");
    }
  } else if (line == "WFDUMP") {
    // print the dedicated waveform buffer (t_us level), one transition per line
    Serial.println("WFDUMP:");
    uint16_t n = s_wfLen;
    Serial.print("nt="); Serial.println((int)n);
    for (uint16_t i = 0; i < n; i++) {
      uint32_t t = (uint32_t)s_wf[i * 3] | ((uint32_t)s_wf[i * 3 + 1] << 8);
      Serial.print(t); Serial.print(' '); Serial.println((int)s_wf[i * 3 + 2]);
    }
  } else if (line.startsWith("RIGAP")) {
    // v1.23 Wi-Fi AP role (plan §13): RIGAP on <ssid> <pass> / RIGAP off.
    // B hosts a throwaway-password softAP so A's STA can join for the
    // credential-free r4/r5 uplink tests. The password is NEVER printed
    // (confirm strings carry ssid/ip/heap only). Console line cap is 63
    // chars: "RIGAP on " + ssid + " " + pass must fit (battery fixture = 36).
    String toks[4];
    int nt = bpTokens(line, 6, toks, 4);
    if (nt < 1) { Serial.println("RIGAP: bad args"); return; }
    String op = toks[0];
    if (op == "off") {
      if (!s_rigapOn) { Serial.println("RIGAP: not on"); return; }
      WiFi.softAPdisconnect(true);
      WiFi.mode(WIFI_OFF);
      s_rigapOn = false;
      Serial.println("RIGAP: off");
    } else if (op == "on") {
      if (nt < 3) { Serial.println("RIGAP: bad args"); return; }
      String ssid = toks[1];
      String pass = toks[2];
      if (ssid.length() < 1 || ssid.length() > 32) { Serial.println("RIGAP: bad ssid"); return; }
      if (pass.length() < 8 || pass.length() > 63) { Serial.println("RIGAP: bad pass (8-63 for WPA2)"); return; }
      if (s_rigapOn) WiFi.softAPdisconnect(true);  // idempotent restart
      WiFi.mode(WIFI_AP);
      // v1.24 (plan §13.8 D5): subnet separation -- A's own AP runs at the
      // firmware default 192.168.4.1 and leaves a poisoned 192.168.4.0/24
      // route/netif state in lwIP after `ap stop` (the "ghost": join+DHCP
      // still work, unicast ICMP to the gateway dies 0/3 time -1 ms).
      // Putting B's softAP on 192.168.5.0/24 removes any route overlap, so
      // the ghost cannot poison the uplink regardless of A's session state.
      WiFi.softAPConfig(IPAddress(192, 168, 5, 1), IPAddress(192, 168, 5, 1),
                        IPAddress(255, 255, 255, 0));
      if (!WiFi.softAP(ssid.c_str(), pass.c_str())) { Serial.println("RIGAP: on failed"); return; }
      s_rigapOn = true;
      char rb[96];
      snprintf(rb, sizeof(rb), "RIGAP: on ssid=%s ip=%s heap=%lu",
               ssid.c_str(), WiFi.softAPIP().toString().c_str(),
               (unsigned long)ESP.getFreeHeap());
      Serial.println(rb);
    } else {
      Serial.println("RIGAP: bad args");
    }
  } else if (line.startsWith("SPI")) {
    // v1.25 SPI slave role: "SPI on" / "SPI off" (no arguments; extra tokens
    // ignored). Confirms carry the pin map only -- no credentials involved.
    String toks[2];
    int nt = bpTokens(line, 3, toks, 2);
    if (nt < 1) { Serial.println("SPI: bad args"); return; }
    String op = toks[0];
    if (op == "off") {
      if (!s_spiOn) { Serial.println("SPI: not on"); return; }
      spiRoleOff();
      Serial.println("SPI: off");
    } else if (op == "on") {
      if (s_spiOn) { Serial.println("SPI: already on"); return; }
      if (!spiRoleOn()) { Serial.println("SPI: on failed"); return; }
      Serial.printf("SPI: on cs=%d sck=%d miso=%d mosi=%d\n",
                    SPI_CS, SPI_SCK, SPI_MISO, SPI_MOSI);
    } else {
      Serial.println("SPI: bad args");
    }
  }
}

// ---- GPIO mirror ----
static void pollMirror() {
  if (!s_mirror || s_square) return;
  static int last = -1;
  int v = digitalRead(MIRROR_IN);
  if (v != last) {
    last = v;
    digitalWrite(MIRROR_OUT, v ? HIGH : LOW);
    s_lastT = millis();
    logAppend("MIRROR in="); logUint((uint32_t)v);
  }
}

// ---- setup / loop ----
void setup() {
  Serial.begin(115200);
  memset(regs, 0, sizeof(regs));
  s_rom[7] = crc8(s_rom, 7);
  s_spad[6] = crc8(s_spad, 6);   // DS18B20-style
  s_spad[7] = crc8(s_spad, 7);   // A's 0xAA read check: crc8(0..6) == byte 7
  s_spad[8] = crc8(s_spad, 8);   // A's 0xBE read check: crc8(0..7) == byte 8

  // 1-Wire DQ: open drain (OUTEN off, pull-up on, input readable)
  pinMode(DW_PIN, OUTPUT);
  GPIO.out_w1ts    = (1u << DW_PIN);   // data 1
  GPIO.enable_w1tc = (1u << DW_PIN);   // OUTEN 0 -> floats high via pull-up
  gpio_ll_pullup_en(&GPIO, DW_PIN);    // internal pull-up (S3 pin-mux register)

  // Raw GPIO interrupt wiring — driver bypass (v1.7):
  //  - the driver's gpio_isr_register funnels registration through Core 1's
  //    ipc task (2 KB stack) -> stack-canary overflow (ipc1 crash, v1.4/v1.6);
  //  - the driver edge path (ESP_INTR_FLAG_EDGE) never delivered pin-11 edges
  //    in testing (ISR never entered).
  // S3 registers (per esp-idf S3 HAL): pins 0-31 share ETS_GPIO_INTR_SOURCE;
  // per-pin int_type + int_ena = BIT(0) (pro/app share one enable bit);
  // edge status latches in pcpu_int, cleared via status_w1tc.
  // esp_intr_alloc on the calling core (Core 0 / loopTask) -> no IPC at all.
  // v1.22: ANYEDGE — duration sampling needs BOTH edges (write-1 ~10us low
  // vs write-0 ~65us low vs reset 480us is decoded at the rising edge from
  // hardware stamps; the old +20/+30us main-loop level sampling lost bits
  // whenever the loop stalled past the slot window).
  GPIO.pin[DW_PIN].int_type = GPIO_INTR_ANYEDGE;
  GPIO.pin[DW_PIN].int_ena  = 1;              // GPIO_LL_INTR_ENA = BIT(0)
  GPIO.status_w1tc = (1u << DW_PIN);          // clear any pending status
  static intr_handle_t s_dwIntr = NULL;
  esp_err_t dwErr = esp_intr_alloc(ETS_GPIO_INTR_SOURCE, ESP_INTR_FLAG_LOWMED,
                                   dwGpioIsr, NULL, &s_dwIntr);
  if (dwErr != ESP_OK) Serial.printf("DW isr alloc failed: %d\n", dwErr);

  u1.begin(115200, SERIAL_8N1, U1_RX, U1_TX);
  // v1.21 H1: internal pull-up on UART1 RX (pin 4), AFTER u1.begin so the
  // direct register write wins over core init. The wire to A's GPIO43 floats
  // whenever A is not in uart mode; without this the RX is a noise antenna
  // (~17-51 garbage lines/s observed -> blocking ECHO storms -> late 1-Wire
  // presence). Driven signals (A's UART TX) override the ~45k pull-up. The
  // pull-up lives in the IO-MUX register and survives the console STOP/UART
  // re-begins, so one call here covers the whole session.
  gpio_ll_pullup_en(&GPIO, U1_RX);
  // NOTE: pin 15 (MIRROR_OUT) is owned by u1 (UART1 TX) from here on.
  // Do NOT pinMode/digitalWrite it in setup — that would not re-route the
  // GPIO matrix away from UART1 TX (v1.2 bug: pin stuck at UART idle level).

  // v1.6: 4-arg begin = I2C SLAVE at 0x50 (v1.5 used the master form).
  Wire.begin(SLAVE_ADDR, I2C_SDA, I2C_SCL, 400000);
  Wire.onReceive(onI2cReceive);
  Wire.onRequest(onI2cRequest);

  pinMode(MIRROR_IN, INPUT_PULLUP);  // v1.15

  delay(5);
  Serial.printf("DQ idle level: %d (expect 1 = pull-up OK)\n", dwLevel());

  Serial.println("RIG-RESPONDER v1.25 up");
  Serial.printf("ROM:");
  for (int i = 0; i < 8; i++) Serial.printf(" %02X", s_rom[i]);
  Serial.println();
  Serial.printf("SPAD:");
  for (int i = 0; i < 9; i++) Serial.printf(" %02X", s_spad[i]);
  Serial.println();
  Serial.println("I2C slave SDA=8 SCL=9 @0x50; DQ=11 (open-drain ISR); UART1 RX=4 TX=15; MIRROR in=10 out=15; console: SQUARE/STOP/GPIO/UART/AUDIT n");
}

void loop() {
  s_mainTicks++;
  if ((s_mainTicks & 0xFF) == 0) s_mainCore = (uint32_t)xTaskGetCoreID(xTaskGetCurrentTaskHandle());
  s_loopStage = 0;
  if (s_square) {
    uint32_t now = (uint32_t)micros();
    if (now - s_sqLast >= 500) {   // 1 kHz: 500 us per half-cycle
      s_sqLast = now;
      s_sqHi = !s_sqHi;
      digitalWrite(MIRROR_OUT, s_sqHi ? HIGH : LOW);
    }
  }
  // 1-Wire state machine FIRST: write-slot sampling is latency-critical
  // (sample @ +30us of a 65us slot). Running it after pollUart/pollConsole
  // delayed the sample past the slot, misreading consecutive write bytes
  // as HIGH (write-sp / scan failures).
  dwSlavePoll();
  spiServicePoll();   // v1.25: harvest/re-arm the SPI slave role (no-op when off)
  s_loopStage = 1;
  pollUart();
  s_loopStage = 2;
  pollConsole();
  s_loopStage = 3;
  pollMirror();
  s_loopStage = 4;
  pollAudit();
  s_loopStage = 5;
  flushLog();
  s_loopStage = 6;
  if (s_probeDone && !s_probeActive) {
    s_probeDone = false;
    Serial.println("DQPROBE: done");
  }
  s_loopStage = 7;
}
