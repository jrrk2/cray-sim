// SPDX-License-Identifier: MIT
//
// The IOS device processor's program (rtl/ios_ctl.sv): the devices behind the IOPs' firmware
// channels (rtl/iop/iop_fwdev.sv), with an SD card as their media.
//
// It is the simulator's Peripheral Expander (simulator/sim_lib/iop_expander.cpp, IopChannelExp_c)
// and the devices on it: the tape (IopExpTape_c on TapFile_c), the Ampex DM980 disk, the printer
// (to the debug line), the clock, and dummy devices; and the BIOP's DD-29 disks (iop_disk.cpp,
// IopDiskDD29_c).  Each function follows its C++ counterpart
// statement by statement; where the simulator asserts, this program says what went wrong on the
// debug line and stops answering (the IOP then waits for ever on that I/O instruction).
//
// The card (tools/mksd.py makes it from a simulator configuration):
//   block 0      an MBR: a device's medium in each partition; past three media, the fourth
//                partition is an extended one and the rest are its logical partitions (5, 6, ...)
//   block 1      the device table: "CRAYIOS1", then which expander, and its devices (see dev_t)
//   partitions   a tape (.tap: records with their lengths before and after, a zero length a tape
//                mark; the configuration's pokes already applied) or a disk image
// No card, or no table: the expander is there with no devices on it.
//
// The SD card's driver is z86_pc's VC707 board controller's (boards/vc707/bmc/main.c), which is
// legend64's monitor's (sw/sd.c) for lowRISC's SD host.
#include <stdint.h>

#define SDR(n)     (*(volatile uint32_t *)(0x20000000u + 8u * (n)))   // the SD host's registers
#define SDBUF(i)   (*(volatile uint32_t *)(0x20004000u + 4u * (i)))   // its buffer, 32 bits at a time
#define STATUS     (*(volatile uint32_t *)0x30000000u)
#define CYCLES     (*(volatile uint32_t *)0x30000004u)
#define CLK_HZ     (*(volatile uint32_t *)0x30000008u)
#define DEBUG_CH   (*(volatile uint32_t *)0x30000010u)
#define SIM        (*(volatile uint32_t *)0x30000014u)
#define MB(n)      (*(volatile uint32_t *)(0x40000000u + 4u * (n)))   // the IOP mailbox (iop_fwdev)

enum { MB_REQ, MB_REQ_DATA, MB_ANSWER, MB_LINES, MB_MC, MB_DMA_ADDR, MB_DMA, MB_PRESENT };
// STATUS: bit 31 running, 30 a card, 29 a device table, 28 stopped on an error, 27 ready (the
// channels are there: the IOS may deadstart); 15:0 requests served / 256
enum { ST_RUN = 1u << 31, ST_CARD = 1u << 30, ST_TABLE = 1u << 29, ST_FATAL = 1u << 28, ST_READY = 1u << 27 };

// ---------------------------------------------------------------- small things
static void putch(char c) { DEBUG_CH = (uint8_t)c; }
static void puts_(const char *s) { while (*s) { if (*s == '\n') putch('\r'); putch(*s++); } }
static void puthex(uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) putch("0123456789abcdef"[(v >> (4 * i)) & 15]); }
static void putoct(uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) putch('0' + ((v >> (3 * i)) & 7)); }
static void putdec(uint32_t v) { char b[12]; int i = 0; do { b[i++] = '0' + v % 10; v /= 10; } while (v); while (i) putch(b[--i]); }
static uint32_t status_word;
static void fatal(const char *what, uint32_t a, uint32_t b) {
  puts_("\nIOS-FW STOP: "); puts_(what); puts_(" ("); putoct(a, 6); putch(' '); putoct(b, 6); puts_(")\n");
  STATUS = status_word | ST_FATAL;
  for (;;) ;
}
#define ASSERT(c, what, a, b) do { if (!(c)) fatal(what, (a), (b)); } while (0)
static void wait_ms(uint32_t ms) {
  if (SIM) return;
  uint32_t per = CLK_HZ / 1000, t0 = CYCLES;
  while (CYCLES - t0 < ms * per) ;
}

// ---------------------------------------------------------------- the SD card (z86_pc bmc/main.c)
enum { lsd_align, lsd_div, lsd_arg, lsd_cmd, lsd_setting, lsd_start, lsd_reset, lsd_blkcnt, lsd_blksize, lsd_timeout,
       lsd_dma, lsd_irq_en, lsd_led = 15 };
enum { lsd_resp0, lsd_resp1, lsd_resp2, lsd_resp3, lsd_wait, lsd_status, lsd_packet0, lsd_packet1, lsd_data_wait,
       lsd_trans_cnt, lsd_detect = 12 };
enum { LSD_NONE = 0, LSD_SHORT = 1, LSD_LONG = 3, LSD_DATA = 4, LSD_WRITE = 8, LSD_READ = 0x10, LSD_WIDE = 0x20 };
enum { LSD_ST_DATA_CRC_OK = 1 << 5, LSD_ST_CRC_OK = 1 << 6, LSD_ST_CMD_END = 1 << 8, LSD_ST_DATA_END = 1 << 10 };
#define SD_FAST_HZ 6250000

static uint32_t sd_hc, sd_rca, sd_wide, sd_tmo_clocks, sd_blocks, sd_r[4];
#define SD_RSP (sd_r[0])

static uint32_t sd_clock(uint32_t hz) {
  uint32_t clk = CLK_HZ;
  uint32_t n = (clk + 2 * hz - 1) / (2 * hz);
  n = n ? n - 1 : 0; if (n > 255) n = 255;
  SDR(lsd_div) = n;
  sd_tmo_clocks = clk / (2 * (n + 1)) / 2;      // half a second of SD clocks
  return clk / (2 * (n + 1));
}
static void sd_idle(void) { SDR(lsd_reset) = 5; SDR(lsd_start) = 0; SDR(lsd_reset) = 7; }

// 0, or what went wrong: 1 no answer, 2 the answer's CRC, 0x10 the data did not end, 0x20 the
// data's CRC, 0x40 the card refused a written block
static int sd_cmd(uint32_t cmd, uint32_t arg, uint32_t how, uint32_t blocks, uint32_t blksize) {
  int e = 0;
  uint32_t st = 0, t0, sec = CLK_HZ;
  SDR(lsd_start) = 0;
  for (t0 = CYCLES; SDR(lsd_status) & LSD_ST_CMD_END; ) if (CYCLES - t0 > sec / 100) break;
  SDR(lsd_reset) = 5;
  SDR(lsd_align) = 0; SDR(lsd_arg) = arg; SDR(lsd_cmd) = cmd;
  SDR(lsd_setting) = how | ((how & LSD_DATA) ? sd_wide : 0);
  if (how & LSD_DATA) { SDR(lsd_blkcnt) = blocks; SDR(lsd_blksize) = blksize; }
  SDR(lsd_dma) = 0;
  SDR(lsd_start) = 0;
  SDR(lsd_reset) = 7;
  SDR(lsd_timeout) = sd_tmo_clocks;
  SDR(lsd_start) = 1;
  for (t0 = CYCLES; !((st = SDR(lsd_status)) & LSD_ST_CMD_END); ) if (CYCLES - t0 > sec) { e = 1; break; }
  if (!e && (how & 3)) {
    if (SDR(lsd_wait) >= sd_tmo_clocks) e = 1;
    else if (!(st & LSD_ST_CRC_OK) && cmd != 41 && !(how == LSD_LONG)) e = 2;
  }
  for (int i = 0; i < 4; i++) sd_r[i] = SDR(lsd_resp0 + i);
  if (!e && (how & LSD_DATA)) {
    uint32_t dw;
    for (t0 = CYCLES; !((st = SDR(lsd_status)) & LSD_ST_DATA_END); ) if (CYCLES - t0 > 2 * sec) { e = 0x10; break; }
    dw = SDR(lsd_data_wait);
    if (!e && dw >= 0xffffffe0u) e = 0x40;
    else if (!e && dw >= sd_tmo_clocks) e = 0x10;
    else if (!e && (how & LSD_READ) && sd_wide && !(st & LSD_ST_DATA_CRC_OK)) e = 0x20;
  }
  sd_idle();
  return e;
}
static uint32_t sd_long(int i) { return i == 3 ? sd_r[0] << 8 : sd_r[3 - i] << 8 | sd_r[2 - i] >> 24; }
static int sd_acmd(uint32_t cmd, uint32_t arg, uint32_t how, uint32_t blocks, uint32_t blksize) {
  int e = sd_cmd(55, sd_rca << 16, LSD_SHORT, 0, 0);
  return e ? e : sd_cmd(cmd, arg, how, blocks, blksize);
}
// CMD0, 8, ACMD41, CMD2, 3, 9, 7, then four data lines at the data clock. 1: a card is ready.
static int sd_start(void) {
  uint32_t r[4];
  int n;
  sd_rca = 0; sd_hc = 0; sd_wide = 0; sd_blocks = 0;
  SDR(lsd_reset) = 0; wait_ms(1);
  sd_clock(400000);
  SDR(lsd_reset) = 4; wait_ms(2);
  sd_cmd(0, 0, LSD_NONE, 0, 0);
  int v2 = !sd_cmd(8, 0x1aa, LSD_SHORT, 0, 0) && (SD_RSP & 0xfff) == 0x1aa;
  for (n = 1; ; n++) {
    if (sd_acmd(41, 0x00ff8000 | (v2 ? 1u << 30 : 0), LSD_SHORT, 0, 0)) return 0;
    if (SD_RSP >> 31) break;
    if (n == 1000) return 0;
    wait_ms(1);
  }
  sd_hc = (SD_RSP >> 30) & 1;
  if (sd_cmd(2, 0, LSD_LONG, 0, 0)) return 0;
  if (sd_cmd(3, 0, LSD_SHORT, 0, 0)) return 0;
  sd_rca = SD_RSP >> 16;
  if (sd_cmd(9, sd_rca << 16, LSD_LONG, 0, 0)) return 0;
  for (int i = 0; i < 4; i++) r[i] = sd_long(i);
  sd_blocks = (r[0] >> 30) == 1 ? (((r[1] & 0x3f) << 16 | r[2] >> 16) + 1) << 10
            : (((r[1] & 0x3ff) << 2 | r[2] >> 30) + 1) << (((r[2] >> 15) & 7) + 2 + ((r[1] >> 16) & 15) - 9);
  if (sd_cmd(7, sd_rca << 16, LSD_SHORT, 0, 0)) return 0;
  sd_clock(SD_FAST_HZ);
  if (sd_acmd(6, 2, LSD_SHORT, 0, 0)) return 0;
  sd_wide = LSD_WIDE;
  return 1;
}
// The block in the host's buffer (~0: none).  Every transfer goes through it.
static uint32_t buf_lba = ~0u;
// one block between the card and the host's buffer; once more, the card set up again, if it fails
static void sd_block(int write, uint32_t lba) {
  if (!write && lba == buf_lba) return;
  buf_lba = ~0u;
  for (int tries = 0; ; tries++) {
    int e = sd_cmd(write ? 24 : 17, sd_hc ? lba : lba * 512,
                   LSD_SHORT | LSD_DATA | (write ? LSD_WRITE : LSD_READ), 1, 512);
    if (!e) { buf_lba = lba; return; }
    puts_("IOS-FW: SD block "); puthex(lba, 8); putch(' '); puthex(e, 2); puts_("\n");
    if (tries || !sd_start()) fatal("SD card failed", lba, e);
  }
}
static uint8_t  b8(int o)  { return SDBUF(o >> 2) >> (8 * (o & 3)); }
static uint32_t b16(int o) { return b8(o) | b8(o + 1) << 8; }
static uint32_t b32(int o) { return b16(o) | b16(o + 2) << 16; }

// ---------------------------------------------------------------- IOP local memory (Dma_c)
static int dma_node = -1, dma_next = -1;
static void dma_at(int node, uint16_t addr) {
  if (node != dma_node || addr != dma_next) MB(MB_DMA_ADDR) = (uint32_t)node << 24 | addr;
  dma_node = node; dma_next = addr;
}
static void dma_write(int node, uint16_t addr, uint16_t data) { dma_at(node, addr); MB(MB_DMA) = data; dma_next = (uint16_t)(addr + 1); }
static uint16_t dma_read(int node, uint16_t addr) { dma_at(node, addr); uint16_t d = MB(MB_DMA); dma_next = (uint16_t)(addr + 1); return d; }

// ---------------------------------------------------------------- the device table (block 1)
enum { T_TAPE = 1, T_AMPEX = 2, T_PRINTER = 3, T_CLOCK = 4, T_DUMMY = 5, T_DD29 = 6, T_CONC = 7 };
enum { F_READONLY = 1, F_YEARLIMIT = 2 };
typedef struct {
  // from the table: 32 bytes each
  uint8_t  type, chan, chan2, intr, part, flags, node, pad1;   // chan: the expander's device address,
                                 // or for a DD-29 the IOP channel; node: a DD-29's IOP
  uint32_t p0, p1, p2, p3;       // disk: heads, sectors, tracks, sector size; clock: timeout (clocks)
  uint32_t lba, bytes;           // the medium: first block, length
  // state
  uint16_t ra, ra_stat, rb, rc, status;
  uint8_t  busy, done, ie, ia, ia2, graphics;
  // tape (TapFile_c)
  uint32_t pos, rec_left, rec_start;
  uint8_t  is_open, eof, rec_valid, rec_eof, dir;
  // disk
  uint16_t trk, head, sec, cnt;
  // DD-29
  uint16_t maddr, srr;
  uint8_t  op, mounted, echo;
  uint16_t *ebuf;                // the buffer of buffer echo mode (512 parcels)
  // concentrator: [0] the input channel (chan), [1] the output channel (chan2)
  uint16_t c_addr[2], c_size[2]; // quadword address and count, as the simulator keeps them
  uint8_t  c_act[2], c_done[2], c_ie[2];
  // clock
  char     req[16], resp[16];
  uint8_t  req_n, resp_i, resp_n;
  uint32_t timer_t0;
  uint8_t  timer_on;
} dev_t;
#define MAXDEV 16
#define MAXDD  10
static dev_t devs[MAXDEV];
static uint16_t dd_ebuf[MAXDD][512];
static dev_t *chan_dev[3][64];     // the DD-29s and the concentrators: by IOP node and channel
static int ndev;
static dev_t *dev_at[64];          // mDevices: by device address
static uint8_t int_map[64];        // mDeviceIntMapping
static uint32_t base_secs;         // the clock: seconds since 2000-01-01 00:00 at power on
static int exp_node, exp_chan, verbose;

// ---------------------------------------------------------------- the expander (IopChannelExp_c)
static struct { uint8_t done, busy, ie, die, dip; int active; int op; } X;
enum { OP_A, OP_B, OP_C, OP_INT, OP_IDLE };
enum { S_DMA = 1 << 7, S_IE = 1 << 9, S_DELAYED = 1 << 10, S_INT = 1 << 13, S_BUSY = 1 << 14, S_DONE = 1 << 15 };
enum { C_START = 1, C_CLEAR = 2, C_PULSE = 4, C_RESET = 8 };

static uint16_t dev_status(dev_t *d, int addr) {
  uint16_t r = S_DMA;
  uint8_t ia = (d->type == T_CLOCK && addr == d->chan2) ? d->ia2 : d->ia;
  if (d->ie) r |= S_IE;
  if (ia) r |= S_INT;
  if (d->busy) r |= S_BUSY;
  if (d->done) r |= S_DONE;
  return r;
}
static void int_status_changed(void) {
  X.dip = 0;
  for (int i = 0; i < 64; i++)
    if (dev_at[i]) {
      uint16_t s = dev_status(dev_at[i], i);
      if ((s & S_IE) && (s & S_INT)) { X.dip = 1; break; }
    }
}
static void set_ia(dev_t *d, int addr, int on) {
  if (d->type == T_CLOCK && addr == d->chan2) d->ia2 = on; else d->ia = on;
  int_status_changed();
}
static void set_ie(dev_t *d, int on) { d->ie = on; int_status_changed(); }

// -------- the tape (TapFile_c, positions in bytes from the partition's start)
enum { TS_BOT, TS_EOT, TS_EOF, TS_EOR, TS_NORMAL };
enum { D_FWD, D_BACK, D_NONE };
// n bytes from the tape at pos (fewer at its end: then eof); each to sink, if there is one
// The tape's block last read, in RAM (tapes are only read)
static uint32_t tblk[128], tblk_lba = ~0u;
// to IOP local memory: big-endian words through the mailbox's DMA register (its address set
// beforehand, stepping by itself); an odd byte waits in tdma_b0
static int tdma_hi;
static uint8_t tdma_b0;
static uint32_t tdma_words;
static uint32_t tape_bytes(dev_t *d, uint32_t n, uint8_t *to, int dma) {
  uint32_t got = 0;
  while (got < n) {
    if (d->pos >= d->bytes) { d->eof = 1; break; }
    uint32_t lba = d->lba + d->pos / 512;
    if (lba != tblk_lba) {
      sd_block(0, lba);
      for (int i = 0; i < 128; i++) tblk[i] = SDBUF(i);
      tblk_lba = lba;
    }
    const uint8_t *blk = (const uint8_t *)tblk;
    uint32_t o = d->pos % 512, k = 512 - o;
    if (k > n - got) k = n - got;
    if (k > d->bytes - d->pos) k = d->bytes - d->pos;
    if (to) for (uint32_t i = 0; i < k; i++) to[got + i] = blk[o + i];
    if (dma) {
      uint32_t i = 0;
      if (tdma_hi && k) { MB(MB_DMA) = (uint32_t)tdma_b0 << 8 | blk[o]; tdma_words++; tdma_hi = 0; i = 1; }
      uint32_t first = i;
      for (; i + 1 < k; i += 2) MB(MB_DMA) = (uint32_t)blk[o + i] << 8 | blk[o + i + 1];
      tdma_words += (i - first) / 2;
      if (i < k) { tdma_b0 = blk[o + i]; tdma_hi = 1; }
    }
    d->pos += k; got += k;
  }
  return got;
}
static uint32_t tape_u32(dev_t *d) {
  uint8_t b[4] = {0, 0, 0, 0};
  tape_bytes(d, 4, b, 0);
  return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
}
static void tape_reset(dev_t *d) { d->rec_left = 0; d->rec_start = 0; d->rec_valid = 0; }
static void tape_reopen(dev_t *d) {
  if (d->is_open) return;
  d->is_open = 1; d->eof = 0; tape_reset(d); d->pos = 0; d->dir = D_NONE;
}
static void tape_close(dev_t *d) { d->is_open = 0; tape_reset(d); d->dir = D_NONE; }
static int tape_state(dev_t *d) {
  if (!d->is_open) return TS_BOT;
  if (d->eof) return TS_EOT;
  if (d->pos == 0) return TS_BOT;
  if (d->rec_eof) return TS_EOF;
  if (!d->rec_valid) return TS_EOR;
  if (d->rec_left == 0 && d->dir == D_BACK) return TS_EOR;
  return TS_NORMAL;
}
static void tape_next(dev_t *d) {          // SeekToNextRecord
  d->dir = D_FWD;
  if (d->rec_valid && !d->rec_eof) { d->pos += d->rec_left + 4; d->rec_valid = 0; return; }
  if (d->eof) return;
  uint32_t size = tape_u32(d);
  if (d->eof) return;
  if (size > 0) { d->pos += size; tape_u32(d); }
  d->rec_eof = size == 0;
  if (d->rec_eof) { d->rec_valid = 1; d->rec_left = 0; d->rec_start = d->pos; }
  else d->rec_valid = 0;
}
static void tape_prev(dev_t *d) {          // SeekToPrevRecord
  d->dir = D_BACK;
  if (d->eof) d->eof = 0;
  if (d->pos == 0) { tape_reset(d); d->rec_eof = 0; return; }
  if (d->rec_valid) {
    d->pos = d->rec_start - 4;
    tape_reset(d);
    return;
  }
  d->rec_eof = 0;
  if (d->pos != 0) {
    d->pos -= 4;
    uint32_t end_size = tape_u32(d);
    if (end_size != 0) {
      d->pos -= end_size + 8;
      tape_u32(d);
      tape_reset(d);
      d->pos -= 4;
    } else {
      d->rec_eof = 1;
      d->rec_valid = 0;
      d->pos -= 4;
    }
  }
}
// Read(aMaxSize): the bytes go to IOP local memory (tdma_*); returns how many
static uint32_t tape_read(dev_t *d, uint32_t max) {
  d->dir = D_FWD;
  if (!d->rec_valid || d->rec_eof) {
    if (d->eof) return 0;
    uint32_t size = tape_u32(d);
    if (d->eof) return 0;
    if (size > 0) {
      uint32_t cur = d->pos;
      d->pos += size;
      tape_u32(d);
      ASSERT(!d->eof, "tape record runs past the end of the image", size, cur);
      d->pos = cur;
    }
    d->rec_left = size;
    d->rec_start = d->pos;
    d->rec_valid = 1;
    d->rec_eof = size == 0;
    if (d->rec_eof) return 0;
  }
  uint32_t n = max < d->rec_left ? max : d->rec_left;
  if (n) tape_bytes(d, n, 0, 1);
  if (max >= d->rec_left) { tape_u32(d); d->rec_valid = 0; }
  d->rec_left -= n;
  return n;
}
static void tape_bot(dev_t *d) {          // SeekToBeginningOfTape
  d->dir = D_BACK;
  d->eof = 0;
  tape_reset(d);
  d->rec_eof = 0;
  d->pos = 0;
}

enum { TP_READY = 0x0001, TP_RO = 0x0004, TP_BOT = 0x0080, TP_EOF = 0x0100, TP_EOT = 0x0200,
       TP_ILLEGAL = 0x1000, TP_ERROR = 0x8000 };
static uint16_t tape_rega(dev_t *d) {
  uint16_t r = d->ra_stat;
  if (d->flags & F_READONLY) r |= TP_RO;
  switch (tape_state(d)) {
    case TS_BOT: r |= TP_BOT; break;
    case TS_EOT: r |= TP_EOT; break;
    case TS_EOF: r |= TP_EOF; break;
    default: break;
  }
  return r;
}
static void tape_finalize(dev_t *d, uint16_t st) { d->done = 1; d->busy = 0; d->ra_stat |= st; set_ia(d, d->chan, 1); }
static void tape_control(dev_t *d, uint16_t c) {
  ASSERT((c & ~(C_START | C_CLEAR)) == 0, "tape: control", d->chan, c);
  if (c & C_CLEAR) set_ia(d, d->chan, 0);
  if (!(c & C_START)) return;
  d->ra_stat = 0;
  int cmd = (d->ra >> 3) & 7;
  if (verbose) { puts_("tape "); putoct(cmd, 1); putch(' '); puthex(d->rb, 4); putch(' '); puthex(d->rc, 4); puts_("\n"); }
  switch (cmd) {
    case 0: {                               // read forward
      tape_reopen(d);
      int words = -(int16_t)d->rc;
      ASSERT(words > 0, "tape: read of no words", d->rc, 0);
      dma_at(exp_node, d->rb);
      tdma_hi = 0; tdma_words = 0;
      tape_read(d, (uint32_t)words * 2);
      if (tdma_hi) { MB(MB_DMA) = (uint32_t)tdma_b0 << 8; tdma_words++; }   // an odd byte count: padded with 0
      d->rb += tdma_words; d->rc += tdma_words;
      dma_next = d->rb;
      switch (tape_state(d)) {
        case TS_EOT: tape_finalize(d, TP_READY | TP_ERROR); break;
        case TS_EOF: tape_finalize(d, TP_READY | TP_ERROR); break;
        default:     tape_finalize(d, TP_READY); break;
      }
    } break;
    case 1:                                 // rewind
      tape_reopen(d);
      tape_bot(d);
      tape_finalize(d, TP_READY);
      tape_close(d);
      break;
    case 3: case 4: {                       // space forward, backward
      tape_reopen(d);
      int n = -(int16_t)d->rc;
      ASSERT(n > 0, "tape: space of no records", d->rc, cmd);
      for (int i = 0; i < n; i++) {
        if (cmd == 3) tape_next(d); else tape_prev(d);
        int s = tape_state(d);
        if (s == TS_EOT || s == TS_EOF) { tape_finalize(d, TP_READY | TP_ERROR); break; }
        d->rc++;
      }
      if (d->rc == 0) tape_finalize(d, TP_READY);
    } break;
    default:
      // write forward, write EOF: the card's tape is not written; erase is not in the simulator
      fatal("tape: command not supported (write, write EOF, erase)", d->chan, cmd);
  }
}

// -------- the Ampex DM980 disk
static void ampex_regc(dev_t *d, uint16_t v) {
  d->rc = v;
  switch (v) {
    case 5: d->trk = d->rb; break;          // cylinder
    case 1: d->head = d->rb; break;
    case 2: d->sec = d->rb; break;
    case 3: d->cnt = d->rb; break;
    default: break;
  }
}
static void ampex_control(dev_t *d, uint16_t c) {
  ASSERT((c & ~(C_START | C_CLEAR)) == 0, "disk: control", d->chan, c);
  if (c & C_CLEAR) set_ia(d, d->chan, 0);
  if (!(c & C_START)) return;
  uint32_t heads = d->p0, sectors = d->p1, ssize = d->p3;
  uint32_t idx = d->trk * sectors * heads + d->head * sectors + d->sec;
  uint32_t per = ssize / 512, cnt = d->cnt;
  if (verbose) { puts_("disk "); putoct(d->rc, 3); putch(' '); putdec(idx); putch(' '); putdec(cnt); putch(' '); puthex(d->rb, 4); puts_("\n"); }
  switch (d->rc) {
    case 000: case 010: case 020: {         // read, write, format
      ASSERT((idx + cnt) * ssize <= d->bytes, "disk: transfer past the end of the image", idx, cnt);
      for (uint32_t s = 0; s < cnt * per; s++) {
        uint32_t lba = d->lba + idx * per + s;
        if (d->rc == 000) {
          sd_block(0, lba);
          for (int i = 0; i < 512; i += 2) { dma_write(exp_node, d->rb, (uint16_t)(b8(i) << 8 | b8(i + 1))); d->rb++; }
        } else {
          for (int i = 0; i < 128; i++) {
            uint32_t w = 0;
            for (int h = 0; h < 2; h++) {
              uint16_t v = 0;
              if (d->rc == 010) v = dma_read(exp_node, d->rb);
              d->rb++;
              w |= (uint32_t)((v >> 8) | (v & 0xff) << 8) << (16 * h);
            }
            SDBUF(i) = w;
          }
          sd_block(1, lba);
        }
      }
      d->done = 1; d->busy = 0; d->ra &= ~1; set_ia(d, d->chan, 1);
    } break;
    case 0120:                              // return to zero
      d->trk = 0; d->head = 0; d->sec = 0;
      /* fall through */
    case 040:                               // checksum
      d->done = 1; d->busy = 0; d->ra &= ~1; set_ia(d, d->chan, 1);
      break;
    default:                                // start seek, select drive, attempt correction, ...
      break;
  }
}

// -------- the printer: to the debug line
static void printer_regc(dev_t *d, uint16_t v) {
  d->rc = v; d->busy = 0; d->done = 1;
  set_ia(d, d->chan, 1);
  while (d->rb != 0) {
    uint16_t w = dma_read(exp_node, d->rc);
    if (d->graphics) for (int i = 0; i < 16; i++) { putch((w & 0x8000) ? 'X' : ' '); w <<= 1; }
    else { putch(w >> 8); putch(w & 0xff); }
    d->rc++; d->rb++;
  }
  d->status = 0x4000;
}
static void printer_control(dev_t *d, uint16_t c) {
  ASSERT((c & ~(C_START | C_CLEAR | C_PULSE)) == 0, "printer: control", d->chan, c);
  if (c & C_CLEAR) set_ia(d, d->chan, 0);
  if (!(c & C_PULSE)) return;
  d->done = 1; d->busy = 0;
  switch (d->ra) {
    case 6: d->done = 1; d->busy = 0; set_ia(d, d->chan, 0); d->status = 0; break;
    case 4: d->done = 1; d->busy = 0; d->status = 0; d->graphics = 0; break;
    case 1: d->done = 1; d->busy = 0; d->status = 0; d->graphics = 1; break;
    case 3: d->done = 1; set_ia(d, d->chan, 1); puts_("\n"); d->status = 0x4000; break;
    case 0: d->done = 1; d->busy = 0; set_ia(d, d->chan, 1); putch('\f'); d->status = 0x4000; break;
    default:
      d->done = 1; d->busy = 0;
      puts_("\n---- printer: unknown code "); putdec(d->ra); puts_("\n");
      d->status = 0;
      break;
  }
}

// -------- the clock (Hayes Chronograph protocol); responses on chan, requests on chan2
static uint64_t uptime_clocks;
static uint32_t uptime_last;
static void uptime(void) { uint32_t c = CYCLES; uptime_clocks += (uint32_t)(c - uptime_last); uptime_last = c; }
static void two(char *p, uint32_t v) { p[0] = '0' + v / 10 % 10; p[1] = '0' + v % 10; }
static void clock_process(dev_t *d) {
  char *r = d->resp;
  d->req[d->req_n] = 0;
  int is = d->req_n >= 4 && d->req[0] == 'A' && d->req[1] == 'T';
  if (is && d->req[2] == 'R' && (d->req[3] == 'T' || d->req[3] == 'D') && d->req_n == 4) {
    uptime();
    uint32_t s = base_secs + (uint32_t)(uptime_clocks / CLK_HZ);
    uint32_t days = s / 86400, t = s % 86400;
    if (d->req[3] == 'T') { two(r, t / 3600); two(r + 2, t / 60 % 60); two(r + 4, t % 60); }
    else {                                  // civil from days (since 2000-03-01)
      int32_t z = (int32_t)days + 10957 + 719468;
      int32_t era = z / 146097, doe = z - era * 146097;
      int32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
      int32_t y = yoe + era * 400, doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
      int32_t mp = (5 * doy + 2) / 153, dd = doy - (153 * mp + 2) / 5 + 1, mm = mp < 10 ? mp + 3 : mp - 9;
      if (mm <= 2) y++;
      if (d->flags & F_YEARLIMIT) y = y % 20 + 80;
      two(r, y); two(r + 2, mm); two(r + 4, dd);
    }
    r[6] = 0x0d; d->resp_n = 7;
  } else { r[0] = '0'; r[1] = 0x0d; d->resp_n = 2; }
  d->resp_i = 0;
  d->timer_on = 1; d->timer_t0 = CYCLES;
}
static uint16_t clock_rega(dev_t *d, int addr) {
  uint16_t v = 0;
  if (addr == d->chan && d->resp_i < d->resp_n) { v = (uint8_t)d->resp[d->resp_i++]; set_ia(d, addr, 1); }
  return v;
}
static void clock_control(dev_t *d, int addr, uint16_t c) {
  ASSERT((c & ~(C_START | C_CLEAR | C_PULSE)) == 0, "clock: control", addr, c);
  if (c & C_CLEAR) {
    set_ia(d, addr, 0);
    if (addr == d->chan && d->resp_i < d->resp_n) { d->timer_on = 1; d->timer_t0 = CYCLES; }
  }
  if (c & C_START) {
    if ((d->ra & 0xff) == 0x0d) { clock_process(d); d->req_n = 0; }
    else if (d->req_n < sizeof d->req - 1) d->req[d->req_n++] = (char)(d->ra & 0xff);
    set_ia(d, addr, 1);
  }
}
static int clock_tick(void) {
  int fired = 0;
  for (int i = 0; i < ndev; i++) {
    dev_t *d = &devs[i];
    if (d->type == T_CLOCK && d->timer_on && CYCLES - d->timer_t0 > d->p0) { d->timer_on = 0; set_ia(d, d->chan, 1); fired = 1; }
  }
  return fired;
}

// -------- the concentrator (IopConcentratorChannel_c) with no station attached: what the
// simulator does when nothing has connected to its TCP port.  An output transfer completes at
// once and its data is dropped; an input transfer waits for data that never comes.
static void conc_master_clear(dev_t *d) {
  for (int k = 0; k < 2; k++) { d->c_addr[k] = 0; d->c_size[k] = 0; d->c_act[k] = 0; d->c_done[k] = 0; d->c_ie[k] = 1; }
}
static void conc_lines(dev_t *d) {
  for (int k = 0; k < 2; k++)
    MB(MB_LINES) = (uint32_t)d->node << 24 | (uint32_t)(k ? d->chan2 : d->chan) << 8 |
                   (d->c_ie[k] && d->c_done[k]) << 2 | d->c_act[k] << 1 | d->c_done[k];
}
static uint16_t conc_doio(dev_t *d, int out, int fn, uint16_t data) {
  if (verbose) { puts_(out ? "conco fn " : "conci fn "); putoct(fn, 3); putch(' '); puthex(data, 4); puts_("\n"); }
  switch (fn) {
    case 000: d->c_act[out] = 0; d->c_done[out] = 0; return 0;      // clear channel
    case 001:                                                       // address, start the transfer
      d->c_addr[out] = data >> 2; d->c_act[out] = 1; d->c_done[out] = 0;
      if (out) {
        // the simulator's Tick moves every quadword at once (a count of 0 is 0x4000 of them)
        uint16_t n = d->c_size[out] ? d->c_size[out] : 0x4000;
        d->c_addr[out] = (uint16_t)((d->c_addr[out] + n) & 0x3fff);
        d->c_size[out] = 0; d->c_act[out] = 0; d->c_done[out] = 1;
      }
      return 0;
    case 002: d->c_size[out] = data >> 2; return 0;                // parcel count
    case 003: return 0;                                             // clear the error flags
    case 004: return 0;                                             // ready waiting / external control
    case 006: d->c_ie[out] = 0; return 0;
    case 007: d->c_ie[out] = 1; return 0;
    case 010: return (uint16_t)(d->c_addr[out] << 2);
    case 011: return 0;                                             // not ready waiting; no errors
    default: return 0;
  }
}

// -------- the DD-29 disk (IopDiskDD29_c), on a BIOP channel of its own
enum { DD_READ, DD_WRITE, DD_FORMAT, DD_IDLE };
static void dd_master_clear(dev_t *d) {
  d->done = 0; d->op = DD_IDLE; d->ie = 1; d->maddr = 0; d->head = 0; d->sec = 0; d->trk = 0;
  d->mounted = 0; d->srr = 0; d->echo = 1;
}
static void dd_lines(dev_t *d) {
  MB(MB_LINES) = (uint32_t)d->node << 24 | (uint32_t)d->chan << 8 | (d->ie && d->done) << 2 | (d->op != DD_IDLE) << 1 | d->done;
}
static void dd_exec(dev_t *d) {
  uint32_t heads = d->p0, sectors = d->p1, ssize = d->p3, per = ssize / 512;
  uint32_t idx = d->trk * heads * sectors + d->head * sectors + d->sec;
  if (verbose) { puts_("dd "); putoct(d->chan, 2); putch(' '); putdec(d->op); putch(' '); putdec(idx); putch(' '); puthex(d->maddr, 4); puts_("\n"); }
  if (d->echo) {
    switch (d->op) {
      case DD_IDLE: return;
      case DD_READ:
        for (int i = 0; i < 512; i++) dma_write(d->node, (uint16_t)(d->maddr + i), d->ebuf[i]);
        break;
      default:
        for (int i = 0; i < 512; i++) d->ebuf[i] = dma_read(d->node, (uint16_t)(d->maddr + i));
        break;
    }
    d->maddr += 512; d->done = 1; d->op = DD_IDLE;
    return;
  }
  switch (d->op) {
    case DD_IDLE: return;
    case DD_READ:
      ASSERT(d->mounted && !d->done, "DD-29: read of an unmounted disk", d->chan, d->done);
      ASSERT((idx + 1) * ssize <= d->bytes, "DD-29: sector past the end of the image", d->chan, idx);
      dma_at(d->node, d->maddr);
      for (uint32_t b = 0; b < per; b++) {
        sd_block(0, d->lba + idx * per + b);
        for (int i = 0; i < 128; i++) {
          uint32_t w = SDBUF(i);              // bytes b0 b1 b2 b3: parcels b0b1, b2b3
          MB(MB_DMA) = (w & 0xff) << 8 | ((w >> 8) & 0xff);
          MB(MB_DMA) = ((w >> 16) & 0xff) << 8 | w >> 24;
        }
      }
      d->maddr += ssize / 2; dma_next = d->maddr;
      break;
    case DD_WRITE:
    case DD_FORMAT:
      ASSERT(d->mounted && !d->done, "DD-29: write to an unmounted disk", d->chan, d->done);
      ASSERT(!(d->flags & F_READONLY), "DD-29: write to a read-only disk", d->chan, idx);
      // a format's sector is (track, sector, head), as the simulator has it
      if (d->op == DD_FORMAT) idx = d->trk * heads * sectors + d->sec * heads + d->head;
      ASSERT((idx + 1) * ssize <= d->bytes, "DD-29: sector past the end of the image", d->chan, idx);
      for (uint32_t b = 0; b < per; b++) {
        for (int i = 0; i < 128; i++) {
          uint32_t w = 0;
          if (d->op == DD_WRITE) {
            uint16_t a = dma_read(d->node, d->maddr), c = dma_read(d->node, (uint16_t)(d->maddr + 1));
            w = (uint32_t)(a >> 8) | (uint32_t)(a & 0xff) << 8 | (uint32_t)(c >> 8) << 16 | (uint32_t)(c & 0xff) << 24;
          }
          d->maddr += 2;
          SDBUF(i) = w;
        }
        sd_block(1, d->lba + idx * per + b);
        if (tblk_lba == d->lba + idx * per + b) tblk_lba = ~0u;
      }
      break;
  }
  d->done = 1; d->op = DD_IDLE;
}
static uint16_t dd_doio(dev_t *d, int fn, uint16_t data) {
  if (verbose) { puts_("dd "); putoct(d->chan, 2); puts_(" fn "); putoct(fn, 3); putch(' '); puthex(data, 4); puts_("\n"); }
  switch (fn) {
    case 000: d->op = DD_IDLE; d->done = 0; return 0;
    case 001:
      d->echo = 0;
      switch ((data & 0777000) >> 9) {
        case 00: d->mounted = 0; d->op = DD_IDLE; d->done = 1; break;              // release unit
        case 01: d->mounted = 1; d->head = 0; d->op = DD_IDLE; d->done = 1; break; // reserve unit
        case 02: d->op = DD_IDLE; d->done = 1; break;                              // clear fault flags
        case 03: d->trk = 0; d->op = DD_IDLE; d->done = 1; break;                  // return to cylinder 0
        case 04: fatal("DD-29: select cylinder margin", d->chan, data); break;
        case 05: d->srr = d->sec; d->op = DD_IDLE; d->done = 1; break;             // read sector number
        case 06: d->srr = 0; d->op = DD_IDLE; d->done = 1; break;                  // read error flags
        case 07:
          switch (data & 0777) {
            case 0: d->srr = d->trk; d->op = DD_IDLE; d->done = 1; break;
            case 1:
              d->srr = d->mounted ? (uint16_t)((d->head & 0xf) | 1 << 5 | (d->bytes > 600000000u ? 1 << 6 : 0)) : 0;
              d->op = DD_IDLE; d->done = 1; break;
            case 2: case 3: d->srr = 0; d->op = DD_IDLE; d->done = 1; break;
            default: break;
          }
          break;
        default: break;
      }
      d->maddr = data >> 2;
      return 0;
    case 002:
      ASSERT(d->mounted || d->echo, "DD-29: read of an unmounted disk", d->chan, data);
      ASSERT((data & 0xe0) == 0, "DD-29: read with a special mode", d->chan, data);
      d->sec = data & 037; d->op = DD_READ; d->done = 0;
      dd_exec(d);
      return 0;
    case 003:
      ASSERT(d->mounted || d->echo, "DD-29: write to an unmounted disk", d->chan, data);
      d->sec = data & 037; d->op = (data & 0xe0) == 0 ? DD_WRITE : DD_FORMAT; d->done = 0;
      dd_exec(d);
      return 0;
    case 004: d->mounted = 1; d->head = data; return 0;
    case 005: d->trk = data; d->op = DD_IDLE; d->srr = (uint16_t)(d->trk << 5); d->done = 1; return 0;
    case 006: d->ie = 0; return 0;
    case 007: d->ie = 1; return 0;
    case 010: return d->maddr;
    case 011: return d->srr;
    case 014: d->maddr = data; return 0;
    case 015: d->srr = data; return 0;
    default: return 0;
  }
}

// -------- the device interface
static void dev_set_ie(dev_t *d, int on) { set_ie(d, on); }
static uint16_t dev_rega(dev_t *d, int a) {
  switch (d->type) {
    case T_TAPE: return tape_rega(d);
    case T_PRINTER: return d->status;
    case T_CLOCK: return clock_rega(d, a);
    default: return d->ra;
  }
}
static void dev_seta(dev_t *d, int a, uint16_t v) {
  d->ra = v;
  if (d->type == T_TAPE) d->ra_stat = 0;
  if (d->type == T_CLOCK && ((a == d->chan2) ? d->ia2 : d->ia)) set_ia(d, a, 0);
}
static void dev_setc(dev_t *d, uint16_t v) {
  if (d->type == T_AMPEX) ampex_regc(d, v);
  else if (d->type == T_PRINTER) printer_regc(d, v);
  else d->rc = v;
}
static void dev_control(dev_t *d, int a, uint16_t c) {
  switch (d->type) {
    case T_TAPE: tape_control(d, c); break;
    case T_AMPEX: ampex_control(d, c); break;
    case T_PRINTER: printer_control(d, c); break;
    case T_CLOCK: clock_control(d, a, c); break;
    default:
      ASSERT((c & ~(C_START | C_CLEAR | C_PULSE)) == 0, "dummy: control", a, c);
      if (c & C_CLEAR) set_ia(d, a, 0);
      break;
  }
}

static void exp_master_clear(void) { X.done = 0; X.busy = 0; X.ie = 1; X.active = -1; X.op = OP_IDLE; }
static uint16_t exp_doio(int fn, uint16_t data) {
  dev_t *d = X.active >= 0 ? dev_at[X.active] : 0;
  uint16_t st;
  if (verbose) { puts_("exp "); putoct(fn, 3); putch(' '); puthex(data, 4); putch(' '); putoct(X.active & 63, 2); puts_("\n"); }
  if (((fn >= 001 && fn <= 004) || fn == 010 || fn == 011 || fn >= 013) && X.active < 0)
    fatal("expander: no device selected", fn, data);
  switch (fn) {
    case 000: X.busy = 0; X.done = 0; X.ie = 0; return 0;
    case 001: X.op = OP_A; X.busy = 0; X.done = 1; return 0;
    case 002: X.op = OP_B; X.busy = 0; X.done = 1; return 0;
    case 003: X.op = OP_C; X.busy = 0; X.done = 1; return 0;
    case 004: X.op = OP_INT; X.busy = 0; X.done = 1; return 0;
    case 005: X.active = data & 63; return 0;
    case 006:
      if (data == 0 || data == 0xffff) {
        for (int i = 0; i < 64; i++) if (dev_at[i]) dev_set_ie(dev_at[i], data == 0);
      } else {
        for (int n = 0; n < 16; n++)
          for (int i = 0; i < 64; i++)
            if (dev_at[i] && int_map[i] == n) dev_set_ie(dev_at[i], (data & (1 << n)) == 0);
      }
      return 0;
    case 007: X.ie = data & 1; X.die = (data >> 1) & 1; return 0;
    case 010:
      if (!d) { puts_("operation 010 to non-existent EXP channel: "); putoct(X.active, 3); puts_("\n"); return 0; }
      switch (X.op) {
        case OP_A: return dev_rega(d, X.active);
        case OP_B: return d->rb;
        case OP_C: return d->rc;
        default: fatal("expander: 010 without a register selected", X.active, X.op);
      }
      return 0;
    case 011:
      st = 0;
      if (d) st = dev_status(d, X.active);
      if (X.ie) st |= 1 << 8;
      if (X.busy) st |= 1 << 11;
      if (X.done) st |= 1 << 12;
      for (int i = 0; i < 64; i++) if (dev_at[i] && (dev_status(dev_at[i], i) & S_INT)) { st |= i; break; }
      return st;
    case 013:
      st = 0;
      if (d) st = dev_status(d, X.active);
      if (X.ie) st |= 1 << 8;
      if (X.busy) st |= 1 << 11;
      if (X.done) st |= 1 << 12;
      return st | X.active;
    case 014: case 015: case 016: case 017:
      if (!d) { puts_("operation "); putoct(fn, 3); puts_(" to non-existent EXP channel: "); putoct(X.active, 3); puts_("\n"); }
      else if (fn == 014) dev_seta(d, X.active, data);
      else if (fn == 015) d->rb = data;
      else if (fn == 016) dev_setc(d, data);
      else dev_control(d, X.active, data);
      X.busy = 0; X.done = 1;
      return 0;
    default: return 0;
  }
}
static int exp_int(void) { return (X.ie && X.done) || (X.die && X.dip); }
static void exp_lines(void) {
  MB(MB_LINES) = (uint32_t)exp_node << 24 | (uint32_t)exp_chan << 8 | exp_int() << 2 | X.busy << 1 | X.done;
}

// ---------------------------------------------------------------- start
static const char *type_name(int t) {
  switch (t) { case T_TAPE: return "tape"; case T_AMPEX: return "disk"; case T_PRINTER: return "printer";
               case T_CLOCK: return "clock"; case T_DUMMY: return "dummy"; case T_DD29: return "DD-29"; case T_CONC: return "concentrator (no station)"; default: return "?"; }
}
#define MAXPART 16
static uint32_t plba[MAXPART], psize[MAXPART];
static int ndd, nexp;               // DD-29s, expander devices
static void load_table(void) {
  sd_block(0, 0);
  if (b16(510) != 0xaa55) { puts_("IOS-FW: no MBR on the card\n"); return; }
  uint32_t ext = 0;
  for (int p = 0; p < 4; p++) {
    uint8_t t = b8(446 + 16 * p + 4);
    plba[p] = b32(446 + 16 * p + 8); psize[p] = b32(446 + 16 * p + 12);
    if (t == 0x05 || t == 0x0f) ext = plba[p];
  }
  // logical partitions: a chain of EBRs from the extended partition's start
  for (int p = 4, ebr = ext; ebr && p < MAXPART; p++) {
    sd_block(0, ebr);
    ASSERT(b16(510) == 0xaa55, "a logical partition's EBR is not one", ebr, p);
    plba[p] = ebr + b32(446 + 8); psize[p] = b32(446 + 12);
    uint32_t next = b32(446 + 16 + 8);
    ebr = next ? ext + next : 0;
  }
  sd_block(0, 1);
  static const char magic[] = "CRAYIOS1";
  for (int i = 0; i < 8; i++) if (b8(i) != (uint8_t)magic[i]) { puts_("IOS-FW: no device table on the card\n"); return; }
  status_word |= ST_TABLE;
  int n = b32(8);
  base_secs = b32(12);
  exp_node = b8(16); exp_chan = b8(17); verbose = b8(18);
  ASSERT(n <= MAXDEV, "too many devices in the table", n, MAXDEV);
  for (int i = 0; i < n; i++) {
    dev_t *d = &devs[i];
    int o = 32 + 32 * i;
    d->type = b8(o); d->chan = b8(o + 1); d->chan2 = b8(o + 2); d->intr = b8(o + 3);
    d->part = b8(o + 4); d->flags = b8(o + 5); d->node = b8(o + 6);
    d->p0 = b32(o + 8); d->p1 = b32(o + 12); d->p2 = b32(o + 16); d->p3 = b32(o + 20);
    d->lba = b32(o + 24); d->bytes = b32(o + 28);
    if (d->type == T_DD29) {
      ASSERT(d->node < 3 && d->chan < 42 && !chan_dev[d->node][d->chan], "DD-29 channel in use", d->chan, d->node);
      ASSERT(ndd < MAXDD, "too many DD-29s", i, MAXDD);
      ASSERT(d->p3 % 512 == 0 && d->p3, "DD-29 sector size not a multiple of 512", d->chan, d->p3);
      chan_dev[d->node][d->chan] = d;
      d->ebuf = dd_ebuf[ndd++];
      dd_master_clear(d);
    } else if (d->type == T_CONC) {
      ASSERT(d->node < 3 && d->chan < 42 && d->chan2 < 42 && d->chan != d->chan2 &&
             !chan_dev[d->node][d->chan] && !chan_dev[d->node][d->chan2], "concentrator channel in use", d->chan, d->node);
      ASSERT(d->part == 0xff, "a concentrator with a medium", d->chan, d->part);
      chan_dev[d->node][d->chan] = d; chan_dev[d->node][d->chan2] = d;
      conc_master_clear(d);
    } else ASSERT(d->chan < 64 && !dev_at[d->chan], "device address in use", d->chan, i);
    if (d->part != 0xff) {
      ASSERT(d->part < MAXPART && plba[d->part] == d->lba && (uint64_t)psize[d->part] * 512 >= d->bytes,
             "device table and partition table differ", d->chan, d->part);
      ASSERT(d->lba + (d->bytes + 511) / 512 <= sd_blocks, "partition past the end of the card", d->chan, d->part);
    }
    if (d->type == T_AMPEX) ASSERT(d->p3 % 512 == 0 && d->p3, "disk sector size not a multiple of 512", d->chan, d->p3);
    if (d->type != T_DD29 && d->type != T_CONC) {
      d->done = d->type != T_CLOCK;
      dev_at[d->chan] = d; int_map[d->chan] = d->intr;
      nexp++;
    }
    if (d->type == T_CLOCK) {
      ASSERT(d->chan2 < 64 && !dev_at[d->chan2], "device address in use", d->chan2, i);
      dev_at[d->chan2] = d; int_map[d->chan2] = d->intr;
    }
    if (d->type == T_TAPE) { d->is_open = 1; d->dir = D_NONE; }
    puts_("IOS-FW:   ");
    if (d->type == T_DD29 || d->type == T_CONC) { puts_("IOP "); putdec(d->node); puts_(" channel "); }
    putoct(d->chan, 3); putch(' ');
    if (d->type == T_CONC) { putoct(d->chan2, 3); putch(' '); }
    puts_(type_name(d->type));
    if (d->part != 0xff) { puts_(", partition "); putdec(d->part + 1); puts_(", "); putdec(d->bytes); puts_(" bytes"); }
    puts_("\n");
  }
  ndev = n;
}

int main(void) {
  status_word = ST_RUN;
  STATUS = status_word;
  exp_node = 0; exp_chan = 017;
  puts_("\nIOS-FW: SD card: ");
  int card = 0;
  for (int tries = 0; tries < 3 && !card; tries++) card = sd_start();
  if (card) {
    status_word |= ST_CARD;
    putdec(sd_blocks); puts_(" blocks\n");
    load_table();
  } else puts_("none\n");
  exp_master_clear();
  int_status_changed();
  uptime_last = CYCLES;
  // the channels there are: the expander if it has devices, the DD-29s
  if (nexp) {
    puts_("IOS-FW: expander on IOP "); putdec(exp_node); puts_(" channel "); putoct(exp_chan, 3);
    puts_(", "); putdec(nexp); puts_(" devices\n");
    MB(MB_PRESENT) = (uint32_t)exp_node << 24 | (uint32_t)exp_chan << 8 | 1;
    exp_lines();
  } else puts_("IOS-FW: no expander\n");
  for (int i = 0; i < ndev; i++)
    if (devs[i].type == T_DD29) {
      MB(MB_PRESENT) = (uint32_t)devs[i].node << 24 | (uint32_t)devs[i].chan << 8 | 1;
      dd_lines(&devs[i]);
    } else if (devs[i].type == T_CONC) {
      MB(MB_PRESENT) = (uint32_t)devs[i].node << 24 | (uint32_t)devs[i].chan << 8 | 1;
      MB(MB_PRESENT) = (uint32_t)devs[i].node << 24 | (uint32_t)devs[i].chan2 << 8 | 1;
      conc_lines(&devs[i]);
    }
  status_word |= ST_READY;
  STATUS = status_word;
  uint32_t served = 0;
  for (;;) {
    uint32_t mc = MB(MB_MC);
    if (mc) {
      MB(MB_MC) = mc;
      if (mc & (1u << exp_node)) { exp_master_clear(); if (nexp) exp_lines(); }
      for (int i = 0; i < ndev; i++)
        if (devs[i].type == T_DD29 && (mc & (1u << devs[i].node))) { dd_master_clear(&devs[i]); dd_lines(&devs[i]); }
        else if (devs[i].type == T_CONC && (mc & (1u << devs[i].node))) { conc_master_clear(&devs[i]); conc_lines(&devs[i]); }
      dma_node = -1;
    }
    uint32_t r = MB(MB_REQ);
    if (r >> 31) {
      int node = (r >> 24) & 3, fn = (r >> 16) & 15, ch = (r >> 8) & 63;
      uint16_t data = MB(MB_REQ_DATA), res = 0;
      dev_t *d = ch < 64 ? chan_dev[node][ch] : 0;
      if (nexp && node == exp_node && ch == exp_chan) {
        res = exp_doio(fn, data);
        if (verbose && (fn == 010 || fn == 011 || fn == 013)) { puts_("  = "); puthex(res, 4); puts_("\n"); }
        exp_lines();
      } else if (d && d->type == T_CONC) {
        res = conc_doio(d, ch == d->chan2, fn, data);
        conc_lines(d);
      } else if (d) {
        res = dd_doio(d, fn, data);
        dd_lines(d);
      } else fatal("I/O to a channel the firmware does not serve", node, ch);
      MB(MB_ANSWER) = (uint32_t)node << 24 | res;
      if ((++served & 255) == 0) STATUS = status_word | served >> 8;
    }
    if (clock_tick()) exp_lines();
    uptime();
  }
}
