/* What loaded programs link against: the 8051's side of the names a program calls.  Built like the programs
 * (--stack-auto --xstack, every pointer is __xdata) with the types the host calls them with, and linked apart from the
 * firmware, right above it.  The firmware gives its symbols to the host (0xF6), which links each program against them. */
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned long uint32_t;
typedef long int32_t;
typedef unsigned long long uint64_t;
typedef long long int64_t;

/* the firmware's calls (crt0) take their args here: addr[8] data[8] fmt byte_en n */
#define REQ     ((__xdata uint8_t *)0x5DE0)
#define ADDR    (*(__xdata uint64_t *)0x5DE0)
#define DATA    (*(__xdata uint64_t *)0x5DE8)
#define DATA32  (*(__xdata uint32_t *)0x5DE8)
#define FMT     (*(__xdata uint16_t *)0x5DF0)
#define N       (*(__xdata uint8_t *)0x5DF2)
#define CLOCK   (*(__xdata uint32_t *)0x5DF8)
#define FW(at)  ((void (*)(__xdata uint8_t *))(at))
#define FW_TLP 0x16
#define FW_CLOCK 0x19
#define FW_CFG 0x1C
#define FW_SLEEP 0x1F

/* the gpu's memory, a dword or two at a time.  A read that failed is all ones */
static void tlp(uint64_t addr, uint16_t fmt, uint8_t n) { ADDR = addr; FMT = fmt; N = n; FW(FW_TLP)(REQ); }
void tlp_w4(uint64_t addr, uint32_t val) { DATA32 = val; tlp(addr, 0x0F60, 1); }
void tlp_w8(uint64_t addr, uint64_t val) { DATA = val; tlp(addr, 0x0F60, 2); }
uint32_t tlp_r4(uint64_t addr) { tlp(addr, 0x0F20, 1); return DATA32; }
uint64_t tlp_r8(uint64_t addr) { tlp(addr, 0x0F20, 2); return DATA; }

/* n bytes (whole dwords) to the gpu's memory, from XDATA or zeros */
void tlp_copy(uint64_t addr, __xdata uint32_t *src, uint64_t n) { for (uint16_t i = n; i; i -= 4, addr += 4) tlp_w4(addr, *src++); }
void tlp_zero(uint64_t addr, uint64_t n) { for (uint16_t i = n; i; i -= 4, addr += 4) tlp_w4(addr, 0); }

/* the gpu's config space: off is the offset, its bus above (bits 24+).  fd is not used */
int64_t pread(int32_t fd, __xdata uint32_t *buf, uint64_t n, int64_t off) {
  (void)fd; ADDR = off; DATA = 0; FMT = 0x04; N = n; FW(FW_CFG)(REQ); *buf = DATA32; return n;
}
int64_t pwrite(int32_t fd, __xdata uint32_t *buf, uint64_t n, int64_t off) {
  (void)fd; ADDR = off; DATA = *buf; FMT = 0x44; N = n; FW(FW_CFG)(REQ); return n;
}

int32_t usleep(uint32_t us) { DATA32 = us; FW(FW_SLEEP)((__xdata uint8_t *)&DATA32); return 0; }
int32_t clock_gettime(int32_t clk, __xdata uint64_t *ts) { /* the firmware counts a ms when it is asked */
  (void)clk; ((void (*)(void))FW_CLOCK)(); ts[0] = CLOCK / 1000; ts[1] = (CLOCK % 1000) * 1000000; return 0;
}

uint64_t memcpy(__xdata uint8_t *dst, __xdata uint8_t *src, uint64_t n) { for (uint16_t i = n; i; i--) *dst++ = *src++; return 0; }
uint64_t memset(__xdata uint8_t *dst, int32_t c, uint64_t n) { for (uint16_t i = n; i; i--) *dst++ = c; return 0; }
