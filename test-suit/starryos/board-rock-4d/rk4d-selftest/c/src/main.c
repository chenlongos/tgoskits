/*
 * Rock 4D first vertical-slice self test.
 *
 * Cases:
 *   bridge_absent (--expect-absent mode, for production kernels) the test
 *                 bridge node must NOT exist: /sys/kernel/debug/rockchip_test
 *                 is feature-gated and must never reach a production build
 *   device        every selected UART node exists and /dev/ttyS0 is present
 *   bridge        read-only debugfs bridge answers the documented commands
 *   clk           every selected baud clock is readable at the expected rate
 *   uart_loopback_internal  kernel-side MCR.LOOP data-path self-test per port
 *   uart_echo        framed host echo over the selected header UART
 *   echo_binary      32-byte 0x00..0x1F pattern
 *   echo_extreme     64-byte 0x00/0xFF/0x55/0xAA pattern
 *   echo_repeat      8 rounds of 16 bytes
 *   echo_baud        9600/115200/1500000 with in-band host baud handshake
 *   termios_readback CS8, no parity, 1 stop bit, speed readback
 *   gic           GICv2 info, Timer SPI 45 count, read-only affinity, SGI 15 IPI
 *   pll           read-only PLL rate/mode/lock decode for all seven RK3576 PLLs
 *   pmu           read-only status of all nineteen RK3576 power domains
 *   uart_throughput  1.5 Mbaud unidirectional host-echo throughput, >= 80 % of
 *                    the theoretical 150000 B/s (8N1), checked per direction
 *   uart_irq          per-tty top-half IRQ count delta around each throughput
 *                     direction: > 0 and no storm (at least 8 payload bytes/IRQ)
 *   mem           /proc/meminfo MemTotal above the 6 GiB board floor, the
 *                 read-only bridge `mem map` coverage vs MemTotal, a 32 MiB
 *                 anonymous mmap pattern write/read stress (bandwidth is
 *                 printed for reference only, not judged), and an SDMMC
 *                 file write + fsync + read-back DMA check
 *   gpio          bridge enumeration and config readback of the three
 *                 whitelisted pins, direction control, writes across two
 *                 banks, the physical GPIO3-A2 -> GPIO3-A3 loopback over
 *                 8 alternating rounds, the write-whitelist denials, and the
 *                 input restore of every pin (failures still run to restore)
 *
 * Markers:
 *   RK4D_BRIDGE_ABSENT_OK
 *   RK4D_GIC_OK / RK4D_GIC_IPI_OK / RK4D_GIC_SLICE_OK
 *   RK4D_PLL_INFO_OK / RK4D_PLL_GET_OK / RK4D_PLL_LOCK_OK / RK4D_PLL_SLICE_OK
 *   RK4D_PMU_LIST_OK / RK4D_PMU_STATUS_OK / RK4D_PMU_REJECT_OK / RK4D_PMU_OK
 *   RK4D_UART_CLK / RK4D_UART_LOOPBK_OK / RK4D_UART_ECHO* /
 *   RK4D_UART_THROUGHPUT / RK4D_UART_IRQ_OK / RK4D_UART_OK (each carries tty=)
 *   RK4D_UART_LIST <tty>=ok|console|no-device|no-bridge|error ...
 *   RK4D_MEM_INFO_OK / RK4D_MEM_MAP_OK / RK4D_MEM_STRESS_OK /
 *   RK4D_MEM_PATTERN_OK / RK4D_MEM_DMA_OK / RK4D_MEM_SLICE_OK
 *   RK4D_GPIO_ENUM_OK / RK4D_GPIO_CFG_OK / RK4D_GPIO_DIR_OK / RK4D_GPIO_WR_OK /
 *   RK4D_GPIO_LOOP_OK / RK4D_GPIO_DENY_OK / RK4D_GPIO_RST_OK / RK4D_GPIO_SLICE_OK
 *   RK4D_SLICE_LIST / RK4D_SLICE_OK
 *   RK4D_SLICE_FAIL <case> <detail>
 */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define BRIDGE_PATH "/sys/kernel/debug/rockchip_test"
#define UART0_PATH "/dev/ttyS0"
#define UART_PATH_MAX 24
/* --uart is repeatable, and the board exposes five testable ports today. */
#define MAX_UARTS 8
/* Must stay in sync with the bridge `clk list` answer. */
#define CLK_LIST                                                        \
    "names=uart2,uart2-pclk,uart3,uart3-pclk,uart4,uart4-pclk,"         \
    "uart7,uart7-pclk,uart10,uart10-pclk,sdmmc0,sdmmc0-hclk"
#define ECHO_TEXT "RK4D-ECHO"
#define ECHO_TEXT_LEN 9
#define ECHO_FRAME_TIMEOUT_MS 1000
#define ECHO_SYNC_TIMEOUT_MS 5000
#define ECHO_SYNC_RETRY_MS 100
#define ECHO_REPEAT_ROUNDS 8
#define ECHO_MAGIC0 0xA5
#define ECHO_MAGIC1 0x5A
#define ECHO_PROTOCOL_VERSION 2
#define ECHO_DATA_MAX 64
#define ECHO_FRAME_MAX_PAYLOAD (ECHO_DATA_MAX + 2)
#define ECHO_FRAME_MAX_BYTES (6 + ECHO_FRAME_MAX_PAYLOAD + 2)
#define DEFAULT_EXPECT_HZ 24000000ULL
#define BRIDGE_BUFFER 256
#define THROUGHPUT_TOTAL 65536
#define THROUGHPUT_CHUNK 4096
#define THROUGHPUT_TIMEOUT_MS 3000
/* 1500000 baud, 8N1 -> 10 bits per byte -> 150000 B/s theoretical.
 * The floor is 80%: the 90% target was investigated and proved unreachable
 * on this single-core build. Root cause (measured on board): every 64-byte
 * TX FIFO burst ends with one THRE interrupt round trip, and the IRQ-wake
 * plus scheduling latency of the task-mode serial worker costs ~66 us per
 * burst, capping sustained host-echo traffic at ~129 kB/s (86%) after the
 * driver burst-size and worker-budget fixes. 120000 B/s keeps a clear margin
 * above the pre-fix 107 kB/s so a regression to 16-byte bursts still fails. */
#define THROUGHPUT_MIN_BPS 120000ULL
/* Echo traffic can never beat the wire: samples above the line rate mean the
 * timing or the unit conversion is broken, or bytes were counted twice. */
#define THROUGHPUT_MAX_BPS 150000ULL
#define MEMINFO_PATH "/proc/meminfo"
/* Rock 4D ships 6 GiB LPDDR5 and U-Boot reports "DRAM: 6 GiB"; a MemTotal
 * below 5.5 GiB means the kernel lost a large chunk of usable RAM. */
#define MEM_MIN_TOTAL_KB (5ULL * 1024 * 1024 + 512ULL * 1024)
/* 32 MiB is far larger than the RK3576 L2, so the write/read pass lands
 * almost entirely on DDR rather than cache. */
#define MEM_MAP_BYTES (32UL * 1024 * 1024)
#define MEM_PATTERN_SEED 0x9E3779B97F4A7C15ULL
/* The bridge `mem map` answer lists every physical region; the RK3576 FDT
 * yields a few dozen MMIO/reserved/RAM lines, so it needs a bigger buffer
 * than BRIDGE_BUFFER. */
#define MEMMAP_BUFFER 8192
/* SDMMC DMA check: one mebibyte written to the ext4 root on the SD card,
 * fsynced, then read back and compared byte for byte. */
#define DMA_FILE "/root/rk4d-mem-dma.bin"
#define DMA_BYTES (1024 * 1024)
#define DMA_CHUNK 8192
/* The throughput run moves ~2.4k top-half IRQs for 64 KiB in each direction
 * (64-byte TX bursts, 48-byte RX trigger). A storm (per-byte RX IRQs or a
 * lost rearm) pushes the delta past one IRQ per 8 payload bytes. */
#define UART_IRQ_MAX_PER_BYTE 8
/* GPIO-05 physical loopback: alternating rounds driving GPIO3-A2 and reading
 * GPIO3-A3 back through the bridge. */
#define GPIO_LOOP_ROUNDS 8

static int failures;
/* Selected tty names. uart2 stays the default so --all keeps the first-phase
 * scope and only an explicit --uart widens it. */
static const char *uart_names[MAX_UARTS] = { "ttyS2" };
static int uart_count = 1;
static int uart_explicit;
/* Set while one port's echo cases run, so every marker and failure line
 * says which tty it belongs to without threading it through each helper. */
static const char *current_uart;

static void fail(const char *case_name, const char *format, ...)
{
    va_list args;

    failures++;
    printf("RK4D_SLICE_FAIL %s ", case_name);
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
    if (current_uart != NULL) {
        printf(" tty=%s", current_uart);
    }
    putchar('\n');
}

enum echo_frame_type {
    ECHO_TYPE_HELLO = 1,
    ECHO_TYPE_DATA = 2,
    ECHO_TYPE_SWITCH = 3,
    ECHO_TYPE_STREAM_START = 4,
    ECHO_TYPE_STREAM_END = 5,
    ECHO_TYPE_DONE = 6,
    ECHO_TYPE_ABORT = 7,
    ECHO_TYPE_STREAM_GO = 8,
};

enum echo_stream_direction {
    ECHO_STREAM_DIR_BOARD_TX = 1,
    ECHO_STREAM_DIR_HOST_TX = 2,
};

enum echo_case_id {
    ECHO_CASE_TEXT = 1,
    ECHO_CASE_BINARY = 2,
    ECHO_CASE_EXTREME = 3,
    ECHO_CASE_REPEAT = 4,
    ECHO_CASE_BAUD = 5,
};

static int tty_number(const char *tty)
{
    const char *digit;

    if (strncmp(tty, "ttyS", 4) != 0) {
        return -1;
    }
    for (digit = tty + 4; *digit != '\0'; digit++) {
        if (*digit < '0' || *digit > '9') {
            return -1;
        }
    }
    return digit == tty + 4 ? -1 : atoi(tty + 4);
}

static void tty_device_path(char *out, size_t n, const char *tty)
{
    snprintf(out, n, "/dev/%s", tty);
}

/* The ttyS<n> port is driven by the CRU clock named uart<n>. */
static void tty_clock_name(char *out, size_t n, const char *tty)
{
    snprintf(out, n, "uart%s", tty + strlen("ttyS"));
}

static int bridge_write(const char *command)
{
    int fd;
    size_t len = strlen(command);
    ssize_t written;

    fd = open(BRIDGE_PATH, O_WRONLY | O_TRUNC);
    if (fd < 0) {
        return -1;
    }
    written = write(fd, command, len);
    close(fd);
    return written == (ssize_t)len ? 0 : -1;
}

static int bridge_read(char *buffer, size_t capacity)
{
    int fd;
    ssize_t got;

    if (capacity == 0) {
        return -1;
    }
    fd = open(BRIDGE_PATH, O_RDONLY);
    if (fd < 0) {
        return -1;
    }
    got = read(fd, buffer, capacity - 1);
    close(fd);
    if (got < 0) {
        return -1;
    }
    buffer[got] = '\0';
    while (got > 0 && (buffer[got - 1] == '\n' || buffer[got - 1] == '\r')) {
        buffer[--got] = '\0';
    }
    return (int)got;
}

static int bridge_command(const char *command, char *buffer, size_t capacity)
{
    if (bridge_write(command) != 0) {
        return -1;
    }
    return bridge_read(buffer, capacity);
}

static void check_device(void)
{
    struct stat status;
    char path[UART_PATH_MAX];
    int i;

    if (stat(UART0_PATH, &status) != 0 || !S_ISCHR(status.st_mode)) {
        fail("device", "%s missing: console regression", UART0_PATH);
        return;
    }
    for (i = 0; i < uart_count; i++) {
        tty_device_path(path, sizeof(path), uart_names[i]);
        if (stat(path, &status) != 0 || !S_ISCHR(status.st_mode)) {
            fail("device", "%s missing: %s", path, strerror(errno));
            continue;
        }
        printf("RK4D_DEVICE %s %s ok\n", path, UART0_PATH);
    }
}

/* Production-kernel negative: the rk3576-test feature is off there, so the
 * bridge node must be absent. A present node means the test feature leaked
 * into a production build. */
static void check_bridge_absent(void)
{
    struct stat status;

    if (stat(BRIDGE_PATH, &status) == 0) {
        fail("bridge_absent", "%s exists: test feature leaked into production",
             BRIDGE_PATH);
        return;
    }
    if (errno != ENOENT) {
        fail("bridge_absent", "stat %s: %s", BRIDGE_PATH, strerror(errno));
        return;
    }
    printf("RK4D_BRIDGE_ABSENT_OK path=%s\n", BRIDGE_PATH);
}

static void check_bridge(void)
{
    char buffer[BRIDGE_BUFFER];

    if (bridge_command("version", buffer, sizeof(buffer)) < 0) {
        fail("bridge", "cannot access %s: %s", BRIDGE_PATH, strerror(errno));
        return;
    }
    if (strcmp(buffer, "OK version api=1 soc=rk3576") != 0) {
        fail("bridge", "unexpected version response: %s", buffer);
        return;
    }

    if (bridge_command("clk list", buffer, sizeof(buffer)) < 0) {
        fail("bridge", "clk list read failed");
        return;
    }
    if (strcmp(buffer, CLK_LIST) != 0) {
        fail("bridge", "unexpected clk list response: %s", buffer);
        return;
    }

    if (bridge_command("not-a-command", buffer, sizeof(buffer)) < 0) {
        fail("bridge", "unknown command response missing");
        return;
    }
    if (strcmp(buffer, "ERR EINVAL unknown command") != 0) {
        fail("bridge", "unexpected unknown command response: %s", buffer);
        return;
    }

    printf("RK4D_BRIDGE version=1 soc=rk3576 %s ok\n", CLK_LIST);
}

/* `clk get <name>` decoded to a rate, or -1 with the raw answer left in buffer. */
static int bridge_clock_hz(const char *clock, unsigned long long *hz,
                           char *buffer, size_t capacity)
{
    char command[64];
    char prefix[96];
    char *end = NULL;
    size_t prefix_len;

    snprintf(command, sizeof(command), "clk get %s", clock);
    if (bridge_command(command, buffer, capacity) < 0) {
        snprintf(buffer, capacity, "bridge access failed: %s", strerror(errno));
        return -1;
    }
    snprintf(prefix, sizeof(prefix), "OK clk_get name=%s hz=", clock);
    prefix_len = strlen(prefix);
    if (strncmp(buffer, prefix, prefix_len) != 0) {
        return -1;
    }
    errno = 0;
    *hz = strtoull(buffer + prefix_len, &end, 10);
    if (errno != 0 || end == buffer + prefix_len || *end != '\0') {
        return -1;
    }
    return 0;
}

static void check_clk(unsigned long long expect_hz)
{
    char buffer[BRIDGE_BUFFER];
    char clock[UART_PATH_MAX];
    unsigned long long actual_hz;
    int i;

    for (i = 0; i < uart_count; i++) {
        tty_clock_name(clock, sizeof(clock), uart_names[i]);
        if (bridge_clock_hz(clock, &actual_hz, buffer, sizeof(buffer)) != 0) {
            fail("clk", "clk get %s: %s", clock, buffer);
            continue;
        }
        if (actual_hz != expect_hz) {
            fail("clk", "%s=%llu expected=%llu", clock, actual_hz, expect_hz);
            continue;
        }
        printf("RK4D_CLK name=%s hz=%llu ok\n", clock, actual_hz);
    }
}

static int parse_hex_ulong(const char *text, unsigned long *value)
{
    char *end = NULL;

    errno = 0;
    *value = strtoul(text, &end, 16);
    if (errno != 0 || end == text || *end != '\0') {
        return -1;
    }
    return 0;
}

static int bridge_field_ull(const char *buffer, const char *key,
                            unsigned long long *value)
{
    const char *start = strstr(buffer, key);
    char *end = NULL;

    if (start == NULL) {
        return -1;
    }
    start += strlen(key);
    errno = 0;
    *value = strtoull(start, &end, 10);
    if (errno != 0 || end == start) {
        return -1;
    }
    return 0;
}

static int bridge_field_ll(const char *buffer, const char *key, long long *value)
{
    const char *start = strstr(buffer, key);
    char *end = NULL;

    if (start == NULL) {
        return -1;
    }
    start += strlen(key);
    errno = 0;
    *value = strtoll(start, &end, 10);
    if (errno != 0 || end == start) {
        return -1;
    }
    return 0;
}

static int bridge_field_hex(const char *buffer, const char *key,
                            unsigned long long *value)
{
    const char *start = strstr(buffer, key);
    char *end = NULL;

    if (start == NULL) {
        return -1;
    }
    start += strlen(key);
    errno = 0;
    *value = strtoull(start, &end, 16);
    if (errno != 0 || end == start) {
        return -1;
    }
    return 0;
}

static int bridge_field_text(const char *buffer, const char *key,
                             char *value, size_t capacity)
{
    const char *start = strstr(buffer, key);
    size_t length;

    if (start == NULL) {
        return -1;
    }
    start += strlen(key);
    length = strcspn(start, " \r\n");
    if (length == 0 || length >= capacity) {
        return -1;
    }
    memcpy(value, start, length);
    value[length] = '\0';
    return 0;
}

static int sysreg_read_offset(unsigned long offset, unsigned long *value,
                              char *response, size_t capacity)
{
    char command[64];
    char prefix[96];
    int length;

    length = snprintf(command, sizeof(command), "sysreg read pmu0-grf 0x%lx", offset);
    if (length < 0 || (size_t)length >= sizeof(command)) {
        snprintf(response, capacity, "command format error");
        return -1;
    }
    if (bridge_command(command, response, capacity) < 0) {
        snprintf(response, capacity, "bridge access failed: %s", strerror(errno));
        return -1;
    }

    length = snprintf(prefix, sizeof(prefix),
                      "OK sysreg_read region=pmu0-grf offset=0x%lx value=0x",
                      offset);
    if (length < 0 || (size_t)length >= sizeof(prefix)) {
        snprintf(response, capacity, "prefix format error");
        return -1;
    }
    if (strncmp(response, prefix, (size_t)length) != 0 ||
        parse_hex_ulong(response + length, value) != 0) {
        return -1;
    }
    return 0;
}

static int expect_bridge(const char *case_name, const char *command,
                         const char *expected, const char *label)
{
    char buffer[BRIDGE_BUFFER];

    if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
        fail(case_name, "%s: bridge access failed: %s", label, strerror(errno));
        return -1;
    }
    if (strcmp(buffer, expected) != 0) {
        fail(case_name, "%s: expected \"%s\", got \"%s\"", label, expected, buffer);
        return -1;
    }
    return 0;
}

static void check_cru(void)
{
    char buffer[BRIDGE_BUFFER];
    const char *sd_prefix = "OK clk_get name=sdmmc0 hz=";
    unsigned long long sd_hz;
    char *end = NULL;

    if (expect_bridge("cru_clk", "clk get uart2",
                      "OK clk_get name=uart2 hz=24000000", "uart2 rate") != 0) {
        return;
    }
    printf("RK4D_CRU_CLK_OK name=uart2 hz=24000000\n");

    if (bridge_command("clk get sdmmc0", buffer, sizeof(buffer)) < 0) {
        fail("cru_clk", "clk get sdmmc0 failed");
        return;
    }
    if (strncmp(buffer, sd_prefix, strlen(sd_prefix)) != 0) {
        fail("cru_clk", "unexpected sdmmc0 response: %s", buffer);
        return;
    }
    errno = 0;
    sd_hz = strtoull(buffer + strlen(sd_prefix), &end, 10);
    if (errno != 0 || end == buffer + strlen(sd_prefix) || *end != '\0' || sd_hz == 0) {
        fail("cru_clk", "cannot parse sdmmc0 rate: %s", buffer);
        return;
    }
    printf("RK4D_CRU_SD_OK name=sdmmc0 hz=%llu\n", sd_hz);

    if (expect_bridge("cru_gate", "clk is-enabled uart2",
                      "OK clk_is_enabled name=uart2 enabled=1", "uart2 enabled") != 0 ||
        expect_bridge("cru_gate", "clk disable uart2",
                      "OK clk_disable name=uart2 observed=0 restored=1", "uart2 gate") != 0) {
        return;
    }
    printf("RK4D_CRU_GATE_OK name=uart2 observed=0 restored=1\n");

    if (expect_bridge("cru_rate", "clk set uart2 24000000",
                      "OK clk_set name=uart2 hz=24000000", "uart2 set rate") != 0) {
        return;
    }
    printf("RK4D_CRU_RATE_OK name=uart2 hz=24000000\n");

    if (expect_bridge("cru_reset", "reset state 690",
                      "OK reset_state id=690 asserted=0", "reset 690 state") != 0 ||
        expect_bridge("cru_reset", "reset deassert 690",
                      "OK reset_deassert id=690 asserted=0", "reset 690 deassert") != 0) {
        return;
    }
    printf("RK4D_CRU_RESET_OK id=690 asserted=0\n");

    if (expect_bridge("cru_unsupported", "clk get uart2-pclk",
                      "ERR EINVAL unsupported clock", "uart2-pclk") != 0 ||
        expect_bridge("cru_unsupported", "clk get uart5",
                      "ERR EPERM clock not whitelisted", "uart5") != 0 ||
        expect_bridge("cru_unsupported", "reset state 9999",
                      "ERR EINVAL unsupported reset", "unknown reset") != 0) {
        return;
    }
    printf("RK4D_CRU_UNSUPPORTED_OK clk=uart2-pclk,uart5 reset=9999\n");

    printf("RK4D_CRU_SLICE_OK\n");
}

static void check_timer(void)
{
    char buffer[BRIDGE_BUFFER];
    char source[16];
    char mode[16];
    unsigned long long base = 0;
    unsigned long long hz = 0;
    unsigned long long irq = 0;
    unsigned long long samples = 0;
    unsigned long long wraps = 0;
    unsigned long long mono = 0;
    unsigned long long sample_hz = 0;
    long long err_ppm = 0;

    if (bridge_command("timer info", buffer, sizeof(buffer)) < 0) {
        fail("timer_info", "timer info failed: %s", strerror(errno));
        return;
    }
    if (strncmp(buffer, "OK timer_info ", 14) != 0) {
        fail("timer_info", "unexpected response: %s", buffer);
        return;
    }
    if (bridge_field_hex(buffer, "base=0x", &base) != 0 || base != 0x2acc0000ULL) {
        fail("timer_info", "unexpected base: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " hz=", &hz) != 0 || hz == 0) {
        fail("timer_info", "missing hz: %s", buffer);
        return;
    }
    if (bridge_field_text(buffer, " src=", source, sizeof(source)) != 0) {
        fail("timer_info", "missing src: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " irq=", &irq) != 0 || irq != 77) {
        fail("timer_info", "unexpected irq: %s", buffer);
        return;
    }
    if (bridge_field_text(buffer, " mode=", mode, sizeof(mode)) != 0 ||
        strcmp(mode, "free-run") != 0) {
        fail("timer_info", "unexpected mode: %s", buffer);
        return;
    }
    if (strcmp(source, "xin24m") == 0) {
        if (hz != 24000000ULL) {
            fail("timer_info", "src=xin24m hz=%llu", hz);
            return;
        }
    } else if (strcmp(source, "cpll_div10") == 0) {
        if (hz != 100000000ULL) {
            fail("timer_info", "src=cpll_div10 hz=%llu", hz);
            return;
        }
    } else {
        fail("timer_info", "unknown src=%s", source);
        return;
    }
    printf("RK4D_TIMER_INFO_OK base=0x2acc0000 hz=%llu src=%s irq=77\n", hz, source);

    if (bridge_command("timer sample 32", buffer, sizeof(buffer)) < 0) {
        fail("timer_mono", "timer sample failed: %s", strerror(errno));
        return;
    }
    if (strncmp(buffer, "OK timer_sample ", 16) != 0) {
        fail("timer_mono", "unexpected response: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " samples=", &samples) != 0 || samples != 32) {
        fail("timer_mono", "unexpected sample count: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " wraps=", &wraps) != 0) {
        fail("timer_mono", "missing wraps: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " mono=", &mono) != 0 || mono != 1) {
        fail("timer_mono", "samples are not strictly monotonic: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " hz=", &sample_hz) != 0 || sample_hz != hz) {
        fail("timer_freq", "sample hz mismatch: %s", buffer);
        return;
    }
    if (bridge_field_ll(buffer, " err_ppm=", &err_ppm) != 0) {
        fail("timer_freq", "missing err_ppm: %s", buffer);
        return;
    }
    if (err_ppm < -10000 || err_ppm > 10000) {
        fail("timer_freq", "err_ppm=%lld outside +/-10000", err_ppm);
        return;
    }
    printf("RK4D_TIMER_MONO_OK samples=%llu wraps=%llu\n", samples, wraps);
    printf("RK4D_TIMER_FREQ_OK hz=%llu err_ppm=%lld\n", sample_hz, err_ppm);

    {
        unsigned long long pending = 0;
        unsigned long long elapsed_us = 0;
        unsigned long long max_us = 0;
        int round;

        for (round = 0; round < 3; round++) {
            if (bridge_command("timer oneshot 1000", buffer, sizeof(buffer)) < 0) {
                fail("timer_oneshot", "round=%d bridge failed: %s", round, strerror(errno));
                return;
            }
            if (strncmp(buffer, "OK timer_oneshot ", 17) != 0) {
                fail("timer_oneshot", "round=%d unexpected response: %s", round, buffer);
                return;
            }
            if (bridge_field_ull(buffer, " pending=", &pending) != 0 || pending != 1) {
                fail("timer_oneshot", "round=%d pending not set: %s", round, buffer);
                return;
            }
            if (bridge_field_ull(buffer, " elapsed_us=", &elapsed_us) != 0) {
                fail("timer_oneshot", "round=%d missing elapsed: %s", round, buffer);
                return;
            }
            if (elapsed_us < 500 || elapsed_us > 5000) {
                fail("timer_oneshot", "round=%d elapsed_us=%llu outside 500..5000",
                     round, elapsed_us);
                return;
            }
            if (elapsed_us > max_us) {
                max_us = elapsed_us;
            }
        }
        printf("RK4D_TIMER_ONESHOT_OK us=1000 pending=1 rounds=3 max_elapsed_us=%llu\n",
               max_us);

        if (bridge_command("timer info", buffer, sizeof(buffer)) < 0 ||
            bridge_field_text(buffer, " mode=", mode, sizeof(mode)) != 0 ||
            strcmp(mode, "free-run") != 0) {
            fail("timer_restore", "mode is not free-run: %s", buffer);
            return;
        }
        {
            unsigned long long ticks = 0;

            if (bridge_command("timer read", buffer, sizeof(buffer)) < 0 ||
                bridge_field_ull(buffer, " ticks=", &ticks) != 0) {
                fail("timer_restore", "timer read failed: %s", buffer);
                return;
            }
        }
        printf("RK4D_TIMER_RESTORE_OK mode=free-run mono=1\n");
    }

    {
        unsigned long long count = 0;
        unsigned long long latency_us = 0;
        unsigned long long quiet = 0;
        unsigned long long max_latency = 0;
        int round;

        for (round = 0; round < 3; round++) {
            if (bridge_command("timer irq-test 1000", buffer, sizeof(buffer)) < 0) {
                fail("timer_irq", "round=%d bridge failed: %s", round, strerror(errno));
                return;
            }
            if (strncmp(buffer, "OK timer_irq ", 13) != 0) {
                fail("timer_irq", "round=%d unexpected response: %s", round, buffer);
                return;
            }
            if (bridge_field_ull(buffer, " count=", &count) != 0 || count != 1) {
                fail("timer_irq", "round=%d unexpected count: %s", round, buffer);
                return;
            }
            if (bridge_field_ull(buffer, " latency_us=", &latency_us) != 0) {
                fail("timer_irq", "round=%d missing latency: %s", round, buffer);
                return;
            }
            if (latency_us < 500 || latency_us > 5000) {
                fail("timer_irq", "round=%d latency_us=%llu outside 500..5000",
                     round, latency_us);
                return;
            }
            if (bridge_field_ull(buffer, " quiet=", &quiet) != 0 || quiet != 1) {
                fail("timer_irq", "round=%d retrigger while enabled: %s", round, buffer);
                return;
            }
            if (bridge_field_text(buffer, " mode=", mode, sizeof(mode)) != 0 ||
                strcmp(mode, "free-run") != 0) {
                fail("timer_irq", "round=%d mode not restored: %s", round, buffer);
                return;
            }
            if (latency_us > max_latency) {
                max_latency = latency_us;
            }
        }
        printf("RK4D_TIMER_IRQ_OK rounds=3 count=1 max_latency_us=%llu\n", max_latency);
        printf("RK4D_TIMER_IRQ_QUIET_OK quiet=1\n");
    }

    printf("RK4D_TIMER_SLICE_OK\n");
}

static void check_gic(void)
{
    char buffer[BRIDGE_BUFFER];
    unsigned long long version = 0;
    unsigned long long domain = 0;
    unsigned long long cpus = 0;
    unsigned long long max_irq = 0;
    unsigned long long before = 0;
    unsigned long long after = 0;
    unsigned long long last_cpu = 0;
    unsigned long long p50_ns = 0;
    unsigned long long timeouts = 0;
    unsigned long long bench_cpu = 0;
    unsigned long long candidate;

    if (bridge_command("gic info", buffer, sizeof(buffer)) < 0) {
        fail("gic_info", "bridge failed: %s", strerror(errno));
        return;
    }
    if (strncmp(buffer, "OK gic_info ", 12) != 0) {
        fail("gic_info", "unexpected response: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " version=", &version) != 0 || version != 2) {
        fail("gic_info", "unexpected version: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " domain=", &domain) != 0) {
        fail("gic_info", "missing domain: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " cpus=", &cpus) != 0 || cpus == 0) {
        fail("gic_info", "invalid cpu count: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " max_irq=", &max_irq) != 0 || max_irq <= 77) {
        fail("gic_info", "invalid max_irq: %s", buffer);
        return;
    }
    printf("RK4D_GIC_INFO_OK version=%llu domain=%llu cpus=%llu max_irq=%llu\n",
           version, domain, cpus, max_irq);

    if (bridge_command("gic irq-count 77", buffer, sizeof(buffer)) < 0) {
        fail("gic_irq", "irq-count before failed: %s", strerror(errno));
        return;
    }
    if (bridge_field_ull(buffer, " count=", &before) != 0) {
        fail("gic_irq", "missing initial count: %s", buffer);
        return;
    }

    if (bridge_command("timer irq-test 1000", buffer, sizeof(buffer)) < 0) {
        fail("gic_irq", "timer irq-test failed: %s", strerror(errno));
        return;
    }
    if (strncmp(buffer, "OK timer_irq ", 13) != 0) {
        fail("gic_irq", "unexpected timer irq response: %s", buffer);
        return;
    }

    if (bridge_command("gic irq-count 77", buffer, sizeof(buffer)) < 0) {
        fail("gic_irq", "irq-count after failed: %s", strerror(errno));
        return;
    }
    if (bridge_field_ull(buffer, " count=", &after) != 0 || after != before + 1) {
        fail("gic_irq", "count did not increase by one (before=%llu): %s",
             before, buffer);
        return;
    }
    printf("RK4D_GIC_OK irq=77 total=%llu\n", after);
    printf("RK4D_GIC_IRQ_OK irq=77 delta=1 total=%llu\n", after);

    if (bridge_command("gic affinity 77", buffer, sizeof(buffer)) < 0) {
        fail("gic_affinity", "bridge failed: %s", strerror(errno));
        return;
    }
    if (strncmp(buffer, "OK gic_affinity ", 16) != 0 ||
        strstr(buffer, " affinity=any") == NULL) {
        fail("gic_affinity", "unexpected response: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " last_cpu=", &last_cpu) != 0 || last_cpu >= cpus) {
        fail("gic_affinity", "invalid last_cpu: %s", buffer);
        return;
    }
    printf("RK4D_GIC_AFFINITY_OK irq=77 affinity=any last_cpu=%llu\n", last_cpu);

    if (cpus < 2) {
        printf("RK4D_GIC_IPI_SKIPPED cpus=%llu reason=single-core\n", cpus);
        return;
    }

    for (candidate = 1; candidate < cpus; candidate++) {
        char command[64];

        snprintf(command, sizeof(command), "gic ipi-bench %llu 1000", candidate);
        if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
            fail("gic_ipi", "cpu=%llu bridge failed: %s", candidate, strerror(errno));
            return;
        }
        if (strncmp(buffer, "OK gic_ipi_bench ", 17) == 0) {
            bench_cpu = candidate;
            break;
        }
        if (strstr(buffer, "ERR EINVAL gic same cpu") != NULL) {
            continue;
        }
        fail("gic_ipi", "cpu=%llu unexpected response: %s", candidate, buffer);
        return;
    }
    if (bench_cpu == 0) {
        fail("gic_ipi", "no usable target cpu");
        return;
    }
    if (bridge_field_ull(buffer, " p50_ns=", &p50_ns) != 0) {
        fail("gic_ipi", "missing p50: %s", buffer);
        return;
    }
    if (bridge_field_ull(buffer, " timeouts=", &timeouts) != 0 || timeouts != 0) {
        fail("gic_ipi", "timeouts observed: %s", buffer);
        return;
    }
    if (p50_ns >= 5000) {
        fail("gic_ipi", "p50_ns=%llu exceeds 5000", p50_ns);
        return;
    }
    printf("RK4D_GIC_IPI_OK cpu=%llu iters=1000 p50_ns=%llu\n", bench_cpu, p50_ns);
    printf("RK4D_GIC_SLICE_OK\n");
}

struct pll_expect {
    const char *name;
    unsigned long long hz;
};

static int rate_matches(unsigned long long actual, unsigned long long expect)
{
    unsigned long long difference = actual > expect ? actual - expect : expect - actual;

    return difference * 1000ULL <= expect;
}

static int pll_lock_required(const char *name)
{
    return strcmp(name, "cpll") == 0 || strcmp(name, "gpll") == 0 ||
           strcmp(name, "aupll") == 0;
}

static void check_pll(void)
{
    static const struct pll_expect expected[] = {
        {"bpll", 816000000ULL},  {"lpll", 816000000ULL},
        {"vpll", 594000000ULL},  {"aupll", 786432000ULL},
        {"cpll", 1000000000ULL}, {"gpll", 1188000000ULL},
        {"ppll", 1300000000ULL},
    };
    char summary[BRIDGE_BUFFER] = {0};
    char buffer[BRIDGE_BUFFER];
    size_t index;

    if (expect_bridge("pll_list", "pll list",
                      "OK pll_list names=bpll,lpll,vpll,aupll,cpll,gpll,ppll",
                      "pll list") != 0) {
        return;
    }

    for (index = 0; index < sizeof(expected) / sizeof(expected[0]); index++) {
        char command[64];
        char mode[16];
        unsigned long long hz = 0;
        unsigned long long locked = 0;
        unsigned long long pwrdn = 0;
        unsigned long long m = 0;
        unsigned long long p = 0;
        unsigned long long s = 0;
        unsigned long long k = 0;
        size_t used;

        snprintf(command, sizeof(command), "pll get %s", expected[index].name);
        if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
            fail("pll_get", "%s bridge failed: %s", expected[index].name,
                 strerror(errno));
            return;
        }
        if (strncmp(buffer, "OK pll_get ", 11) != 0) {
            fail("pll_get", "%s unexpected response: %s", expected[index].name,
                 buffer);
            return;
        }
        if (bridge_field_ull(buffer, " hz=", &hz) != 0 ||
            !rate_matches(hz, expected[index].hz)) {
            fail("pll_get", "%s expected %llu Hz: %s", expected[index].name,
                 expected[index].hz, buffer);
            return;
        }
        if (bridge_field_text(buffer, " mode=", mode, sizeof(mode)) != 0 ||
            strcmp(mode, "normal") != 0) {
            fail("pll_get", "%s unexpected mode: %s", expected[index].name,
                 buffer);
            return;
        }
        if (bridge_field_ull(buffer, " locked=", &locked) != 0 ||
            bridge_field_ull(buffer, " pwrdn=", &pwrdn) != 0 ||
            bridge_field_ull(buffer, " m=", &m) != 0 ||
            bridge_field_ull(buffer, " p=", &p) != 0 ||
            bridge_field_ull(buffer, " s=", &s) != 0 ||
            bridge_field_ull(buffer, " k=", &k) != 0) {
            fail("pll_get", "%s missing fields: %s", expected[index].name,
                 buffer);
            return;
        }
        if (pll_lock_required(expected[index].name) &&
            (locked != 1 || pwrdn != 0)) {
            fail("pll_lock", "%s locked=%llu pwrdn=%llu", expected[index].name,
                 locked, pwrdn);
            return;
        }

        used = strlen(summary);
        snprintf(summary + used, sizeof(summary) - used, "%s%s=%llu",
                 index == 0 ? "" : " ", expected[index].name, hz);
    }

    printf("RK4D_PLL_INFO_OK count=%zu\n",
           sizeof(expected) / sizeof(expected[0]));
    printf("RK4D_PLL_GET_OK %s\n", summary);
    printf("RK4D_PLL_LOCK_OK cpll=1 gpll=1 aupll=1\n");
    printf("RK4D_PLL_SLICE_OK\n");
}

static const char *const pmu_domains[] = {
    "npu",    "nputop", "npu0",   "npu1",  "gpu",
    "nvm",    "sdgmac", "usb",    "php",   "subphp",
    "audio",  "vepu0",  "vepu1",  "vpu",   "vdec",
    "vi",     "vo0",    "vo1",    "vop",
};
#define PMU_DOMAIN_COUNT (sizeof(pmu_domains) / sizeof(pmu_domains[0]))

/* Returns 0 on "OK pmu_status name=<name> powered=<0|1>" and stores the
 * value; on failure fills response with the reason or raw reply. */
static int pmu_read_status(const char *name, int *powered,
                           char *response, size_t capacity)
{
    char command[64];
    char prefix[96];
    int length;

    length = snprintf(command, sizeof(command), "pmu status %s", name);
    if (length < 0 || (size_t)length >= sizeof(command)) {
        snprintf(response, capacity, "command format error");
        return -1;
    }
    if (bridge_command(command, response, capacity) < 0) {
        snprintf(response, capacity, "bridge access failed: %s", strerror(errno));
        return -1;
    }
    length = snprintf(prefix, sizeof(prefix), "OK pmu_status name=%s powered=", name);
    if (length < 0 || (size_t)length >= sizeof(prefix)) {
        snprintf(response, capacity, "prefix format error");
        return -1;
    }
    if (strncmp(response, prefix, (size_t)length) != 0) {
        return -1;
    }
    if (response[length] == '1' && response[length + 1] == '\0') {
        *powered = 1;
        return 0;
    }
    if (response[length] == '0' && response[length + 1] == '\0') {
        *powered = 0;
        return 0;
    }
    return -1;
}

static void check_pmu(void)
{
    static const char expected_list[] =
        "OK pmu_list count=19 "
        "names=npu,nputop,npu0,npu1,gpu,nvm,sdgmac,usb,php,subphp,"
        "audio,vepu0,vepu1,vpu,vdec,vi,vo0,vo1,vop";
    char buffer[BRIDGE_BUFFER];
    char response[BRIDGE_BUFFER];
    size_t index;
    int powered_count = 0;
    int off_count = 0;

    if (bridge_command("pmu list", buffer, sizeof(buffer)) < 0) {
        fail("pmu_list", "bridge access failed: %s", strerror(errno));
        return;
    }
    if (strcmp(buffer, expected_list) != 0) {
        fail("pmu_list", "unexpected response: %s", buffer);
        return;
    }
    printf("RK4D_PMU_LIST_OK count=%d\n", (int)PMU_DOMAIN_COUNT);

    for (index = 0; index < PMU_DOMAIN_COUNT; index++) {
        int first = -1;
        int second = -1;

        if (pmu_read_status(pmu_domains[index], &first,
                            response, sizeof(response)) != 0) {
            fail("pmu_status", "domain=%s read: %s", pmu_domains[index], response);
            return;
        }
        /* Second read: the bridge must reflect live status bits and the
         * power state must not drift while the test runs. */
        if (pmu_read_status(pmu_domains[index], &second,
                            response, sizeof(response)) != 0) {
            fail("pmu_status", "domain=%s second read: %s", pmu_domains[index], response);
            return;
        }
        if (first != second) {
            fail("pmu_status", "domain=%s unstable: first=%d second=%d",
                 pmu_domains[index], first, second);
            return;
        }
        if (first) {
            powered_count++;
        } else {
            off_count++;
        }
    }
    printf("RK4D_PMU_STATUS_OK domains=%d powered=%d off=%d\n",
           (int)PMU_DOMAIN_COUNT, powered_count, off_count);

    if (bridge_command("pmu status not-a-domain", buffer, sizeof(buffer)) < 0) {
        fail("pmu_reject", "bridge access failed: %s", strerror(errno));
        return;
    }
    if (strcmp(buffer, "ERR EINVAL unknown domain") != 0) {
        fail("pmu_reject", "unexpected response: %s", buffer);
        return;
    }
    printf("RK4D_PMU_REJECT_OK domain=not-a-domain\n");
    printf("RK4D_PMU_OK\n");
}

static int check_sysreg_whitelist(unsigned long *value_0x40)
{
    static const unsigned long offsets[] = {0x0, 0x4, 0x8, 0x40};
    char response[BRIDGE_BUFFER];
    size_t index;

    for (index = 0; index < sizeof(offsets) / sizeof(offsets[0]); index++) {
        unsigned long first = 0;
        unsigned long second = 0;

        if (sysreg_read_offset(offsets[index], &first, response, sizeof(response)) != 0) {
            fail("sysreg_whitelist", "offset=0x%lx first read: %s", offsets[index], response);
            return -1;
        }
        if (sysreg_read_offset(offsets[index], &second, response, sizeof(response)) != 0) {
            fail("sysreg_whitelist", "offset=0x%lx second read: %s", offsets[index], response);
            return -1;
        }
        if (first != second) {
            fail("sysreg_whitelist", "offset=0x%lx unstable: first=0x%lx second=0x%lx",
                 offsets[index], first, second);
            return -1;
        }
        if (offsets[index] == 0x40UL) {
            *value_0x40 = first;
        }
    }

    printf("RK4D_SYSREG_WHITELIST ok offsets=0x0,0x4,0x8,0x40\n");
    return 0;
}

static int check_sysreg_reject(void)
{
    static const struct {
        const char *command;
        const char *expected;
        const char *label;
    } cases[] = {
        {"sysreg read pmu0-grf 0x1000", "ERR EPERM offset not whitelisted", "offset 0x1000"},
        {"sysreg read pmu0-grf 0xffc", "ERR EPERM offset not whitelisted", "offset 0xffc"},
        {"sysreg read pmu0-grf 0x41", "ERR EINVAL unaligned offset", "offset 0x41"},
        {"sysreg read foo 0x40", "ERR EPERM region not whitelisted", "region foo"},
        {"sysreg read pmu0-grf zz", "ERR EINVAL offset", "offset zz"},
    };
    size_t index;

    for (index = 0; index < sizeof(cases) / sizeof(cases[0]); index++) {
        if (expect_bridge("sysreg_reject", cases[index].command,
                          cases[index].expected, cases[index].label) != 0) {
            return -1;
        }
    }

    printf("RK4D_SYSREG_REJECT ok eperm=0x1000,0xffc einval=0x41 region=foo syntax=zz\n");
    return 0;
}

static int check_sysreg_readonly(void)
{
    if (expect_bridge("sysreg_readonly", "sysreg write pmu0-grf 0x40 0x1",
                      "ERR EINVAL unknown command", "write") != 0) {
        return -1;
    }

    printf("RK4D_SYSREG_READONLY ok write=unknown-command\n");
    return 0;
}

static void check_sysreg(void)
{
    unsigned long value = 0;

    if (check_sysreg_whitelist(&value) != 0) {
        return;
    }
    if (check_sysreg_reject() != 0) {
        return;
    }
    if (check_sysreg_readonly() != 0) {
        return;
    }

    printf("RK4D_SYSREG_SLICE_OK value=0x%lx\n", value);
}

static int write_all(int fd, const unsigned char *buffer, size_t length)
{
    size_t written = 0;

    while (written < length) {
        ssize_t count = write(fd, buffer + written, length - written);
        if (count < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (count == 0) {
            return -1;
        }
        written += (size_t)count;
    }
    return 0;
}

static int apply_raw_speed(int fd, speed_t speed)
{
    struct termios raw;

    if (tcgetattr(fd, &raw) != 0) {
        return -1;
    }
    cfmakeraw(&raw);
    raw.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    raw.c_cflag |= CS8 | CLOCAL | CREAD;
    if (cfsetispeed(&raw, speed) != 0 || cfsetospeed(&raw, speed) != 0) {
        return -1;
    }
    return tcsetattr(fd, TCSANOW, &raw);
}

static unsigned long baud_number(speed_t speed)
{
    switch (speed) {
    case B9600:
        return 9600;
    case B115200:
        return 115200;
#ifdef B1500000
    case B1500000:
        return 1500000;
#endif
    default:
        return 0;
    }
}

static void run_termios_readback(int fd)
{
    struct termios current;
    speed_t speed = B115200;

    if (apply_raw_speed(fd, speed) != 0) {
        fail("termios_readback", "tcsetattr 115200: %s", strerror(errno));
        return;
    }
    if (tcgetattr(fd, &current) != 0) {
        fail("termios_readback", "tcgetattr: %s", strerror(errno));
        return;
    }
    if ((current.c_cflag & CSIZE) != CS8) {
        fail("termios_readback", "CSIZE is not CS8");
        return;
    }
    if (current.c_cflag & PARENB) {
        fail("termios_readback", "PARENB is set");
        return;
    }
    if (current.c_cflag & CSTOPB) {
        fail("termios_readback", "CSTOPB is set");
        return;
    }
    if (cfgetispeed(&current) != speed || cfgetospeed(&current) != speed) {
        fail("termios_readback", "speed readback is not 115200");
        return;
    }

    printf("RK4D_UART_TERMIOS tty=%s cs8=1 parity=0 stop=1 speed=115200 ok\n",
           current_uart);
}

static unsigned long long monotonic_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (unsigned long long)ts.tv_sec * 1000000ULL +
           (unsigned long long)ts.tv_nsec / 1000ULL;
}


static void echo_put_le32(unsigned char *out, unsigned long value)
{
    out[0] = (unsigned char)(value & 0xFFUL);
    out[1] = (unsigned char)((value >> 8) & 0xFFUL);
    out[2] = (unsigned char)((value >> 16) & 0xFFUL);
    out[3] = (unsigned char)((value >> 24) & 0xFFUL);
}

static unsigned short echo_crc16(const unsigned char *data, size_t length)
{
    unsigned short crc = 0xFFFF;
    size_t i;
    int bit;

    for (i = 0; i < length; i++) {
        crc ^= (unsigned short)((unsigned short)data[i] << 8);
        for (bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000) != 0) {
                crc = (unsigned short)((crc << 1) ^ 0x1021);
            } else {
                crc = (unsigned short)(crc << 1);
            }
        }
    }
    return crc;
}

static int echo_read_byte_deadline(int fd, unsigned char *byte,
                                   unsigned long long deadline)
{
    for (;;) {
        unsigned long long now = monotonic_us();
        int timeout_ms;
        struct pollfd poll_fd;
        int ready;
        ssize_t count;

        if (now >= deadline) {
            return -1;
        }
        timeout_ms = (int)((deadline - now + 999ULL) / 1000ULL);
        poll_fd.fd = fd;
        poll_fd.events = POLLIN;
        poll_fd.revents = 0;
        ready = poll(&poll_fd, 1, timeout_ms);
        if (ready < 0 && errno == EINTR) {
            continue;
        }
        if (ready <= 0) {
            return -1;
        }
        count = read(fd, byte, 1);
        if (count == 1) {
            return 0;
        }
        if (count < 0 && (errno == EINTR || errno == EAGAIN)) {
            continue;
        }
        return -1;
    }
}

/* Returns 0 on a complete CRC-valid frame, -1 on timeout/io, and -2 when a
 * magic candidate has an invalid length or CRC. */
static int echo_read_frame(int fd, unsigned char *raw, size_t *raw_len,
                           int timeout_ms)
{
    unsigned long long deadline =
        monotonic_us() + (unsigned long long)timeout_ms * 1000ULL;
    unsigned char byte;
    size_t got = 0;
    size_t payload_len;
    size_t total;
    unsigned short crc;

    while (got < 2) {
        if (echo_read_byte_deadline(fd, &byte, deadline) != 0) {
            return -1;
        }
        if (got == 0) {
            if (byte == ECHO_MAGIC0) {
                raw[0] = byte;
                got = 1;
            }
        } else if (byte == ECHO_MAGIC1) {
            raw[1] = byte;
            got = 2;
        } else if (byte == ECHO_MAGIC0) {
            raw[0] = byte;
            got = 1;
        } else {
            got = 0;
        }
    }

    while (got < 6) {
        if (echo_read_byte_deadline(fd, &byte, deadline) != 0) {
            return -1;
        }
        raw[got++] = byte;
    }
    payload_len = (size_t)raw[4] | ((size_t)raw[5] << 8);
    if (payload_len > ECHO_FRAME_MAX_PAYLOAD) {
        return -2;
    }
    total = 6 + payload_len + 2;
    while (got < total) {
        if (echo_read_byte_deadline(fd, &byte, deadline) != 0) {
            return -1;
        }
        raw[got++] = byte;
    }
    crc = (unsigned short)((unsigned short)raw[total - 2] |
                           ((unsigned short)raw[total - 1] << 8));
    if (echo_crc16(raw + 2, 4 + payload_len) != crc) {
        return -2;
    }
    *raw_len = total;
    return 0;
}

static int echo_encode_frame(unsigned char *raw, size_t *raw_len,
                             unsigned char type, unsigned char seq,
                             const unsigned char *payload, size_t payload_len)
{
    unsigned short crc;

    if (payload_len > ECHO_FRAME_MAX_PAYLOAD) {
        return -1;
    }
    raw[0] = ECHO_MAGIC0;
    raw[1] = ECHO_MAGIC1;
    raw[2] = type;
    raw[3] = seq;
    raw[4] = (unsigned char)(payload_len & 0xFFU);
    raw[5] = (unsigned char)((payload_len >> 8) & 0xFFU);
    if (payload_len > 0) {
        memcpy(raw + 6, payload, payload_len);
    }
    crc = echo_crc16(raw + 2, 4 + payload_len);
    raw[6 + payload_len] = (unsigned char)(crc & 0xFFU);
    raw[7 + payload_len] = (unsigned char)((crc >> 8) & 0xFFU);
    *raw_len = 8 + payload_len;
    return 0;
}

/* -1 write/read timeout or io, -2 malformed echo, -3 payload/header mismatch. */
static int echo_exchange(int fd, unsigned char seq, unsigned char type,
                         const unsigned char *payload, size_t payload_len,
                         int timeout_ms)
{
    unsigned char sent[ECHO_FRAME_MAX_BYTES];
    unsigned char echoed[ECHO_FRAME_MAX_BYTES];
    size_t sent_len = 0;
    size_t echoed_len = 0;
    int rc;

    if (echo_encode_frame(sent, &sent_len, type, seq, payload, payload_len) != 0) {
        return -4;
    }
    if (write_all(fd, sent, sent_len) != 0) {
        return -1;
    }
    rc = echo_read_frame(fd, echoed, &echoed_len, timeout_ms);
    if (rc != 0) {
        return rc;
    }
    if (echoed_len != sent_len || memcmp(echoed, sent, sent_len) != 0) {
        return -3;
    }
    return 0;
}

static int echo_sync_hello(int fd, unsigned char *seq, speed_t speed)
{
    unsigned char payload[2 + UART_PATH_MAX + 4];
    size_t tty_len = strlen(current_uart);
    size_t payload_len;
    unsigned long long deadline =
        monotonic_us() + (unsigned long long)ECHO_SYNC_TIMEOUT_MS * 1000ULL;

    if (tty_len > UART_PATH_MAX) {
        tty_len = UART_PATH_MAX;
    }
    payload[0] = ECHO_PROTOCOL_VERSION;
    payload[1] = (unsigned char)tty_len;
    memcpy(payload + 2, current_uart, tty_len);
    echo_put_le32(payload + 2 + tty_len, (unsigned long)baud_number(speed));
    payload_len = 2 + tty_len + 4;

    while (monotonic_us() < deadline) {
        int rc = echo_exchange(fd, *seq, ECHO_TYPE_HELLO, payload, payload_len,
                               ECHO_SYNC_RETRY_MS);
        if (rc == 0) {
            (*seq)++;
            return 0;
        }
    }
    return -1;
}

static int echo_send_data(int fd, unsigned char *seq, unsigned char case_id,
                          unsigned char arg, const unsigned char *data,
                          size_t length, const char *fail_name)
{
    unsigned char payload[ECHO_FRAME_MAX_PAYLOAD];
    int rc;

    if (length > ECHO_DATA_MAX) {
        fail(fail_name, "echo pattern too large");
        return -1;
    }
    payload[0] = case_id;
    payload[1] = arg;
    if (length > 0) {
        memcpy(payload + 2, data, length);
    }
    rc = echo_exchange(fd, *seq, ECHO_TYPE_DATA, payload, length + 2,
                       ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        if (rc == -1) {
            fail(fail_name, "no complete host echo within %d ms",
                 ECHO_FRAME_TIMEOUT_MS);
        } else if (rc == -2) {
            fail(fail_name, "malformed echo frame");
        } else if (rc == -3) {
            fail(fail_name, "echo payload mismatch");
        } else {
            fail(fail_name, "echo exchange failed (%d)", rc);
        }
        return -1;
    }
    return 0;
}

static int echo_run_baud_case(int fd, unsigned char *seq, unsigned char arg,
                              unsigned long baud, const char *fail_name)
{
    unsigned char pattern[16];
    size_t i;

    for (i = 0; i < sizeof(pattern); i++) {
        pattern[i] = (unsigned char)i;
    }
    if (echo_send_data(fd, seq, ECHO_CASE_BAUD, arg, pattern, sizeof(pattern),
                       fail_name) != 0) {
        return -1;
    }
    printf("RK4D_UART_ECHO_BAUD tty=%s bytes=%zu baud=%lu ok\n",
           current_uart, sizeof(pattern), baud);
    return 0;
}

static int echo_check_pattern(int fd, unsigned char *seq,
                              unsigned char case_id, unsigned char arg,
                              const unsigned char *pattern, size_t length,
                              const char *fail_name, const char *marker)
{
    if (echo_send_data(fd, seq, case_id, arg, pattern, length, fail_name) != 0) {
        return -1;
    }
    printf("RK4D_UART_%s tty=%s bytes=%zu baud=115200 ok\n",
           marker, current_uart, length);
    return 0;
}

static int echo_run_repeat(int fd, unsigned char *seq)
{
    unsigned char pattern[16];
    size_t i;
    int round;

    for (round = 0; round < ECHO_REPEAT_ROUNDS; round++) {
        for (i = 0; i < sizeof(pattern); i++) {
            pattern[i] = (unsigned char)(round * (int)sizeof(pattern) + (int)i);
        }
        if (echo_send_data(fd, seq, ECHO_CASE_REPEAT, (unsigned char)round,
                           pattern, sizeof(pattern), "uart_echo_repeat") != 0) {
            return -1;
        }
    }
    printf("RK4D_UART_ECHO_REPEAT tty=%s rounds=%d bytes=%zu baud=115200 ok\n",
           current_uart, ECHO_REPEAT_ROUNDS, sizeof(pattern));
    return 0;
}

static int echo_switch_baud(int fd, unsigned char *seq, speed_t next_speed,
                            const char *fail_name)
{
    unsigned char payload[4];
    int rc;

    echo_put_le32(payload, (unsigned long)baud_number(next_speed));
    rc = echo_exchange(fd, *seq, ECHO_TYPE_SWITCH, payload, sizeof(payload),
                       ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail(fail_name, "baud switch handshake to %lu failed (%d)",
             baud_number(next_speed), rc);
        return -1;
    }
    if (apply_raw_speed(fd, next_speed) != 0) {
        fail(fail_name, "tcsetattr %lu: %s",
             baud_number(next_speed), strerror(errno));
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    if (echo_sync_hello(fd, seq, next_speed) != 0) {
        fail(fail_name, "no host echo after switching to %lu",
             baud_number(next_speed));
        return -1;
    }
    return 0;
}

#ifdef B1500000
static int echo_can_set_speed(int fd, speed_t speed, speed_t restore)
{
    if (apply_raw_speed(fd, speed) != 0) {
        return -1;
    }
    if (apply_raw_speed(fd, restore) != 0) {
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    return 0;
}
#endif

static void echo_finish_session(int fd, unsigned char *seq,
                                unsigned char type, unsigned char status)
{
    unsigned char payload[1];

    payload[0] = status;
    (void)echo_exchange(fd, *seq, type, payload, sizeof(payload),
                        ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
}

/* Cumulative top-half IRQ counters of one tty via the bridge (no GICD access). */
static int bridge_uart_irq_counts(const char *tty,
                                  unsigned long long *handled,
                                  unsigned long long *spurious)
{
    char buffer[BRIDGE_BUFFER];
    char command[64];

    snprintf(command, sizeof(command), "uart irq-count %s", tty);
    if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
        return -1;
    }
    if (strncmp(buffer, "OK uart_irq_count ", 18) != 0) {
        return -1;
    }
    if (bridge_field_ull(buffer, "handled=", handled) != 0 ||
        bridge_field_ull(buffer, "spurious=", spurious) != 0) {
        return -1;
    }
    return 0;
}

/* 1.5 Mbaud unidirectional host-echo throughput: the board sends 64 KiB in
 * the tx direction (host only verifies), then the host sends 64 KiB in the rx
 * direction (board verifies), so each direction is timed without simultaneous
 * traffic.  This avoids depending on a full-duplex USB-UART adapter while
 * still exercising both board data paths at line rate. */
static void check_uart_throughput_irq(const char *direction, int irq_base_ok,
                                      unsigned long long irq0,
                                      unsigned long long sp0)
{
    unsigned long long irq1 = 0, sp1 = 0;
    char fail_name[32];

    snprintf(fail_name, sizeof(fail_name), "uart_irq_%s", direction);
    if (!irq_base_ok || bridge_uart_irq_counts(current_uart, &irq1, &sp1) != 0 ||
        irq1 < irq0) {
        fail(fail_name, "bridge uart irq-count unavailable");
    } else if (irq1 == irq0) {
        fail(fail_name, "no IRQ counted for %d bytes", THROUGHPUT_TOTAL);
    } else if (irq1 - irq0 > THROUGHPUT_TOTAL / UART_IRQ_MAX_PER_BYTE) {
        fail(fail_name, "storm: delta=%llu for %d bytes", irq1 - irq0,
             THROUGHPUT_TOTAL);
    } else {
        printf("RK4D_UART_IRQ_OK tty=%s direction=%s delta=%llu bytes=%d "
               "spurious=%llu\n",
               current_uart, direction, irq1 - irq0, THROUGHPUT_TOTAL, sp1 - sp0);
    }
}

static int check_uart_throughput_rate(const char *direction,
                                      unsigned long long bps)
{
    char fail_name[32];

    snprintf(fail_name, sizeof(fail_name), "uart_throughput_%s", direction);
    if (bps < THROUGHPUT_MIN_BPS) {
        fail(fail_name, "below 80%% of theoretical: %s=%llu min=%llu B/s",
             direction, bps, THROUGHPUT_MIN_BPS);
        return -1;
    }
    if (bps > THROUGHPUT_MAX_BPS) {
        fail(fail_name, "above line rate: %s=%llu max=%llu B/s", direction,
             bps, THROUGHPUT_MAX_BPS);
        return -1;
    }
    return 0;
}

static int run_uart_throughput_tx(int fd, unsigned char *seq,
                                  const unsigned char *payload)
{
    unsigned char stream_start[6];
    size_t tx = 0;
    unsigned long long start_us;
    unsigned long long elapsed_us;
    unsigned long long bps;
    unsigned long long irq0 = 0, sp0 = 0;
    int irq_base_ok;
    unsigned long wr_calls = 0, wr_again = 0;
    int rc;

    echo_put_le32(stream_start, (unsigned long)THROUGHPUT_TOTAL);
    stream_start[4] = 1;
    stream_start[5] = ECHO_STREAM_DIR_BOARD_TX;
    rc = echo_exchange(fd, *seq, ECHO_TYPE_STREAM_START, stream_start,
                       sizeof(stream_start), ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail("uart_throughput_tx", "host echo stream start failed (%d)", rc);
        return -1;
    }

    irq_base_ok = (bridge_uart_irq_counts(current_uart, &irq0, &sp0) == 0);
    tcflush(fd, TCIOFLUSH);
    start_us = monotonic_us();

    while (tx < THROUGHPUT_TOTAL) {
        size_t chunk;
        ssize_t count;

        if (monotonic_us() - start_us >
            (unsigned long long)THROUGHPUT_TIMEOUT_MS * 1000ULL) {
            break;
        }
        chunk = THROUGHPUT_TOTAL - tx;
        if (chunk > THROUGHPUT_CHUNK) {
            chunk = THROUGHPUT_CHUNK;
        }
        count = write(fd, payload + tx, chunk);
        wr_calls++;
        if (count > 0) {
            tx += (size_t)count;
        } else if (count < 0 && errno == EAGAIN) {
            wr_again++;
        } else if (count < 0 && errno != EINTR) {
            fail("uart_throughput_tx", "write: %s", strerror(errno));
            return -1;
        }
    }
    if (tx < THROUGHPUT_TOTAL) {
        fail("uart_throughput_tx", "incomplete tx=%zu of %d within %d ms", tx,
             THROUGHPUT_TOTAL, THROUGHPUT_TIMEOUT_MS);
        return -1;
    }

    /* The host only echoes STREAM_END after receiving all 64 KiB, so this
     * round trip also covers the final line drain and host verification. */
    rc = echo_exchange(fd, *seq, ECHO_TYPE_STREAM_END, NULL, 0,
                       THROUGHPUT_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail("uart_throughput_tx", "host echo stream end failed (%d)", rc);
        return -1;
    }

    elapsed_us = monotonic_us() - start_us;
    if (elapsed_us == 0) {
        fail("uart_throughput_tx", "zero elapsed time");
        return -1;
    }
    bps = (unsigned long long)tx * 1000000ULL / elapsed_us;
    printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=tx bytes=%d "
           "elapsed_us=%llu bps=%llu samples=1\n",
           current_uart, THROUGHPUT_TOTAL, elapsed_us, bps);
    printf("RK4D_UART_TP_STATS tty=%s direction=tx wr_calls=%lu wr_again=%lu\n",
           current_uart, wr_calls, wr_again);
    if (check_uart_throughput_rate("tx", bps) != 0) {
        return -1;
    }
    check_uart_throughput_irq("tx", irq_base_ok, irq0, sp0);
    return 0;
}

static int run_uart_throughput_rx(int fd, unsigned char *seq,
                                  const unsigned char *payload)
{
    unsigned char stream_start[6];
    unsigned char received[THROUGHPUT_CHUNK];
    size_t rx = 0;
    size_t i;
    unsigned long long start_us;
    unsigned long long elapsed_us;
    unsigned long long bps;
    unsigned long long irq0 = 0, sp0 = 0;
    int irq_base_ok;
    unsigned long rd_calls = 0, rd_again = 0, poll_calls = 0;
    int rc;

    echo_put_le32(stream_start, (unsigned long)THROUGHPUT_TOTAL);
    stream_start[4] = 1;
    stream_start[5] = ECHO_STREAM_DIR_HOST_TX;
    rc = echo_exchange(fd, *seq, ECHO_TYPE_STREAM_START, stream_start,
                       sizeof(stream_start), ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail("uart_throughput_rx", "host echo stream start failed (%d)", rc);
        return -1;
    }

    irq_base_ok = (bridge_uart_irq_counts(current_uart, &irq0, &sp0) == 0);
    tcflush(fd, TCIOFLUSH);
    /* Start timing before STREAM_GO so the handshake and all host bytes are
     * inside the measured interval; the small control frame keeps the rate
     * conservatively below the raw wire rate. */
    start_us = monotonic_us();
    rc = echo_exchange(fd, *seq, ECHO_TYPE_STREAM_GO, NULL, 0,
                       ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail("uart_throughput_rx", "host echo stream go failed (%d)", rc);
        return -1;
    }

    while (rx < THROUGHPUT_TOTAL) {
        size_t chunk;
        ssize_t count;

        if (monotonic_us() - start_us >
            (unsigned long long)THROUGHPUT_TIMEOUT_MS * 1000ULL) {
            break;
        }
        chunk = THROUGHPUT_TOTAL - rx;
        if (chunk > sizeof(received)) {
            chunk = sizeof(received);
        }
        count = read(fd, received, chunk);
        rd_calls++;
        if (count > 0) {
            for (i = 0; i < (size_t)count; i++) {
                if (received[i] != payload[rx + i]) {
                    fail("uart_throughput_rx", "payload mismatch at rx=%zu",
                         rx + i);
                    return -1;
                }
            }
            rx += (size_t)count;
        } else if (count < 0 && errno == EAGAIN) {
            rd_again++;
            {
                struct pollfd poll_fd;
                poll_fd.fd = fd;
                poll_fd.events = POLLIN;
                poll_fd.revents = 0;
                poll_calls++;
                if (poll(&poll_fd, 1, 20) < 0 && errno != EINTR) {
                    break;
                }
            }
        } else if (count < 0 && errno != EINTR) {
            fail("uart_throughput_rx", "read: %s", strerror(errno));
            return -1;
        } else if (count == 0) {
            struct pollfd poll_fd;
            poll_fd.fd = fd;
            poll_fd.events = POLLIN;
            poll_fd.revents = 0;
            poll_calls++;
            if (poll(&poll_fd, 1, 20) < 0 && errno != EINTR) {
                break;
            }
        }
    }
    elapsed_us = monotonic_us() - start_us;
    if (rx < THROUGHPUT_TOTAL || elapsed_us == 0) {
        fail("uart_throughput_rx", "incomplete rx=%zu of %d within %d ms", rx,
             THROUGHPUT_TOTAL, THROUGHPUT_TIMEOUT_MS);
        return -1;
    }

    rc = echo_exchange(fd, *seq, ECHO_TYPE_STREAM_END, NULL, 0,
                       ECHO_FRAME_TIMEOUT_MS);
    (*seq)++;
    if (rc != 0) {
        fail("uart_throughput_rx", "host echo stream end failed (%d)", rc);
        return -1;
    }

    bps = (unsigned long long)rx * 1000000ULL / elapsed_us;
    printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=rx bytes=%d "
           "elapsed_us=%llu bps=%llu samples=1\n",
           current_uart, THROUGHPUT_TOTAL, elapsed_us, bps);
    printf("RK4D_UART_TP_STATS tty=%s direction=rx rd_calls=%lu rd_again=%lu "
           "poll_calls=%lu\n",
           current_uart, rd_calls, rd_again, poll_calls);
    if (check_uart_throughput_rate("rx", bps) != 0) {
        return -1;
    }
    check_uart_throughput_irq("rx", irq_base_ok, irq0, sp0);
    return 0;
}

static int run_uart_throughput(int fd, unsigned char *seq)
{
    static unsigned char payload[THROUGHPUT_TOTAL];
    size_t i;

    for (i = 0; i < sizeof(payload); i++) {
        payload[i] = (unsigned char)(i * 31 + 7);
    }
    if (run_uart_throughput_tx(fd, seq, payload) != 0) {
        return -1;
    }
    if (run_uart_throughput_rx(fd, seq, payload) != 0) {
        return -1;
    }
    printf("RK4D_UART_OK tty=%s\n", current_uart);
    return 0;
}

/* The driver only registers a port once its baud clock resolves to 24 MHz, so
 * a readable rate here is the CRU-side evidence for this specific tty. */
static void check_uart_clock(const char *tty)
{
    char buffer[BRIDGE_BUFFER];
    char clock[UART_PATH_MAX];
    unsigned long long hz;

    tty_clock_name(clock, sizeof(clock), tty);
    if (bridge_clock_hz(clock, &hz, buffer, sizeof(buffer)) != 0) {
        fail("uart_clk", "%s (%s): %s", clock, tty, buffer);
        return;
    }
    if (hz != DEFAULT_EXPECT_HZ) {
        fail("uart_clk", "%s hz=%llu expected=%llu", clock, hz, DEFAULT_EXPECT_HZ);
        return;
    }
    printf("RK4D_UART_CLK tty=%s clk=%s hz=%llu ok\n", tty, clock, hz);
}

static void check_uart_loopback_internal(const char *tty)
{
    char command[64];
    char expected[128];

    snprintf(command, sizeof(command), "uart loopback-internal %s", tty);
    snprintf(expected, sizeof(expected),
             "OK uart_loopback_internal tty=%s sent=32 received=32 mismatches=0", tty);
    if (expect_bridge("uart_loopbk_internal", command, expected,
                      "internal loopback") != 0) {
        return;
    }
    printf("RK4D_UART_LOOPBK_OK tty=%s sent=32 received=32 mismatches=0\n", tty);
}

static void check_uart_echo(const char *tty)
{
    struct termios saved;
    unsigned char binary[32];
    unsigned char extreme[64];
    unsigned char seq = 0;
    char path[UART_PATH_MAX];
    size_t i;
    int fd;

    for (i = 0; i < sizeof(binary); i++) {
        binary[i] = (unsigned char)i;
    }
    for (i = 0; i < sizeof(extreme); i++) {
        switch (i % 4) {
        case 0:
            extreme[i] = 0x00;
            break;
        case 1:
            extreme[i] = 0xFF;
            break;
        case 2:
            extreme[i] = 0x55;
            break;
        default:
            extreme[i] = 0xAA;
            break;
        }
    }

    tty_device_path(path, sizeof(path), tty);
    fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fail("uart_echo", "open %s: %s", path, strerror(errno));
        return;
    }
    if (tcgetattr(fd, &saved) != 0) {
        fail("uart_echo", "tcgetattr: %s", strerror(errno));
        close(fd);
        return;
    }

    if (apply_raw_speed(fd, B9600) != 0) {
        fail("uart_echo_sync", "tcsetattr 9600: %s", strerror(errno));
        goto restore;
    }
    tcflush(fd, TCIOFLUSH);
    if (echo_sync_hello(fd, &seq, B9600) != 0) {
        fail("uart_echo_sync",
             "no host echo peer at 9600 on %s (start scripts/rock4d_uart_echo.py)",
             tty);
        goto restore;
    }

    if (echo_run_baud_case(fd, &seq, 0, 9600, "uart_echo_baud_9600") != 0) {
        goto abort;
    }
    if (echo_switch_baud(fd, &seq, B115200, "uart_echo_switch_115200") != 0) {
        goto abort;
    }
    if (echo_check_pattern(fd, &seq, ECHO_CASE_TEXT, 0,
                           (const unsigned char *)ECHO_TEXT, ECHO_TEXT_LEN,
                           "uart_echo", "ECHO") != 0) {
        goto abort;
    }
    if (echo_check_pattern(fd, &seq, ECHO_CASE_BINARY, 0,
                           binary, sizeof(binary),
                           "uart_echo_binary", "ECHO_BINARY") != 0) {
        goto abort;
    }
    if (echo_check_pattern(fd, &seq, ECHO_CASE_EXTREME, 0,
                           extreme, sizeof(extreme),
                           "uart_echo_extreme", "ECHO_EXTREME") != 0) {
        goto abort;
    }
    if (echo_run_repeat(fd, &seq) != 0) {
        goto abort;
    }
    run_termios_readback(fd);
    if (echo_run_baud_case(fd, &seq, 1, 115200, "uart_echo_baud_115200") != 0) {
        goto abort;
    }

#ifdef B1500000
    if (echo_can_set_speed(fd, B1500000, B115200) != 0) {
        printf("RK4D_UART_ECHO_BAUD tty=%s baud=1500000 skipped: %s\n",
               current_uart, strerror(errno));
        printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=tx skipped: unsupported speed\n",
               current_uart);
        printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=rx skipped: unsupported speed\n",
               current_uart);
        echo_finish_session(fd, &seq, ECHO_TYPE_DONE, 0);
        goto restore;
    }
    if (echo_switch_baud(fd, &seq, B1500000, "uart_echo_switch_1500000") != 0) {
        goto abort;
    }
    if (echo_run_baud_case(fd, &seq, 2, 1500000, "uart_echo_baud_1500000") != 0) {
        goto abort;
    }
    if (run_uart_throughput(fd, &seq) != 0) {
        goto abort;
    }
#else
    printf("RK4D_UART_ECHO_BAUD tty=%s baud=1500000 skipped: unsupported speed\n",
           current_uart);
    printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=tx skipped: unsupported speed\n",
           current_uart);
    printf("RK4D_UART_THROUGHPUT tty=%s baud=1500000 direction=rx skipped: unsupported speed\n",
           current_uart);
#endif

    echo_finish_session(fd, &seq, ECHO_TYPE_DONE, 0);
    goto restore;

abort:
    echo_finish_session(fd, &seq, ECHO_TYPE_ABORT, 1);

restore:
    tcsetattr(fd, TCSANOW, &saved);
    close(fd);
}

static unsigned long long rotl64(unsigned long long value, unsigned shift)
{
    return (value << shift) | (value >> (64 - shift));
}

static size_t dma_chunk_size(size_t offset)
{
    size_t n = DMA_BYTES - offset;

    return n > DMA_CHUNK ? DMA_CHUNK : n;
}

static unsigned long long mem_pattern(size_t index)
{
    return MEM_PATTERN_SEED * ((unsigned long long)index + 1ULL) ^
           rotl64((unsigned long long)index, 17);
}

static void check_mem(void)
{
    unsigned long long total_kb = 0;
    unsigned long long expected = 0;
    unsigned long long observed = 0;
    unsigned long long start_us;
    unsigned long long elapsed_us;
    unsigned long long mbps;
    size_t words = MEM_MAP_BYTES / sizeof(unsigned long long);
    size_t index;
    unsigned long long *page;
    FILE *fp;
    char line[128];

    fp = fopen(MEMINFO_PATH, "r");
    if (fp == NULL) {
        fail("mem_total", "open %s: %s", MEMINFO_PATH, strerror(errno));
        return;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        char *end = NULL;

        if (strncmp(line, "MemTotal:", 9) != 0) {
            continue;
        }
        errno = 0;
        total_kb = strtoull(line + 9, &end, 10);
        if (errno != 0 || end == line + 9) {
            fail("mem_total", "cannot parse MemTotal line: %s", line);
            fclose(fp);
            return;
        }
        break;
    }
    fclose(fp);
    if (total_kb == 0) {
        fail("mem_total", "no MemTotal line in %s", MEMINFO_PATH);
        return;
    }
    if (total_kb < MEM_MIN_TOTAL_KB) {
        fail("mem_info", "MemTotal=%llu kB below floor %llu kB",
             total_kb, MEM_MIN_TOTAL_KB);
        return;
    }
    printf("RK4D_MEM_INFO_OK kb=%llu min=%llu\n", total_kb, MEM_MIN_TOTAL_KB);

    /* RK4D-MEM-01: the read-only bridge map must cover MemTotal. MemTotal is
     * what the allocator kept after the kernel image and static reservations,
     * so it sits just under the free-RAM sum; a bank missing from the map or
     * a stale table breaks the bounds. */
    {
        static char mapbuf[MEMMAP_BUFFER];
        unsigned long long ram_bytes = 0;
        unsigned long long regions = 0;
        unsigned long long ram_kb;

        if (bridge_command("mem map", mapbuf, sizeof(mapbuf)) < 0) {
            fail("mem_map", "bridge mem map: %s", strerror(errno));
        } else if (strncmp(mapbuf, "OK mem_map ", 11) != 0) {
            fail("mem_map", "bridge mem map: %s", mapbuf);
        } else if (bridge_field_ull(mapbuf, "ram_bytes=", &ram_bytes) != 0 ||
                   bridge_field_ull(mapbuf, "regions=", &regions) != 0) {
            fail("mem_map", "cannot parse mem map header");
        } else {
            ram_kb = ram_bytes / 1024;
            if (ram_kb < total_kb || ram_kb - total_kb > ram_kb / 16) {
                fail("mem_map", "ram_kb=%llu vs MemTotal=%llu kb",
                     ram_kb, total_kb);
            } else {
                printf("RK4D_MEM_MAP_OK regions=%llu ram_kb=%llu "
                       "memtotal_kb=%llu\n", regions, ram_kb, total_kb);
            }
        }
    }

    page = mmap(NULL, MEM_MAP_BYTES, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (page == MAP_FAILED) {
        fail("mem_stress", "mmap %lu bytes: %s", MEM_MAP_BYTES, strerror(errno));
        return;
    }

    start_us = monotonic_us();
    for (index = 0; index < words; index++) {
        page[index] = mem_pattern(index);
    }
    /* Second pass reads the pages back and the expectation is recomputed
     * from the formula only, so corruption between write and read (bad
     * rows, wrong mapping, zero-filled pages) changes observed but not
     * expected. */
    for (index = 0; index < words; index++) {
        observed += page[index] + rotl64((unsigned long long)index, 7);
        expected += mem_pattern(index) + rotl64((unsigned long long)index, 7);
    }
    elapsed_us = monotonic_us() - start_us;
    mbps = elapsed_us ?
           (2UL * (MEM_MAP_BYTES / (1024UL * 1024UL)) * 1000000UL) / elapsed_us
           : 0;
    munmap(page, MEM_MAP_BYTES);

    if (observed != expected) {
        fail("mem_pattern", "checksum mismatch expected=0x%llx observed=0x%llx",
             expected, observed);
        return;
    }
    printf("RK4D_MEM_STRESS_OK bytes=%lu\n", MEM_MAP_BYTES);
    printf("RK4D_MEM_PATTERN_OK words=%zu checksum=0x%llx "
           "elapsed_us=%llu mbps=%llu\n",
           words, observed, elapsed_us, mbps);

    /* RK4D-MEM-04: SDMMC DMA read-back. The file lands on the ext4 root on
     * the SD card, so the write goes through the dwmmc DMA path; fsync must
     * complete it, and the re-read must return the exact pattern. */
    {
        static unsigned char chunk[DMA_CHUNK];
        size_t offset;
        int fd;
        int bad = 0;

        fd = open(DMA_FILE, O_RDWR | O_CREAT | O_TRUNC, 0600);
        if (fd < 0) {
            fail("mem_dma", "open %s: %s", DMA_FILE, strerror(errno));
        } else {
            for (offset = 0; offset < DMA_BYTES; offset += dma_chunk_size(offset)) {
                size_t n = dma_chunk_size(offset);
                size_t j;
                ssize_t w;

                for (j = 0; j < n; j++) {
                    chunk[j] = (unsigned char)((offset + j) * 163 + 71);
                }
                w = write(fd, chunk, n);
                if (w != (ssize_t)n) {
                    bad = 1;
                    break;
                }
            }
            if (bad == 0 && fsync(fd) != 0) {
                bad = 2;
            }
            close(fd);
            if (bad == 1) {
                fail("mem_dma", "write %s at offset %zu: %s",
                     DMA_FILE, offset, strerror(errno));
            } else if (bad == 2) {
                fail("mem_dma", "fsync %s: %s", DMA_FILE, strerror(errno));
            } else {
                bad = 0;
                fd = open(DMA_FILE, O_RDONLY);
                if (fd < 0) {
                    fail("mem_dma", "reopen %s: %s", DMA_FILE, strerror(errno));
                } else {
                    for (offset = 0; offset < DMA_BYTES; offset += dma_chunk_size(offset)) {
                        size_t n = dma_chunk_size(offset);
                        size_t j;
                        ssize_t r;

                        r = read(fd, chunk, n);
                        if (r != (ssize_t)n) {
                            bad = 1;
                            break;
                        }
                        for (j = 0; j < n; j++) {
                            if (chunk[j] !=
                                (unsigned char)((offset + j) * 163 + 71)) {
                                bad = 2;
                                break;
                            }
                        }
                        if (bad != 0) {
                            break;
                        }
                    }
                    close(fd);
                    if (bad == 1) {
                        fail("mem_dma", "short read at offset %zu", offset);
                    } else if (bad == 2) {
                        fail("mem_dma", "pattern mismatch at offset %zu", offset);
                    } else {
                        printf("RK4D_MEM_DMA_OK bytes=%d fsync=1\n", DMA_BYTES);
                    }
                }
                unlink(DMA_FILE);
            }
        }
    }
    printf("RK4D_MEM_SLICE_OK\n");
}

/* Ports the 40-pin header can reach here: the console plus the five UARTs whose
 * clocks the bridge knows. Probing answers "what is worth wiring" better than
 * the DTB status, because a port whose clock cannot resolve registers no
 * device at all. */
static const char *const header_uarts[] = {
    "ttyS0", "ttyS2", "ttyS3", "ttyS4", "ttyS7", "ttyS10",
};

static void list_uarts(void)
{
    char path[UART_PATH_MAX];
    char command[64];
    char buffer[BRIDGE_BUFFER];
    struct stat status;
    size_t i;

    printf("RK4D_UART_LIST");
    for (i = 0; i < sizeof(header_uarts) / sizeof(header_uarts[0]); i++) {
        const char *tty = header_uarts[i];
        const char *state;

        tty_device_path(path, sizeof(path), tty);
        if (stat(path, &status) != 0 || !S_ISCHR(status.st_mode)) {
            state = "no-device";
        } else {
            snprintf(command, sizeof(command), "uart diag %s", tty);
            if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
                state = "no-bridge";
            } else if (strncmp(buffer, "OK uart_diag", 12) == 0) {
                state = "ok";
            } else if (strncmp(buffer, "ERR EPERM", 9) == 0) {
                state = "console";
            } else {
                state = "error";
            }
        }
        printf(" %s=%s", tty, state);
    }
    printf("\n");
}

/* Run one bridge command and require the response to start with prefix, so a
 * response can carry dynamic fields the caller does not judge (gpio init= for
 * a floating input). Reports the failure under case_name and leaves the raw
 * answer in buffer for the detail line. */
static int bridge_expect_prefix(const char *case_name, const char *command,
                                const char *prefix, char *buffer, size_t capacity)
{
    if (bridge_command(command, buffer, capacity) < 0) {
        fail(case_name, "\"%s\": bridge access failed: %s", command, strerror(errno));
        return -1;
    }
    if (strncmp(buffer, prefix, strlen(prefix)) != 0) {
        fail(case_name, "\"%s\": expected prefix \"%s\", got \"%s\"",
             command, prefix, buffer);
        return -1;
    }
    return 0;
}

/* GPIO slice (plan section 6.2): unlike check_cru a failing case does not
 * return early; every case runs through the input restore so the pins are
 * never left claimed as outputs. The aggregate marker prints only when all
 * seven cases passed, judged from the shared failures counter. */
static void check_gpio(void)
{
    static const struct {
        const char *pin;
        unsigned long long id;
    } gpio_pins[3] = {
        { "GPIO3-A2", 98 }, { "GPIO3-A3", 99 }, { "GPIO0-C4", 20 },
    };
    static const struct {
        const char *pin;
        unsigned long long id;
    } gpio_wr_pins[2] = {
        { "GPIO3-A2", 98 }, { "GPIO0-C4", 20 },
    };
    char buffer[BRIDGE_BUFFER];
    char command[64];
    char expect[96];
    int start = failures;
    int i;
    int round;
    int level;
    int mismatches = 0;
    int ok;

    /* GPIO-01 enumeration: fixed bank geometry and the exact whitelist. */
    if (expect_bridge("gpio_enum", "gpio list",
                      "OK gpio_list banks=5 lines=160"
                      " whitelist=GPIO3-A2,GPIO3-A3,GPIO0-C4",
                      "gpio list") != 0) {
        ok = 0;
    } else {
        ok = 1;
        printf("RK4D_GPIO_ENUM_OK banks=5 lines=160\n");
    }

    /* GPIO-02 config readback: every whitelisted pin resolves to its frozen
     * PinId and the pad must currently serve the GPIO function (mux 0). */
    for (i = 0; i < 3; i++) {
        snprintf(command, sizeof(command), "gpio info %s", gpio_pins[i].pin);
        snprintf(expect, sizeof(expect), "OK gpio_info pin=%s id=%llu mux=0",
                 gpio_pins[i].pin, gpio_pins[i].id);
        if (bridge_expect_prefix("gpio_cfg", command, expect,
                                 buffer, sizeof(buffer)) != 0) {
            ok = 0;
        }
    }
    if (ok) {
        printf("RK4D_GPIO_CFG_OK\n");
    }

    /* GPIO-03 direction: drive A2 low (deterministic init), read it back,
     * then make A3 the loopback input (its pad floats, so no init check). */
    ok = 1;
    if (expect_bridge("gpio_dir", "gpio dir GPIO3-A2 output=0",
                      "OK gpio_dir pin=GPIO3-A2 dir=output init=0",
                      "A2 output=0") != 0) {
        ok = 0;
    }
    if (bridge_expect_prefix("gpio_dir", "gpio info GPIO3-A2",
                             "OK gpio_info pin=GPIO3-A2 id=98",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    } else if (strstr(buffer, "dir=output value=0") == NULL) {
        fail("gpio_dir", "A2 info readback: %s", buffer);
        ok = 0;
    }
    if (bridge_expect_prefix("gpio_dir", "gpio dir GPIO3-A3 input",
                             "OK gpio_dir pin=GPIO3-A3 dir=input",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    } else if (bridge_expect_prefix("gpio_dir", "gpio info GPIO3-A3",
                                   "OK gpio_info pin=GPIO3-A3 id=99",
                                   buffer, sizeof(buffer)) != 0) {
        ok = 0;
    } else if (strstr(buffer, "dir=input") == NULL) {
        fail("gpio_dir", "A3 input readback: %s", buffer);
        ok = 0;
    }
    if (ok) {
        printf("RK4D_GPIO_DIR_OK\n");
    }

    /* GPIO-04 write readback on two banks: A2 is already output, C4 (the
     * user LED, bank 0) gets its direction first. */
    ok = 1;
    if (bridge_expect_prefix("gpio_wr", "gpio dir GPIO0-C4 output=0",
                             "OK gpio_dir pin=GPIO0-C4 dir=output",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    }
    for (i = 0; i < 2 && ok; i++) {
        for (level = 1; level >= 0 && ok; level--) {
            snprintf(command, sizeof(command), "gpio set %s %d",
                     gpio_wr_pins[i].pin, level);
            snprintf(expect, sizeof(expect), "OK gpio_set pin=%s value=%d",
                     gpio_wr_pins[i].pin, level);
            if (bridge_expect_prefix("gpio_wr", command, expect,
                                     buffer, sizeof(buffer)) != 0) {
                ok = 0;
                break;
            }
            snprintf(command, sizeof(command), "gpio get %s", gpio_wr_pins[i].pin);
            snprintf(expect, sizeof(expect), "OK gpio_get pin=%s id=%llu value=%d",
                     gpio_wr_pins[i].pin, gpio_wr_pins[i].id, level);
            if (bridge_expect_prefix("gpio_wr", command, expect,
                                     buffer, sizeof(buffer)) != 0) {
                ok = 0;
            }
        }
    }
    if (ok) {
        printf("RK4D_GPIO_WR_OK pins=GPIO3-A2,GPIO0-C4\n");
    }

    /* GPIO-05 physical loopback pin29 -> pin37: re-assert the directions
     * (cheap after any earlier failure), then alternate A2 for eight rounds
     * and require A3 to follow every time. */
    ok = 1;
    if (bridge_expect_prefix("gpio_loop", "gpio dir GPIO3-A2 output=0",
                             "OK gpio_dir pin=GPIO3-A2 dir=output",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    }
    if (bridge_expect_prefix("gpio_loop", "gpio dir GPIO3-A3 input",
                             "OK gpio_dir pin=GPIO3-A3 dir=input",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    }
    for (round = 0; ok && round < GPIO_LOOP_ROUNDS; round++) {
        snprintf(command, sizeof(command), "gpio set GPIO3-A2 %d", round & 1);
        if (bridge_expect_prefix("gpio_loop", command,
                                 round & 1 ? "OK gpio_set pin=GPIO3-A2 value=1"
                                           : "OK gpio_set pin=GPIO3-A2 value=0",
                                 buffer, sizeof(buffer)) != 0) {
            ok = 0;
            break;
        }
        snprintf(expect, sizeof(expect),
                 "OK gpio_get pin=GPIO3-A3 id=99 value=%d", round & 1);
        if (bridge_command("gpio get GPIO3-A3", buffer, sizeof(buffer)) < 0 ||
            strcmp(buffer, expect) != 0) {
            mismatches++;
        }
    }
    if (ok && mismatches == 0) {
        printf("RK4D_GPIO_LOOP_OK rounds=%d mismatches=0\n", GPIO_LOOP_ROUNDS);
    } else if (ok) {
        fail("gpio_loop", "A3 readback differed in %d/%d rounds:"
             " check the pin29-pin37 jumper before the driver",
             mismatches, GPIO_LOOP_ROUNDS);
    }

    /* GPIO-06 denials: writes outside the whitelist and invalid pins must be
     * refused, while read-only info stays allowed for any valid pin. */
    ok = 1;
    if (expect_bridge("gpio_deny", "gpio set GPIO1-C7 1",
                      "ERR EPERM pin not whitelisted", "non-whitelist set") != 0) {
        ok = 0;
    }
    if (expect_bridge("gpio_deny", "gpio dir 160 input",
                      "ERR EINVAL invalid pin", "out-of-range dir") != 0) {
        ok = 0;
    }
    if (expect_bridge("gpio_deny", "gpio get not-a-pin",
                      "ERR EINVAL invalid pin", "unparsable get") != 0) {
        ok = 0;
    }
    if (bridge_expect_prefix("gpio_deny", "gpio info GPIO1-C7",
                             "OK gpio_info pin=GPIO1-C7 id=55",
                             buffer, sizeof(buffer)) != 0) {
        ok = 0;
    }
    if (ok) {
        printf("RK4D_GPIO_DENY_OK\n");
    }

    /* GPIO-07 restore: always executed, one failing pin must not strand the
     * others as outputs. */
    ok = 1;
    for (i = 0; i < 3; i++) {
        snprintf(command, sizeof(command), "gpio dir %s input", gpio_pins[i].pin);
        if (bridge_expect_prefix("gpio_rst", command, "OK gpio_dir",
                                 buffer, sizeof(buffer)) != 0) {
            ok = 0;
            continue;
        }
        snprintf(command, sizeof(command), "gpio info %s", gpio_pins[i].pin);
        if (bridge_command(command, buffer, sizeof(buffer)) < 0) {
            fail("gpio_rst", "gpio info %s: bridge access failed: %s",
                 gpio_pins[i].pin, strerror(errno));
            ok = 0;
            continue;
        }
        if (strstr(buffer, "dir=input") == NULL) {
            fail("gpio_rst", "%s still not input: %s", gpio_pins[i].pin, buffer);
            ok = 0;
        }
    }
    if (ok) {
        printf("RK4D_GPIO_RST_OK\n");
    }

    if (failures == start) {
        printf("RK4D_GPIO_SLICE_OK\n");
    }
}

/* One selected port at a time: current_uart labels every marker and failure in
 * the section, so a multi-port run stays attributable in the log. */
static void run_uart_slice(void)
{
    int i;

    for (i = 0; i < uart_count; i++) {
        current_uart = uart_names[i];
        check_uart_clock(current_uart);
        check_uart_loopback_internal(current_uart);
        check_uart_echo(current_uart);
    }
    current_uart = NULL;
}

static const char *const slice_names[] = {
    "device", "bridge", "clk", "cru", "timer", "gic", "pll", "pmu",
    "sysreg", "mem", "gpio", "uart",
};
#define SLICE_COUNT (sizeof(slice_names) / sizeof(slice_names[0]))

static int slice_known(const char *name)
{
    size_t i;

    for (i = 0; i < SLICE_COUNT; i++) {
        if (strcmp(name, slice_names[i]) == 0) {
            return 1;
        }
    }
    return 0;
}

static void run_slice(const char *name, unsigned long long expect_hz)
{
    if (strcmp(name, "device") == 0) {
        check_device();
    } else if (strcmp(name, "bridge") == 0) {
        check_bridge();
    } else if (strcmp(name, "clk") == 0) {
        check_clk(expect_hz);
    } else if (strcmp(name, "cru") == 0) {
        check_cru();
    } else if (strcmp(name, "timer") == 0) {
        check_timer();
    } else if (strcmp(name, "gic") == 0) {
        check_gic();
    } else if (strcmp(name, "pll") == 0) {
        check_pll();
    } else if (strcmp(name, "pmu") == 0) {
        check_pmu();
    } else if (strcmp(name, "sysreg") == 0) {
        check_sysreg();
    } else if (strcmp(name, "mem") == 0) {
        check_mem();
    } else if (strcmp(name, "gpio") == 0) {
        check_gpio();
    } else if (strcmp(name, "uart") == 0) {
        run_uart_slice();
    }
}

static void usage(const char *program)
{
    fprintf(stderr,
            "usage: %s --all [--expect-hz <rate>]\n"
            "       %s --slice <name> [--slice <name>] ... [--expect-hz <rate>]\n"
            "       %s --list\n"
            "       %s --list-uarts\n"
            "       %s --expect-absent\n"
            "  --all           run every vertical-slice case (uart2 only)\n"
            "  --slice         run only the named slice (repeatable)\n"
            "  --uart          port for the uart slice, e.g. ttyS4 (repeatable)\n"
            "  --list          print the slice names and exit\n"
            "  --list-uarts    probe the header ports and exit\n"
            "  --expect-hz     expected uart baud clock (default %llu)\n"
            "  --expect-absent production-kernel negative: the test bridge\n"
            "                  node must not exist (no other case runs)\n",
            program, program, program, program, program, DEFAULT_EXPECT_HZ);
}

int main(int argc, char **argv)
{
    unsigned long long expect_hz = DEFAULT_EXPECT_HZ;
    const char *selected[SLICE_COUNT];
    int run_all = 0;
    int expect_absent = 0;
    int nslices = 0;
    int i;

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--all") == 0) {
            run_all = 1;
        } else if (strcmp(argv[i], "--expect-absent") == 0) {
            expect_absent = 1;
        } else if (strcmp(argv[i], "--expect-hz") == 0 && i + 1 < argc) {
            expect_hz = strtoull(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--list") == 0) {
            size_t j;

            printf("RK4D_SLICE_LIST");
            for (j = 0; j < SLICE_COUNT; j++) {
                printf(" %s", slice_names[j]);
            }
            printf("\n");
            return 0;
        } else if (strcmp(argv[i], "--list-uarts") == 0) {
            list_uarts();
            return 0;
        } else if (strcmp(argv[i], "--uart") == 0 && i + 1 < argc) {
            const char *tty = argv[++i];
            int j;

            if (tty_number(tty) < 0) {
                usage(argv[0]);
                return 2;
            }
            if (!uart_explicit) {
                uart_count = 0;
                uart_explicit = 1;
            }
            for (j = 0; j < uart_count; j++) {
                if (strcmp(uart_names[j], tty) == 0) {
                    break;
                }
            }
            if (j < uart_count) {
                continue;
            }
            if (uart_count == MAX_UARTS) {
                usage(argv[0]);
                return 2;
            }
            uart_names[uart_count++] = tty;
        } else if (strcmp(argv[i], "--slice") == 0 && i + 1 < argc) {
            if (!slice_known(argv[i + 1]) || nslices == SLICE_COUNT) {
                usage(argv[0]);
                return 2;
            }
            selected[nslices++] = argv[++i];
        } else {
            usage(argv[0]);
            return 2;
        }
    }
    if (run_all + expect_absent + (nslices > 0) != 1 || (uart_explicit && !nslices)) {
        usage(argv[0]);
        return 2;
    }
    if (expect_absent) {
        check_bridge_absent();
        if (failures != 0) {
            printf("RK4D_SLICE_FAILURES %d\n", failures);
            return 1;
        }
        printf("RK4D_SLICE_OK\n");
        return 0;
    }

    if (nslices > 0) {
        for (i = 0; i < nslices; i++) {
            run_slice(selected[i], expect_hz);
        }
    } else {
        /* --all walks the registered slice list, so a new slice cannot be
         * added to --slice while being forgotten here. */
        size_t s;

        for (s = 0; s < SLICE_COUNT; s++) {
            run_slice(slice_names[s], expect_hz);
        }
    }

    if (failures != 0) {
        printf("RK4D_SLICE_FAILURES %d\n", failures);
        return 1;
    }
    printf("RK4D_SLICE_OK\n");
    return 0;
}