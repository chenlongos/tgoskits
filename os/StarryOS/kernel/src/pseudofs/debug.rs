use alloc::sync::Arc;

use super::{DirMaker, DirMapping, SimpleDir, SimpleFile, SimpleFs};

const DEBUGFS_MAGIC: u32 = 0x64626720;

/// Create a new debugfs filesystem.
pub fn new_debugfs() -> axfs_ng_vfs::Filesystem {
    // TODO: update fs_type
    SimpleFs::new_with("debug".into(), DEBUGFS_MAGIC, debugfs_builder)
}

fn debugfs_builder(fs: Arc<SimpleFs>) -> DirMaker {
    let mut root = DirMapping::new();
    let tracing = crate::tracepoint::init_tracing_dir(fs.clone());
    root.add("tracing", tracing);
    root.add(
        "net_queue",
        SimpleFile::new_regular(fs.clone(), || Ok(render_net_queue())),
    );
    #[cfg(feature = "uaccess-lock-regression")]
    root.add(
        "uaccess_lock_regression",
        SimpleFile::new_regular(
            fs.clone(),
            super::RwFile::new(
                |operation| -> axfs_ng_vfs::VfsResult<Option<alloc::vec::Vec<u8>>> {
                    match operation {
                        super::SimpleFileOperation::Read => Ok(Some(alloc::vec![
                            0;
                            crate::mm::observe_user_copy_test_state()
                        ])),
                        super::SimpleFileOperation::Write(b"hold") => {
                            if crate::mm::hold_address_space_until_user_copy() {
                                Ok(None)
                            } else {
                                Err(axfs_ng_vfs::VfsError::InvalidInput)
                            }
                        }
                        super::SimpleFileOperation::Write(_) => {
                            Err(axfs_ng_vfs::VfsError::InvalidInput)
                        }
                    }
                },
            ),
        ),
    );
    #[cfg(feature = "rk3576-test")]
    root.add(
        "rockchip_test",
        super::SpecialFsFile::new_regular_with_perm(
            fs.clone(),
            RockchipTestFile,
            axfs_ng_vfs::NodePermission::default(),
        ),
    );
    #[cfg(feature = "qperf-metrics")]
    root.add(
        "scheduler_metrics",
        SimpleFile::new_regular(fs.clone(), || Ok(render_scheduler_metrics())),
    );
    #[cfg(feature = "qperf-metrics")]
    root.add(
        "file_lock_metrics",
        SimpleFile::new_regular(fs.clone(), || Ok(crate::syscall::render_file_lock_metrics())),
    );
    SimpleDir::new_maker(fs, Arc::new(root))
}

/// Last response of the read-only RK3576 vertical-slice bridge.
///
/// The bridge follows the debugfs command/write-then-read convention: writing a
/// command stores its result, and reading the same file returns that result.
#[cfg(feature = "rk3576-test")]
static ROCKCHIP_TEST_RESULT: crate::sync::Mutex<alloc::string::String> =
    crate::sync::Mutex::new(alloc::string::String::new());

/// The bridge treats every write as one complete command, so shell redirection
/// (`echo cmd > file`, which truncates first) and single-write clients both
/// work. `SimpleFile` cannot be used here: it merges short writes at offset 0
/// with the previous response and would corrupt the command.
#[cfg(feature = "rk3576-test")]
struct RockchipTestFile;

#[cfg(feature = "rk3576-test")]
impl super::DirectRwFsFileOps for RockchipTestFile {
    fn read_at(
        &self,
        buf: &mut [u8],
        offset: u64,
    ) -> axfs_ng_vfs::VfsResult<usize> {
        let content = ROCKCHIP_TEST_RESULT.lock();
        let data = content.as_bytes();
        if offset >= data.len() as u64 {
            return Ok(0);
        }
        let data = &data[offset as usize..];
        let read = data.len().min(buf.len());
        buf[..read].copy_from_slice(&data[..read]);
        Ok(read)
    }

    fn write_at(&self, buf: &[u8], _offset: u64) -> axfs_ng_vfs::VfsResult<usize> {
        if !buf.is_empty() {
            run_rockchip_test_command(buf);
        }
        Ok(buf.len())
    }
}

#[cfg(feature = "rk3576-test")]
fn run_rockchip_test_command(data: &[u8]) {
    use alloc::string::String;

    let command = core::str::from_utf8(data).unwrap_or("").trim();
    let response = match command {
        "version" => String::from("OK version api=1 soc=rk3576\n"),
        "clk list" => clk_list_response(),
        command if command.starts_with("clk get ") => run_clk_get(command),
        command if command.starts_with("clk is-enabled ") => run_clk_is_enabled(command),
        command if command.starts_with("clk enable ") => run_clk_enable(command),
        command if command.starts_with("clk disable ") => run_clk_disable(command),
        command if command.starts_with("clk set ") => run_clk_set(command),
        command if command.starts_with("reset state ") => run_reset_state(command),
        command if command.starts_with("reset deassert ") => run_reset_deassert(command),
        command if command.starts_with("sysreg read ") => run_sysreg_read(command),
        "timer info" => run_timer_info(),
        "timer read" => run_timer_read(),
        command if command.starts_with("timer sample") => run_timer_sample(command),
        command if command.starts_with("timer oneshot") => run_timer_oneshot(command),
        command if command.starts_with("timer irq-test") => run_timer_irq_test(command),
        "gic info" => run_gic_info(),
        command if command.starts_with("gic irq-count ") => run_gic_irq_count(command),
        command if command.starts_with("gic affinity ") => run_gic_affinity(command),
        command if command.starts_with("gic ipi-bench ") => run_gic_ipi_bench(command),
        "pll list" => run_pll_list(),
        command if command.starts_with("pll get ") => run_pll_get(command),
        command if command.starts_with("pll lock ") => run_pll_lock(command),
        "pmu list" => run_pmu_list(),
        command if command.starts_with("pmu status ") => run_pmu_status(command),
        "mem map" => run_mem_map(),
        "gpio list" => run_gpio_list(),
        command if command.starts_with("gpio info ") => run_gpio_info(command),
        command if command.starts_with("gpio dir ") => run_gpio_dir(command),
        command if command.starts_with("gpio set ") => run_gpio_set(command),
        command if command.starts_with("gpio get ") => run_gpio_get(command),
        command if command.starts_with("gpio raw ") => run_gpio_raw(command),
        command if command.starts_with("uart loopback-internal ") => {
            run_uart_loopback_internal(command)
        }
        command if command.starts_with("uart diag-reset ") => run_uart_diag(command, true),
        command if command.starts_with("uart diag ") => run_uart_diag(command, false),
        command if command.starts_with("uart irq-count ") => run_uart_irq_count(command),
        _ => String::from("ERR EINVAL unknown command\n"),
    };
    *ROCKCHIP_TEST_RESULT.lock() = response;
}

#[cfg(feature = "rk3576-test")]
const CLK_SDMMC0: usize = 303;
#[cfg(feature = "rk3576-test")]
const CLK_SDMMC0_HCLK: usize = 304;
#[cfg(feature = "rk3576-test")]
const RST_SDMMC0: u64 = 690;

/// Baud (`sclk`) and bus (`pclk`) clock ids of the UARTs the bridge may drive,
/// keyed by the `uartN` name used on the command line. Entries follow the
/// `rockchip,rk3576-cru.h` binding ids; ports missing here are rejected even
/// though the binding numbers them.
#[cfg(feature = "rk3576-test")]
const UART_CLOCKS: &[(&str, usize, usize)] = &[
    ("uart2", 147, 136),
    ("uart3", 148, 137),
    ("uart4", 149, 138),
    ("uart7", 152, 141),
    ("uart10", 155, 144),
];

#[cfg(feature = "rk3576-test")]
const PLL_BPLL: usize = 1;
#[cfg(feature = "rk3576-test")]
const PLL_LPLL: usize = 3;
#[cfg(feature = "rk3576-test")]
const PLL_VPLL: usize = 4;
#[cfg(feature = "rk3576-test")]
const PLL_AUPLL: usize = 5;
#[cfg(feature = "rk3576-test")]
const PLL_CPLL: usize = 6;
#[cfg(feature = "rk3576-test")]
const PLL_GPLL: usize = 7;
#[cfg(feature = "rk3576-test")]
const PLL_PPLL: usize = 9;

#[cfg(feature = "rk3576-test")]
const PLL_NAMES: &str = "bpll,lpll,vpll,aupll,cpll,gpll,ppll";

#[cfg(feature = "rk3576-test")]
fn uart_clock_ids(name: &str) -> Option<(usize, usize)> {
    UART_CLOCKS
        .iter()
        .find(|(uart, _, _)| *uart == name)
        .map(|&(_, sclk, pclk)| (sclk, pclk))
}

#[cfg(feature = "rk3576-test")]
fn clock_id(name: &str) -> Option<usize> {
    if let Some(uart) = name.strip_suffix("-pclk") {
        return uart_clock_ids(uart).map(|(_, pclk)| pclk);
    }
    match name {
        "sdmmc0" => Some(CLK_SDMMC0),
        "sdmmc0-hclk" => Some(CLK_SDMMC0_HCLK),
        "bpll" => Some(PLL_BPLL),
        "lpll" => Some(PLL_LPLL),
        "vpll" => Some(PLL_VPLL),
        "aupll" => Some(PLL_AUPLL),
        "cpll" => Some(PLL_CPLL),
        "gpll" => Some(PLL_GPLL),
        "ppll" => Some(PLL_PPLL),
        _ => uart_clock_ids(name).map(|(sclk, _)| sclk),
    }
}

#[cfg(feature = "rk3576-test")]
fn clk_list_response() -> alloc::string::String {
    use alloc::{format, string::String};
    use core::fmt::Write;

    let mut names = String::new();
    for (uart, _, _) in UART_CLOCKS {
        let _ = write!(names, "{uart},{uart}-pclk,");
    }
    format!("names={names}sdmmc0,sdmmc0-hclk\n")
}

#[cfg(feature = "rk3576-test")]
fn command_argument<'a>(command: &'a str, prefix: &str) -> &'a str {
    command.strip_prefix(prefix).unwrap_or("").trim()
}

#[cfg(feature = "rk3576-test")]
fn run_clk_get(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let name = command_argument(command, "clk get ");
    let Some(id) = clock_id(name) else {
        return String::from("ERR EPERM clock not whitelisted\n");
    };
    match ax_driver::soc::rk3576_clk_get_rate(id) {
        Ok(hz) => alloc::format!("OK clk_get name={name} hz={hz}\n"),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_clk_is_enabled(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let name = command_argument(command, "clk is-enabled ");
    let Some(id) = clock_id(name) else {
        return String::from("ERR EPERM clock not whitelisted\n");
    };
    match ax_driver::soc::rk3576_clk_is_enabled(id) {
        Ok(enabled) => alloc::format!(
            "OK clk_is_enabled name={name} enabled={}\n",
            u8::from(enabled)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_clk_enable(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let name = command_argument(command, "clk enable ");
    let Some(id) = clock_id(name) else {
        return String::from("ERR EPERM clock not whitelisted\n");
    };
    if let Err(err) = ax_driver::soc::rk3576_clk_enable(id) {
        return alloc::format!("ERR {err}\n");
    }
    match ax_driver::soc::rk3576_clk_is_enabled(id) {
        Ok(enabled) => alloc::format!(
            "OK clk_enable name={name} enabled={}\n",
            u8::from(enabled)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_clk_disable(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let name = command_argument(command, "clk disable ");
    let Some((id, _)) = uart_clock_ids(name) else {
        return String::from("ERR EPERM clock not whitelisted\n");
    };
    let before = match ax_driver::soc::rk3576_clk_is_enabled(id) {
        Ok(enabled) => enabled,
        Err(err) => return alloc::format!("ERR {err}\n"),
    };
    if let Err(err) = ax_driver::soc::rk3576_clk_disable(id) {
        return alloc::format!("ERR {err}\n");
    }
    let observed = match ax_driver::soc::rk3576_clk_is_enabled(id) {
        Ok(enabled) => enabled,
        Err(err) => return alloc::format!("ERR {err}\n"),
    };
    if before
        && let Err(err) = ax_driver::soc::rk3576_clk_enable(id)
    {
        return alloc::format!("ERR {err} restore failed\n");
    }
    let restored = match ax_driver::soc::rk3576_clk_is_enabled(id) {
        Ok(enabled) => enabled,
        Err(err) => return alloc::format!("ERR {err}\n"),
    };
    if observed || restored != before {
        return alloc::format!(
            "ERR EIO clk_disable observed={} restored={}\n",
            u8::from(observed),
            u8::from(restored)
        );
    }
    alloc::format!(
        "OK clk_disable name={name} observed={} restored={}\n",
        u8::from(observed),
        u8::from(restored)
    )
}

#[cfg(feature = "rk3576-test")]
fn run_clk_set(command: &str) -> alloc::string::String {
    use alloc::string::String;

    const UART_RATE_HZ: u64 = 24_000_000;

    let rest = command_argument(command, "clk set ");
    let mut parts = rest.split_whitespace();
    let name = parts.next().unwrap_or("");
    let rate_text = parts.next().unwrap_or("");
    let Some((id, _)) = uart_clock_ids(name) else {
        return String::from("ERR EPERM clock not whitelisted\n");
    };
    let rate_hz = match rate_text.parse::<u64>() {
        Ok(rate_hz) => rate_hz,
        Err(_) => return String::from("ERR EINVAL rate not allowed\n"),
    };
    if rate_hz != UART_RATE_HZ {
        return String::from("ERR EINVAL rate not allowed\n");
    }
    match ax_driver::soc::rk3576_clk_set_rate(id, rate_hz) {
        Ok(actual) => alloc::format!("OK clk_set name={name} hz={actual}\n"),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_pll_list() -> alloc::string::String {
    alloc::format!("OK pll_list names={PLL_NAMES}\n")
}

#[cfg(feature = "rk3576-test")]
fn pll_mode_name(mode: u32) -> &'static str {
    match mode {
        0 => "slow",
        1 => "normal",
        2 => "deep",
        _ => "unknown",
    }
}

#[cfg(feature = "rk3576-test")]
fn run_pll_get(command: &str) -> alloc::string::String {
    let name = command_argument(command, "pll get ");
    match ax_driver::soc::rk3576_pll_info(name) {
        Ok(info) => alloc::format!(
            "OK pll_get name={name} hz={} mode={} locked={} pwrdn={} m={} p={} s={} k={}\n",
            info.rate_hz,
            pll_mode_name(info.mode),
            u8::from(info.locked),
            u8::from(info.powered_down),
            info.m,
            info.p,
            info.s,
            info.k
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_pll_lock(command: &str) -> alloc::string::String {
    let name = command_argument(command, "pll lock ");
    match ax_driver::soc::rk3576_pll_info(name) {
        Ok(info) => alloc::format!(
            "OK pll_lock name={name} locked={} pwrdn={}\n",
            u8::from(info.locked),
            u8::from(info.powered_down)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
const DEFERRED_RESET_IDS: [u64; 5] = [536, 537, 538, 539, 540];

#[cfg(feature = "rk3576-test")]
fn run_pmu_list() -> alloc::string::String {
    use alloc::string::ToString;

    match ax_driver::soc::rk3576_pmu_list() {
        Ok(domains) => {
            let names = domains
                .iter()
                .map(|(_, name)| name.to_string())
                .collect::<alloc::vec::Vec<_>>()
                .join(",");
            alloc::format!("OK pmu_list count={} names={}\n", domains.len(), names)
        }
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_pmu_status(command: &str) -> alloc::string::String {
    let name = command_argument(command, "pmu status ");
    match ax_driver::soc::rk3576_pmu_status(name) {
        Ok(powered) => alloc::format!(
            "OK pmu_status name={name} powered={}\n",
            u8::from(powered)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

/// Resolves a `ttyS<N>` argument to a serial runtime the bridge may exercise.
///
/// The number is the one Starry assigns from the `/aliases serial<N>` cell, so
/// acceptance follows driver registration rather than a fixed port. The runtime
/// owning the active physical console stays unreachable: the service path and
/// the emergency console share it (design §5.4 whitelist).
#[cfg(feature = "rk3576-test")]
fn resolve_uart_runtime(
    tty: &str,
) -> Result<&'static ax_runtime::serial::SerialRuntimeHandle, alloc::string::String> {
    use alloc::{format, string::String};

    let number = tty
        .strip_prefix("ttyS")
        .and_then(|suffix| suffix.parse::<usize>().ok())
        .ok_or_else(|| String::from("ERR EINVAL uart name not ttyS<N>\n"))?;
    let Some(runtime) = ax_runtime::serial::runtimes()
        .iter()
        .find(|serial| ax_runtime::console::tty_number(serial) == Some(number))
    else {
        return Err(format!("ERR ENOENT {tty} runtime not found\n"));
    };
    if ax_runtime::console::is_active(runtime) {
        return Err(format!("ERR EPERM {tty} is the active console\n"));
    }
    Ok(runtime)
}

/// Diagnostic counter snapshot/reset for the whitelisted non-console port.
/// `uart diag ttyS2` copies the worker counters; `uart diag-reset ttyS2`
/// clears them. Read-only with respect to the service path.
#[cfg(feature = "rk3576-test")]
fn run_uart_diag(command: &str, reset: bool) -> alloc::string::String {
    use alloc::format;

    let prefix = if reset {
        "uart diag-reset "
    } else {
        "uart diag "
    };
    let tty = command_argument(command, prefix);
    let runtime = match resolve_uart_runtime(tty) {
        Ok(runtime) => runtime,
        Err(err) => return err,
    };
    if reset {
        runtime.diag_reset();
        return format!("OK uart_diag_reset tty={tty}\n");
    }
    let s = runtime.diag_snapshot();
    format!(
        "OK uart_diag tty={tty} tx_calls={} tx_zero={} tx_bytes={} \
         burst_lt8={} burst_lt16={} burst_eq16={} burst_lt32={} burst_lt64={} burst_ge64={} \
         tx_space_ev={} gap_n={} gap_sum_us={} gap_max_us={} \
         tx_yields={} rx_calls={} rx_samples={} rx_yields={} \
         loops={} waits={} wouldblock={}\n",
        s.tx_calls,
        s.tx_zero_calls,
        s.tx_bytes,
        s.tx_burst_lt8,
        s.tx_burst_lt16,
        s.tx_burst_eq16,
        s.tx_burst_lt32,
        s.tx_burst_lt64,
        s.tx_burst_ge64,
        s.tx_space_events,
        s.tx_gap_count,
        s.tx_gap_us_sum,
        s.tx_gap_us_max,
        s.tx_budget_yields,
        s.rx_calls,
        s.rx_samples,
        s.rx_budget_yields,
        s.loop_iters,
        s.wait_calls,
        s.tx_wouldblock,
    )
}

/// Cumulative top-half IRQ counters of one whitelisted UART runtime.
#[cfg(feature = "rk3576-test")]
fn run_uart_irq_count(command: &str) -> alloc::string::String {
    use alloc::format;

    let tty = command_argument(command, "uart irq-count ");
    let runtime = match resolve_uart_runtime(tty) {
        Ok(runtime) => runtime,
        Err(err) => return err,
    };
    let (handled, spurious, fault) = runtime.irq_counts();
    format!("OK uart_irq_count tty={tty} handled={handled} spurious={spurious} fault={fault}\n")
}

/// Read-only physical memory map straight from the HAL region table; it
/// never touches DRAM contents. One `R` line per region plus a summary.
#[cfg(feature = "rk3576-test")]
fn run_mem_map() -> alloc::string::String {
    use alloc::format;
    use alloc::string::String;
    use ax_runtime::hal::mem::MemRegionFlags;
    use core::fmt::Write;

    let mut out = String::new();
    let mut regions = 0usize;
    let mut ram_bytes = 0usize;
    let mut reserved_bytes = 0usize;
    for region in ax_runtime::hal::mem::memory_regions() {
        regions += 1;
        let free = region.flags.contains(MemRegionFlags::FREE);
        if free {
            ram_bytes += region.size;
        }
        if region.flags.contains(MemRegionFlags::RESERVED)
            && !region.flags.contains(MemRegionFlags::DEVICE)
        {
            reserved_bytes += region.size;
        }
        let _ = writeln!(
            out,
            "R paddr={:#x} size={:#x} free={} name={}",
            region.paddr.as_usize(),
            region.size,
            u8::from(free),
            region.name
        );
    }
    format!("OK mem_map regions={regions} ram_bytes={ram_bytes} reserved_bytes={reserved_bytes}\n{out}")
}

/// GPIO bridge commands (design §6.9.4): pure string parsing and response
/// formatting. Whitelist, mux guard, and register access all live in the
/// `rk3576_gpio_*` helpers inside ax-driver; no MMIO happens here.
#[cfg(feature = "rk3576-test")]
fn run_gpio_list() -> alloc::string::String {
    use alloc::format;
    use alloc::string::ToString;
    use alloc::vec::Vec;

    match ax_driver::soc::rk3576_gpio_list() {
        Ok(summary) => {
            let whitelist = summary
                .whitelist
                .iter()
                .map(|name| name.to_string())
                .collect::<Vec<_>>()
                .join(",");
            format!(
                "OK gpio_list banks={} lines={} whitelist={whitelist}\n",
                summary.banks, summary.lines
            )
        }
        Err(err) => format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_gpio_info(command: &str) -> alloc::string::String {
    use alloc::format;

    let arg = command_argument(command, "gpio info ");
    match ax_driver::soc::rk3576_gpio_info(arg) {
        Ok(info) => format!(
            "OK gpio_info pin={} id={} mux={} pull={} drive={} dir={} value={}\n",
            info.pin,
            info.id,
            info.mux,
            info.pull,
            info.drive,
            if info.output { "output" } else { "input" },
            u8::from(info.value)
        ),
        Err(err) => format!("ERR {err}\n"),
    }
}

/// `gpio dir <pin> input` or `gpio dir <pin> output=<0|1>`: the initial level
/// is written before the direction flip by the driver helper (no glitch).
#[cfg(feature = "rk3576-test")]
fn run_gpio_dir(command: &str) -> alloc::string::String {
    use alloc::format;
    use alloc::string::String;

    let rest = command_argument(command, "gpio dir ");
    let Some((pin_arg, mode)) = rest.split_once(' ') else {
        return String::from("ERR EINVAL missing direction\n");
    };
    let (output, initial) = match mode {
        "input" => (false, false),
        "output=0" => (true, false),
        "output=1" => (true, true),
        _ => return format!("ERR EINVAL invalid direction {mode}\n"),
    };
    match ax_driver::soc::rk3576_gpio_set_direction(pin_arg, output, initial) {
        Ok(info) => format!(
            "OK gpio_dir pin={} dir={} init={}\n",
            info.pin,
            if info.output { "output" } else { "input" },
            u8::from(info.value)
        ),
        Err(err) => format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_gpio_set(command: &str) -> alloc::string::String {
    use alloc::format;
    use alloc::string::String;

    let rest = command_argument(command, "gpio set ");
    let Some((pin_arg, value_arg)) = rest.split_once(' ') else {
        return String::from("ERR EINVAL missing value\n");
    };
    let value = match value_arg {
        "0" => false,
        "1" => true,
        _ => return format!("ERR EINVAL invalid value {value_arg}\n"),
    };
    match ax_driver::soc::rk3576_gpio_set_value(pin_arg, value) {
        Ok(info) => format!("OK gpio_set pin={} value={}\n", info.pin, u8::from(info.value)),
        Err(err) => format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_gpio_get(command: &str) -> alloc::string::String {
    use alloc::format;

    let arg = command_argument(command, "gpio get ");
    match ax_driver::soc::rk3576_gpio_get_value(arg) {
        Ok((pin, id, value)) => {
            format!("OK gpio_get pin={pin} id={id} value={}\n", u8::from(value))
        }
        Err(err) => format!("ERR {err}\n"),
    }
}

/// Dump the raw GPIO bank window for one pin, exposing `ext_port` (the
/// direction-independent pad level) and the debounce filter registers next to
/// the `dr_*`/`ddr_*` registers the normal commands read.
#[cfg(feature = "rk3576-test")]
fn run_gpio_raw(command: &str) -> alloc::string::String {
    use alloc::format;

    let arg = command_argument(command, "gpio raw ");
    match ax_driver::soc::rk3576_gpio_raw(arg) {
        Ok(raw) => {
            let mut out = format!("OK gpio_raw pin={} id={} bank={}\n", raw.pin, raw.id, raw.bank);
            for (name, value) in raw.regs {
                out.push_str(&format!("  {name}=0x{value:08x}\n"));
            }
            out
        }
        Err(err) => format!("ERR {err}\n"),
    }
}

/// One-shot internal-loopback self-test on the whitelisted non-console port.
///
/// Runs the transaction through the serial runtime handle so the port lock and
/// register gate exclude the worker and the emergency path. Any registered
/// non-console port is accepted, the active console never is (design §5.4
/// whitelist).
#[cfg(feature = "rk3576-test")]
fn run_uart_loopback_internal(command: &str) -> alloc::string::String {
    use alloc::format;

    let tty = command_argument(command, "uart loopback-internal ");
    let runtime = match resolve_uart_runtime(tty) {
        Ok(runtime) => runtime,
        Err(err) => return err,
    };

    let pattern: [u8; 32] = core::array::from_fn(|index| index as u8);
    match runtime.loopback_selftest(&pattern) {
        Ok(report)
            if report.sent == pattern.len()
                && report.received == pattern.len()
                && report.mismatches == 0 =>
        {
            format!(
                "OK uart_loopback_internal tty={tty} sent={} received={} mismatches={}\n",
                report.sent, report.received, report.mismatches
            )
        }
        Ok(report) => format!(
            "ERR EIO uart_loopback_internal tty={tty} sent={} received={} mismatches={}\n",
            report.sent, report.received, report.mismatches
        ),
        Err(err) => format!("ERR {err} uart_loopback_internal tty={tty}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn parse_reset_id(text: &str) -> Option<u64> {
    text.strip_prefix("0x")
        .map_or_else(|| text.parse::<u64>(), |hex| u64::from_str_radix(hex, 16))
        .ok()
}

#[cfg(feature = "rk3576-test")]
fn check_reset_id(id: u64) -> Result<(), &'static str> {
    if id == RST_SDMMC0 {
        Ok(())
    } else if DEFERRED_RESET_IDS.contains(&id) {
        Err("EPERM reset not whitelisted")
    } else {
        Err("EINVAL unsupported reset")
    }
}

#[cfg(feature = "rk3576-test")]
fn run_reset_state(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let text = command_argument(command, "reset state ");
    let Some(id) = parse_reset_id(text) else {
        return String::from("ERR EINVAL reset id\n");
    };
    if let Err(err) = check_reset_id(id) {
        return alloc::format!("ERR {err}\n");
    }
    match ax_driver::soc::rk3576_reset_is_asserted(id) {
        Ok(asserted) => alloc::format!(
            "OK reset_state id={id} asserted={}\n",
            u8::from(asserted)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_reset_deassert(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let text = command_argument(command, "reset deassert ");
    let Some(id) = parse_reset_id(text) else {
        return String::from("ERR EINVAL reset id\n");
    };
    if let Err(err) = check_reset_id(id) {
        return alloc::format!("ERR {err}\n");
    }
    if let Err(err) = ax_driver::soc::rk3576_reset_deassert(id) {
        return alloc::format!("ERR {err}\n");
    }
    match ax_driver::soc::rk3576_reset_is_asserted(id) {
        Ok(asserted) => alloc::format!(
            "OK reset_deassert id={id} asserted={}\n",
            u8::from(asserted)
        ),
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_sysreg_read(command: &str) -> alloc::string::String {
    use alloc::string::String;

    const OFFSETS: [usize; 4] = [0x0, 0x4, 0x8, 0x40];

    let rest = command.strip_prefix("sysreg read ").unwrap_or("").trim();
    let mut parts = rest.split_whitespace();
    let region = parts.next().unwrap_or("");
    let offset_text = parts.next().unwrap_or("");
    if region != "pmu0-grf" {
        return String::from("ERR EPERM region not whitelisted\n");
    }
    let offset = match usize::from_str_radix(offset_text.trim_start_matches("0x"), 16) {
        Ok(offset) => offset,
        Err(_) => return String::from("ERR EINVAL offset\n"),
    };
    if offset % 4 != 0 {
        return String::from("ERR EINVAL unaligned offset\n");
    }
    if !OFFSETS.contains(&offset) {
        return String::from("ERR EPERM offset not whitelisted\n");
    }
    match ax_driver::soc::rk3576_sysreg_read(offset) {
        Ok(value) => {
            alloc::format!("OK sysreg_read region=pmu0-grf offset={offset:#x} value={value:#x}\n")
        }
        Err(err) => alloc::format!("ERR {err}\n"),
    }
}

#[cfg(feature = "rk3576-test")]
fn run_timer_info() -> alloc::string::String {
    use alloc::string::String;

    match ax_driver::soc::rk3576_timer_info() {
        Ok(info) => alloc::format!(
            "OK timer_info base={:#x} hz={} src={} irq={} mode={} revision={:#010x}\n",
            info.base, info.hz, info.source, info.irq, info.mode, info.revision
        ),
        Err(err) => String::from(err) + "\n",
    }
}

#[cfg(feature = "rk3576-test")]
fn run_timer_read() -> alloc::string::String {
    use alloc::string::String;

    match ax_driver::soc::rk3576_timer_read() {
        Ok(ticks) => alloc::format!("OK timer_read ticks={ticks}\n"),
        Err(err) => String::from(err) + "\n",
    }
}

/// Samples the timer about once per millisecond and cross-checks the tick
/// delta against the Arm Generic Timer reference.
#[cfg(feature = "rk3576-test")]
fn run_timer_sample(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let count = match command.split_whitespace().nth(2) {
        Some(value) => match value.parse::<u32>() {
            Ok(count) if (2..=1024).contains(&count) => count,
            _ => return String::from("ERR EINVAL timer command\n"),
        },
        None => 32,
    };

    let hz = match ax_driver::soc::rk3576_timer_info() {
        Ok(info) => info.hz,
        Err(err) => return String::from(err) + "\n",
    };
    let ref_hz = ax_cpu::timer::counter_frequency();
    if hz == 0 || ref_hz == 0 {
        return String::from("ERR EIO timer not found\n");
    }
    let period = (ref_hz / 1_000).max(1);

    let ref_start = ax_cpu::timer::physical_counter();
    let first = match ax_driver::soc::rk3576_timer_read() {
        Ok(ticks) => ticks,
        Err(err) => return String::from(err) + "\n",
    };
    let mut last = first;
    let mut min_step = u64::MAX;
    let mut max_step = 0_u64;
    let mut wraps = 0_u32;
    let mut mono = true;

    for _ in 1..count {
        let deadline = ax_cpu::timer::physical_counter().saturating_add(period);
        while ax_cpu::timer::physical_counter() < deadline {
            core::hint::spin_loop();
        }
        let current = match ax_driver::soc::rk3576_timer_read() {
            Ok(ticks) => ticks,
            Err(err) => return String::from(err) + "\n",
        };
        let step = current.wrapping_sub(last);
        if step == 0 {
            mono = false;
        }
        if step > hz {
            wraps += 1;
        }
        min_step = min_step.min(step);
        max_step = max_step.max(step);
        last = current;
    }
    let ref_end = ax_cpu::timer::physical_counter();

    let delta = last.wrapping_sub(first);
    let ref_delta = ref_end.saturating_sub(ref_start);
    let expected = (ref_delta as u128 * hz as u128 / ref_hz as u128) as u64;
    let err_ppm = if expected == 0 {
        0
    } else {
        ((delta as i128 - expected as i128) * 1_000_000 / expected as i128) as i64
    };

    alloc::format!(
        "OK timer_sample samples={count} wraps={wraps} mono={} first={first} last={last} \
         delta={delta} min_step={min_step} max_step={max_step} hz={hz} ref_hz={ref_hz} \
         ref_delta={ref_delta} err_ppm={err_ppm}\n",
        u8::from(mono)
    )
}

/// Programs a single user-defined down-count event, polls `INT_STATUS`, and
/// restores free-running mode. No GIC interrupt is registered.
#[cfg(feature = "rk3576-test")]
fn run_timer_oneshot(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let us = match command.split_whitespace().nth(2) {
        Some(value) => match value.parse::<u64>() {
            Ok(us) if (100..=1_000_000).contains(&us) => us,
            _ => return String::from("ERR EINVAL timer range\n"),
        },
        None => return String::from("ERR EINVAL timer command\n"),
    };

    let ticks = match ax_driver::soc::rk3576_timer_oneshot(us) {
        Ok(ticks) => ticks,
        Err(err) => return String::from(err) + "\n",
    };

    let ref_hz = ax_cpu::timer::counter_frequency();
    if ref_hz == 0 {
        return String::from("ERR EIO timer not found\n");
    }
    let start = ax_cpu::timer::physical_counter();
    let timeout_ticks = (us.saturating_add(100_000) as u128 * ref_hz as u128 / 1_000_000) as u64;
    let poll_ticks = (ref_hz / 100_000).max(1);
    let mut next_poll = start.saturating_add(poll_ticks);

    let elapsed_ticks = loop {
        if matches!(ax_driver::soc::rk3576_timer_pending(), Ok(true)) {
            break ax_cpu::timer::physical_counter().saturating_sub(start);
        }
        let now = ax_cpu::timer::physical_counter();
        if now.saturating_sub(start) >= timeout_ticks {
            let _ = ax_driver::soc::rk3576_timer_clear_pending();
            let _ = ax_driver::soc::rk3576_timer_stop();
            let _ = ax_driver::soc::rk3576_timer_restore();
            return String::from("ERR ETIMEDOUT timer irq\n");
        }
        while ax_cpu::timer::physical_counter() < next_poll {
            core::hint::spin_loop();
        }
        next_poll = next_poll.saturating_add(poll_ticks);
    };

    let elapsed_us = (elapsed_ticks as u128 * 1_000_000 / ref_hz as u128) as u64;
    let _ = ax_driver::soc::rk3576_timer_clear_pending();
    let _ = ax_driver::soc::rk3576_timer_stop();
    if let Err(err) = ax_driver::soc::rk3576_timer_restore() {
        return String::from(err) + "\n";
    }
    let mode = match ax_driver::soc::rk3576_timer_mode() {
        Ok(mode) => mode,
        Err(err) => return String::from(err) + "\n",
    };

    alloc::format!(
        "OK timer_oneshot us={us} ticks={ticks} pending=1 elapsed_us={elapsed_us} mode={mode}\n"
    )
}

/// Timestamp and count of the timer IRQ, written from interrupt context.
#[cfg(feature = "rk3576-test")]
static TIMER_IRQ_COUNT: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[cfg(feature = "rk3576-test")]
static TIMER_IRQ_STAMP: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// Cumulative Timer SPI count and the CPU that last served it.
#[cfg(feature = "rk3576-test")]
static GIC_IRQ_TOTAL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[cfg(feature = "rk3576-test")]
static GIC_IRQ_LAST_CPU: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(u32::MAX);

/// Registers GIC SPI 45, runs one user-defined event, and reports the
/// interrupt count plus a quiet-window check.
#[cfg(feature = "rk3576-test")]
fn run_timer_irq_test(command: &str) -> alloc::string::String {
    use alloc::string::String;
    use ax_runtime::hal::irq::{
        AutoEnable, HwIrq, IrqDomainId, IrqId, IrqRequest, IrqReturn, disable_irq, enable_irq,
        free_irq, request_irq, synchronize_irq,
    };
    use core::sync::atomic::Ordering;

    let us = match command.split_whitespace().nth(2) {
        Some(value) => match value.parse::<u64>() {
            Ok(us) if (100..=1_000_000).contains(&us) => us,
            _ => return String::from("ERR EINVAL timer range\n"),
        },
        None => return String::from("ERR EINVAL timer command\n"),
    };
    let info = match ax_driver::soc::rk3576_timer_info() {
        Ok(info) => info,
        Err(err) => return String::from(err) + "\n",
    };
    let ref_hz = ax_cpu::timer::counter_frequency();
    if ref_hz == 0 {
        return String::from("ERR EIO timer not found\n");
    }

    TIMER_IRQ_COUNT.store(0, Ordering::Relaxed);
    TIMER_IRQ_STAMP.store(0, Ordering::Relaxed);

    let request = IrqRequest::new(|ctx| {
        TIMER_IRQ_STAMP.store(ax_cpu::timer::physical_counter(), Ordering::Relaxed);
        GIC_IRQ_TOTAL.fetch_add(1, Ordering::Relaxed);
        GIC_IRQ_LAST_CPU.store(ctx.cpu.0 as u32, Ordering::Relaxed);
        ax_driver::soc::rk3576_timer_ack_irq();
        // Publish the count last: the wait loop keys off it and then reads
        // TIMER_IRQ_STAMP, so the timestamp must be visible beforehand.
        TIMER_IRQ_COUNT.fetch_add(1, Ordering::Release);
        IrqReturn::Handled
    })
    .auto_enable(AutoEnable::No);
    let irq = IrqId::new(IrqDomainId(info.irq_domain), HwIrq(info.irq));
    let handle = match request_irq(irq, request) {
        Ok(handle) => handle,
        Err(_) => return String::from("ERR EIO timer irq\n"),
    };

    let _ = ax_driver::soc::rk3576_timer_stop();
    let _ = ax_driver::soc::rk3576_timer_clear_pending();
    if enable_irq(handle).is_err() {
        let _ = free_irq(handle);
        let _ = ax_driver::soc::rk3576_timer_restore();
        return String::from("ERR EIO timer irq\n");
    }

    let start = ax_cpu::timer::physical_counter();
    if let Err(err) = ax_driver::soc::rk3576_timer_oneshot(us) {
        let _ = disable_irq(handle);
        let _ = free_irq(handle);
        let _ = ax_driver::soc::rk3576_timer_restore();
        return String::from(err) + "\n";
    }

    let timeout_ticks = (us.saturating_add(100_000) as u128 * ref_hz as u128 / 1_000_000) as u64;
    let mut count = 0;
    while count == 0 {
        count = TIMER_IRQ_COUNT.load(Ordering::Acquire);
        if ax_cpu::timer::physical_counter().saturating_sub(start) >= timeout_ticks {
            break;
        }
        core::hint::spin_loop();
    }

    let stamp = TIMER_IRQ_STAMP.load(Ordering::Relaxed);
    let latency_us = if stamp > start {
        ((stamp - start) as u128 * 1_000_000 / ref_hz as u128) as u64
    } else {
        0
    };

    // Keep the IRQ enabled for a short quiet window: a missing source
    // acknowledgement would retrigger the level IRQ immediately.
    let quiet_deadline = (ax_cpu::timer::physical_counter() as u128
        + (ref_hz as u128 * 2_000 / 1_000_000))
        as u64;
    while ax_cpu::timer::physical_counter() < quiet_deadline {
        core::hint::spin_loop();
    }
    let quiet = TIMER_IRQ_COUNT.load(Ordering::Acquire) == count;

    let _ = disable_irq(handle);
    let _ = synchronize_irq(handle);
    let _ = ax_driver::soc::rk3576_timer_clear_pending();
    let _ = ax_driver::soc::rk3576_timer_stop();
    let _ = ax_driver::soc::rk3576_timer_restore();
    let _ = free_irq(handle);

    if count == 0 {
        return String::from("ERR ETIMEDOUT timer irq\n");
    }
    let mode = match ax_driver::soc::rk3576_timer_mode() {
        Ok(mode) => mode,
        Err(err) => return String::from(err) + "\n",
    };
    alloc::format!(
        "OK timer_irq us={us} count={count} latency_us={latency_us} quiet={} mode={mode}\n",
        u8::from(quiet)
    )
}

/// Read-only GIC metadata; `max_irq` is cached by the GIC probe, not read here.
#[cfg(feature = "rk3576-test")]
fn run_gic_info() -> alloc::string::String {
    let (version, domain, max_irq) = match axplat_dyn::gic_info() {
        Some(info) => info,
        None => return alloc::string::String::from("ERR EIO gic\n"),
    };
    alloc::format!(
        "OK gic_info version={} domain={} cpus={} max_irq={}\n",
        version,
        domain,
        ax_runtime::hal::cpu_num(),
        max_irq
    )
}

#[cfg(feature = "rk3576-test")]
fn format_last_cpu(last: u32) -> alloc::string::String {
    if last == u32::MAX {
        alloc::string::String::from("none")
    } else {
        alloc::format!("{last}")
    }
}

/// Returns the cumulative Timer SPI count maintained by the test IRQ handler.
#[cfg(feature = "rk3576-test")]
fn run_gic_irq_count(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let irq = match command.split_whitespace().nth(2) {
        Some(value) => match value.parse::<u32>() {
            Ok(irq) => irq,
            _ => return String::from("ERR EINVAL gic irq\n"),
        },
        None => return String::from("ERR EINVAL gic command\n"),
    };
    let info = match ax_driver::soc::rk3576_timer_info() {
        Ok(info) => info,
        Err(err) => return String::from(err) + "\n",
    };
    if irq != info.irq {
        return String::from("ERR EINVAL gic irq\n");
    }
    alloc::format!(
        "OK gic_irq_count irq={irq} count={} last_cpu={}\n",
        GIC_IRQ_TOTAL.load(core::sync::atomic::Ordering::Relaxed),
        format_last_cpu(GIC_IRQ_LAST_CPU.load(core::sync::atomic::Ordering::Relaxed))
    )
}

/// Reports the test bridge's own request affinity and the last observed CPU.
/// The IRQ framework has no per-IRQ affinity read-back, so this never touches
/// GICD/GICC.
#[cfg(feature = "rk3576-test")]
fn run_gic_affinity(command: &str) -> alloc::string::String {
    use alloc::string::String;

    let irq = match command.split_whitespace().nth(2) {
        Some(value) => match value.parse::<u32>() {
            Ok(irq) => irq,
            _ => return String::from("ERR EINVAL gic irq\n"),
        },
        None => return String::from("ERR EINVAL gic command\n"),
    };
    let info = match ax_driver::soc::rk3576_timer_info() {
        Ok(info) => info,
        Err(err) => return String::from(err) + "\n",
    };
    if irq != info.irq {
        return String::from("ERR EINVAL gic irq\n");
    }
    let last = GIC_IRQ_LAST_CPU.load(core::sync::atomic::Ordering::Relaxed);
    if last == u32::MAX {
        return String::from("ERR EAGAIN gic no irq\n");
    }
    alloc::format!(
        "OK gic_affinity irq={irq} affinity=any last_cpu={}\n",
        format_last_cpu(last)
    )
}

/// Test-only SGI used for the IPI round trip; SGI 0 stays owned by the runtime.
#[cfg(feature = "rk3576-test")]
const GIC_IPI_BENCH_SGI: u32 = 15;

#[cfg(feature = "rk3576-test")]
static IPI_RTT_ORIGIN: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(usize::MAX);
#[cfg(feature = "rk3576-test")]
static IPI_RTT_TARGET: core::sync::atomic::AtomicUsize =
    core::sync::atomic::AtomicUsize::new(usize::MAX);
#[cfg(feature = "rk3576-test")]
static IPI_RTT_DONE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

/// Runs a serialized SGI 15 ping-pong between the current CPU and `cpu`.
#[cfg(feature = "rk3576-test")]
fn run_gic_ipi_bench(command: &str) -> alloc::string::String {
    use alloc::string::String;
    use alloc::vec::Vec;
    use ax_runtime::hal::irq::{
        CpuId, CpuMask, HwIrq, IpiTarget, IrqDomainId, IrqId, IrqReturn, disable_irq, free_irq,
        is_cpu_online, request_percpu_irq, send_ipi, synchronize_irq,
    };
    use core::sync::atomic::Ordering;

    let mut args = command.split_whitespace();
    let target = match args.nth(2).and_then(|value| value.parse::<usize>().ok()) {
        Some(cpu) => cpu,
        None => return String::from("ERR EINVAL gic cpu\n"),
    };
    let iters = match args.next().and_then(|value| value.parse::<usize>().ok()) {
        Some(iters) if (1..=10_000).contains(&iters) => iters,
        _ => return String::from("ERR EINVAL gic iters\n"),
    };

    let cpu_num = ax_runtime::hal::cpu_num();
    if target >= cpu_num {
        return String::from("ERR EINVAL gic cpu\n");
    }
    if !is_cpu_online(target) {
        return String::from("ERR ENODEV gic cpu offline\n");
    }
    let origin = ax_runtime::hal::percpu::this_cpu_id();
    if target == origin {
        return String::from("ERR EINVAL gic same cpu\n");
    }
    let gic = match axplat_dyn::gic_info() {
        Some(info) => info,
        None => return String::from("ERR EIO gic\n"),
    };
    let ref_hz = ax_cpu::timer::counter_frequency();
    if ref_hz == 0 {
        return String::from("ERR EIO timer not found\n");
    }

    IPI_RTT_ORIGIN.store(origin, Ordering::Relaxed);
    IPI_RTT_TARGET.store(target, Ordering::Relaxed);
    IPI_RTT_DONE.store(0, Ordering::Relaxed);

    let irq = IrqId::new(IrqDomainId(gic.1), HwIrq(GIC_IPI_BENCH_SGI));
    let mut cpus = CpuMask::from_cpu(CpuId(origin));
    cpus.insert(CpuId(target));
    let handle = match request_percpu_irq(irq, cpus, |ctx| {
        if ctx.cpu.0 == IPI_RTT_TARGET.load(Ordering::Relaxed) {
            let origin = IPI_RTT_ORIGIN.load(Ordering::Relaxed);
            let _ = send_ipi(ctx.irq, IpiTarget::Cpu(CpuId(origin)));
        } else {
            IPI_RTT_DONE.store(ax_cpu::timer::physical_counter(), Ordering::Relaxed);
        }
        IrqReturn::Handled
    }) {
        Ok(handle) => handle,
        Err(_) => return String::from("ERR EIO gic ipi\n"),
    };

    let timeout_ticks = (ref_hz as u128 / 1_000).max(1) as u64;
    let mut samples = Vec::with_capacity(iters);
    let mut timeouts = 0usize;
    for _ in 0..iters {
        IPI_RTT_DONE.store(0, Ordering::Relaxed);
        let start = ax_cpu::timer::physical_counter();
        if send_ipi(irq, IpiTarget::Cpu(CpuId(target))).is_err() {
            timeouts += 1;
            break;
        }
        let mut done = 0;
        while done == 0 {
            done = IPI_RTT_DONE.load(Ordering::Relaxed);
            if ax_cpu::timer::physical_counter().saturating_sub(start) >= timeout_ticks {
                break;
            }
            core::hint::spin_loop();
        }
        if done == 0 {
            timeouts += 1;
            break;
        }
        samples.push(done.saturating_sub(start));
    }

    let _ = disable_irq(handle);
    let _ = synchronize_irq(handle);
    let _ = free_irq(handle);

    if samples.is_empty() {
        return alloc::format!("ERR ETIMEDOUT gic ipi timeouts={timeouts}\n");
    }
    samples.sort_unstable();
    let len = samples.len();
    let to_ns = |ticks: u64| -> u64 {
        ((ticks as u128 * 1_000_000_000u128) / ref_hz as u128) as u64
    };
    let min = samples[0];
    let p50 = samples[len / 2];
    let p99 = samples[(len * 99 / 100).min(len - 1)];
    let max = samples[len - 1];
    alloc::format!(
        "OK gic_ipi_bench cpu={target} iters={len} min_ns={} p50_ns={} p99_ns={} max_ns={} timeouts={timeouts}\n",
        to_ns(min),
        to_ns(p50),
        to_ns(p99),
        to_ns(max)
    )
}

/// Column order shared by the `net_queue` header and every record.
const NET_QUEUE_COLUMNS: [&str; 16] = [
    "discovery_order",
    "group",
    "interface",
    "owner_cpu",
    "irq",
    "schedule",
    "missed",
    "poll_batches",
    "budget_exhaustion",
    "spurious",
    "probe_deferred",
    "rearm_race",
    "last_irq_cpu",
    "last_poll_cpu",
    "irq_to_poll_remote_wake",
    "rx_drops",
];

/// Renders `/sys/kernel/debug/net_queue`: one header line and one line per poll
/// group, each with the group's stable identity followed by its counters.
///
/// The first column is the device's discovery order, which is not the published
/// interface order shown by the `interface` column.  A field that has no value
/// yet (interface not bound, CPU never recorded) reads as `-`, and a body with
/// nothing but the header means the runtime has not been published.  This is a
/// diagnostic view, not a stable ABI.
fn render_net_queue() -> alloc::string::String {
    render_queue_snapshots(&ax_net::net_queue_snapshots(), |interface| {
        ax_net::interface_by_id(interface).map(|info| info.name)
    })
}

fn render_queue_snapshots(
    snapshots: &[ax_net::NetQueueSnapshot],
    resolve_interface: impl Fn(ax_net::InterfaceId) -> Option<alloc::string::String>,
) -> alloc::string::String {
    use core::fmt::Write;

    let mut output = alloc::string::String::from("#");
    for column in NET_QUEUE_COLUMNS {
        output.push(' ');
        output.push_str(column);
    }
    output.push('\n');

    for snapshot in snapshots {
        let identity = snapshot.identity;
        let stats = snapshot.stats;
        let interface = snapshot
            .interface
            .and_then(&resolve_interface)
            .unwrap_or_else(|| alloc::string::String::from("-"));
        write!(
            output,
            "{} {} {} {} {} {} {} {} {} {} {} {} ",
            identity.discovery_order,
            identity.group_id.get(),
            interface,
            identity.owner_cpu,
            stats.irq,
            stats.schedule,
            stats.missed,
            stats.poll_batches,
            stats.budget_exhaustion,
            stats.spurious,
            stats.probe_deferred,
            stats.rearm_race,
        )
        .expect("write to String cannot fail");
        render_optional_cpu(&mut output, stats.last_irq_cpu);
        output.push(' ');
        render_optional_cpu(&mut output, stats.last_poll_cpu);
        writeln!(output, " {} {}", stats.irq_to_poll_remote_wake, stats.rx_drops)
            .expect("write to String cannot fail");
    }
    output
}

fn render_optional_cpu(output: &mut alloc::string::String, cpu: Option<usize>) {
    use core::fmt::Write;

    match cpu {
        Some(cpu) => write!(output, "{cpu}").expect("write to String cannot fail"),
        None => output.push('-'),
    }
}

#[cfg(feature = "qperf-metrics")]
fn render_scheduler_metrics() -> alloc::string::String {
    use core::fmt::Write;

    let metrics = ax_runtime::diagnostics::qperf_runtime_scheduler_metrics_snapshot();
    let task = metrics.task;
    let pipe = crate::file::pipe_qperf_metrics_snapshot();
    let mut output = alloc::string::String::new();
    writeln!(
        output,
        "switch_phase_scheduler_count {}",
        task.switch_phase_scheduler_count
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_scheduler_total_ns {}",
        task.switch_phase_scheduler_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_prepare_count {}",
        task.switch_phase_prepare_count
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_prepare_total_ns {}",
        task.switch_phase_prepare_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_runtime_tail_count {}",
        task.switch_phase_runtime_tail_count
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_runtime_tail_total_ns {}",
        task.switch_phase_runtime_tail_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_owner_tail_count {}",
        task.switch_phase_owner_tail_count
    )
    .unwrap();
    writeln!(
        output,
        "switch_phase_owner_tail_total_ns {}",
        task.switch_phase_owner_tail_total_ns
    )
    .unwrap();
    for (index, name) in [
        "account",
        "put_prev",
        "pick",
        "handoff",
        "rq_commit",
        "dispatch",
        "selection_tail",
        "frame_enter",
        "facade_setup",
        "owner_schedule",
        "owner_drain",
        "rq_begin",
        "rq_preflight",
        "rq_lock",
        "rq_clock",
        "rq_clock_source",
        "rq_irq_time",
        "prepare_entry",
        "prepare_mm",
        "prepare_binding",
        "prepare_arch",
        "raw_switch",
        "incoming_binding",
        "owner_runtime_publish",
        "owner_finish_prev",
        "owner_consume_handoff",
        "switch_validate",
        "switch_trace",
        "switch_out_hook",
        "switch_plan",
    ]
    .into_iter()
    .enumerate()
    {
        writeln!(
            output,
            "switch_scheduler_detail_{name}_count {}",
            task.switch_scheduler_detail_count[index]
        )
        .unwrap();
        writeln!(
            output,
            "switch_scheduler_detail_{name}_total_ns {}",
            task.switch_scheduler_detail_total_ns[index]
        )
        .unwrap();
    }
    writeln!(output, "pipe_read_calls {}", pipe.read_calls).unwrap();
    writeln!(output, "pipe_read_waits {}", pipe.read_waits).unwrap();
    writeln!(output, "pipe_read_bytes {}", pipe.read_bytes).unwrap();
    writeln!(output, "pipe_write_calls {}", pipe.write_calls).unwrap();
    writeln!(output, "pipe_write_waits {}", pipe.write_waits).unwrap();
    writeln!(output, "pipe_write_bytes {}", pipe.write_bytes).unwrap();
    writeln!(
        output,
        "pipe_write_reader_wakes_before_wait {}",
        pipe.write_reader_wakes_before_wait
    )
    .unwrap();
    writeln!(
        output,
        "pipe_write_reader_wakes_final {}",
        pipe.write_reader_wakes_final
    )
    .unwrap();
    writeln!(
        output,
        "pipe_write_writer_wakes_final {}",
        pipe.write_writer_wakes_final
    )
    .unwrap();
    writeln!(
        output,
        "pipe_wait_registrations {}",
        pipe.wait_registrations
    )
    .unwrap();
    writeln!(
        output,
        "pipe_wait_registration_races {}",
        pipe.wait_registration_races
    )
    .unwrap();
    writeln!(output, "pipe_wake_calls {}", pipe.wake_calls).unwrap();
    writeln!(
        output,
        "pipe_wake_shared_matches {}",
        pipe.wake_shared_matches
    )
    .unwrap();
    writeln!(
        output,
        "pipe_wake_no_exclusive_match {}",
        pipe.wake_no_exclusive_match
    )
    .unwrap();
    writeln!(
        output,
        "pipe_wake_direct_attempts {}",
        pipe.wake_direct_attempts
    )
    .unwrap();
    writeln!(
        output,
        "pipe_wake_direct_delivered {}",
        pipe.wake_direct_delivered
    )
    .unwrap();
    writeln!(output, "pipe_wake_direct_retry {}", pipe.wake_direct_retry).unwrap();
    writeln!(output, "pipe_wake_direct_stale {}", pipe.wake_direct_stale).unwrap();
    writeln!(
        output,
        "pipe_wake_poll_delivered {}",
        pipe.wake_poll_delivered
    )
    .unwrap();
    writeln!(
        output,
        "pipe_state_lock_attempts {}",
        pipe.state_lock_attempts
    )
    .unwrap();
    writeln!(
        output,
        "pipe_state_lock_contended {}",
        pipe.state_lock_contended
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_same_activations {}",
        metrics.active_mm_same_activations
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_different_activations {}",
        metrics.active_mm_different_activations
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_kernel_lazy_activations {}",
        metrics.active_mm_kernel_lazy_activations
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_hardware_root_writes {}",
        metrics.active_mm_hardware_root_writes
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_lease_activations {}",
        metrics.active_mm_lease_activations
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_lease_deactivations {}",
        metrics.active_mm_lease_deactivations
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_reclaim_ready {}",
        metrics.active_mm_reclaim_ready
    )
    .unwrap();
    writeln!(
        output,
        "active_mm_reclaim_destroyed {}",
        metrics.active_mm_reclaim_destroyed
    )
    .unwrap();
    writeln!(
        output,
        "current_thread_handle_queries {}",
        task.current_thread_handle_queries
    )
    .unwrap();
    writeln!(
        output,
        "runtime_cpu_owner_claims {}",
        task.runtime_cpu_owner_claims
    )
    .unwrap();
    writeln!(
        output,
        "cpu_placement_publication_acquires {}",
        task.cpu_placement_publication_acquires
    )
    .unwrap();
    writeln!(
        output,
        "cpu_owner_control_publication_acquires {}",
        task.cpu_owner_control_publication_acquires
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_entries {}",
        task.scheduler_deadline_derivation_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_clock_event_entries {}",
        task.scheduler_deadline_derivation_clock_event_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_park_arm_entries {}",
        task.scheduler_deadline_derivation_park_arm_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_park_cancel_entries {}",
        task.scheduler_deadline_derivation_park_cancel_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_kernel_timer_entries {}",
        task.scheduler_deadline_derivation_kernel_timer_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_ktimer_service_entries {}",
        task.scheduler_deadline_derivation_ktimer_service_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_enqueue_entries {}",
        task.scheduler_deadline_derivation_enqueue_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_placement_entries {}",
        task.scheduler_deadline_derivation_placement_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_schedule_selection_entries {}",
        task.scheduler_deadline_derivation_schedule_selection_entries
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_deadline_derivation_schedule_no_switch_entries {}",
        task.scheduler_deadline_derivation_schedule_no_switch_entries
    )
    .unwrap();
    writeln!(
        output,
        "runtime_preempt_guard_entries {}",
        task.runtime_preempt_guard_entries
    )
    .unwrap();
    writeln!(
        output,
        "runtime_preempt_guard_none {}",
        task.runtime_preempt_guard_none
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_ticket_entries {}",
        task.preempt_guard_ticket_entries
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_ticket_none {}",
        task.preempt_guard_ticket_none
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_explicit_entries {}",
        task.preempt_guard_explicit_entries
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_explicit_none {}",
        task.preempt_guard_explicit_none
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_sync_entries {}",
        task.preempt_guard_sync_entries
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_sync_none {}",
        task.preempt_guard_sync_none
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_activity_entries {}",
        task.preempt_guard_activity_entries
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_activity_none {}",
        task.preempt_guard_activity_none
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_irq_return_entries {}",
        task.preempt_guard_irq_return_entries
    )
    .unwrap();
    writeln!(
        output,
        "preempt_guard_irq_return_none {}",
        task.preempt_guard_irq_return_none
    )
    .unwrap();
    writeln!(
        output,
        "runtime_irq_guard_entries {}",
        task.runtime_irq_guard_entries
    )
    .unwrap();
    writeln!(
        output,
        "runtime_irq_guard_none {}",
        task.runtime_irq_guard_none
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_ticket_entries {}",
        task.irq_guard_ticket_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_ticket_none {}",
        task.irq_guard_ticket_none
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_thread_sched_entries {}",
        task.irq_ticket_thread_sched_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_deadline_server_entries {}",
        task.irq_ticket_deadline_server_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_entries {}",
        task.irq_ticket_cpu_run_queue_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_transaction_entries {}",
        task.irq_ticket_cpu_run_queue_transaction_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_owner_observation_entries {}",
        task.irq_ticket_cpu_run_queue_owner_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_owner_current_thread_observation_entries {}",
        task.irq_ticket_cpu_run_queue_owner_current_thread_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_owner_current_core_observation_entries {}",
        task.irq_ticket_cpu_run_queue_owner_current_core_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_owner_runnable_observation_entries {}",
        task.irq_ticket_cpu_run_queue_owner_runnable_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_timer_observation_entries {}",
        task.irq_ticket_cpu_run_queue_timer_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_timer_deadline_derivation_observation_entries {}",
        task.irq_ticket_cpu_run_queue_timer_deadline_derivation_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_rt_accounting_entries {}",
        task.irq_ticket_cpu_run_queue_rt_accounting_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_deadline_accounting_entries {}",
        task.irq_ticket_cpu_run_queue_deadline_accounting_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_membarrier_entries {}",
        task.irq_ticket_cpu_run_queue_membarrier_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_run_queue_lifecycle_entries {}",
        task.irq_ticket_cpu_run_queue_lifecycle_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_rt_bandwidth_entries {}",
        task.irq_ticket_cpu_rt_bandwidth_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_entries {}",
        task.irq_ticket_cpu_deadline_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_observation_entries {}",
        task.irq_ticket_cpu_deadline_observation_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_publication_entries {}",
        task.irq_ticket_cpu_deadline_publication_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_registration_entries {}",
        task.irq_ticket_cpu_deadline_registration_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_hard_expiry_entries {}",
        task.irq_ticket_cpu_deadline_hard_expiry_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_soft_expiry_entries {}",
        task.irq_ticket_cpu_deadline_soft_expiry_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_cpu_deadline_lifecycle_entries {}",
        task.irq_ticket_cpu_deadline_lifecycle_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_root_rt_runtime_entries {}",
        task.irq_ticket_root_rt_runtime_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_root_rt_period_entries {}",
        task.irq_ticket_root_rt_period_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_ticket_root_deadline_index_entries {}",
        task.irq_ticket_root_deadline_index_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_explicit_entries {}",
        task.irq_guard_explicit_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_explicit_none {}",
        task.irq_guard_explicit_none
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_runtime_cpu_entries {}",
        task.irq_guard_runtime_cpu_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_runtime_cpu_none {}",
        task.irq_guard_runtime_cpu_none
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_executor_entries {}",
        task.irq_guard_executor_entries
    )
    .unwrap();
    writeln!(
        output,
        "irq_guard_executor_none {}",
        task.irq_guard_executor_none
    )
    .unwrap();
    writeln!(
        output,
        "owner_rq_irqsave_transactions {}",
        task.owner_rq_irqsave_transactions
    )
    .unwrap();
    writeln!(
        output,
        "owner_rq_scheduler_transactions {}",
        task.owner_rq_scheduler_transactions
    )
    .unwrap();
    writeln!(
        output,
        "owner_rq_bootstrap_transactions {}",
        task.owner_rq_bootstrap_transactions
    )
    .unwrap();
    writeln!(output, "direct_wake_attempts {}", task.direct_wake_attempts).unwrap();
    writeln!(
        output,
        "direct_wake_activations {}",
        task.direct_wake_activations
    )
    .unwrap();
    writeln!(output, "direct_wake_enqueues {}", task.direct_wake_enqueues).unwrap();
    writeln!(
        output,
        "direct_wake_preemptions {}",
        task.direct_wake_preemptions
    )
    .unwrap();
    writeln!(
        output,
        "direct_wake_current_kept {}",
        task.direct_wake_current_kept
    )
    .unwrap();
    writeln!(
        output,
        "direct_wake_queued_candidate_selected {}",
        task.direct_wake_queued_candidate_selected
    )
    .unwrap();
    writeln!(
        output,
        "fair_pick_protected_current {}",
        task.fair_pick_protected_current
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_wakee_ineligible {}",
        task.fair_wake_wakee_ineligible
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_current_ineligible {}",
        task.fair_wake_current_ineligible
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_current_protected {}",
        task.fair_wake_current_protected
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_deadline_precedes {}",
        task.fair_wake_deadline_precedes
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_deadline_loses {}",
        task.fair_wake_deadline_loses
    )
    .unwrap();
    writeln!(
        output,
        "fair_sleep_lag_positive {}",
        task.fair_sleep_lag_positive
    )
    .unwrap();
    writeln!(output, "fair_sleep_lag_zero {}", task.fair_sleep_lag_zero).unwrap();
    writeln!(
        output,
        "fair_sleep_lag_negative {}",
        task.fair_sleep_lag_negative
    )
    .unwrap();
    writeln!(
        output,
        "fair_sleep_wake_lag_positive {}",
        task.fair_sleep_wake_lag_positive
    )
    .unwrap();
    writeln!(
        output,
        "fair_sleep_wake_lag_zero {}",
        task.fair_sleep_wake_lag_zero
    )
    .unwrap();
    writeln!(
        output,
        "fair_sleep_wake_lag_negative {}",
        task.fair_sleep_wake_lag_negative
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_wake_lag_zero {}",
        task.fair_delayed_wake_lag_zero
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_wake_lag_negative {}",
        task.fair_delayed_wake_lag_negative
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_wakee_debt_total_ns {}",
        task.fair_wake_wakee_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_current_debt_total_ns {}",
        task.fair_wake_current_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_wake_current_credit_total_ns {}",
        task.fair_wake_current_credit_total_ns
    )
    .unwrap();
    writeln!(output, "fair_yield_eligible {}", task.fair_yield_eligible).unwrap();
    writeln!(
        output,
        "fair_yield_ineligible {}",
        task.fair_yield_ineligible
    )
    .unwrap();
    writeln!(
        output,
        "fair_yield_forfeit_total_ns {}",
        task.fair_yield_forfeit_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_yield_debt_total_ns {}",
        task.fair_yield_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_begin_count {}",
        task.fair_delayed_begin_count
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_begin_debt_total_ns {}",
        task.fair_delayed_begin_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_wake_saved_debt_total_ns {}",
        task.fair_delayed_wake_saved_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_wake_actual_debt_total_ns {}",
        task.fair_delayed_wake_actual_debt_total_ns
    )
    .unwrap();
    writeln!(
        output,
        "fair_delayed_wake_saved_clamp_count {}",
        task.fair_delayed_wake_saved_clamp_count
    )
    .unwrap();
    writeln!(
        output,
        "task_work_publish_calls {}",
        task.task_work_publish_calls
    )
    .unwrap();
    writeln!(
        output,
        "task_work_publish_edges {}",
        task.task_work_publish_edges
    )
    .unwrap();
    writeln!(
        output,
        "task_work_pending_consumed {}",
        task.task_work_pending_consumed
    )
    .unwrap();
    writeln!(
        output,
        "task_work_reassertions {}",
        task.task_work_reassertions
    )
    .unwrap();
    writeln!(
        output,
        "task_work_worker_passes {}",
        task.task_work_worker_passes
    )
    .unwrap();
    writeln!(
        output,
        "task_work_worker_processed {}",
        task.task_work_worker_processed
    )
    .unwrap();
    writeln!(
        output,
        "task_work_worker_yields {}",
        task.task_work_worker_yields
    )
    .unwrap();
    writeln!(
        output,
        "task_work_worker_waits {}",
        task.task_work_worker_waits
    )
    .unwrap();
    writeln!(
        output,
        "task_work_deadline_events {}",
        task.task_work_deadline_events
    )
    .unwrap();
    writeln!(
        output,
        "task_work_scheduler_tick_events {}",
        task.task_work_scheduler_tick_events
    )
    .unwrap();
    writeln!(
        output,
        "task_work_exit_callbacks {}",
        task.task_work_exit_callbacks
    )
    .unwrap();
    writeln!(
        output,
        "task_work_reaped_threads {}",
        task.task_work_reaped_threads
    )
    .unwrap();
    writeln!(
        output,
        "task_work_coroutine_reclaims {}",
        task.task_work_coroutine_reclaims
    )
    .unwrap();
    writeln!(
        output,
        "task_work_address_space_reclaims {}",
        task.task_work_address_space_reclaims
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_lock_attempts {}",
        task.pi_mutex_lock_attempts
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_fast_acquisitions {}",
        task.pi_mutex_fast_acquisitions
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_slow_entries {}",
        task.pi_mutex_slow_entries
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_slow_race_acquisitions {}",
        task.pi_mutex_slow_race_acquisitions
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_waiter_registrations {}",
        task.pi_mutex_waiter_registrations
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_waiter_parks {}",
        task.pi_mutex_waiter_parks
    )
    .unwrap();
    writeln!(
        output,
        "pi_mutex_contended_releases {}",
        task.pi_mutex_contended_releases
    )
    .unwrap();
    writeln!(
        output,
        "pi_schedule_recompute_attempts {}",
        task.pi_schedule_recompute_attempts
    )
    .unwrap();
    writeln!(
        output,
        "pi_schedule_no_rq_fast_returns {}",
        task.pi_schedule_no_rq_fast_returns
    )
    .unwrap();
    writeln!(
        output,
        "pi_schedule_owner_rq_transactions {}",
        task.pi_schedule_owner_rq_transactions
    )
    .unwrap();
    writeln!(
        output,
        "pi_schedule_unchanged_after_rq {}",
        task.pi_schedule_unchanged_after_rq
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_ipi_sends {}",
        metrics.scheduler_ipi_sends
    )
    .unwrap();
    writeln!(
        output,
        "scheduler_ipi_consumes {}",
        metrics.scheduler_ipi_consumes
    )
    .unwrap();
    writeln!(output, "clockevent_irqs {}", metrics.clockevent_irqs).unwrap();
    writeln!(
        output,
        "irq_return_scheduler_continuations {}",
        metrics.irq_return_scheduler_continuations
    )
    .unwrap();
    writeln!(
        output,
        "irq_return_scheduler_windows {}",
        metrics.irq_return_scheduler_windows
    )
    .unwrap();
    writeln!(output, "context_switches {}", task.context_switches).unwrap();
    writeln!(
        output,
        "context_switches_preempted {}",
        task.context_switches_preempted
    )
    .unwrap();
    writeln!(
        output,
        "context_switches_yield {}",
        task.context_switches_yield
    )
    .unwrap();
    writeln!(
        output,
        "context_switches_blocked {}",
        task.context_switches_blocked
    )
    .unwrap();
    writeln!(
        output,
        "context_switches_exited {}",
        task.context_switches_exited
    )
    .unwrap();
    writeln!(
        output,
        "context_switches_migrated {}",
        task.context_switches_migrated
    )
    .unwrap();
    output
}

#[cfg(all(test, feature = "qperf-metrics"))]
mod tests {
    #[test]
    fn scheduler_metrics_are_machine_readable() {
        let output = super::render_scheduler_metrics();
        let keys = output
            .lines()
            .map(|line| line.split_once(' ').unwrap().0)
            .collect::<alloc::vec::Vec<_>>();

        assert_eq!(
            keys,
            [
                "pipe_read_calls",
                "pipe_read_waits",
                "pipe_read_bytes",
                "pipe_write_calls",
                "pipe_write_waits",
                "pipe_write_bytes",
                "pipe_write_reader_wakes_before_wait",
                "pipe_write_reader_wakes_final",
                "pipe_write_writer_wakes_final",
                "pipe_wait_registrations",
                "pipe_wait_registration_races",
                "pipe_wake_calls",
                "pipe_wake_shared_matches",
                "pipe_wake_no_exclusive_match",
                "pipe_wake_direct_attempts",
                "pipe_wake_direct_delivered",
                "pipe_wake_direct_retry",
                "pipe_wake_direct_stale",
                "pipe_wake_poll_delivered",
                "pipe_state_lock_attempts",
                "pipe_state_lock_contended",
                "active_mm_same_activations",
                "active_mm_different_activations",
                "active_mm_kernel_lazy_activations",
                "active_mm_hardware_root_writes",
                "active_mm_lease_activations",
                "active_mm_lease_deactivations",
                "active_mm_reclaim_ready",
                "active_mm_reclaim_destroyed",
                "current_thread_handle_queries",
                "runtime_cpu_owner_claims",
                "scheduler_deadline_derivation_entries",
                "scheduler_deadline_derivation_clock_event_entries",
                "scheduler_deadline_derivation_park_arm_entries",
                "scheduler_deadline_derivation_park_cancel_entries",
                "scheduler_deadline_derivation_kernel_timer_entries",
                "scheduler_deadline_derivation_ktimer_service_entries",
                "scheduler_deadline_derivation_enqueue_entries",
                "scheduler_deadline_derivation_placement_entries",
                "scheduler_deadline_derivation_schedule_selection_entries",
                "scheduler_deadline_derivation_schedule_no_switch_entries",
                "runtime_preempt_guard_entries",
                "runtime_preempt_guard_none",
                "preempt_guard_ticket_entries",
                "preempt_guard_ticket_none",
                "preempt_guard_explicit_entries",
                "preempt_guard_explicit_none",
                "preempt_guard_sync_entries",
                "preempt_guard_sync_none",
                "preempt_guard_activity_entries",
                "preempt_guard_activity_none",
                "preempt_guard_irq_return_entries",
                "preempt_guard_irq_return_none",
                "runtime_irq_guard_entries",
                "runtime_irq_guard_none",
                "irq_guard_ticket_entries",
                "irq_guard_ticket_none",
                "irq_ticket_thread_sched_entries",
                "irq_ticket_deadline_server_entries",
                "irq_ticket_cpu_run_queue_entries",
                "irq_ticket_cpu_run_queue_transaction_entries",
                "irq_ticket_cpu_run_queue_owner_observation_entries",
                "irq_ticket_cpu_run_queue_owner_current_thread_observation_entries",
                "irq_ticket_cpu_run_queue_owner_current_core_observation_entries",
                "irq_ticket_cpu_run_queue_owner_runnable_observation_entries",
                "irq_ticket_cpu_run_queue_timer_observation_entries",
                "irq_ticket_cpu_run_queue_timer_deadline_derivation_observation_entries",
                "irq_ticket_cpu_run_queue_rt_accounting_entries",
                "irq_ticket_cpu_run_queue_deadline_accounting_entries",
                "irq_ticket_cpu_run_queue_membarrier_entries",
                "irq_ticket_cpu_run_queue_lifecycle_entries",
                "irq_ticket_cpu_rt_bandwidth_entries",
                "irq_ticket_cpu_deadline_entries",
                "irq_ticket_cpu_deadline_observation_entries",
                "irq_ticket_cpu_deadline_publication_entries",
                "irq_ticket_cpu_deadline_registration_entries",
                "irq_ticket_cpu_deadline_hard_expiry_entries",
                "irq_ticket_cpu_deadline_soft_expiry_entries",
                "irq_ticket_cpu_deadline_lifecycle_entries",
                "irq_ticket_root_rt_runtime_entries",
                "irq_ticket_root_rt_period_entries",
                "irq_ticket_root_deadline_index_entries",
                "irq_guard_explicit_entries",
                "irq_guard_explicit_none",
                "irq_guard_runtime_cpu_entries",
                "irq_guard_runtime_cpu_none",
                "irq_guard_executor_entries",
                "irq_guard_executor_none",
                "owner_rq_irqsave_transactions",
                "owner_rq_scheduler_transactions",
                "owner_rq_bootstrap_transactions",
                "cpu_placement_publication_acquires",
                "cpu_owner_control_publication_acquires",
                "direct_wake_attempts",
                "direct_wake_activations",
                "direct_wake_enqueues",
                "direct_wake_preemptions",
                "direct_wake_current_kept",
                "direct_wake_queued_candidate_selected",
                "fair_pick_protected_current",
                "fair_wake_wakee_ineligible",
                "fair_wake_current_ineligible",
                "fair_wake_current_protected",
                "fair_wake_deadline_precedes",
                "fair_wake_deadline_loses",
                "fair_sleep_lag_positive",
                "fair_sleep_lag_zero",
                "fair_sleep_lag_negative",
                "fair_sleep_wake_lag_positive",
                "fair_sleep_wake_lag_zero",
                "fair_sleep_wake_lag_negative",
                "fair_delayed_wake_lag_zero",
                "fair_delayed_wake_lag_negative",
                "fair_wake_wakee_debt_total_ns",
                "fair_wake_current_debt_total_ns",
                "fair_wake_current_credit_total_ns",
                "fair_yield_eligible",
                "fair_yield_ineligible",
                "fair_yield_forfeit_total_ns",
                "fair_yield_debt_total_ns",
                "fair_delayed_begin_count",
                "fair_delayed_begin_debt_total_ns",
                "fair_delayed_wake_saved_debt_total_ns",
                "fair_delayed_wake_actual_debt_total_ns",
                "fair_delayed_wake_saved_clamp_count",
                "task_work_publish_calls",
                "task_work_publish_edges",
                "task_work_pending_consumed",
                "task_work_reassertions",
                "task_work_worker_passes",
                "task_work_worker_processed",
                "task_work_worker_yields",
                "task_work_worker_waits",
                "task_work_deadline_events",
                "task_work_scheduler_tick_events",
                "task_work_exit_callbacks",
                "task_work_reaped_threads",
                "task_work_coroutine_reclaims",
                "task_work_address_space_reclaims",
                "pi_mutex_lock_attempts",
                "pi_mutex_fast_acquisitions",
                "pi_mutex_slow_entries",
                "pi_mutex_slow_race_acquisitions",
                "pi_mutex_waiter_registrations",
                "pi_mutex_waiter_parks",
                "pi_mutex_contended_releases",
                "pi_schedule_recompute_attempts",
                "pi_schedule_no_rq_fast_returns",
                "pi_schedule_owner_rq_transactions",
                "pi_schedule_unchanged_after_rq",
                "scheduler_ipi_sends",
                "scheduler_ipi_consumes",
                "clockevent_irqs",
                "context_switches",
                "context_switches_preempted",
                "context_switches_yield",
                "context_switches_blocked",
                "context_switches_exited",
                "context_switches_migrated",
            ]
        );
    }
}

#[cfg(all(test, not(axtest)))]
mod net_queue_tests {
    use alloc::{string::String, vec::Vec};

    use ax_net::{InterfaceId, NetPollGroupId, NetQueueIdentity, NetQueueSnapshot, NetQueueStats};

    use super::render_queue_snapshots;

    fn counters() -> NetQueueStats {
        NetQueueStats {
            irq: 1,
            schedule: 2,
            missed: 3,
            poll_batches: 4,
            budget_exhaustion: 5,
            spurious: 6,
            probe_deferred: 7,
            rearm_race: 8,
            last_irq_cpu: Some(9),
            last_poll_cpu: Some(10),
            irq_to_poll_remote_wake: 11,
            rx_drops: 12,
        }
    }

    fn snapshot(interface: Option<InterfaceId>, stats: NetQueueStats) -> NetQueueSnapshot {
        NetQueueSnapshot {
            identity: NetQueueIdentity {
                discovery_order: 100,
                group_id: NetPollGroupId::new(101),
                owner_cpu: 102,
            },
            interface,
            stats,
        }
    }

    #[test]
    fn net_queue_columns_match_the_header_and_every_counter_keeps_its_column() {
        let rendered = render_queue_snapshots(
            &[snapshot(Some(InterfaceId::new(2)), counters())],
            |interface| (interface == InterfaceId::new(2)).then(|| String::from("eth0")),
        );

        let mut lines = rendered.lines();
        let header = lines.next().expect("header line");
        // Spelled out instead of comparing against NET_QUEUE_COLUMNS, so that
        // renaming or reordering a label in that constant fails here too.
        assert_eq!(
            header
                .trim_start_matches('#')
                .split_whitespace()
                .collect::<Vec<_>>(),
            [
                "discovery_order",
                "group",
                "interface",
                "owner_cpu",
                "irq",
                "schedule",
                "missed",
                "poll_batches",
                "budget_exhaustion",
                "spurious",
                "probe_deferred",
                "rearm_race",
                "last_irq_cpu",
                "last_poll_cpu",
                "irq_to_poll_remote_wake",
                "rx_drops",
            ]
        );

        let record = lines.next().expect("record line");
        assert!(lines.next().is_none(), "one line per snapshot");
        // Every column carries a distinct value, so swapping two counters or
        // replacing an identity column with a constant fails here.
        assert_eq!(
            record.split_whitespace().collect::<Vec<_>>(),
            [
                "100", "101", "eth0", "102", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10",
                "11", "12",
            ]
        );
    }

    #[test]
    fn net_queue_renders_missing_values_as_dashes() {
        let mut stats = counters();
        stats.last_irq_cpu = None;
        stats.last_poll_cpu = None;
        let rendered = render_queue_snapshots(&[snapshot(None, stats)], |_| None);

        let record = rendered.lines().nth(1).expect("record line");
        let fields = record.split_whitespace().collect::<Vec<_>>();
        assert_eq!(fields[2], "-", "unbound interface");
        assert_eq!(fields[12], "-", "no IRQ CPU recorded");
        assert_eq!(fields[13], "-", "no poll CPU recorded");
    }
}
