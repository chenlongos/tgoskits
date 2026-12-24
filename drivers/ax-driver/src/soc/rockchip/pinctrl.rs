extern crate alloc;

use alloc::{format, string::ToString, vec::Vec};
use core::ptr::NonNull;

use fdt_edit::{Fdt, NodeType, Phandle, RegFixed};
use log::info;
use rdif_pinctrl::{
    Bias, ConfigSetting, ConfigTarget, FdtPinctrl, FunctionId, GpioBankId, GpioRange, GroupId,
    Interface as RdifPinctrl, MuxSetting, PinId as RdifPinId, PinState, PinctrlDevice,
    PinctrlError as RdifPinctrlError,
};
use rdrive::{DriverGeneric, probe::OnProbeError, register::ProbeFdt};
use rockchip_soc::{
    GpioDirection, Iomux, PinConfig as RockchipPinConfig, PinCtrl, PinCtrlOp,
    PinId as RockchipPinId, Pull, SocType,
};

use crate::mmio::iomap;

mod rdif_glue;

pub use rdif_glue::RockchipFdtPinctrlParser;
use rdif_glue::{ROCKCHIP_PIN_CONFIG_DRIVE_RAW, gpio_bank_index};

const GPIO_BANK_COUNT: usize = 5;
const GPIO_LINES_PER_BANK: u32 = 32;
const ROCKCHIP_GPIO_RANGES: [GpioRange; GPIO_BANK_COUNT] = [
    GpioRange::new(GpioBankId::new(0), 0, 0, GPIO_LINES_PER_BANK),
    GpioRange::new(GpioBankId::new(1), 32, 0, GPIO_LINES_PER_BANK),
    GpioRange::new(GpioBankId::new(2), 64, 0, GPIO_LINES_PER_BANK),
    GpioRange::new(GpioBankId::new(3), 96, 0, GPIO_LINES_PER_BANK),
    GpioRange::new(GpioBankId::new(4), 128, 0, GPIO_LINES_PER_BANK),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RockchipPinctrlVariant {
    Rk3576,
    Rk3588,
}

impl RockchipPinctrlVariant {
    fn from_compatible(compatible: &str) -> Option<Self> {
        match compatible {
            "rockchip,rk3576-pinctrl" => Some(Self::Rk3576),
            "rockchip,rk3588-pinctrl" => Some(Self::Rk3588),
            _ => None,
        }
    }

    const fn driver_name(self) -> &'static str {
        match self {
            Self::Rk3576 => "rk3576-pinctrl",
            Self::Rk3588 => "rk3588-pinctrl",
        }
    }

    const fn display_name(self) -> &'static str {
        match self {
            Self::Rk3576 => "RK3576",
            Self::Rk3588 => "RK3588",
        }
    }
}

crate::model_register!(
    name: "Rockchip PinCtrl",
    level: ProbeLevel::PreKernel,
    priority: ProbePriority::CLK,
    probe_kinds: &[
        ProbeKind::Fdt {
            compatibles: &["rockchip,rk3576-pinctrl", "rockchip,rk3588-pinctrl"],
            on_probe: probe
        }
    ],
);

pub struct RockchipPinCtrl {
    inner: PinCtrl,
    driver_name: &'static str,
}

unsafe impl Send for RockchipPinCtrl {}

impl RockchipPinCtrl {
    fn new(inner: PinCtrl, driver_name: &'static str) -> Self {
        Self { inner, driver_name }
    }

    pub fn enable_fixed_regulator(&mut self, phandle: Phandle) -> Result<(), OnProbeError> {
        let fdt = live_fdt()?;
        let node = fdt.get_by_phandle(phandle).ok_or_else(|| {
            OnProbeError::other(format!("regulator phandle {phandle:?} not found"))
        })?;
        let node_name = node.name().to_string();
        FdtPinctrl::apply_fixed_regulator(
            self,
            fdt,
            node.as_node(),
            &RockchipFdtPinctrlParser,
            "rockchip-fixed-regulator",
        )
        .map_err(|err| {
            OnProbeError::other(format!(
                "failed to apply fixed regulator [{node_name}] via RDIF pinctrl: {err}"
            ))
        })?;

        let startup_delay_us = node
            .as_node()
            .get_property("startup-delay-us")
            .and_then(|prop| prop.get_u32())
            .unwrap_or(0);
        if startup_delay_us != 0 {
            axklib::time::busy_wait(core::time::Duration::from_micros(u64::from(
                startup_delay_us,
            )));
        }

        info!("Rockchip fixed regulator {node_name} enabled via pinctrl");
        Ok(())
    }
}

impl DriverGeneric for RockchipPinCtrl {
    fn name(&self) -> &str {
        self.driver_name
    }

    fn raw_any(&self) -> Option<&dyn core::any::Any> {
        Some(self)
    }

    fn raw_any_mut(&mut self) -> Option<&mut dyn core::any::Any> {
        Some(self)
    }
}

impl RdifPinctrl for RockchipPinCtrl {
    fn gpio_ranges(&self) -> &[GpioRange] {
        &ROCKCHIP_GPIO_RANGES
    }

    fn can_mux(&self, group: GroupId, function: FunctionId) -> bool {
        rockchip_pin_id(group.raw()).is_ok() && function.raw() <= 0xff
    }

    fn validate_state(&self, state: &PinState) -> Result<(), RdifPinctrlError> {
        for mux in state.muxes() {
            if rockchip_pin_id(mux.group.raw()).is_err() {
                return Err(RdifPinctrlError::InvalidGroup(mux.group));
            }
            if !self.can_mux(mux.group, mux.function) {
                return Err(RdifPinctrlError::InvalidMux {
                    group: mux.group,
                    function: mux.function,
                });
            }
        }

        for config in state.configs() {
            match config.target {
                ConfigTarget::Pin(pin) => {
                    if rockchip_pin_id(pin.raw()).is_err() {
                        return Err(RdifPinctrlError::InvalidPin(pin));
                    }
                }
                ConfigTarget::Group(group) => {
                    if rockchip_pin_id(group.raw()).is_err() {
                        return Err(RdifPinctrlError::InvalidGroup(group));
                    }
                }
            }
        }
        Ok(())
    }

    fn apply_mux(&mut self, setting: &MuxSetting) -> Result<(), RdifPinctrlError> {
        let pin = rockchip_pin_id(setting.group.raw())?;
        let mut config = self.inner.get_config(pin).unwrap_or(RockchipPinConfig {
            id: pin,
            mux: Iomux::from_bits_truncate(0),
            pull: Pull::Disabled,
            drive: None,
        });
        config.mux = Iomux::from_bits_truncate(setting.value.raw() as u8);
        self.inner
            .set_config(config)
            .map_err(|_| RdifPinctrlError::InvalidConfig)
    }

    fn apply_config(&mut self, setting: &ConfigSetting) -> Result<(), RdifPinctrlError> {
        let pin = match setting.target {
            ConfigTarget::Pin(pin) => rockchip_pin_id(pin.raw())?,
            ConfigTarget::Group(group) => rockchip_pin_id(group.raw())?,
        };

        match setting.config {
            rdif_pinctrl::PinConfig::Bias(bias) => self
                .inner
                .set_pull(pin, rockchip_pull_from_rdif_bias(bias))
                .map_err(|_| RdifPinctrlError::InvalidConfig),
            rdif_pinctrl::PinConfig::Vendor { param, value }
                if param == ROCKCHIP_PIN_CONFIG_DRIVE_RAW =>
            {
                self.inner
                    .set_drive(pin, value)
                    .map_err(|_| RdifPinctrlError::InvalidConfig)
            }
            rdif_pinctrl::PinConfig::InputEnable(true) => self
                .inner
                .set_gpio_direction(pin, GpioDirection::Input)
                .map_err(|_| RdifPinctrlError::InvalidConfig),
            rdif_pinctrl::PinConfig::OutputEnable(true) => {
                // Preserve the programmed data latch, not the pad: switching
                // an input to output must not glitch to the sampled level.
                let value = self.inner.read_output_latch(pin).unwrap_or(false);
                self.inner
                    .set_gpio_direction(pin, GpioDirection::Output(value))
                    .map_err(|_| RdifPinctrlError::InvalidConfig)
            }
            rdif_pinctrl::PinConfig::OutputValue(value) => self
                .inner
                .write_gpio(pin, value)
                .map_err(|_| RdifPinctrlError::InvalidConfig),
            rdif_pinctrl::PinConfig::InputEnable(false)
            | rdif_pinctrl::PinConfig::DriveStrengthUa(_)
            | rdif_pinctrl::PinConfig::OutputEnable(false)
            | rdif_pinctrl::PinConfig::SlewRate(_)
            | rdif_pinctrl::PinConfig::DebounceUs(_)
            | rdif_pinctrl::PinConfig::LowPowerMode(_)
            | rdif_pinctrl::PinConfig::Vendor { .. } => Err(RdifPinctrlError::NotSupported),
        }
    }
}

fn probe(probe: ProbeFdt<'_>) -> Result<(), OnProbeError> {
    let (info, plat_dev) = probe.into_parts();
    let variant = info
        .node
        .as_node()
        .compatibles()
        .find_map(RockchipPinctrlVariant::from_compatible)
        .ok_or(OnProbeError::NotMatch)?;
    let fdt = live_fdt()?;

    let grf_phandle = info
        .node
        .as_node()
        .get_property("rockchip,grf")
        .and_then(|prop| prop.get_u32())
        .map(Phandle::from)
        .ok_or_else(|| {
            OnProbeError::other(format!("[{}] has no rockchip,grf", info.node.name()))
        })?;
    let ioc = map_phandle_reg(fdt, grf_phandle, "pinctrl rockchip,grf")?;

    let mut gpio_banks = [None; GPIO_BANK_COUNT];
    for node in fdt.find_compatible(&["rockchip,gpio-bank"]) {
        let Some(bank) = gpio_bank_index(node.as_node()) else {
            continue;
        };
        let bank = bank as usize;
        if gpio_banks[bank].is_some() {
            return Err(OnProbeError::other(format!(
                "{} pinctrl has duplicate GPIO bank {bank}",
                variant.display_name()
            )));
        }
        gpio_banks[bank] = Some(map_node_reg(node, "rockchip,gpio-bank")?);
    }
    let gpio_banks = gpio_banks
        .into_iter()
        .enumerate()
        .map(|(bank, mapped)| {
            mapped.ok_or_else(|| {
                OnProbeError::other(format!(
                    "{} pinctrl is missing GPIO bank {bank}",
                    variant.display_name()
                ))
            })
        })
        .collect::<Result<Vec<_>, _>>()?;

    let pinctrl = match variant {
        RockchipPinctrlVariant::Rk3576 => {
            let sys_grf = info
                .node
                .as_node()
                .get_property("rockchip,sys-grf")
                .and_then(|prop| prop.get_u32())
                .map(Phandle::from)
                .map(|phandle| map_phandle_reg(fdt, phandle, "pinctrl rockchip,sys-grf"))
                .transpose()?;
            #[cfg(feature = "rk3576-test")]
            if let Some(device) = Rk3576GpioTest::new(
                "rk3576-gpio-test",
                PinCtrl::new_rk3576(ioc, sys_grf, &gpio_banks),
                &gpio_banks,
            ) {
                plat_dev.register(device);
            }
            PinCtrl::new_rk3576(ioc, sys_grf, &gpio_banks)
        }
        RockchipPinctrlVariant::Rk3588 => PinCtrl::new(SocType::Rk3588, ioc, &gpio_banks),
    };
    plat_dev.register(PinctrlDevice::with_fdt_parser(
        RockchipPinCtrl::new(pinctrl, variant.driver_name()),
        RockchipFdtPinctrlParser,
    ));
    info!(
        "Rockchip {} pinctrl registered successfully",
        variant.display_name()
    );
    Ok(())
}

pub(crate) fn live_fdt() -> Result<&'static Fdt, OnProbeError> {
    rdrive::fdt_ref().ok_or_else(|| OnProbeError::other("live FDT not found"))
}

pub(crate) fn map_phandle_reg(
    fdt: &Fdt,
    phandle: Phandle,
    context: &str,
) -> Result<NonNull<u8>, OnProbeError> {
    let node = fdt
        .get_by_phandle(phandle)
        .ok_or_else(|| OnProbeError::other(format!("{context} phandle {phandle:?} not found")))?;
    map_node_reg(node, context)
}

fn map_node_reg(node: NodeType<'_>, context: &str) -> Result<NonNull<u8>, OnProbeError> {
    let reg = node.regs().into_iter().next().ok_or_else(|| {
        OnProbeError::other(format!("[{}] has no reg for {context}", node.name()))
    })?;
    map_reg(reg)
}

fn map_reg(reg: RegFixed) -> Result<NonNull<u8>, OnProbeError> {
    let size = align_up_4k((reg.size.unwrap_or(0x1000) as usize).max(1));
    iomap(reg.address as usize, size)
}

fn rockchip_pin_id(raw_pin: u32) -> Result<RockchipPinId, RdifPinctrlError> {
    RockchipPinId::new(raw_pin).ok_or_else(|| RdifPinctrlError::InvalidPin(RdifPinId::new(raw_pin)))
}

fn rockchip_pull_from_rdif_bias(bias: Bias) -> Pull {
    match bias {
        Bias::Disabled => Pull::Disabled,
        Bias::BusHold => Pull::BusHold,
        Bias::PullUp => Pull::PullUp,
        Bias::PullDown => Pull::PullDown,
        Bias::PullPinDefault => Pull::PullPinDefault,
    }
}

fn align_up_4k(size: usize) -> usize {
    const MASK: usize = 0xfff;
    (size + MASK) & !MASK
}

/// Writable pins for the board test bridge: `GPIO3-A2` (header pin 29),
/// `GPIO3-A3` (pin 37) and `GPIO0-C4` (user LED). The two CAN-function pins
/// have no enabled consumer in the Rock 4D DTB.
#[cfg(any(feature = "rk3576-test", test))]
pub(crate) const GPIO_TEST_WHITELIST: [u32; 3] = [98, 99, 20];

/// Normalized pin names reported by the bridge, paired with the ids above.
#[cfg(any(feature = "rk3576-test", test))]
pub(crate) const GPIO_TEST_NAMES: [&str; 3] = ["GPIO3-A2", "GPIO3-A3", "GPIO0-C4"];

/// Live GPIO state of one pin; every field is read back from registers.
#[cfg(any(feature = "rk3576-test", test))]
pub struct Rk3576GpioInfo {
    pub pin: alloc::string::String,
    pub id: u32,
    pub mux: u32,
    pub pull: u32,
    pub drive: u32,
    pub output: bool,
    pub value: bool,
}

/// Raw register window dumped by the `gpio raw` bridge command. Offsets
/// follow the RK3576 GPIO controller map; `ext_port` (0x70) mirrors the pad
/// level independently of the direction-controlled `dr_*` data registers.
#[cfg(any(feature = "rk3576-test", test))]
const GPIO_RAW_REGS: [(u32, &str); 10] = [
    (0x00, "dr_l"),
    (0x04, "dr_h"),
    (0x08, "ddr_l"),
    (0x0c, "ddr_h"),
    (0x38, "debounce_l"),
    (0x3c, "debounce_h"),
    (0x40, "dbclk_en_l"),
    (0x48, "dbclk_con"),
    (0x70, "ext_port"),
    (0x78, "ver_id"),
];

/// Test-only provider exposing whitelisted RK3576 GPIO direction and level
/// operations through the production `PinCtrlOp` methods.
#[cfg(any(feature = "rk3576-test", test))]
pub(crate) struct Rk3576GpioTest {
    name: &'static str,
    pin: PinCtrl,
    banks: [NonNull<u8>; GPIO_BANK_COUNT],
}

#[cfg(any(feature = "rk3576-test", test))]
impl Rk3576GpioTest {
    pub(crate) fn new(name: &'static str, pin: PinCtrl, banks: &[NonNull<u8>]) -> Option<Self> {
        let banks = <[NonNull<u8>; GPIO_BANK_COUNT]>::try_from(banks).ok()?;
        Some(Self { name, pin, banks })
    }

    fn info(&self, pin: RockchipPinId) -> Result<Rk3576GpioInfo, &'static str> {
        let config = self
            .pin
            .get_config(pin)
            .map_err(|_| "EIO pinctrl config readback failed")?;
        let direction = self
            .pin
            .gpio_direction(pin)
            .map_err(|_| "EIO gpio direction readback failed")?;
        let value = self
            .pin
            .read_gpio(pin)
            .map_err(|_| "EIO gpio level readback failed")?;
        Ok(Rk3576GpioInfo {
            pin: format!("{pin}"),
            id: pin.raw(),
            mux: u32::from(config.mux.bits()),
            pull: config.pull as u32,
            drive: config.drive.unwrap_or(0),
            output: matches!(direction, GpioDirection::Output(_)),
            value,
        })
    }

    /// Gates every write: board allowlist first, then an IOC mux readback
    /// proving the pin currently serves the GPIO function, so data-register
    /// writes never glitch a pin owned by another peripheral.
    fn guard_write(&self, pin: RockchipPinId) -> Result<(), &'static str> {
        if !GPIO_TEST_WHITELIST.contains(&pin.raw()) {
            return Err("EPERM pin not whitelisted");
        }
        let config = self
            .pin
            .get_config(pin)
            .map_err(|_| "EIO mux readback failed")?;
        if config.mux.bits() != 0 {
            return Err("EBUSY pin not in GPIO function");
        }
        Ok(())
    }

    /// Read-only dump of the whole register window of one bank, used to tell
    /// a frozen `dr_*` input readback apart from a pad that really holds the
    /// level (`ext_port` samples the pins directly).
    fn raw(&self, pin: RockchipPinId) -> Vec<(&'static str, u32)> {
        let base = self.banks[pin.bank().raw() as usize].as_ptr().cast::<u32>();
        GPIO_RAW_REGS
            .iter()
            .map(|(offset, name)| {
                // SAFETY: the probe maps every bank with at least 0x200
                // bytes (`rockchip,gpio-bank` reg), and every offset listed
                // in `GPIO_RAW_REGS` is a read-safe 32-bit register.
                let value = unsafe { core::ptr::read_volatile(base.add(*offset as usize / 4)) };
                (*name, value)
            })
            .collect()
    }
}

/// Parses a decimal pin id (`0..=159`) or a `GPIO3-A2` / `3-a2` style name.
#[cfg(any(feature = "rk3576-test", test))]
pub(crate) fn parse_gpio_pin(arg: &str) -> Option<RockchipPinId> {
    if let Ok(raw) = arg.parse::<u32>() {
        return RockchipPinId::new(raw);
    }
    let lower = arg.to_ascii_lowercase();
    let (bank_part, pin_part) = lower.split_once('-')?;
    let bank_part = bank_part.strip_prefix("gpio").unwrap_or(bank_part);
    let bank = rockchip_soc::BankId::new(bank_part.parse().ok()?)?;
    let mut chars = pin_part.chars();
    let group_base: u32 = match chars.next()? {
        'a' => 0,
        'b' => 8,
        'c' => 16,
        'd' => 24,
        _ => return None,
    };
    let digit = chars.as_str().parse::<u32>().ok()?;
    if digit > 7 {
        return None;
    }
    RockchipPinId::from_bank_pin(bank, group_base + digit)
}

#[cfg(any(feature = "rk3576-test", test))]
impl DriverGeneric for Rk3576GpioTest {
    fn name(&self) -> &str {
        self.name
    }
}

// SAFETY: Moving the provider does not change the validity or aliasing of
// its MMIO mappings; register access synchronization remains with the
// device lock (same argument as `rockchip_soc::PinCtrl`).
#[cfg(any(feature = "rk3576-test", test))]
unsafe impl Send for Rk3576GpioTest {}

#[cfg(feature = "rk3576-test")]
fn with_gpio_test<T>(f: impl FnOnce(&Rk3576GpioTest) -> T) -> Result<T, &'static str> {
    let device = rdrive::get_one::<Rk3576GpioTest>().ok_or("EIO GPIO test provider not found")?;
    let driver = device.lock().map_err(|_| "EIO GPIO test lock failed")?;
    Ok(f(&driver))
}

/// Bridge-visible GPIO inventory reported by the `gpio list` command.
#[cfg(feature = "rk3576-test")]
pub struct Rk3576GpioSummary {
    pub banks: usize,
    pub lines: u32,
    pub whitelist: &'static [&'static str],
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_list() -> Result<Rk3576GpioSummary, &'static str> {
    with_gpio_test(|_| Rk3576GpioSummary {
        banks: GPIO_BANK_COUNT,
        lines: GPIO_BANK_COUNT as u32 * GPIO_LINES_PER_BANK,
        whitelist: &GPIO_TEST_NAMES,
    })
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_info(arg: &str) -> Result<Rk3576GpioInfo, &'static str> {
    let pin = parse_gpio_pin(arg).ok_or("EINVAL invalid pin")?;
    with_gpio_test(|test| test.info(pin))?
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_set_direction(
    arg: &str,
    output: bool,
    initial: bool,
) -> Result<Rk3576GpioInfo, &'static str> {
    let pin = parse_gpio_pin(arg).ok_or("EINVAL invalid pin")?;
    with_gpio_test(|test| {
        test.guard_write(pin)?;
        let direction = if output {
            GpioDirection::Output(initial)
        } else {
            GpioDirection::Input
        };
        test.pin
            .set_gpio_direction(pin, direction)
            .map_err(|_| "EIO gpio direction write failed")?;
        test.info(pin)
    })?
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_set_value(arg: &str, value: bool) -> Result<Rk3576GpioInfo, &'static str> {
    let pin = parse_gpio_pin(arg).ok_or("EINVAL invalid pin")?;
    with_gpio_test(|test| {
        test.guard_write(pin)?;
        let direction = test
            .pin
            .gpio_direction(pin)
            .map_err(|_| "EIO gpio direction readback failed")?;
        if !matches!(direction, GpioDirection::Output(_)) {
            return Err("EINVAL pin not output");
        }
        test.pin
            .write_gpio(pin, value)
            .map_err(|_| "EIO gpio value write failed")?;
        test.info(pin)
    })?
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_get_value(
    arg: &str,
) -> Result<(alloc::string::String, u32, bool), &'static str> {
    let info = rk3576_gpio_info(arg)?;
    Ok((info.pin, info.id, info.value))
}

/// Raw bank register dump reported by the `gpio raw` command; any valid pin
/// may be read because the window is per bank and read-only.
#[cfg(feature = "rk3576-test")]
pub struct Rk3576GpioRaw {
    pub pin: alloc::string::String,
    pub id: u32,
    pub bank: u32,
    pub regs: Vec<(&'static str, u32)>,
}

#[cfg(feature = "rk3576-test")]
pub fn rk3576_gpio_raw(arg: &str) -> Result<Rk3576GpioRaw, &'static str> {
    let pin = parse_gpio_pin(arg).ok_or("EINVAL invalid pin")?;
    let regs = with_gpio_test(|test| test.raw(pin))?;
    Ok(Rk3576GpioRaw {
        pin: format!("{pin}"),
        id: pin.raw(),
        bank: pin.bank().raw(),
        regs,
    })
}

#[cfg(test)]
mod tests {
    use alloc::{vec, vec::Vec};

    use fdt_edit::{Node, Property};

    use super::*;

    fn mmio(words: &mut [u32]) -> NonNull<u8> {
        NonNull::new(words.as_mut_ptr().cast()).unwrap()
    }

    fn prop_u32s(name: &str, values: &[u32]) -> Property {
        Property::new(
            name,
            values
                .iter()
                .flat_map(|value| value.to_be_bytes())
                .collect(),
        )
    }

    fn prop_strs(name: &str, values: &[&str]) -> Property {
        let mut bytes = Vec::new();
        for value in values {
            bytes.extend_from_slice(value.as_bytes());
            bytes.push(0);
        }
        Property::new(name, bytes)
    }

    fn node_with_props(name: &str, properties: &[Property]) -> Node {
        let mut node = Node::new(name);
        for property in properties {
            node.add_property(property.clone());
        }
        node
    }

    #[test]
    fn selects_rk3576_pinctrl_from_fdt_compatible() {
        let variant = RockchipPinctrlVariant::from_compatible("rockchip,rk3576-pinctrl").unwrap();

        assert_eq!(variant, RockchipPinctrlVariant::Rk3576);
        assert_eq!(variant.driver_name(), "rk3576-pinctrl");
        assert_eq!(variant.display_name(), "RK3576");
    }

    #[test]
    fn preserves_rk3588_pinctrl_selection() {
        let variant = RockchipPinctrlVariant::from_compatible("rockchip,rk3588-pinctrl").unwrap();

        assert_eq!(variant, RockchipPinctrlVariant::Rk3588);
        assert_eq!(variant.driver_name(), "rk3588-pinctrl");
    }

    #[test]
    fn rejects_unknown_rockchip_pinctrl_compatible() {
        assert!(RockchipPinctrlVariant::from_compatible("rockchip,rk3568-pinctrl").is_none());
    }

    #[test]
    fn rock_4d_sdmmc_default_state_programs_rk3576_ioc() {
        let mut ioc_memory = vec![0_u32; (0xb398 + 4) / 4];
        let mut gpio_memory: Vec<Vec<u32>> = (0..5).map(|_| vec![0_u32; 0x200 / 4]).collect();
        let gpio_banks = gpio_memory
            .iter_mut()
            .map(|bank| mmio(bank))
            .collect::<Vec<_>>();
        let pinctrl = PinCtrl::new_rk3576(mmio(&mut ioc_memory), None, &gpio_banks);
        let mut controller = RockchipPinCtrl::new(pinctrl, "rk3576-pinctrl");

        let mut fdt = Fdt::new();
        let root = fdt.root_id();
        fdt.add_node(
            root,
            node_with_props(
                "pcfg-pull-up-drv-level-3",
                &[
                    prop_u32s("phandle", &[1]),
                    Property::new("bias-pull-up", Vec::new()),
                    prop_u32s("drive-strength", &[3]),
                ],
            ),
        );
        fdt.add_node(
            root,
            node_with_props(
                "sdmmc0-pins",
                &[
                    prop_u32s("phandle", &[2]),
                    prop_u32s(
                        "rockchip,pins",
                        &[
                            2, 0, 1, 1, // GPIO2_A0: data
                            2, 5, 1, 1, // GPIO2_A5: clock
                            0, 7, 1, 1, // GPIO0_A7: card detect
                            0, 14, 1, 1, // GPIO0_B6: power enable
                        ],
                    ),
                ],
            ),
        );
        let consumer = fdt.add_node(
            root,
            node_with_props(
                "mmc@2a310000",
                &[
                    prop_strs("pinctrl-names", &["default"]),
                    prop_u32s("pinctrl-0", &[2]),
                ],
            ),
        );

        FdtPinctrl::apply_state_from_consumer(
            &mut controller,
            &fdt,
            fdt.node(consumer).unwrap(),
            0,
            &RockchipFdtPinctrlParser,
        )
        .unwrap();

        assert_eq!(ioc_memory[0x4040 / 4], 0x000f_0001);
        assert_eq!(ioc_memory[0x4044 / 4], 0x00f0_0010);
        assert_eq!(ioc_memory[0x0004 / 4], 0xf000_1000);
        assert_eq!(ioc_memory[0x2000 / 4], 0x0f00_0100);
        assert_eq!(ioc_memory[0x6120 / 4], 0x0c00_0c00);
        assert_eq!(ioc_memory[0x6044 / 4], 0x00f0_0060);
    }

    #[test]
    fn rk3576_fixed_gpio_regulator_applies_pinctrl_and_drives_enable() {
        let mut ioc_memory = vec![0_u32; (0xb398 + 4) / 4];
        let mut gpio_memory: Vec<Vec<u32>> = (0..5).map(|_| vec![0_u32; 0x200 / 4]).collect();
        let gpio_banks = gpio_memory
            .iter_mut()
            .map(|bank| mmio(bank))
            .collect::<Vec<_>>();
        let pinctrl = PinCtrl::new_rk3576(mmio(&mut ioc_memory), None, &gpio_banks);
        let mut controller = RockchipPinCtrl::new(pinctrl, "rk3576-pinctrl");

        let mut fdt = Fdt::new();
        let root = fdt.root_id();
        fdt.add_node(
            root,
            node_with_props(
                "gpio@2ae20000",
                &[
                    prop_u32s("phandle", &[30]),
                    prop_strs("compatible", &["rockchip,gpio-bank"]),
                    prop_u32s("gpio-ranges", &[40, 0, 64, 32]),
                ],
            ),
        );
        fdt.add_node(
            root,
            node_with_props(
                "pcfg-pull-none",
                &[
                    prop_u32s("phandle", &[31]),
                    Property::new("bias-disable", Vec::new()),
                ],
            ),
        );
        fdt.add_node(
            root,
            node_with_props(
                "sd-enable-pin",
                &[
                    prop_u32s("phandle", &[32]),
                    prop_u32s("rockchip,pins", &[2, 7, 0, 31]),
                ],
            ),
        );
        let regulator = fdt.add_node(
            root,
            node_with_props(
                "vcc3v3-sd",
                &[
                    prop_strs("compatible", &["regulator-fixed"]),
                    prop_strs("pinctrl-names", &["default"]),
                    prop_u32s("pinctrl-0", &[32]),
                    prop_u32s("gpios", &[30, 7, 0]),
                ],
            ),
        );

        FdtPinctrl::apply_fixed_regulator(
            &mut controller,
            &fdt,
            fdt.node(regulator).unwrap(),
            &RockchipFdtPinctrlParser,
            "test-sd-regulator",
        )
        .unwrap();

        assert_eq!(ioc_memory[0x4044 / 4], 0xf000_0000);
        assert_eq!(gpio_memory[2][0x00], 0xffff_0080);
        assert_eq!(gpio_memory[2][0x08 / 4], 0xffff_0080);
    }

    #[test]
    fn gpio_test_parses_ids_and_pin_names() {
        assert_eq!(parse_gpio_pin("98").map(|pin| pin.raw()), Some(98));
        assert_eq!(parse_gpio_pin("GPIO3-A2").map(|pin| pin.raw()), Some(98));
        assert_eq!(parse_gpio_pin("3-a2").map(|pin| pin.raw()), Some(98));
        assert_eq!(parse_gpio_pin("GPIO0-C4").map(|pin| pin.raw()), Some(20));
        assert!(parse_gpio_pin("160").is_none());
        assert!(parse_gpio_pin("gpio3-a8").is_none());
        assert!(parse_gpio_pin("gpio5-a0").is_none());
        assert!(parse_gpio_pin("gpio3-").is_none());
        assert!(parse_gpio_pin("").is_none());
    }

    #[test]
    fn gpio_test_write_guard_enforces_whitelist_and_mux() {
        let mut ioc_memory = vec![0_u32; (0xb398 + 4) / 4];
        let mut gpio_memory: Vec<Vec<u32>> = (0..5).map(|_| vec![0_u32; 0x200 / 4]).collect();
        let gpio_banks = gpio_memory
            .iter_mut()
            .map(|bank| mmio(bank))
            .collect::<Vec<_>>();
        let test = Rk3576GpioTest::new(
            "rk3576-gpio-test",
            PinCtrl::new_rk3576(mmio(&mut ioc_memory), None, &gpio_banks),
            &gpio_banks,
        )
        .unwrap();
        let pin98 = RockchipPinId::new(98).unwrap();

        assert_eq!(
            test.guard_write(RockchipPinId::new(55).unwrap()),
            Err("EPERM pin not whitelisted")
        );
        assert_eq!(
            test.guard_write(RockchipPinId::new(21).unwrap()),
            Err("EPERM pin not whitelisted")
        );

        // RK3576 pin 98 mux field lives at IOC 0x4060 bits 8..12; function 1
        // means the pad serves a non-GPIO peripheral and writes must be refused.
        ioc_memory[0x4060 / 4] = 0x0000_0100;
        assert_eq!(
            test.guard_write(pin98),
            Err("EBUSY pin not in GPIO function")
        );
        let info = test.info(pin98).unwrap();
        assert_eq!((info.pin.as_str(), info.id, info.mux), ("GPIO3-A2", 98, 1));

        ioc_memory[0x4060 / 4] = 0;
        assert!(test.guard_write(pin98).is_ok());
    }

    #[test]
    fn gpio_test_direction_and_level_use_register_halves() {
        let mut ioc_memory = vec![0_u32; (0xb398 + 4) / 4];
        let mut gpio_memory: Vec<Vec<u32>> = (0..5).map(|_| vec![0_u32; 0x200 / 4]).collect();
        let gpio_banks = gpio_memory
            .iter_mut()
            .map(|bank| mmio(bank))
            .collect::<Vec<_>>();
        let test = Rk3576GpioTest::new(
            "rk3576-gpio-test",
            PinCtrl::new_rk3576(mmio(&mut ioc_memory), None, &gpio_banks),
            &gpio_banks,
        )
        .unwrap();
        let pin98 = RockchipPinId::new(98).unwrap();
        let pin99 = RockchipPinId::new(99).unwrap();
        let led = RockchipPinId::new(20).unwrap();

        test.pin
            .set_gpio_direction(pin98, GpioDirection::Output(false))
            .unwrap();
        // GPIO3 is bank 3: DDR_L bit2 marks output, DR_L stays low.
        assert_eq!(gpio_memory[3][0x08 / 4], 0xffff_0004);
        assert_eq!(gpio_memory[3][0x00], 0xffff_0000);
        assert!(test.info(pin98).unwrap().output);
        assert!(!test.info(pin98).unwrap().value);

        test.pin.write_gpio(pin98, true).unwrap();
        assert_eq!(gpio_memory[3][0x00], 0xffff_0004);
        // The array model has no pad feedback: poke ext_port to simulate the
        // pad following the latch, since every value read samples ext_port.
        gpio_memory[3][0x70 / 4] |= 0x0000_0004;
        assert!(test.info(pin98).unwrap().value);
        // The neighbouring whitelisted line keeps its own (low) pad level.
        assert!(!test.info(pin99).unwrap().value);

        // GPIO0-C4 is bit 20 of bank 0, so it lands in the DR_H half alone.
        test.pin
            .set_gpio_direction(led, GpioDirection::Output(true))
            .unwrap();
        assert_eq!(gpio_memory[0][0x04 / 4], 0xffff_0010);
        assert_eq!(gpio_memory[0][0x00], 0xffff_0000);
        gpio_memory[0][0x70 / 4] |= 0x0010_0000;
        assert!(test.info(led).unwrap().value);

        // Pin 15 / 16 straddle the l/h boundary without clobbering each other.
        test.pin
            .set_gpio_direction(RockchipPinId::new(15).unwrap(), GpioDirection::Output(true))
            .unwrap();
        test.pin
            .set_gpio_direction(RockchipPinId::new(16).unwrap(), GpioDirection::Output(true))
            .unwrap();
        assert_eq!(gpio_memory[0][0x00], 0xffff_8000);
        // DR_H keeps the LED bit4 and gains pin 16's bit0.
        assert_eq!(gpio_memory[0][0x04 / 4], 0xffff_0011);

        // Switching back to input clears the DDR bit, and the level follows
        // ext_port only: the stale DR latch bit must not leak into reads
        // (the exact board failure this guards against).
        gpio_memory[3][0x70 / 4] &= !0x0000_0004;
        test.pin
            .set_gpio_direction(pin98, GpioDirection::Input)
            .unwrap();
        assert_eq!(gpio_memory[3][0x08 / 4], 0xffff_0000);
        assert_eq!(gpio_memory[3][0x00], 0xffff_0004);
        let info = test.info(pin98).unwrap();
        assert!(!info.output);
        assert!(!info.value);
    }

    #[test]
    fn gpio_test_raw_dumps_bank_window() {
        let mut ioc_memory = vec![0_u32; (0xb398 + 4) / 4];
        let mut gpio_memory: Vec<Vec<u32>> = (0..5).map(|_| vec![0_u32; 0x200 / 4]).collect();
        let gpio_banks = gpio_memory
            .iter_mut()
            .map(|bank| mmio(bank))
            .collect::<Vec<_>>();
        let test = Rk3576GpioTest::new(
            "rk3576-gpio-test",
            PinCtrl::new_rk3576(mmio(&mut ioc_memory), None, &gpio_banks),
            &gpio_banks,
        )
        .unwrap();
        let pin99 = RockchipPinId::new(99).unwrap();
        let pin55 = RockchipPinId::new(55).unwrap();

        test.pin
            .set_gpio_direction(pin99, GpioDirection::Output(true))
            .unwrap();

        let find = |regs: &[(&'static str, u32)], name: &str| {
            regs.iter()
                .find(|(reg_name, _)| *reg_name == name)
                .map(|(_, value)| *value)
        };
        let bank3 = test.raw(pin99);
        assert_eq!(find(&bank3, "dr_l"), Some(0xffff_0008));
        assert_eq!(find(&bank3, "ddr_l"), Some(0xffff_0008));
        assert_eq!(find(&bank3, "debounce_l"), Some(0));
        assert_eq!(find(&bank3, "ext_port"), Some(0));
        assert_eq!(bank3.len(), GPIO_RAW_REGS.len());

        // The window is per bank: bank 1 is untouched, and any valid pin
        // (whitelisted or not) selects its own bank.
        let bank1 = test.raw(pin55);
        assert_eq!(find(&bank1, "dr_l"), Some(0));
        assert_eq!(find(&bank1, "ddr_l"), Some(0));
    }
}
