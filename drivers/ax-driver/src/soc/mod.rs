// Copyright 2025 The Axvisor Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#[cfg(feature = "pinctrl")]
mod fixed_regulator;
#[cfg(feature = "rockchip-soc")]
pub(crate) mod rockchip;
#[cfg(any(feature = "rk3588-cpufreq", feature = "rockchip-dwmmc"))]
pub mod scmi;
#[cfg(feature = "starfive-soc")]
mod starfive;

#[cfg(feature = "rk3588-cpufreq-thermal-test")]
pub use rockchip::cpufreq::set_test_cpu_temperature_mc;
#[cfg(feature = "rockchip-soc")]
pub use rockchip::{RockchipFdtPinctrlParser, RockchipPinCtrl};

#[cfg(not(feature = "rockchip-soc"))]
pub struct RockchipPinCtrl;

#[cfg(not(feature = "rockchip-soc"))]
pub struct RockchipFdtPinctrlParser;

#[cfg(not(feature = "rockchip-soc"))]
impl rdrive::DriverGeneric for RockchipPinCtrl {
    fn name(&self) -> &str {
        "rk3588-pinctrl-unavailable"
    }
}

#[cfg(not(feature = "rockchip-soc"))]
impl RockchipPinCtrl {
    pub fn enable_fixed_regulator(
        &mut self,
        phandle: fdt_edit::Phandle,
    ) -> Result<(), rdrive::probe::OnProbeError> {
        Err(rdrive::probe::OnProbeError::other(alloc::format!(
            "RK3588 pinctrl support is not enabled for regulator phandle {phandle:?}"
        )))
    }
}

#[cfg(feature = "pwm")]
mod cv181x_clock;

#[cfg(all(feature = "rockchip-soc", feature = "rk3576-test"))]
pub use rockchip::{
    Rk3576GpioInfo, Rk3576GpioRaw, Rk3576GpioSummary, Rk3576TimerInfo, rk3576_clk_disable,
    rk3576_clk_enable, rk3576_clk_get_rate, rk3576_clk_is_enabled, rk3576_clk_set_rate,
    rk3576_gpio_get_value, rk3576_gpio_info, rk3576_gpio_list, rk3576_gpio_raw,
    rk3576_gpio_set_direction, rk3576_gpio_set_value, rk3576_pll_info, rk3576_pmu_list,
    rk3576_pmu_status, rk3576_reset_deassert, rk3576_reset_is_asserted, rk3576_sysreg_read,
    rk3576_timer_ack_irq, rk3576_timer_clear_pending, rk3576_timer_info, rk3576_timer_mode,
    rk3576_timer_oneshot, rk3576_timer_pending, rk3576_timer_read, rk3576_timer_restore,
    rk3576_timer_stop, rk3576_uart2_clock_hz,
};
