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

#[cfg(feature = "rk3588-cpufreq")]
pub(crate) mod cpufreq;

#[cfg(feature = "rockchip-soc")]
mod cru;

#[cfg(feature = "rockchip-soc")]
mod timer;

#[cfg(all(feature = "rockchip-soc", feature = "rk3576-test"))]
#[allow(unused_imports)]
pub use cru::{
    rk3576_clk_disable, rk3576_clk_enable, rk3576_clk_get_rate, rk3576_clk_is_enabled,
    rk3576_clk_set_rate, rk3576_pll_info, rk3576_reset_deassert, rk3576_reset_is_asserted,
    rk3576_sysreg_read, rk3576_uart2_clock_hz,
};
#[cfg(all(feature = "rockchip-soc", feature = "rk3576-test"))]
pub use timer::{
    Rk3576TimerInfo, rk3576_timer_ack_irq, rk3576_timer_clear_pending, rk3576_timer_info,
    rk3576_timer_mode, rk3576_timer_oneshot, rk3576_timer_pending, rk3576_timer_read,
    rk3576_timer_restore, rk3576_timer_stop,
};

#[cfg(feature = "rockchip-pm")]
mod pm;

#[cfg(all(feature = "rockchip-pm", feature = "rk3576-test"))]
pub use pm::{rk3576_pmu_list, rk3576_pmu_status};

#[cfg(feature = "rockchip-soc")]
mod pinctrl;

#[cfg(all(feature = "rockchip-soc", feature = "rk3576-test"))]
pub use pinctrl::{
    Rk3576GpioInfo, Rk3576GpioRaw, Rk3576GpioSummary, rk3576_gpio_get_value, rk3576_gpio_info,
    rk3576_gpio_list, rk3576_gpio_raw, rk3576_gpio_set_direction, rk3576_gpio_set_value,
};
#[cfg(feature = "rockchip-soc")]
pub use pinctrl::{RockchipFdtPinctrlParser, RockchipPinCtrl};
