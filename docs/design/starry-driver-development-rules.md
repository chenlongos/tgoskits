# Starry 驱动开发规则（TGOSKits / ROCK 4D）

> 适用对象：在 [TGOSKits](https://github.com/chenlongos/tgoskits) 仓库中为 StarryOS 编写、移植、评审驱动的开发者。
> 上游仓库：<https://github.com/chenlongos/tgoskits>（默认分支 `dev`，下文简称“仓库”）。
> 路径约定：正文中的 `drivers/…`、`docs/…` 等路径均相对于仓库根目录；第 13 节提供可点击的 GitHub 链接。
> 文档定位：驱动开发规范与评审依据，不是完成度快照；具体模块进度以项目进度记录为准。

---

## 0. 结论先行

为 Starry 写驱动的核心不是“写一个 Rust 版 Linux 驱动”，而是把同一份硬件逻辑放进仓库既定的四层结构中：

1. **硬件核心**（`drivers/<type>/...`）：寄存器、描述符、状态机，`#![no_std]`、不依赖任何 OS。
2. **能力接口**（`drivers/interface/rdif-*`）：`rdif-*` trait，定义操作、错误和所有权，不含线程/锁/设备树。
3. **平台绑定**（`drivers/ax-driver/src/...`）：FDT/ACPI/PCI 探测、MMIO/DMA/时钟/复位/电源/中断资源、注册到 `rdrive`。
4. **OS 运行时与集成**（`fs/ax-block`、`net/ax-net`、`os/arceos/...`、`os/StarryOS/...`）：任务、唤醒、等待、用户态设备语义。

另外三条硬约束贯穿始终：

- **资源来自固件**：MMIO 地址、IRQ、时钟频率、复位、电源域不得在可移植代码里硬编码或猜测。
- **注册唯一来源**：设备发现、身份、实例只来自 `rdrive`，不得另建第二张设备表。
- **中断只同步状态，任务才推进流程**：硬中断禁区以 6.2 为唯一定义，硬中断侧不承担任务级工作。

---

## 1. 规则的载体与优先级

仓库里的规则分布在四处，冲突时按下列优先级判断：

| 优先级 | 载体 | 位置 | 性质 |
| --- | --- | --- | --- |
| 1 | 可执行事实 | `Cargo.toml`、宏定义、trait 签名、`rustfmt.toml`、`rust-toolchain.toml`、CI/xtask | 代码即规则，必须遵守 |
| 2 | 项目级约束 | 根 `AGENTS.md` | 全仓库强制 |
| 3 | 专项技能 | `.agents/skills/cross-kernel-driver/`、`rust-*` 系列 | 驱动/语言专项规则 |
| 4 | 架构文档 | `docs/docs/architecture/driver/*.md`、`docs/docs/architecture/platform/*.md`、`docs/design/*.md` | 设计解释与审查依据 |

注意：文档可能落后于代码。例如 `docs/docs/architecture/platform/devices.md` 说注册项放在 `.init_array`，实际 `drivers/rdrive/src/lib.rs` 的 `module_driver!` 使用 `.driver.register` 段。**以代码为准，并在提交中同步文档**。

本文把规则分为三类标注：

- 【文档】仓库已有明文规定；
- 【代码】由宏、trait、构建配置等代码强制或体现；代码内文档注释（`///`）也归入此类，不单列标签；
- 【隐含】仓库未单列条文，但由既有代码一致性、设计文档和评审实践归纳，实际必须遵守。

**核对基线**：本文事实性断言以 TGOSKits 仓库提交 [`1e2936344`](https://github.com/chenlongos/tgoskits/commit/1e2936344530a306627052a880a75f427a86dd69)（2026-11-18）为准。上游更新后，§9、§11 与 §13 必须重新核对；已修复的遗留项应从 §9 删除，而不是继续当作现状介绍。

---

## 2. 分层与目录规则

### 2.1 代码放在哪一层

【文档】`cross-kernel-driver` 与 `docs/docs/architecture/driver/layering.md` 规定：

| 内容 | 位置 |
| --- | --- |
| 可复用硬件/IP 核逻辑 | `drivers/<device-type>/<crate>` 或 `drivers/<device-type>/<vendor>/<crate>` |
| 领域能力 trait/错误/端点 | `drivers/interface/rdif-<domain>` |
| 设备发现、FDT/ACPI/PCI 资源绑定、对象构造 | `drivers/ax-driver/src/<domain>/...` 或 `.../soc/<vendor>/...` |
| 通用 OS 适配（块运行时、网卡运行时） | `fs/ax-block/src/block/runtime/`、`net/ax-net/src/queue_runtime/` |
| ArceOS 启动与设备接管 | `os/arceos/modules/axruntime/src/` |
| StarryOS 用户态语义（fd、ioctl、sysfs、设备节点） | `os/StarryOS/kernel/src/...` |
| 平台启动、HAL、IRQ domain、MMIO 映射 | `platforms/somehal`、`platforms/axplat-dyn`、`platforms/ax-plat` |
| 内存资源能力 | `memory/mmio-api`、`memory/dma-api` |

### 2.2 可移植核心的硬性要求

【文档】【代码】

- `drivers/<type>` 下可复用 crate 默认 `#![no_std]`；只有确实需要时才引入 `alloc`，不得无理由引入 `std`。
- 普通 `[dependencies]` 不得出现 OS 特定包（`axruntime`、`starry-kernel`、`axklib`、`somehal` 等）。
- OS 特定包只能出现在 `[dev-dependencies]`、平台绑定层或独立的 OS 适配 crate。
- 可移植核心不得调用 `iomap`/`ioremap`、不得包含设备树解析、不得持有内核锁、不得创建任务。
- `src/` 内不得出现“当前是 Starry 还是 ArceOS”的分支；策略属于消费方。

### 2.3 新 crate 的接入动作

【文档】新增可复用 crate 时必须同时完成：

1. 加入根 `Cargo.toml` 的 `[workspace] members`；
2. 其他 workspace crate 需要复用时，加入 `[workspace.dependencies]`；
3. 成员 `Cargo.toml` 用 `<dep>.workspace = true`，不重复写版本；
4. 若驱动要进入镜像，增加 `ax-driver` 的硬件 feature（见 7.3）；
5. 有宿主测试的，按仓库约定加入对应测试清单，而不是只本地跑 `cargo test`。

---

## 3. 注册与探测规则（rdrive）

### 3.1 两个注册宏

【代码】

| 宏 | 所在 crate | 使用者 |
| --- | --- | --- |
| `rdrive::module_driver!` | `drivers/rdrive` | 平台/HAL 层（如 `somehal`） |
| `ax-driver::model_register!` | `drivers/ax-driver` | 驱动平台绑定（`drivers/ax-driver/src/**`） |

两者都会生成一个 `#[link_section = ".driver.register"]` + `#[used(linker)]` 的 `DriverRegister` 静态项，由 `axruntime` 的 `append_linker_registers()` 收集。规则：

- **同一镜像内注册 `name` 必须唯一**：`__mod_maker` 用 `name` 生成模块标识 `__mod_{name}` 和带 `#[unsafe(no_mangle)]` 的静态符号 `__DRIVER_{NAME}`，重名会在链接期产生重复符号；Static 后端又以 `name` 为去重键，重名会被静默判为 `NotMatch`。
- “一个模块一个注册项”只是书写习惯，不是硬约束；同一模块内放多个注册项，只要 `name` 不同即可。
- 可移植驱动核心（`drivers/<type>`）不得使用这两个宏；
- 注册项中的 `name` 不是设备身份，但决定链接符号与 Static 去重，应带厂商/设备语义并保持稳定；
- 不要手写 `.driver.register` 静态项绕过宏。

### 3.2 探测阶段与优先级

【代码】`drivers/rdrive/src/register/mod.rs`：

```text
CLK = 6, INTC = 10, TIMER = 20, MSI = 30,
EARLY_DEVICE = 128, DEFAULT = 256, LAST = usize::MAX
```

【文档】规则：

- 平台资源提供者（CRU/PLL、电源、pinctrl、INTC）必须早于其消费者发布；
- `ProbePriority` 只决定调度顺序，**不自动解析依赖图**；资源提供者未发布时，消费者必须返回错误，不能用默认值补齐；
- 早期启动需要的设备用 `PreKernel`，普通设备用 `PostKernel`；
- 同阶段同优先级内，顺序是 Static → FDT（按节点顺序）→ ACPI；PCI 枚举在 `probe_all()` 最后。
- 分组排序是对 `(level, priority)` 的稳定排序：同键注册项保持链接段内的相对次序，而该次序取决于 crate 链接顺序、feature 组合和工具链，日志中也不体现。**存在资源依赖的两个注册项必须使用不同的 `priority` 数值**，禁止依赖同优先级内的调度先后。

### 3.3 `ProbeKind` 与匹配语义

【代码】`ProbeKind::{Static, Fdt, Acpi, Pci}`：

- `Fdt` 的 `compatibles` 必须与 BSP 设备树完全一致（含厂商前缀），不能凭经验缩写；
- `Static` 用于没有固件节点的板级显式注册，但仍要完成与 FDT 等价的资源有效性检查；
- `Pci` 没有 compatible 表，厂商/设备/class 筛选在回调内完成；
- 匹配成功不等于设备可用，回调仍需校验时钟、复位、电源、映射等资源。

### 3.4 错误约定（关键）

【代码】`drivers/rdrive/src/probe/mod.rs`：

- `OnProbeError::NotMatch`：**当前回调不接管该设备**，始终被忽略并继续匹配；
- 其他 `OnProbeError`：`stop_if_fail = false` 时记录 `warn` 并继续；`stop_if_fail = true` 时立即返回 `Err`，终止本次 `probe_all()` 中**剩余全部探测**，包括后续优先级组和最后的 PCI 枚举，而不是只终止当前阶段；
- 后端外层 `ProbeError`（如 `results?` 抛出的错误）：无论 `stop_if_fail` 取何值都直接向上返回，同样终止剩余全部探测；
- `probe_pre_kernel()` 固定传入 `true`，因此 PreKernel 阶段任何一个真实错误都会让排序在其后的所有注册项不再探测，现象是“后续设备莫名消失”，而不是“某个驱动失败”。

【隐含】由此得到三条实践规则：

1. “这不是我的设备/模式不对”用 `NotMatch`；“是我的设备但资源缺失/初始化失败”用具体错误，不能用 `NotMatch` 掩盖真实故障。
2. 探测回调中禁止 `unwrap`/`expect`/`panic` 处理外部输入和设备状态；失败必须带设备名与阶段信息返回。
3. 早期 provider 必须自证资源就绪；排查“后续设备消失”时，先找排序最早的真实 probe 错误，而不是从缺失设备本身开始。

### 3.5 设备身份与重复注册

【代码】`drivers/rdrive/src/driver/mod.rs`：

- `PlatformDevice::register()` 在同一 `DeviceId` 下重复注册**相同外层类型**会 panic；
- 同一硬件发布不同能力时，应使用不同外层包装类型（如 `rdif_clk::Clk` 与 `rdif_reset::Reset`）；
- `Device<T>` 是弱句柄，`DeviceGuard<T>` 才保证存活与独占访问；
- `get_list()` 会取全局锁并分配 `Vec`，**禁止在硬中断中调用**。

【文档】`take`/接管失败（返回空或错误）是领域合同，不代表需要重新 probe，也不得在服务层静默重新取设备。

---

## 4. 能力接口规则（rdif）

### 4.1 接口定义方式

【代码】`drivers/interface/rdif-base/src/_macros.rs`：

- 领域能力 trait 必须继承 `DriverGeneric`（`Send + Any`，提供 `name()`）；
- 用 `def_driver!(Name, Interface)` 生成 `Box<dyn Interface>` 包装，导出 `Name::new`、`typed_ref`、`typed_mut`；
- 新领域接口放在新的 `drivers/interface/rdif-<domain>` crate，不把设备方法塞进已有领域 trait；
- ID 类型用 `custom_type!`（如 `ClockId`、`ResetId`），不要用裸 `usize` 跨层传递；
- 领域错误优先用 `thiserror` 派生；能力层也可复用 `KError`；
- 排他访问优先 `&mut self`；可移植 trait 不得要求调用方传入内核锁。

### 4.2 已有一阶段相关接口

| 领域 | crate | 关键 trait/类型 |
| --- | --- | --- |
| 时钟 | `rdif-clk` | `Interface`、`ClockId` |
| 复位 | `rdif-reset` | `Interface`、`ResetId`、`ResetError` |
| 电源域 | `rdif-power` | `Interface`、`PowerDomainId`、`PowerError` |
| 中断控制器 | `rdif-intc` | `Interface`、`Intc`、`IrqTranslation` |
| 串口 | `rdif-serial` | `SplitUart`、`SerialParts` |
| 定时器 | `rdif-timer` / `rdif-systick` | `Interface`、`InterfaceCPU` |
| 引脚 | `rdif-pinctrl` | `Interface`、`MuxSetting`、`PinConfig`、`ConfigSetting` |

方法名与签名会随提交变化，本文不逐一抄写；实现前直接查看对应 crate 的 `Interface` 定义。

**注意**：`rdif-clk::Interface::perper_enable` 是现有 API 的实际拼写，实现时照写；不要擅自改名引入不兼容。

### 4.3 设备树 ID 与厂商编号

【代码】【隐含】

- `ClockId`/`ResetId` 在能力层只是包装类型，其数值沿用**厂商 DT binding 编号**（例如 RK3576 的 `PCLK_BUSTIMER0=173`、`CLK_TIMER0=176`）。
- 绑定层负责把 `ClockId` 映射到 SoC 驱动的内部枚举，不得重新发明一套编号；
- 不同 provider 的 ID 语义不同，不能因为数值相等就跨设备复用。

---

## 5. 平台资源规则

### 5.1 一切资源来自固件

【文档】`docs/docs/architecture/driver/resources.md`：

- MMIO 地址/长度来自 FDT `reg` 或 ACPI/PCI 资源，不在驱动里写死；
- IRQ 来源保留为 `BindingIrq::Source`（FDT specifier / ACPI route / PCI INTx），由平台 resolver 转成 `IrqId`；
- 时钟、复位、电源、pinctrl 通过 provider 查询，不能猜频率、默认 IRQ 或固定映射；
- 共享寄存器（CRU、GRF、PMU）不得因一个消费者停止就任意释放或改写保护边界。

### 5.2 MMIO

【文档】【代码】

- 新绑定代码优先使用 `mmio-api`：`MmioOp`、`ioremap`、`Mmio`/`MmioRaw`；
- 现有 `drivers/ax-driver/src/mmio.rs` 的 `iomap()` 是历史入口，返回 `NonNull<u8>`；新代码不要继续扩散它；
- 驱动核心接收已映射区域或类型化寄存器包装器，**不得自己 ioremap**；
- 寄存器位域用 `tock-registers`（`register_structs!` / `register_bitfields!`）表达；协议线格式字段用类型化编码器，不要用 MMIO 寄存器抽象；
- 映射长度、对齐、偏移必须校验；`unsafe` 构造要写 `# Safety` 并靠近映射边界。

### 5.3 DMA

【文档】

- 平台层实现 `dma_api::DmaOp`，设备侧用 `DeviceDma::new(mask, &impl)`；
- 驱动核心用 `DArray`/`DBox`/`SArrayPtr`/`DmaDirection`/`DmaAddr`/`DmaHandle` 等抽象，不手工维护裸总线地址；
- 每条 DMA 路径必须明确：地址掩码/宽度、对齐、缓存同步方向、所有权与生命周期、CPU 虚拟地址与总线地址的区别；
- 不得把 MMIO 映射当 DMA buffer，也不得把 DMA 地址当普通指针解引用。

### 5.4 时钟/复位/电源/引脚

【文档】

- 绑定层用 `ProbeFdt` 的资源 helper：`find_clock_line_by_name`、`find_reset_line_by_name`、`find_power_domain_line_by_name`、`clock_lines`、`reset_lines`、`apply_assigned_clocks` 等；
- provider 必须先发布；`ProbePriority` 靠前不等于依赖已满足；
- `reset()` 默认只做 assert→deassert，设备特定的脉冲延时由实现或调用方补；
- 时钟打开、复位释放、电源稳定、PLL 锁定是四件不同的事，不能互相替代；
- 探测时保留 bootloader/BSP 已配置的波形与时钟源，除非 BSP 明确要求重置。

### 5.5 中断

【文档】

- 绑定层用 `BindingInfo`/`BindingIrqBinding` 保存 `source_id → BindingIrq` 的完整映射；
- 多源设备必须用 `with_irq_sources()` 显式保存，不能用单源 helper 假装收集全；
- `irq_num()` 只是 legacy 便利接口，不能代替 `irq_sources()` 或 `IrqId` 注册；
- FDT 中断必须保留 controller 与原始 cells；ACPI 必须保留 route 的 trigger/polarity；不得把 `0xdd` 直接当全局 IRQ 号；
- 硬中断需要的端点、完成状态、通知句柄必须在注册 action **之前**发布，不能在每次中断里查设备。

---

## 6. 并发、中断与运行时规则

### 6.1 端点拆分

【文档】中断驱动设备按三类端点拆分：

```text
控制端点：启动、配置、服务、延后排空（任务上下文）
中断端点：确认/屏蔽/快照，写预分配事件（中断上下文）
队列端点：提交、回收、消费队列局部完成状态（运行时所有者）
```

- 构造函数显式返回部件（如 `DeviceParts { control, irq, queues }`）；
- `irq` 移入中断注册回调，任务侧只持有 `control` 与队列；
- 不要用 `Arc<Mutex<_>>` 共享中断处理器；
- 中断端点应是共享/破坏性中断状态的唯一读取与清除者，队列不得重新读同一全局寄存器。

### 6.2 硬中断红线

本节是硬中断禁区的**唯一定义处**，§0 与 §12 只引用本节，不重复展开。其中 `get_list()`/`get()`/`get_one()` 的非中断安全约束同时写在 `drivers/rdrive/src/lib.rs` 的函数文档注释中，按本文口径归为【代码】。

【文档】【代码】硬中断只允许：

- 有界地识别、确认、屏蔽中断源；
- 读取必要状态并发布预分配事件/待处理位；
- 返回稳定事件（`handle_irq(&mut self) -> Event`）。

硬中断禁止：

- 分配内存、阻塞、取可能被任务持有的锁；
- 排空 DMA/完成队列（块设备由已确认中断后的队列所有者调用 `drain_completions()`）；
- 调用协议栈、任意唤醒器、文件/设备管理回调；
- 调用 `rdrive::get_list()` 等会分配和取全局锁的查询。

### 6.3 中断与任务共享状态的排他协议

【文档】当任务与中断都要访问登记表/队列槽时：

1. 任务侧先屏蔽能进入该路径的精确中断源，再取锁修改；
2. 中断侧不取同一把锁，只访问中断使能前已建立生命周期的条目；
3. 共享状态只放稳定描述符、队列槽、原子量、就绪位；
4. 任务侧完整发布后再重新使能中断源。

无法证明时，改用原子待处理位 + 延后工作任务，而不是“换一把更快的锁”。

### 6.4 队列与完成

【文档】

- 块设备：`submit_batch_owned()` 只移动已接受前缀，未接受请求仍由运行时持有；接受数非零时必须调用一次 `commit_submissions()`；`drain_completions()` 只在匹配且已确认的中断事件后调用；
- `advance_register_retry()` 只推进寄存器/协议记账，不读取硬件完成源；
- 网络：固定 CPU poll group，`中断回调处理器 == 轮询组所有者 == 队列处理处理器`；禁止 `IrqAffinity::Any`、远端唤醒、周期轮询、无中断后备路径；
- 串口：IRQ 端点可有界读取 RX 样本，但不调用运行时业务代码、不写 TX FIFO；`mask()` 只屏蔽本设备源；
- 其他领域不得把网络的“固定 CPU/禁止轮询”扩大为全框架规则，也不得反过来给网络加轮询后备。

### 6.5 `unsafe` 与 `Send/Sync`

【文档】`rust-unsafe-safety` / `rust-concurrency-safety`：

- `unsafe` 块尽量小，块前写明实际证明（来源、范围、对齐、初始化、别名、生命周期、并发、释放责任）；
- 每个 `unsafe fn` 要有 `# Safety`；每个 `unsafe impl` 要说明如何满足不变量；
- `unsafe impl Send/Sync` 必须逐字段证明，不能因为包了 `Arc` 就假定安全；
- 安全接口对错误、取消、panic、重复调用和并发都必须健全。

---

## 7. StarryOS 集成规则

### 7.1 设备如何到达 Starry

【代码】【文档】

1. `platforms/somehal/src/driver.rs` 的 `rdrive_setup()` 根据 `someboot::fdt_addr()` / `rsdp_addr_phys()` 选择 FDT 或 ACPI 来源；
2. `axruntime`（Starry 复用 ArceOS 启动模块）`append_linker_registers()` 收集 `.driver.register` 项；
3. `probe_all(false)` 执行探测；
4. 各领域在 `devices.rs` 或 Starry 内核模块中按类型查询/接管；
5. Starry 在 `os/StarryOS/kernel/src/entry.rs` 调用 `rdrive_osal::init()`，为 `rdrive` 提供 PID 与 `relax()` 语义。

【隐含】驱动开发者不要：

- 在 Starry 里再造一套 probe；
- 在 `os/StarryOS` 里直接解析 FDT 找设备；
- 把 sysfs/ioctl 语义下沉到 `drivers/` 或 `rdif-*`。

### 7.2 用户态边界、停止与撤销

【文档】

- 用户可见对象（设备节点、sysfs、fd、ioctl、用户态映射）属于 `os/StarryOS/kernel/src/...`（如 `pseudofs/dev/`）；
- 硬件核心只提供寄存器级操作和有界事件；
- 领域运行时负责等待、唤醒、预算、背压。

#### 7.2.1 停止

`docs/docs/architecture/driver/lifecycle.md` 的最小可核查契约：

- 状态证据必须在持有该状态的对象上确认；注册表中仍有 `DeviceId` 不等于设备当前可用。
- 顺序是：先阻止新请求 → 按领域协议停 IRQ、同步 callback → 停止 DMA/任务 → 完成上层可见性撤销。顺序由领域合同决定，不能用一个无条件 `Drop` 代替。
- 释放条件未确认时必须保留资源：网络要求 `irq_synchronized && dma_stopped` 才能释放 backing；串口 `ConfigError::RegisterError` 表示不能证明硬件已恢复，调用方必须停止正常服务，而不是当作可忽略错误。
- 共享 provider 的时钟或 IRQ 线路不能因一个消费者停止就关闭。
- 失败记录必须覆盖失败阶段、已接管资源和停止条件，不能吞掉错误后报告设备可用。

#### 7.2.2 撤销

- `rdrive` 不提供反注册接口；`Manager::unregistered()` 的语义是“尚未探测的注册项”，不是“撤销已发布设备”。
- 动态设备与热插拔由总线状态机和领域生命周期处理；Starry 层分别负责设备可见性、未完成请求和地址空间归属。
- 不得用“删除 `DeviceId` 或释放底层对象”宣称卸载完成；现有读者、等待者和 DMA 所有权必须先有终态。

### 7.3 板级配置

【代码】

- 板卡配置：`os/StarryOS/configs/board/rock-4d-board.toml`、`rock-4d-uboot.toml`；
- 构建预设：`scripts/axbuild/src/starry/config/presets/rock_4d.rs`（`name = "rock-4d"`）；
- 板卡身份：`components/ax-config/src/boards/rock_4d.rs`；
- 新增驱动要进入镜像，必须改预设的 feature 列表，而不是改设备代码里的 `cfg`。
- 【隐含】`ax-driver` 的硬件 feature 是该驱动是否参与编译的唯一开关：SoC 专用驱动用 `<vendor>-<ip>`（如 `rockchip-sdhci`），通用能力用领域名（如 `pwm`）；每个 feature 必须带上它依赖的领域 feature（`block`/`net`/`serial` 等）和 `dep:` 依赖。
- 【隐含】新增或修改 feature 后至少验证三种组合：默认构建、`--no-default-features --features <新feature>`、`rock-4d` 预设构建。只验证预设构建不能证明 feature 独立成立。
- 组合能否共存以编译结果为准；确实互斥的组合要在 PR 中列出并说明选择理由，不能靠运行时优先级掩盖。

---

## 8. 代码、提交与验证规则

### 8.1 语言与风格

【文档】根 `AGENTS.md`：

- 公共接口/共享代码注释用英文；文档、PR、issue、评审回复用中文；
- 命令、路径、标识符、标准正式名称保留原文；
- 提交标题英文，正文中文，说明问题、改动、每步方案逻辑；
- PR 标题用 `type(scope): content`；禁止加入 `codex`/`agent`/`AI` 等宣传性标签；
- 不得通过新增 `allow` 属性绕过静态检查，除非用户明确要求。

### 8.2 工具链与格式

【代码】

- 使用 `rust-toolchain.toml` 固定的 nightly 与组件；
- 使用根 `rustfmt.toml`（`style_edition = "2024"`、导入分组等）作为唯一格式事实来源；
- 编辑 Rust 后运行 `cargo fmt`；不要手工对齐会被格式化器改写的内容。

### 8.3 验证入口

【文档】必须用项目入口，不用原生 Cargo 替代：

```bash
cargo fmt
cargo xtask clippy --package <crate>
cargo xtask clippy --package ax-driver        # 绑定层改动
cargo xtask test --since <ref>                # 需要宿主标准库测试时
cargo xtask ktest qemu -p <crate>             # 目标侧 axtest，在 QEMU 运行
cargo xtask ktest board -p <crate> --test <target> -b <board>  # 目标侧 axtest，在远程板卡运行
cargo xtask board ...                         # 板卡注册/连接/状态管理
cargo xtask starry build --preset rock-4d     # 板级构建
```

- 驱动 crate 已通过 clippy 但不在 clippy 清单中时，在同一改动中加入；
- `ktest` 只对声明了 axtest 测试目标（`[[test]]` + `required-features = ["axtest"]`、`[package.metadata.axtest]`）的包有效；没有该目标的驱动不能用它替代普通测试；
- `drivers/*/tests` 下的裸机/板卡测试视为目标特定验证，不默认进入 CI；
- 纯文档改动只检查差异与引用，不跑 Rust 构建。

### 8.4 测试布局

【文档】

- 单元测试放在对应源码末尾 `#[cfg(test)] mod tests`；
- 公开 API 集成测试放 `{crate}/tests/`；
- 禁止用 `#[path]` 或文本包含引入生产实现；
- 不为测试扩大公共接口；
- 修复 bug 先证明同一测试在错误实现上必然失败，再修复并验证通过；
- 目标侧测试用显式 `[[test]]` target + `required-features = ["axtest"]` 声明，并在 `[package.metadata.axtest]` 登记；用 `cargo xtask ktest qemu -p <crate>` 或 `cargo xtask ktest board -p <crate> --test <target> -b <board>` 运行，由工具传入 `--cfg axtest`；
- `#[cfg(axtest)]` 只用于目标侧测试辅助接口（如 `rdrive::with_registry_locked_for_test`），不得变成生产代码的隐藏分支；使用该 `cfg` 的 crate 必须在 `Cargo.toml` 的 `unexpected_cfgs` 中登记；
- 硬件相关结论要区分“源码存在 / feature 公开 / 目标编译 / 启动成功 / 真实传输验证”。

---

## 9. 仓库现状与“不要照抄”清单

以下是已发现的文档与代码差异或历史遗留，均以 `1e2936344`（2026-11-18）核对。写新驱动时**不要复制**；对应问题修复后应删除该行，而不是继续作为现状介绍。

| 现象 | 位置 | 正确做法 |
| --- | --- | --- |
| 文档说注册段是 `.init_array` | [platform/devices.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/platform/devices.md) | 实际是 `.driver.register`（`rdrive::module_driver!`）；以代码为准 |
| RK3576 CRU 绑定硬编码 `0x2602_4000` PMU0_GRF | [soc/rockchip/cru/rk3576.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/soc/rockchip/cru/rk3576.rs) | 新代码从 FDT `sys_grf`/phandle 解析；至少集中为带 BSP 依据的常量并标注待替换 |
| 绑定层仍用 `crate::mmio::iomap`（`NonNull<u8>`） | [ax-driver/src/mmio.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/mmio.rs) 及多处 probe | 新代码优先 `mmio-api::MmioOp`；旧入口只在兼容时使用 |
| `rdif-clk` 方法名 `perper_enable` | [rdif-clk/src/lib.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/interface/rdif-clk/src/lib.rs) | 实现时照写，不要另起别名造成双入口 |
| `unsafe impl Send` 缺少证明注释 | [soc/rockchip/cru/mod.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/soc/rockchip/cru/mod.rs) | 新代码按 `rust-unsafe-safety` 写清字段级证明 |
| `iomap` 直接返回非空指针、长度由调用方给 | 同上（`ax-driver/src/mmio.rs`） | 校验长度/对齐；映射对象生命周期由适配器持有 |
| 文档与代码对 `ProbePriority` 描述不完全一致 | [driver/probe.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/probe.md) vs 代码 | 以 `register/mod.rs` 常量为准 |

---

## 10. 隐含与补充规则

这些规则多数未单列条文，由既有代码的一致做法与设计文档归纳而来；少数已在上游有明文，按标注的出处执行，不再视为“隐含”。

1. **BSP 是硬件事实来源**：寄存器顺序、舍入、时钟编号、极性以本地厂商 BSP 的具体提交为准；不能为了“更像主线”替换语义。PWM 已有明文（`docs/design/pwm-bsp.md`），其他模块同理。
2. **先证伪再修复**：见 `AGENTS.md` §2.1，属项目级强制约束，不是隐含规则；先确认同一测试在错误实现上必然失败，再实现修复并验证通过。
3. **保守支持范围**：无法证明的位宽、频率、通道数、最大拍数，明确拒绝或限制并在文档说明；不把推测写成硬件结论。
4. **探测不降级**：资源缺失时返回错误，不偷偷切到轮询、默认频率、猜测地址或禁用功能。
5. **保留启动方配置**：probe 默认不重置 bootloader/BSP 已配置的波形、时钟源、分频；只有 BSP 明确要求时才改。
6. **共享寄存器最小写**：用类型化读改写，只改本设备/本通道位，保留其他位；不整寄存器覆盖。
7. **一个概念一个名字**：设备、队列、请求、端点、能力、错误在每个层次用同一词；不保留同义双入口。
8. **不造投机抽象**：只为当前调用点服务的 helper、没有独立不变量的包装层不新增。
9. **热路径不分配**：硬中断、队列提交/回收、DMA 完成路径不分配、不格式化日志、不克隆大对象。
10. **日志有界且分层**：使用 `log` 门面，不自造日志宏。等级边界：`error` 用于无法继续或资源不一致；`warn` 用于可继续的降级与探测失败；`info` 只记录生命周期节点；`debug`/`trace` 记录探测细节，不得在正常热路径每包/每中断打印。消息模板为“设备名 + 阶段 + 参数 + 结果”，例如 `error!("{dev}: map mmio failed: pa={pa:#x}, len={len}")`；正常/重试分支不刷屏，同一根因不在多层重复打印。
11. **只改授权范围**：见 `AGENTS.md` §2.4，属项目级强制约束，不是隐含规则；保留用户已有改动，范围外问题列为建议，不顺手重构。
12. **提交可回滚**：源码、Cargo 配置、板级配置、文档同步更新；不留旧 feature 别名制造双路径。

---

## 11. 第一阶段（RK3576 / ROCK 4D）落地映射

本节只规定落位与边界，不记录完成度；各模块现状与排期以项目进度记录为准，避免规范文档与进度文档两处状态漂移。

| 模块 | 应遵循的落位 | 关键约束 |
| --- | --- | --- |
| CRU + PLL | 扩展既有 CRU 核心（`drivers/soc/rockchip/rockchip-soc/src/variants/rk3576`）与绑定（`drivers/ax-driver/src/soc/rockchip/cru/rk3576.rs`） | ID 用 DT binding 编号；GRF 基址从 FDT 解析（当前硬编码见 §9）；注册 `rdif_clk::Clk` + `rdif_reset::Reset`，priority `CLK` |
| PMU | 既有 `drivers/ax-driver/src/soc/rockchip/pm.rs` 与 `drivers/soc/rockchip/rockchip-pm` | 注册 `rdif_power::Power`；电源域 ID 用 DT binding；不把 PMU 初始化塞进 CRU |
| SystemRegister / GRF | 作为 syscon/共享寄存器资源被绑定层消费 | 不要为它发明独立 `rdif-*`，除非确实有消费者需要能力接口 |
| Timer | 优先确认 `arm,armv8-timer`；否则用 `rdif-systick`/`rdif-timer` 移植 `rktimer` | priority `TIMER`；必须先完成 CRU 的 pclk 使能与频率查询 |
| Interrupt Controller | 复用 `somehal` + `arm-gic-driver` 的 `arm,gic-400` 路径 | 不要新写 GIC；新 irqchip 才用 `rdif-intc` + `IrqDomain`，priority `INTC` |
| DDR / DMC | 第一阶段不移植 DDR 初始化；如需 DMC 频率切换，作为独立能力 | DDR training 在 U-Boot/rkbin，内核只做调频；不混入 CRU |
| UART | 用现有 `some-serial` 核心与 `drivers/ax-driver/src/serial` 绑定 | compatible 与 BSP 一致；时钟来自 CRU；早期控制台走 `ax-plat::console`，用户态语义留在 Starry |

**依赖顺序**：CRU(含 PLL) → Timer / UART / 其他外设；PMU 与 pinctrl 按消费者需要提前；INTC 必须先于任何申请 IRQ 的设备。

---

## 12. 提交前速查清单

- [ ] 硬件逻辑在 `drivers/`，OS 依赖只出现在绑定/运行时/Starry 层
- [ ] 可移植 crate `#![no_std]`，无 `iomap`、无设备树、无内核锁、无任务
- [ ] 新增 crate 已加入 workspace `members` / `[workspace.dependencies]`
- [ ] 使用 `rdrive` 注册宏，未手写注册段；注册 `name` 在镜像内唯一
- [ ] `compatible`、时钟 ID、复位 ID、电源域 ID 与 BSP/DT binding 一致
- [ ] 地址、IRQ、频率全部来自固件/provider，无硬编码或猜测
- [ ] MMIO 长度/对齐已校验；新代码优先 `mmio-api`；寄存器用 `tock-registers`
- [ ] 中断侧符合 6.2（只确认/快照并发布事件；无分配、无阻塞、无队列排空、无全局查询）
- [ ] 任务/中断共享状态有明确排他协议或原子+延后处理
- [ ] `unsafe` 块最小且写明证明；`unsafe fn` 有 `# Safety`；`unsafe impl Send/Sync` 有逐字段理由
- [ ] 错误用 `NotMatch` 区分“不是我的设备”，真实失败带上下文返回
- [ ] 失败路径明确已发布资源、回滚/保留策略；不静默降级；已确认失败不会连带屏蔽后续 provider（PreKernel 的 `stop_if_fail = true` 会终止剩余全部探测）
- [ ] 公共注释英文、项目文档中文；命名表达领域概念与单位
- [ ] `cargo fmt`、`cargo xtask clippy --package <crate>` 通过
- [ ] 有确定性测试；目标侧测试已按 §8.3 的 `ktest` 命令运行（如适用）
- [ ] 新增 `ax-driver` feature 已验证默认、单 feature、`rock-4d` 预设三种构建组合
- [ ] 硬件结论区分编译/启动/真实传输
- [ ] 提交标题英文、正文中文；未混入无关重构；未加 `allow` 绕过
- [ ] 上游基线更新后，已重新核对 §9、§11、§13 并删除已修复条目

---

## 13. 证据索引

以下路径均相对于仓库根目录；除个别标注为提交链接的条目外，链接指向默认分支 `dev`。

### 13.1 规范与技能

- 项目级约束：[AGENTS.md](https://github.com/chenlongos/tgoskits/blob/dev/AGENTS.md)
- 跨内核驱动：[SKILL.md](https://github.com/chenlongos/tgoskits/blob/dev/.agents/skills/cross-kernel-driver/SKILL.md)、[architecture.md](https://github.com/chenlongos/tgoskits/blob/dev/.agents/skills/cross-kernel-driver/references/architecture.md)
- 语言与接口规则：[rust-code-quality](https://github.com/chenlongos/tgoskits/tree/dev/.agents/skills/rust-code-quality)、[rust-api-design](https://github.com/chenlongos/tgoskits/tree/dev/.agents/skills/rust-api-design)、[rust-unsafe-safety](https://github.com/chenlongos/tgoskits/tree/dev/.agents/skills/rust-unsafe-safety)、[rust-concurrency-safety](https://github.com/chenlongos/tgoskits/tree/dev/.agents/skills/rust-concurrency-safety)

### 13.2 驱动架构文档

- 总览与分层：[overview.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/overview.md)、[architecture.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/architecture.md)、[layering.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/layering.md)
- 设备管理与探测：[rdrive.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/rdrive.md)、[probe.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/probe.md)
- 能力、资源与中断：[capability.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/capability.md)、[resources.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/resources.md)、[irq.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/irq.md)
- 运行时与生命周期：[runtime.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/runtime.md)、[lifecycle.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/lifecycle.md)、[services.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/services.md)、[integration.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/integration.md)
- 构建配置与迁移：[features.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/features.md)、[migration.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/driver/migration.md)
- 平台契约与设备发现：[overview.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/platform/overview.md)、[contract.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/platform/contract.md)、[devices.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/docs/architecture/platform/devices.md)
- BSP 语义范例：[pwm-bsp.md](https://github.com/chenlongos/tgoskits/blob/dev/docs/design/pwm-bsp.md)

### 13.3 代码入口

- 注册实现：[lib.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/rdrive/src/lib.rs)、[register/mod.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/rdrive/src/register/mod.rs)、[driver/mod.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/rdrive/src/driver/mod.rs)、[probe/mod.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/rdrive/src/probe/mod.rs)
- 能力接口：[rdif-base/_macros.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/interface/rdif-base/src/_macros.rs)、[rdif-clk](https://github.com/chenlongos/tgoskits/tree/dev/drivers/interface/rdif-clk)、[rdif-reset](https://github.com/chenlongos/tgoskits/tree/dev/drivers/interface/rdif-reset)、[rdif-power](https://github.com/chenlongos/tgoskits/tree/dev/drivers/interface/rdif-power)、[rdif-intc](https://github.com/chenlongos/tgoskits/tree/dev/drivers/interface/rdif-intc)、[rdif-serial](https://github.com/chenlongos/tgoskits/tree/dev/drivers/interface/rdif-serial)
- 平台绑定范例：[pwm/rockchip.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/pwm/rockchip.rs)、[soc/rockchip/cru/rk3576.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/soc/rockchip/cru/rk3576.rs)、[soc/rockchip/pm.rs](https://github.com/chenlongos/tgoskits/blob/dev/drivers/ax-driver/src/soc/rockchip/pm.rs)
- Starry 集成：[entry.rs](https://github.com/chenlongos/tgoskits/blob/dev/os/StarryOS/kernel/src/entry.rs)、[rdrive_osal.rs](https://github.com/chenlongos/tgoskits/blob/dev/os/StarryOS/kernel/src/rdrive_osal.rs)、[rock-4d-board.toml](https://github.com/chenlongos/tgoskits/blob/dev/os/StarryOS/configs/board/rock-4d-board.toml)
- 构建预设：[rock_4d.rs](https://github.com/chenlongos/tgoskits/blob/1e2936344530a306627052a880a75f427a86dd69/scripts/axbuild/src/starry/config/presets/rock_4d.rs)（该文件仅存在于基线分支，故用提交链接）

### 13.4 维护约定

- 本文事实性断言以提交 [`1e2936344`](https://github.com/chenlongos/tgoskits/commit/1e2936344530a306627052a880a75f427a86dd69)（2026-11-18）为基线；正文链接指向 `dev` 当前内容，两者不一致时以基线提交判断文中结论是否仍成立。
- 上游删除或改名接口、修正 §9 遗留、调整文档路径后，要同步更新本索引与相关小节；未命中的条目在所属小节标记“待复核”，并在 PR 中说明。
- 修改规范时同时检查 §9 和本索引是否仍然成立；已修复的遗留项应删除，不要保留为“现状”。
- §11 的完成度不在此校验，统一以项目进度记录为准。
- 发现问题请提交 Issue 或 PR，附上文件路径、提交号与可复现的命令或日志，便于定位规则与实现的偏差。