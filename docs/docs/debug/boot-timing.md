---
sidebar_position: 12
sidebar_label: "启动分段计时"
---

# 启动分段计时（`/proc/boot_timing`）

RISC-V 64 平台（SG2002 / AKA-00）在启动路径上记录只读时间戳，并通过 `/proc/boot_timing` 输出一行固定格式的 `key=value` 数据，用于启动优化前后对照和分段归因。该功能只读、无动态分配，不改变正常启动流程。

## 字段含义

单位为微秒（µs），取自启动计时器计数起点，各字段单调不减：

| 字段 | 记录位置 | 含义 |
|------|----------|------|
| `entry` | `platforms/someboot/src/arch/riscv64/entry.rs` | 主核初始化控制台后、打印第一行日志前 |
| `probe` | `os/arceos/modules/axruntime/src/lib.rs` | 设备探测开始前 |
| `drivers` | 同上 | 设备探测完成、文件系统初始化前 |
| `fs` | 同上 | 根文件系统初始化完成、显示/网络初始化前 |
| `net` | 同上 | 网络初始化完成（未启用 `net` feature 时仍会记录该时间点） |
| `init` | `os/StarryOS/kernel/src/entry.rs` | 首个用户态 init 任务派生时 |
| `prompt` | `os/StarryOS/kernel/src/pseudofs/proc.rs` | 串口首次输出 shell 提示符 `root@starry:/root # ` 时 |

说明：

- `prompt` 通过流式匹配串口输出文本得到，不保存输出内容；若启动未到达交互 shell（例如被测试脚本接管或启动失败），该字段为 `0`。
- 计时点只覆盖上述阶段，不代表完整启动分解；`entry` 之前（bootloader / U-Boot）不在统计范围内。
- 仅 `target_arch = "riscv64"` 启用；其他架构不编译这些打点与 `/proc/boot_timing`。

## 读取方式

板端进入 shell 后执行：

```sh
cat /proc/boot_timing
```

输出固定为一行：

```text
v1 entry=<entry> probe=<probe> drivers=<drivers> fs=<fs> net=<net> init=<init> prompt=<prompt>
```

## 冷启动采集模板

至少采集 3 次**冷启动**（断电重启或复位，而非 `reboot` 热重启）。每次启动后在串口 shell 执行 `cat /proc/boot_timing`，把输出保存为 `run1.txt`、`run2.txt`、`run3.txt`，然后在本机汇总中位数与范围：

```sh
python3 - <<'EOF'
from statistics import median

runs = []
for i in (1, 2, 3):
    line = open(f"run{i}.txt").read().strip()
    assert line.startswith("v1 "), line
    runs.append(dict(kv.split("=") for kv in line[3:].split()))

keys = ["entry", "probe", "drivers", "fs", "net", "init", "prompt"]
print(f"{'field':8} {'median_us':>10} {'min_us':>10} {'max_us':>10}")
for k in keys:
    values = [int(r[k]) for r in runs]
    print(f"{k:8} {int(median(values)):10d} {min(values):10d} {max(values):10d}")
EOF
```

对照未打补丁构建时，保持同一镜像、同一启动模式与同一配置，记录 `/proc/boot_timing` 各行与串口首行到 shell 提示符的总耗时；比较总耗时是否落在测量噪声内。
