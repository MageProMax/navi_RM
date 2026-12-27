# 模拟峰值定位：纯 vcan 与线程调度对照

## 这次确认了什么

在本次 WSL2、200 Hz、两核竞争的模拟条件下，已经配对的多个毫秒级写入峰值主要是
线程处于可运行状态却等待 CPU，而不是解析代码持续计算了数毫秒。
绕过 USB、桥接和发送队列的纯 vcan 路径也能复现这种等待。
将通信任务和合成计算负载分配到不同核心后，峰值与超过 1 ms 的接收次数减少，
但老卡仍有偶发峰值，不能承诺消除所有延迟。

本次只增加诊断和可控的测试负载分核，没有给生产线程默认绑核或提升实时优先级。
实际视觉推理、导航点云处理、GPU/内存负载与合成整数计算不同，上机还需验证。

## 对照设置

每种路径每轮发送 1000 帧、200 Hz，两个真实 `bngu_can::Client` 接收，固定运行三轮。
路径为纯 vcan、模拟旧卡、模拟新卡。轮次内交替正序/倒序，所有组开启同样的分段追踪、
线程 CPU 时间与内核调度追踪。三个正式组顺序为共核竞争、分核、无合成负载。
每组每路径累计 3000 帧，两个客户端累计 6000 次接收；三组共发送 27000 帧，接收 54000 次。
均无本地提交失败、缺失、重复、乱序及载荷异常。

- 无合成负载：通信可使用 CPU 0..3，没有合成工作线程。
- 共核竞争：通信和两个计算工作线程都限制在 CPU 0、1。
- 分核：通信限制在 CPU 0，两个计算工作线程限制在 CPU 1；计算负载数量不变。

纯 vcan 模式使用独立发送 socket 直接发 `0x153`，两个客户端仍使用正式接收实现。
`vcan_health_fixture` 只提供测试健康响应，不转发数据，不包含 USB 或桥接队列。
USB 组仍使用默认每次模拟传输约 1 ms 休眠的 fixture；纯 vcan 不含这段人为休眠。
因此不能拿 USB 总往返时间与纯 vcan 总时间直接相减，作为桥接开销。

## 实际数据

下表为三轮中观察到的最大值，单位 ms。写入列在纯 vcan 为独立发送器提交，
在两代卡为桥接向 vcan 写入；接收列为内核时间戳至客户端 recvmsg 返回。
这不是同一个测量区间，不是硬实时上界。

| 负载 | 路径 | 写入最大值 | 接收最大值（两客户端合计） | 接收超过 1 ms 次数 / 6000 |
| --- | --- | ---: | ---: | ---: |
| 无合成负载 | 纯 vcan | 0.393 | 1.265 | 4 |
| 无合成负载 | 旧卡 | 0.323 | 0.721 | 0 |
| 无合成负载 | 新卡 | 0.418 | 2.056 | 2 |
| 共核竞争 | 纯 vcan | 5.719 | 5.211 | 17 |
| 共核竞争 | 旧卡 | 6.200 | 3.830 | 14 |
| 共核竞争 | 新卡 | 6.142 | 5.530 | 40 |
| 分核 | 纯 vcan | 1.062 | 1.501 | 4 |
| 分核 | 旧卡 | 3.022 | 3.066 | 1 |
| 分核 | 新卡 | 0.338 | 0.392 | 0 |

新卡共核三轮的写入最大值为 5.728 / 5.556 / 6.142 ms，分核后为 0.338 / 0.241 / 0.249 ms。
旧卡分核三轮为 3.022 / 0.222 / 1.360 ms，仍有峰值。
实验运行在 WSL，宿主及其他系统任务未隔离；追踪本身也有开销。
这些是探索性对照，不能作为实卡性能或统计显著性的证明，也不能用不同实验的最大值相减计算优化收益。

### 与具体峰值配对的调度证据

使用 tracefs 独立实例记录 `sched_switch` / `sched_wakeup` / `sched_wakeup_new`，时钟选 mono。
三组正式记录均检查每核 overrun、commit overrun、dropped events 为零。

| 已配对峰值 | 墙钟区间 | runnable 等待 CPU | guest Linux scheduled | 线程 CPU 时间 |
| --- | ---: | ---: | ---: | ---: |
| 共核旧卡第 2 轮桥接写入 | 6.200 ms | 6.154 ms | 0.046 ms | 0.041 ms |
| 共核新卡第 3 轮桥接写入 | 6.142 ms | 6.096 ms | 0.046 ms | 0.041 ms |
| 共核纯 vcan 第 1 轮提交 | 5.719 ms | 5.657 ms | 0.062 ms | 0.057 ms |
| 分核旧卡第 1 轮桥接写入 | 3.022 ms | 2.965 ms | 0.057 ms | 0.069 ms |

线程 CPU 时钟只包围发送及少量诊断开销，其边界与墙钟读数不同，不能逐纳秒相减或视为纯系统调用成本。
scheduled 指 guest Linux 认为线程占用 CPU，不排除宿主暂停、IRQ 及虚拟化影响。

也有不同类型的峰值：无合成负载的新卡第 1 轮，客户端 1 的接收区间为 2.056 ms，
其中约 2.011 ms 被记录为 blocked，runnable 仅约 0.016 ms；对应桥接写调用约 0.131 ms。
这不能用“线程已就绪但没抢到 CPU”解释，需要进一步区分内核投递、唤醒及 WSL 环境影响。
本次没有把所有剩余峰值都归因于 CPU 竞争。

## 使用方法

按 [PERFORMANCE.md](PERFORMANCE.md) 构建后，设置 `BUILD`、`TEST`。
仅使用脚本创建的随机 vcan 和模拟 USB，不连接实体卡，不打开相机、串口。

```bash
# 一次比较三条路径，固定三轮。
python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-shared \
  --path all --frames 1000 --hz 200 --repeats 3 --cpu-workers 2 --cpus 0,1

# 相同数量的计算线程移至 CPU 1，通信留在 CPU 0。
python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-split \
  --path all --frames 1000 --hz 200 --repeats 3 --cpu-workers 2 --cpus 0 --load-cpus 1

# 调度追踪需要 root 和已挂载的 tracefs；不自动挂载、不改全局追踪。
# capture_sched 启动一个专属实例，退出保存并删除自己的实例。
sudo -n python3 "$TEST/capture_sched.py" --buffer-kb 32768 --output sched-shared -- \
  python3 "$TEST/run_latency.py" --build "$BUILD" --output perf-traced \
    --path all --frames 1000 --hz 200 --repeats 3 --cpu-workers 2 --cpus 0,1

python3 "$TEST/analyze_sched.py" --results perf-traced --trace sched-shared \
  --output scheduler-analysis.json
```

CPU 编号必须在当前允许列表中。`--load-cpus` 只作用于测试的计算工作线程，失败会报错。
`--path vcan` 只测试纯 vcan，`--path usb` 保持原两代卡测试。
所有输出目录须为空，防止旧 CSV 被误当新结果。

诊断在每个被追踪线程启动时写一次 marker，将 namespace-local TID 与 ftrace kernel TID 对齐。
这对 WSL/容器很重要，不能直接假定两个编号相同。
映射缺失、冲突或 trace 丢失时拒绝归因；分析仍保存报告，但退出失败，分解字段为 null。
整体 `trace_integrity_valid` 还不代表每个测量区间都完整，具体峰值须查看
`interval_coverage_complete` 和组内 `coverage_incomplete`。

追踪器对 SIGTERM/SIGINT 执行清理，终止本次创建的独立进程组、关闭并删除自己的实例。
已实际测试 SIGTERM 中断，退出码 130，无遗留测试 vcan 或 trace 实例。
SIGKILL/断电无法保证执行 Python 清理。

## 原始记录

本地测试目录 `D:/RM-2027/.can-share-build/results/`：

- `mapped-contention/` 与 `sched-mapped-contention/`：正式共核三轮。
- `isolated-cpu/` 与 `sched-isolated-cpu/`：正式分核三轮。
- `quiet-v2/` 与 `sched-quiet-v2/`：正式无合成负载三轮。
- 每个结果目录含发送/客户端/桥接 CSV、CPU 采样、SHA256、`summary.json` 与 `scheduler_analysis.json`。
- `cancel-check.json`：中断清理验证。

早期 `isolate-contention-v2` 的调度记录没有 namespace TID marker，不能配对，已标记归因无效，
没有使用它解释上表中的正式调度证据。

新增工具、报告单测和两边构建已验证；视觉和导航各 6 项 CTest 通过。
没有改变机器人默认启动配置、生产绑核策略或电控协议。
