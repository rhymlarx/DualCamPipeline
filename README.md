# DualCamPipeline

在 K230 的 RT-Smart 用户态运行的双摄采集与配对应用。左右采集任务独立取帧，配对任务按应用到达时间组成帧对，MockConsumer 用可配置延迟模拟慢消费。运行统计通过板端终端输出。当前验证覆盖 RISC-V ELF 交叉编译，上板运行和源码断点待验证。

~~~text
左 VICAP → 左采集 → 左输入队列（4 帧） ┐
                                        ├→ 配对 → 输出队列（2 对） → MockConsumer
右 VICAP → 右采集 → 右输入队列（4 帧） ┘

监控线程 → 周期快照和终端统计
~~~

默认配置为左 CSI0 / VICAP DEV0 / CHN0，右 CSI1 / VICAP DEV1 / CHN0，使用 OFFLINE 模式。传感器输入配置为 1920×1080@30，默认输出为 1280×720。配对使用板端应用取到帧后的单调时钟时间戳。任务间移动帧描述符及归还责任，图像数据留在 VB 缓冲中。输出队列默认满时丢最旧的一对，旧帧由 FrameRef 析构归还。

## 目录

| 路径 | 职责 |
|---|---|
| [app/main.cpp](app/main.cpp) | 参数解析、设备启停、采集、配对、模拟消费和监控任务 |
| [app/camera_channel.cpp](app/camera_channel.cpp) | VICAP 通道配置、取帧和归还 |
| [app/frame_ref.hpp](app/frame_ref.hpp) · [frame_meta.hpp](app/frame_meta.hpp) | 帧缓冲的唯一持有者，以及帧序号、时间戳和格式等元数据 |
| [app/bounded_queue.hpp](app/bounded_queue.hpp) · [stereo_frame_coordinator.hpp](app/stereo_frame_coordinator.hpp) | 有界队列、左右帧匹配和过期淘汰 |
| [app/pipeline_stats.cpp](app/pipeline_stats.cpp) | 帧率、配对、队列、持帧、阶段耗时和可用页内存统计 |
| [app/Makefile](app/Makefile) · [scripts/build.sh](scripts/build.sh) | SDK 编译规则和从独立仓库发起构建的入口 |
| build/ | ELF 和构建用临时文件，已加入 Git 忽略规则 |

仓库从 SDK 的 examples 仓库筛选并导入了单摄封装、双摄采集、帧配对和管线统计的相关历史。

## 准备 K230 RTOS Only SDK

- [官方固件编译指南](https://www.kendryte.com/k230_rtos/zh/main/userguide/how_to_build.html)介绍如何获取 SDK、准备工具链、选择板级配置和编译固件。
- [官方 SDK 仓库的 BUILD.md](https://github.com/kendryte/k230_rtos_sdk/blob/main/BUILD.md)列出命令行构建步骤，下载完整 SDK 后也可以在 SDK 根目录查看 BUILD.md。
- [官方固件烧录指南](https://www.kendryte.com/k230_rtos/zh/main/userguide/how_to_flash.html)介绍如何将 SDK 生成的固件镜像写入 SD 卡。

建议把项目和 SDK 并排放在 WSL2 的 Linux 文件系统中。以下以 ttz 用户为例。

~~~text
/home/ttz/
├── DualCamPipeline/
│   ├── app/          # 编辑和提交应用源码
│   ├── scripts/      # 构建脚本
│   └── build/        # 生成的 ELF
└── rtos_k230/        # 已配置并编译的 SDK 根目录
    ├── .config
    ├── include/generated/autoconf.h
    └── src/rtsmart/examples/mpp/dualcam_app/  # 脚本同步的源码副本
~~~

## 在 WSL2 编译

需要一套已完成板级配置和构建的 K230 SDK，包含交叉工具链、生成的配置头和库。脚本用到 Bash、GNU Make、rsync 和 flock。当前验证配置为 k230_rtos_01studio_defconfig，使用 SDK 的 RISC-V GCC 12.0.1 工具链。

~~~bash
cd /home/ttz/DualCamPipeline
./scripts/build.sh --help
./scripts/build.sh
./scripts/build.sh --debug
~~~

### 指定 SDK 路径

采用上面的并排目录结构时，脚本会自动使用同级的 rtos_k230，默认并行编译数为 2。SDK 放在别处时，可以在单次构建前指定 SDK_ROOT。

~~~bash
SDK_ROOT="/opt/k230/rtos_k230" JOBS=4 ./scripts/build.sh
~~~

如果想改脚本的默认位置，打开 [scripts/build.sh](scripts/build.sh)，把 **sdk_root=** 那行的默认路径改为自己的 SDK 根目录。

~~~bash
# 原来默认查找项目旁边的 rtos_k230
sdk_root=${SDK_ROOT:-"$project_root/../rtos_k230"}

# 改成固定路径时，将上面一行替换为下面一行
sdk_root=${SDK_ROOT:-/opt/k230/rtos_k230}
~~~

SDK_ROOT 指向包含 .config 和 src/rtsmart/ 的 SDK 根目录。设置了非空的 SDK_ROOT 时，它优先于脚本中的默认路径。

| 构建方式 | 产物 |
|---|---|
| 普通构建 | build/dualcam_pipeline.elf，移除调试符号 |
| --debug | build/dualcam_pipeline_debug.elf，保留符号和行号，调试源码路径映射到本仓库的 app/ |

### 同步与构建规则

1. 脚本从自身所在位置定位仓库，检查 SDK 配置和示例构建入口。
2. 在 SDK 的 src/rtsmart/examples/mpp/dualcam_app/ 中建立或复用源码副本。首次使用要求目标为空，并写入 .dualcam-sync 标记。同步和编译期间锁住该目录。
3. 使用 rsync 按内容校验并单向更新。**只在本仓库的 app/ 编辑源码。** 构建时 SDK 副本中的本地改动会被覆盖，多余文件会被删除，管理标记会保留。
4. 在 SDK 副本中调用 make。Makefile 通过 ../../mkenv.mk 复用 SDK 环境，并用指定的临时目录存放本轮对象文件和候选 ELF。
5. 编译链接成功后才替换 build/ 中对应的 ELF。脚本退出时清理本轮临时产物，SDK 源码副本保留。构建失败时，已有 ELF 仍可使用，已同步的源码副本仍是本次构建所用的版本。

## 在开发板运行

将生成的 ELF 拷贝到开发板，例如放在 /sdcard/app，然后在 RT-Smart 终端执行。

~~~sh
cd /sdcard/app
./dualcam_pipeline.elf --help
./dualcam_pipeline.elf --seconds 30
./dualcam_pipeline.elf --seconds 30 --consumer-delay-ms 100 --output-policy latest
./dualcam_pipeline.elf --seconds 30 --consumer-delay-ms 100 --output-policy block
~~~

最后两条命令用相同的模拟消费延迟对比丢旧策略和阻塞策略。观察左右采集 FPS、队列峰值、输出丢旧数和消费数据年龄。退出后检查左右未归还数是否都为 0。

需要存图时，--save-seq 将左右单帧写到 /sdcard/app/frames，--save-pair 将指定消费序号的帧对写到 /sdcard/app/pairs。两个选项都保存 YUV420SP 和灰度 PGM。

| 终端输出 | 看什么 |
|---|---|
| DUALCAM_MONITOR | 约每 5 秒的左右采集 FPS、配对率、队列水位、丢帧和持帧量 |
| DUALCAM_PAIR_SUMMARY | 配对率、时间差和配对质量检查。quality_pass 为 1 表示本轮达到 10000 对、左右各至少 28 FPS、至少 95% 配对率、平均时间差不超过 8 ms、P95 桶上界不超过 16 ms、最大时间差不超过 33 ms，并满足无错误、正常结束和关闭存图及逐帧日志的条件 |
| DUALCAM_SUMMARY | 本轮结束后的汇总，包括 RT-Smart 页分配器的总量、已用量和空闲量 |
| DUALCAM_LATENCY · DUALCAM_HIST | 阶段耗时的平均值、P50/P95/P99 桶上界和直方图 |
| DUALCAM_CONSUMER_SUMMARY · DUALCAM_CLEANUP | 输出队列排空情况、归还错误和退出时未归还帧数 |

页内存查询不可用时，page_mem_ok 为 0，字节字段为 -1。active_l/r 和 peak_held_l/r 描述应用持有的 VB 帧数量。
