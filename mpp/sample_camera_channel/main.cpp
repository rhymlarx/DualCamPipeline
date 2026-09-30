// 单摄像头采集测试入口：解析参数 -> 初始化 VB -> 多轮采集 -> 清理资源。
// 本文件负责流程和统计；CameraChannel 封装设备配置、视频流和帧的生命周期。
#include "camera_channel.hpp"

// 标准库分别提供错误码、信号、整数类型、打印、数值解析、字符串和计时接口。
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

// usleep() 用于取帧失败后的短暂休眠，避免立即重试形成忙等。
#include <unistd.h>

// VB（视频缓冲区）为采集模块提供底层缓冲池管理。
#include "k_vb_comm.h"
#include "mpi_vb_api.h"

// 辅助函数和变量仅在当前编译单元内可见。
namespace {

// SIGINT 处理函数置位，正常执行流程检查并退出；不在信号处理函数中清理设备。
// sig_atomic_t 适合信号处理中的标志读写，volatile 不等同于多线程同步。
volatile sig_atomic_t stop_requested = 0;

// 命令行参数的默认值；CSI 默认无效，要求使用者明确选择已验证的物理接口。
struct Options {
    int csi = -1;          // 必须明确指定 D2 跑通的接口。
    int seconds = 10;      // 每轮采集时长。
    int rounds = 1;        // 同进程完整初始化/销毁次数。
    int frame_log = 0;     // 0 仅打印每轮首帧，1 打印每帧。

    int width = 1920;      // CHN0 输出宽高。
    int height = 1080;
};

// 统一转换为 printf 的 %llu / %llx 所要求的类型，避免平台类型别名差异。
unsigned long long number(std::uint64_t value)
{
    return static_cast<unsigned long long>(value);
}

void handle_signal(int)
{
    // 信号处理函数只修改标志，不打印、不操作 MPP。
    stop_requested = 1;
}

// 单调时钟用于测量间隔，不受系统日期调整影响；value 通过引用返回微秒数。
// bool 返回值表示读取是否成功，调用者必须处理失败。
bool monotonic_us(std::uint64_t& value)
{
    timespec ts{};

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        std::printf("D3_ERROR op=clock_gettime errno=%d\n", errno);
        return false;
    }

    // 秒转微秒，纳秒除以 1000 转微秒；先转 64 位再乘，避免中间计算溢出。
    value = static_cast<std::uint64_t>(ts.tv_sec) * 1000000ULL
          + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ULL;
    return true;
}

// program 来自 argv[0]；参数错误或请求 --help 时显示用法。
void usage(const char* program)
{
    std::printf(
        "Usage: %s --csi N [options]\n"
        "  --csi N          D2 verified CSI index: 0..2, required\n"
        "  --seconds N      seconds per round: 1..86400, default 10\n"
        "  --rounds N       full restart rounds: 1..100, default 1\n"
        "  --frame-log N    per-frame log: 0 or 1, default 0\n"
        "  --width N        CHN0 width, default 1920\n"
        "  --height N       CHN0 height, default 1080\n"
        "  --help           show this message\n",
        program);
}

// 所有数值先统一限制为 0..86400，再由 parse_options 校验各参数的具体范围。
bool parse_integer(const char* text, int& value)
{
    if (text == nullptr || *text == '\0') {
        return false;
    }

    // 清除旧错误；end 指向未解析部分，拒绝 12abc 这类带尾随字符的输入。
    errno = 0;
    char* end = nullptr;
    const long parsed = std::strtol(text, &end, 10);

    if (errno != 0 || *end != '\0' ||
        parsed < 0 || parsed > 86400) {
        return false;
    }

    value = static_cast<int>(parsed);
    return true;
}

// 0：成功；1：帮助；-1：参数错误。
int parse_options(int argc, char** argv, Options& options)
{
    // argv[0] 是程序名；其余参数按“选项 数值”读取，--help 是唯一无值选项。
    for (int i = 1; i < argc; ++i) {
        const char* key = argv[i];

        if (std::strcmp(key, "--help") == 0) {
            return 1;
        }

        if (i + 1 >= argc) {
            return -1;
        }

        // ++i 消耗当前选项的数值，for 的 ++i 再移到下一个选项。
        int value = 0;
        if (!parse_integer(argv[++i], value)) {
            return -1;
        }

        if (std::strcmp(key, "--csi") == 0) {
            options.csi = value;
        } else if (std::strcmp(key, "--seconds") == 0) {
            options.seconds = value;
        } else if (std::strcmp(key, "--rounds") == 0) {
            options.rounds = value;
        } else if (std::strcmp(key, "--frame-log") == 0) {
            options.frame_log = value;
        } else if (std::strcmp(key, "--width") == 0) {
            options.width = value;
        } else if (std::strcmp(key, "--height") == 0) {
            options.height = value;
        } else {
            return -1;
        }
    }

    // 必须指定 CSI；秒数上限已在整数解析中检查。
    // CHN0 输出宽度要求 8 对齐，高度要求偶数，且不超过 1920x1080。
    if (options.csi < 0 || options.csi > 2 ||
        options.seconds < 1 ||
        options.rounds < 1 || options.rounds > 100 ||
        options.frame_log > 1 ||
        options.width < 8 || options.width > 1920 ||
        options.width % 8 != 0 ||
        options.height < 2 || options.height > 1080 ||
        options.height % 2 != 0) {
        return -1;
    }

    return 0;
}

// 全局 VB 只初始化一次，各轮仅重建摄像头资源；任一步失败即返回错误。
int init_vb()
{
    // 沿用 D2：公共池配置为空，VICAP 按属性创建所需池。
    k_vb_config config{};
    config.max_pool_cnt = 64; // 缓冲池数量上限，不表示直接分配 64 帧。

    int ret = kd_mpi_vb_set_config(&config);
    if (ret != 0) {
        std::printf(
            "D3_ERROR op=vb_set_config ret=0x%08x\n",
            static_cast<unsigned int>(ret));
        return ret;
    }

    // 设置 JPEG 相关附加信息配置；这一步本身不进行 JPEG 编码。
    k_vb_supplement_config supplement{};
    supplement.supplement_config = VB_SUPPLEMENT_JPEG_MASK;

    ret = kd_mpi_vb_set_supplement_config(&supplement);
    if (ret != 0) {
        std::printf(
            "D3_ERROR op=vb_set_supplement ret=0x%08x\n",
            static_cast<unsigned int>(ret));
        return ret;
    }

    ret = kd_mpi_vb_init();

    std::printf(
        "D3_VB_INIT ret=0x%08x\n",
        static_cast<unsigned int>(ret));

    return ret;
}

// 完成一轮取帧、归还和统计；初始化、启动及关闭由 main 负责。
// camera 是实际设备对象，config 是期望输出，options 控制测试，round 用于日志。
int capture_round(
    CameraChannel& camera,
    const CameraConfig& config,
    const Options& options,
    int round)
{
    std::uint64_t start_us = 0;
    if (!monotonic_us(start_us)) {
        return -1;
    }

    // 窗口基准用于约每秒统计，本轮初始帧数用于整轮平均值。
    std::uint64_t now_us = start_us;
    std::uint64_t window_start_us = start_us;
    std::uint64_t window_start_frames = camera.stats().acquired;
    const std::uint64_t initial_frames = camera.stats().acquired;

    const std::uint64_t duration_us =
        static_cast<std::uint64_t>(options.seconds) * 1000000ULL;

    // 连续失败计数决定何时提前结束；累计失败计数决定整轮是否通过。
    int consecutive_failures = 0;
    int result = 0;
    bool clock_ok = true;

    while (!stop_requested) {
        if (!monotonic_us(now_us)) {
            clock_ok = false;
            result = -1;
            break;
        }

        if (now_us - start_us >= duration_us) {
            break;
        }

        // 这里只接收尺寸、格式和地址等描述信息，不复制整张图像像素。
        k_video_frame_info frame{};

        // 最多等待 1000 ms，主循环可定期检查退出标志。
        // 时长在取帧前检查，因此最后一次等待可能使实际耗时超过设定值。
        int ret = camera.get_frame(frame, 1000);

        if (ret != 0) {
            ++consecutive_failures;

            std::printf(
                "D3_GET_FAIL round=%d consecutive=%d ret=0x%08x\n",
                round,
                consecutive_failures,
                static_cast<unsigned int>(ret));

            // 不把所有非零返回值都叫 timeout。
            // 连续失败 5 次，结束测试并进入清理路径。
            if (consecutive_failures >= 5) {
                result = ret;
                break;
            }

            // 即使错误立即返回，也避免忙等。
            usleep(10000); // 单位为微秒，即休眠 10 ms。
        } else {
            consecutive_failures = 0;

            // 检查实际输出宽高和 YUV420 半平面格式，但仍先归还帧再报告不匹配。
            const bool layout_ok =
                frame.v_frame.width == config.output_width &&
                frame.v_frame.height == config.output_height &&
                frame.v_frame.pixel_format ==
                    PIXEL_FORMAT_YUV_SEMIPLANAR_420;

            // 先归还，再进行日志输出。
            // 后续只读取本地描述符中的数值，不访问像素地址。
            ret = camera.release_frame();
            if (ret != 0) {
                result = ret;
                break;
            }

            // init() 会重置统计，默认每轮只打印首帧；开启 frame_log 后逐帧打印。
            // seq 是应用成功取帧计数；stride 是行跨度，pool 是池编号，phys 是地址值。
            // 帧已归还，下面仅打印描述符数值，不可再通过其中地址访问像素。
            if (camera.stats().acquired == 1 || options.frame_log) {
                std::printf(
                    "D3_FRAME round=%d seq=%llu "
                    "size=%ux%u fmt=%d stride=[%u,%u,%u] "
                    "pool=%u phys=[0x%llx,0x%llx]\n",
                    round,
                    number(camera.stats().acquired),
                    frame.v_frame.width,
                    frame.v_frame.height,
                    static_cast<int>(frame.v_frame.pixel_format),
                    frame.v_frame.stride[0],
                    frame.v_frame.stride[1],
                    frame.v_frame.stride[2],
                    static_cast<unsigned int>(frame.pool_id),
                    number(frame.v_frame.phys_addr[0]),
                    number(frame.v_frame.phys_addr[1]));
            }

            if (!layout_ok) {
                std::printf(
                    "D3_ERROR op=frame_layout expected=%ux%u\n",
                    config.output_width,
                    config.output_height);
                result = -1;
                break;
            }
        }

        // 未提前 break 的成功和失败分支都会执行时间检查与摘要统计。
        if (!monotonic_us(now_us)) {
            clock_ok = false;
            result = -1;
            break;
        }

        const std::uint64_t window_us = now_us - window_start_us;

        if (window_us >= 1000000ULL) {
            const CameraStats& stats = camera.stats();

            // 按窗口实际时长计算应用取帧速率，不假设窗口恰好为一秒。
            const double fps =
                static_cast<double>(
                    stats.acquired - window_start_frames)
                * 1000000.0 / static_cast<double>(window_us);

            std::printf(
                "D3_FPS round=%d cam=%s dt_ms=%.1f fps=%.2f "
                "acquired=%llu released=%llu get_failed=%llu "
                "release_failed=%llu outstanding=%llu\n",
                round,
                config.name,
                window_us / 1000.0,
                fps,
                number(stats.acquired),
                number(stats.released),
                number(stats.get_failed),
                number(stats.release_failed),
                number(stats.outstanding()));

            // 开始下一个统计窗口；累计帧数不清零，只更新窗口基准。
            window_start_us = now_us;
            window_start_frames = stats.acquired;
        }
    }

    if (clock_ok && !monotonic_us(now_us)) {
        clock_ok = false;
        result = -1;
    }

    const CameraStats& stats = camera.stats();

    // 时间读取失败时使用 -1 表示指标无效，避免伪造数据。
    const double elapsed_s =
        clock_ok ? (now_us - start_us) / 1000000.0 : -1.0;

    // 整轮平均值只包含本函数的采集时间，不含摄像头初始化和关闭耗时。
    const double average_fps =
        elapsed_s > 0
        ? static_cast<double>(stats.acquired - initial_frames)
              / elapsed_s
        : -1.0;

    // attempts 为取帧尝试数，acquired/released 为成功取得/归还数。
    // outstanding = acquired - released，表示尚未成功归还的帧数。
    std::printf(
        "D3_SUMMARY round=%d elapsed_s=%.3f avg_fps=%.2f "
        "attempts=%llu acquired=%llu released=%llu "
        "get_failed=%llu release_failed=%llu outstanding=%llu "
        "interrupted=%d clock_ok=%d\n",
        round,
        elapsed_s,
        average_fps,
        number(stats.get_attempts),
        number(stats.acquired),
        number(stats.released),
        number(stats.get_failed),
        number(stats.release_failed),
        number(stats.outstanding()),
        stop_requested ? 1 : 0,
        clock_ok ? 1 : 0);

    // 有采集错误的测试不能被当成无错误测试。
    // 即使一次失败后恢复，也判本轮失败；连续失败 5 次仅是提前停止条件。
    // 一帧都没有取得同样算失败。
    if (stats.get_failed != 0 || stats.release_failed != 0 ||
        stats.acquired == initial_frames) {
        result = -1;
    }

    return result;
}

} // namespace

int main(int argc, char** argv)
{
    // 先解析参数；帮助请求返回 0，参数错误返回 1，均不会初始化硬件。
    Options options{};
    const int parsed = parse_options(argc, argv, options);

    if (parsed != 0) {
        usage(argv[0]);
        return parsed == 1 ? 0 : 1;
    }

    // Ctrl+C 仅设置退出标志，后续由统一清理路径处理设备资源。
    if (std::signal(SIGINT, handle_signal) == SIG_ERR) {
        std::printf("D3_ERROR op=signal errno=%d\n", errno);
        return 1;
    }

    // CSI 选择物理接口，DEV 选择 VICAP 设备，CameraChannel 内部固定使用 CHN0。
    // 未覆盖字段沿用头文件默认值，例如传感器 1080p@30、6 个缓冲。
    CameraConfig left{};
    left.name = "L";
    left.csi_index = static_cast<k_u32>(options.csi);
    left.dev_id = VICAP_DEV_ID_0;
    left.output_width = static_cast<k_u32>(options.width);
    left.output_height = static_cast<k_u32>(options.height);

    // 给右摄预留配置，实际 CSI 映射在 D4 确认。
    // D3 不创建或启动右摄通道。
    CameraConfig right = left;
    right.name = "R";
    right.dev_id = VICAP_DEV_ID_1;
    (void)right; // 显式标记当前未使用，避免编译器未使用变量警告。

    // VB 在全部轮次之间复用；CameraChannel 的生命周期需显式调用 close() 管理。
    if (init_vb() != 0) {
        return 1;
    }

    CameraChannel camera;

    int result = 0;
    bool cleanup_ok = true;
    int completed_rounds = 0;

    // 每轮依次初始化、启动、采集、关闭，用于验证同进程重复启停。
    for (int round = 1;
         round <= options.rounds && !stop_requested;
         ++round) {
        std::printf(
            "D3_ROUND_BEGIN round=%d seconds=%d frame_log=%d\n",
            round, options.seconds, options.frame_log);

        // 只有前一步成功才继续；init 会配置传感器、设备和通道并重置统计。
        int ret = camera.init(left);

        if (ret == 0) {
            ret = camera.start();
        }

        if (ret == 0) {
            ret = capture_round(camera, left, options, round);
        }

        // 无论运行成功、失败还是 Ctrl+C，都进入统一清理。
        // close 顺序为归还帧 -> 停流 -> 反初始化；其中一步失败即返回。
        const int close_ret = camera.close();

        std::printf(
            "D3_ROUND_END round=%d run_ret=0x%08x "
            "close_ret=0x%08x outstanding=%llu\n",
            round,
            static_cast<unsigned int>(ret),
            static_cast<unsigned int>(close_ret),
            number(camera.stats().outstanding()));

        // 清理失败意味着资源状态未确认，停止重试并跳过后面的全局 VB 销毁。
        if (close_ret != 0) {
            cleanup_ok = false;
            result = 1;
            break;
        }

        if (ret != 0) {
            result = 1;
            break;
        }

        // 被中断的轮次不计入完整完成轮数，即使采集和清理未报错。
        if (!stop_requested) {
            ++completed_rounds;
        }
    }

    // 摄像头清理成功后才能释放全局 VB；VB 退出失败也计入最终失败状态。
    if (cleanup_ok) {
        const int ret = kd_mpi_vb_exit();

        std::printf(
            "D3_VB_EXIT ret=0x%08x\n",
            static_cast<unsigned int>(ret));

        if (ret != 0) {
            result = 1;
        }
    } else {
        // 不确定仍有资源被占用时，不强行销毁全局 VB。
        // 这属于异常测试失败，不能继续开启下一轮。
        std::printf(
            "D3_CLEANUP_INCOMPLETE vb_exit_skipped=1 "
            "outstanding=%llu\n",
            number(camera.stats().outstanding()));
    }

    // 0 表示未记录失败，1 表示发生失败；Ctrl+C 本身不一定使返回值变为 1。
    // 因此判断测试是否完整执行，还需结合 completed_rounds 和 interrupted。
    std::printf(
        "D3_EXIT status=%d completed_rounds=%d "
        "requested_rounds=%d interrupted=%d\n",
        result,
        completed_rounds,
        options.rounds,
        stop_requested ? 1 : 0);

    return result;
}