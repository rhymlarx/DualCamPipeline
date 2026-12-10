// Match VICAP frames and exercise output backpressure with a delayed consumer.
#include "camera_channel.hpp"
#include "frame_meta.hpp"
#include "bounded_queue.hpp"
#include "stereo_frame_coordinator.hpp"
#include "pipeline_stats.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <pthread.h>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <sys/stat.h>
#include <unistd.h>
#include "k_vb_comm.h"
#include "mpi_vb_api.h"
#include "mpi_sys_api.h"
#include "mpi_sensor_api.h"

namespace {
static_assert(std::atomic<int>::is_always_lock_free);
std::atomic<int> stop_requested{0};
constexpr int max_threshold_ms = 33;
constexpr std::uint64_t pair_timeout_us = 100000;
constexpr std::uint64_t acceptance_pairs = 10000;
constexpr char frame_directory[] = "/sdcard/app/frames";
constexpr char pair_directory[] = "/sdcard/app/pairs";
struct Options {
    int seconds = 10;
    int rounds = 1;
    int threshold_ms = max_threshold_ms;
    int pair_target = 0;
    int consumer_delay_ms = 0;
    bool block_output = false;
    int save_pair = 0;
    int width = 1280;
    int height = 720;
    int frame_log = 0;
    int save_seq = 0; // 0 disables saving; otherwise save this successful frame per side.
    const char* tag = "baseline";
    int exp_us = 10000;
    int gain = 1; // Integer analog gain multiplier.
};
// One trace per side, reset at the beginning of every round.
struct CaptureTrace {
    bool has_last = false;
    FrameMeta last{};
    std::uint64_t samples = 0;
    std::uint64_t clock_errors = 0;
    std::uint64_t timestamp_backwards = 0;
    std::uint64_t seq_errors = 0;

};
unsigned long long number(std::uint64_t n)
{
    return static_cast<unsigned long long>(n);
}
void handle_signal(int) { stop_requested.store(1, std::memory_order_relaxed); }
int error(const char* op, int ret)
{
    std::printf("DUALCAM_ERROR op=%s ret=0x%08x\n", op, static_cast<unsigned>(ret));
    return ret;
}
bool monotonic_us(std::uint64_t& value)
{
    timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        error("clock_gettime", errno);
        return false;
    }
    value = static_cast<std::uint64_t>(ts.tv_sec) * 1000000ULL
          + static_cast<std::uint64_t>(ts.tv_nsec) / 1000ULL;
    return true;
}
bool measure_clock_cost()
{
    constexpr unsigned reads = 1000;
    timespec resolution{};
    if (clock_getres(CLOCK_MONOTONIC, &resolution) != 0) {
        error("clock_getres", errno);
        return false;
    }
    std::uint64_t first = 0, previous = 0, current = 0, max_gap = 0;
    if (!monotonic_us(first)) return false;
    previous = first;
    for (unsigned i = 0; i < reads; ++i) {
        if (!monotonic_us(current) || current < previous) return false;
        const auto gap = current - previous;
        if (gap > max_gap) max_gap = gap;
        previous = current;
    }
    // Includes loop overhead and scheduling; not a pure clock syscall benchmark.
    std::printf("DUALCAM_CLOCK reads=%u reported_resolution_ns=%llu "
                "clock_loop_avg_us=%.3f max_gap_us=%llu\n", reads,
                number(static_cast<std::uint64_t>(resolution.tv_sec) * 1000000000ULL +
                       static_cast<std::uint64_t>(resolution.tv_nsec)),
                (current - first) / static_cast<double>(reads), number(max_gap));
    return true;
}
void usage(const char* program)
{
    std::printf(
        "Usage: %s [options]\n"
        "  Fixed mapping: L=CSI0/DEV0/CHN0, R=CSI1/DEV1/CHN0; OFFLINE\n"
        "  Sensor input: 1920x1080@30; AE disabled, common manual exposure/gain; AWB enabled\n"
        "  --seconds N    seconds per round: 1..86400 (default 10)\n"
        "  --rounds N     full restart rounds: 1..100 (default 1)\n"
        "  --threshold-ms N  arrival-time limit: 1..33 ms (default 33)\n"
        "  --pairs N      stop at N pairs per round: 0..86400; 0=time only (default 0)\n"
        "                 --seconds is the time limit; missing a requested target fails\n"
        "  --consumer-delay-ms N  0..200 ms per pair (default 0)\n"
        "  --output-policy MODE  latest or block (default latest)\n"
        "  --save-pair N  save the Nth consumed pair under %s; 0=off (default 0)\n"
        "  --width N      output width: 8..1920, multiple of 8 (default 1280)\n"
        "  --height N     output height: 2..1080, even (default 720)\n"
        "  --frame-log N  0=first frame only, 1=every frame (default 0)\n"
        "  --save-seq N   save one frame per side at seq N; 0=off (default 0)\n"
        "  --tag NAME     file label: 1..32 letters/digits/underscores (default baseline)\n"
        "  --exp-us N     common exposure: 1..33333 us (default 10000)\n"
        "  --gain N       common analog gain: integer 1..64 (default 1)\n"
        "  Frame images: %s/TAG_roundN_L/R_seqN.yuv420sp and .pgm\n"
        "  --help         show help without initializing hardware\n",
        program, pair_directory, frame_directory);
}
int parse_options(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i) {
        const char* key = argv[i];
        if (std::strcmp(key, "--help") == 0) return 1;
        if (++i >= argc) return -1;
        if (std::strcmp(key, "--output-policy") == 0) {
            if (std::strcmp(argv[i], "block") == 0) o.block_output = true;
            else if (std::strcmp(argv[i], "latest") == 0) o.block_output = false;
            else return -1;
            continue;
        }
        if (std::strcmp(key, "--tag") == 0) {
            const auto length = std::strlen(argv[i]);
            if (!length || length > 32) return -1;
            for (const char* c = argv[i]; *c; ++c)
                if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') ||
                      (*c >= '0' && *c <= '9') || *c == '_')) return -1;
            o.tag = argv[i];
            continue;
        }
        if (argv[i][0] < '0' || argv[i][0] > '9') return -1;
        errno = 0;
        char* end = nullptr;
        const long value = std::strtol(argv[i], &end, 10);
        if (errno || *end || value < 0 || value > 86400) return -1;
        if (std::strcmp(key, "--seconds") == 0) o.seconds = value;
        else if (std::strcmp(key, "--rounds") == 0) o.rounds = value;
        else if (std::strcmp(key, "--threshold-ms") == 0) o.threshold_ms = value;
        else if (std::strcmp(key, "--pairs") == 0) o.pair_target = value;
        else if (std::strcmp(key, "--consumer-delay-ms") == 0) o.consumer_delay_ms = value;
        else if (std::strcmp(key, "--save-pair") == 0) o.save_pair = value;
        else if (std::strcmp(key, "--width") == 0) o.width = value;
        else if (std::strcmp(key, "--height") == 0) o.height = value;
        else if (std::strcmp(key, "--frame-log") == 0) o.frame_log = value;
        else if (std::strcmp(key, "--save-seq") == 0) o.save_seq = value;
        else if (std::strcmp(key, "--exp-us") == 0) o.exp_us = value;
        else if (std::strcmp(key, "--gain") == 0) o.gain = value;
        else return -1;
    }
    if (o.seconds < 1 || o.rounds < 1 || o.rounds > 100 || o.frame_log > 1 ||
        o.consumer_delay_ms > 200 || o.threshold_ms < 1 || o.threshold_ms > max_threshold_ms ||
        o.width < 8 || o.width > 1920 || o.width % 8 ||
        o.height < 2 || o.height > 1080 || o.height % 2 ||
        o.exp_us < 1 || o.exp_us > 33333 || o.gain < 1 || o.gain > 64) return -1;
    return 0;
}
int init_vb()
{
    // VICAP creates its own pools from the configured attributes.
    k_vb_config config{};
    config.max_pool_cnt = 64;
    int ret = kd_mpi_vb_set_config(&config);
    if (ret) return error("vb_set_config", ret);
    k_vb_supplement_config supplement{};
    supplement.supplement_config = VB_SUPPLEMENT_JPEG_MASK;
    ret = kd_mpi_vb_set_supplement_config(&supplement);
    if (ret) return error("vb_set_supplement", ret);
    ret = kd_mpi_vb_init();
    std::printf("DUALCAM_VB_INIT ret=0x%08x\n", static_cast<unsigned>(ret));
    return ret;
}


// The fd belongs to VICAP; do not close it separately. Apply after stream start,
// as in sample_vicap_sensor. Readback is the driver's quantized value.
int set_manual_sensor(const CameraConfig& c, const Options& o)
{
    k_vicap_sensor_attr attr{};
    attr.dev_num = c.dev_id;
    int ret = kd_mpi_vicap_get_sensor_fd(&attr);
    k_sensor_exposure_time_range exposure_range{};
    k_sensor_gain_info gain_range{};
    if (!ret) ret = kd_mpi_sensor_get_exposure_time_range(attr.sensor_fd, &exposure_range);
    if (!ret) ret = kd_mpi_sensor_get_gain_range(attr.sensor_fd, &gain_range);
    if (!ret && (o.exp_us < exposure_range.min_intg_time_us ||
                 o.exp_us > exposure_range.max_intg_time_us ||
                 o.gain < gain_range.min || o.gain > gain_range.max)) ret = -1;
    k_sensor_intg_time exposure{};
    exposure.intg_time[0] = o.exp_us / 1000000.0f;
    k_sensor_gain gain{};
    gain.gain[0] = static_cast<float>(o.gain);
    if (!ret) ret = kd_mpi_sensor_intg_time_set(attr.sensor_fd, exposure);
    if (!ret) ret = kd_mpi_sensor_again_set(attr.sensor_fd, gain);
    if (!ret) ret = kd_mpi_sensor_intg_time_get(attr.sensor_fd, &exposure);
    if (!ret) ret = kd_mpi_sensor_again_get(attr.sensor_fd, &gain);
    std::printf("DUALCAM_SENSOR_MANUAL cam=%s requested_exp_us=%d requested_again=%d "
                "readback_exp_us=%.1f readback_again=%.3f ret=0x%08x\n",
                c.name, o.exp_us, o.gain, exposure.intg_time[0] * 1000000.0,
                static_cast<double>(gain.gain[0]), static_cast<unsigned>(ret));
    return ret;
}

void remove_saved_frame(const char* base)
{
    char path[176];
    std::snprintf(path, sizeof(path), "%s.yuv420sp", base);
    std::remove(path);
    std::snprintf(path, sizeof(path), "%s.pgm", base);
    std::remove(path);
}

bool prepare_directory(const char* path)
{
    if (mkdir(path, 0777) != 0 && errno != EEXIST) {
        error("mkdir", errno);
        return false;
    }
    struct stat info{};
    if (stat(path, &info) != 0 || !S_ISDIR(info.st_mode)) {
        error("save_directory", -1);
        return false;
    }
    return true;
}

// Save packed YUV420SP plus a viewable grayscale PGM, without a full-frame copy.
// The caller still owns the frame and must release it even when saving fails.
int save_frame(const k_video_frame_info& frame, const CameraConfig& c,
               const char* base, std::uint64_t seq)
{
    const auto& v = frame.v_frame;
    const k_u32 rows[2] = {v.height, v.height / 2};
    k_u32 sizes[2]{};
    if (!v.width || !v.height || v.width % 2 || v.height % 2 ||
        v.pixel_format != PIXEL_FORMAT_YUV_SEMIPLANAR_420 ||
        v.phys_addr[0] == v.phys_addr[1]) return error("save_layout", -1);
    for (int i = 0; i < 2; ++i) {
        if (!v.phys_addr[i] || v.stride[i] < v.width ||
            v.stride[i] > UINT32_MAX / rows[i]) return error("save_layout", -1);
        sizes[i] = v.stride[i] * rows[i];
    }
    char path[176];
    std::snprintf(path, sizeof(path), "%s.yuv420sp", base);
    FILE* raw = std::fopen(path, "wb");
    std::snprintf(path, sizeof(path), "%s.pgm", base);
    FILE* pgm = raw ? std::fopen(path, "wb") : nullptr;
    int ret = raw && pgm ? 0 : -1;
    if (!ret && std::fprintf(pgm, "P5\n%u %u\n255\n", v.width, v.height) < 0) ret = -1;
    for (int i = 0; i < 2 && !ret; ++i) {
        auto* data = static_cast<unsigned char*>(kd_mpi_sys_mmap(v.phys_addr[i], sizes[i]));
        if (!data || data == reinterpret_cast<unsigned char*>(-1)) { ret = -1; break; }
        for (k_u32 row = 0; row < rows[i] && !ret; ++row) {
            const auto* pixels = data + static_cast<std::size_t>(row) * v.stride[i];
            if (std::fwrite(pixels, 1, v.width, raw) != v.width ||
                (i == 0 && std::fwrite(pixels, 1, v.width, pgm) != v.width)) ret = -1;
        }
        const int unmap_ret = kd_mpi_sys_munmap(data, sizes[i]);
        if (unmap_ret) ret = error("save_munmap", unmap_ret);
    }
    if (raw && std::fclose(raw) != 0) ret = -1;
    if (pgm && std::fclose(pgm) != 0) ret = -1;
    // Never leave a partial image looking like a successful capture.
    if (ret) remove_saved_frame(base);
    std::printf("DUALCAM_IMAGE_SAVE cam=%s seq=%llu base=%s raw_bytes=%llu ret=0x%08x\n",
                c.name, number(seq), base,
                number(static_cast<std::uint64_t>(v.width) * v.height * 3 / 2),
                static_cast<unsigned>(ret));
    return ret;
}

struct CapturedFrame {
    FrameRef ref;
    FrameMeta meta;
};

// Successful acquisition arms the lease before any validation or image saving.
int capture_one(CameraChannel& camera, const CameraConfig& config,
                const Options& o, int round, int& consecutive_failures, bool& saved,
                CaptureTrace& trace, CapturedFrame& captured, PipelineStats& pipeline_stats)
{
    std::uint64_t t_before = 0, t_after = 0;
    if (!monotonic_us(t_before)) {
        ++trace.clock_errors;
        std::printf("DUALCAM_ERROR round=%d cam=%s op=clock_before seq=none last_seq=%llu\n",
                    round, config.name, number(camera.stats().acquired));
        return -1; // No successful get, so no newly held frame.
    }
    int ret = camera.get_frame(captured.ref, 1000);
    const bool after_clock_ok = monotonic_us(t_after); // Before checks, logs or saving.
    if (!after_clock_ok) {
        ++trace.clock_errors;
        std::printf("DUALCAM_ERROR round=%d cam=%s op=clock_after seq_valid=%d seq=%llu ret_get=0x%08x\n",
                    round, config.name, ret == 0 ? 1 : 0, number(camera.stats().acquired),
                    static_cast<unsigned>(ret));
    }
    if (ret) {
        const auto stats = camera.stats();
        if (stats.release_failed) return ret;
        ++consecutive_failures;
        const auto failures = stats.get_failed;
        if (failures <= 5 || failures % 30 == 0 || consecutive_failures >= 5) {
            std::printf("DUALCAM_GET_FAIL round=%d cam=%s seq=none last_seq=%llu attempt=%llu "
                        "consecutive=%d total=%llu ret=0x%08x\n", round, config.name,
                        number(stats.acquired), number(stats.get_attempts),
                        consecutive_failures, number(failures), static_cast<unsigned>(ret));
        }
        if (!after_clock_ok || consecutive_failures >= 5) return ret;
        usleep(10000); // Avoid busy retry if the SDK returns immediately.
        return 0;     // The cumulative error still fails the round's final result.
    }
    consecutive_failures = 0;
    const auto& frame = captured.ref.frame();
    const auto& v = frame.v_frame;
    FrameMeta meta{};
    meta.camera_id = config.dev_id == VICAP_DEV_ID_0 ? CameraId::Left : CameraId::Right;
    meta.round = static_cast<std::uint32_t>(round);
    meta.csi_index = config.csi_index;
    meta.dev_id = static_cast<std::uint32_t>(config.dev_id);
    meta.chn_id = VICAP_CHN_ID_0;
    meta.seq = camera.stats().acquired; // Each CameraChannel has its own counter.
    meta.arrival_us = t_after;
    meta.width = v.width;
    meta.height = v.height;
    meta.pixel_format = v.pixel_format;
    for (int p = 0; p < 3; ++p) meta.stride[p] = v.stride[p];
    meta.pool_id = frame.pool_id;

    int meta_ret = after_clock_ok ? 0 : -1;
    std::uint64_t get_call_us = 0;
    if (after_clock_ok) {
        if (t_after < t_before || (trace.has_last && t_after < trace.last.arrival_us)) {
            ++trace.timestamp_backwards;
            meta_ret = -1;
            std::printf("DUALCAM_ERROR round=%d cam=%s op=timestamp_backwards seq=%llu "
                        "before_us=%llu arrival_us=%llu previous_us=%llu\n",
                        round, config.name, number(meta.seq), number(t_before),
                        number(t_after), number(trace.last.arrival_us));
        } else {
            get_call_us = t_after - t_before;
            ++trace.samples;
            pipeline_stats.record(
                config.dev_id == VICAP_DEV_ID_0 ? PipelineStage::GetLeft : PipelineStage::GetRight,
                get_call_us);
        }
        if (meta.seq != (trace.has_last ? trace.last.seq + 1 : 1)) {
            ++trace.seq_errors;
            meta_ret = -1;
            std::printf("DUALCAM_ERROR round=%d cam=%s op=sequence seq=%llu previous_seq=%llu\n",
                        round, config.name, number(meta.seq), number(trace.last.seq));
        }
        trace.last = meta;
        trace.has_last = true;
    }
    const bool layout_ok = meta.width == config.output_width &&
        meta.height == config.output_height &&
        meta.pixel_format == PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    int save_ret = 0;
    if (!meta_ret && layout_ok && o.save_seq && meta.seq == static_cast<unsigned>(o.save_seq)) {
        char base[160];
        std::snprintf(base, sizeof(base), "%s/%s_round%d_%s_seq%06llu",
                      frame_directory, o.tag, round, config.name, number(meta.seq));
        save_ret = save_frame(frame, config, base, meta.seq);
        saved = save_ret == 0;
    }
    if (meta_ret) return meta_ret;
    if (save_ret) {
        std::printf("DUALCAM_ERROR round=%d cam=%s op=save seq=%llu ret=0x%08x\n",
                    round, config.name, number(meta.seq), static_cast<unsigned>(save_ret));
        return save_ret;
    }
    if (meta.seq == 1 || o.frame_log || !layout_ok) {
        std::printf("DUALCAM_FRAME round=%u cam=%s csi=%u dev=%u chn=%u seq=%llu "
                    "arrival_us=%llu get_call_us=%llu width=%u height=%u fmt=%d "
                    "stride0=%u stride1=%u stride2=%u pool=%u\n",
                    meta.round, config.name, meta.csi_index, meta.dev_id, meta.chn_id,
                    number(meta.seq), number(meta.arrival_us), number(get_call_us),
                    meta.width, meta.height, static_cast<int>(meta.pixel_format),
                    meta.stride[0], meta.stride[1], meta.stride[2], meta.pool_id);
    }
    if (!layout_ok) {
        std::printf("DUALCAM_ERROR round=%d cam=%s op=frame_layout seq=%llu expected=%ux%u\n",
                    round, config.name, number(meta.seq), config.output_width, config.output_height);
        return -1;
    }
    captured.meta = meta;
    return 0;
}

using namespace std::chrono_literals;
constexpr std::size_t input_capacity = 4;
constexpr std::size_t output_capacity = 2;
using Coordinator = StereoFrameCoordinator<CapturedFrame>;
using CapturedPair = StereoPair<CapturedFrame>;

// Per side: input, pending matches, output, and one lease each in the three
// stages. Reserve three additional output buffers for VICAP/ISP.
constexpr auto output_buffer_count =
    input_capacity + Coordinator::capacity + output_capacity + 3 + 3;
constexpr std::size_t task_stack_bytes = 64 * 1024;

struct RoundTasks {
    CameraChannel (&cameras)[2];
    const CameraConfig (&configs)[2];
    const Options& options;
    int round;
    std::uint64_t start_us;
    BoundedQueue<CapturedFrame, input_capacity> input[2]{};
    BoundedQueue<CapturedPair, output_capacity> output{};
    CaptureTrace traces[2]{};
    bool saved[2]{};
    std::atomic<int> result{0};
    PipelineStats stats{};
    std::uint64_t clock_drops[2]{};
    bool pair_saved = false;
    bool duration_complete = false;
    bool monitor_clock_ok = true;

    // Camera and queue snapshots are read separately, without nested locks.
    // During execution they are approximate across modules; after join they are stable.
    PipelineSnapshot snapshot() const
    {
        auto value = stats.snapshot();
        for (int i = 0; i < 2; ++i) {
            value.cameras[i] = cameras[i].stats();
            value.inputs[i] = input[i].stats();
        }
        value.output = output.stats();
        return value;
    }

    void stop(int ret = 0)
    {
        if (ret) {
            int expected = 0;
            result.compare_exchange_strong(expected, ret);
        }
        input[0].close();
        input[1].close();
    }
};

struct CaptureArgs {
    RoundTasks& tasks;
    int side;
};

void* capture_task(void* arg)
{
    const auto& a = *static_cast<CaptureArgs*>(arg);
    auto& t = a.tasks;
    const int i = a.side;
    auto& input = t.input[i];
    int consecutive_failures = 0;
    while (!input.stats().closed) {
        CapturedFrame frame{};
        const int ret = capture_one(t.cameras[i], t.configs[i], t.options, t.round,
                                    consecutive_failures, t.saved[i], t.traces[i], frame, t.stats);
        if (ret) {
            t.stop(ret);
            break;
        }
        if (!frame.ref) continue;
        const auto arrival = frame.meta.arrival_us;
        // Copy the timestamp before moving the lease. On failure it remains local.
        const auto status = input.push(std::move(frame), 10ms);
        if (status == QueueResult::Ok) {
            std::uint64_t enqueued = 0;
            if (!monotonic_us(enqueued) || enqueued < arrival) {
                ++t.traces[i].clock_errors;
                t.stop(error("enqueue_clock", -1));
                break;
            }
            // Includes metadata work and waiting inside push; endpoint is push's return.
            t.stats.record(i == 0 ? PipelineStage::EnqueueLeft : PipelineStage::EnqueueRight,
                           enqueued - arrival);
        }
        if (status == QueueResult::Closed) break;
    }
    std::uint64_t finished = 0;
    if (monotonic_us(finished) && finished >= t.start_us) {
        t.stats.finish_capture(i, finished - t.start_us);
    } else {
        ++t.traces[i].clock_errors;
        t.stop(error("capture_end_clock", -1));
    }
    std::printf("DUALCAM_TASK_EXIT round=%d task=%sCaptureTask\n",
                t.round, i == 0 ? "Left" : "Right");
    return nullptr;
}

void* coordinator_task(void* arg)
{
    auto& t = *static_cast<RoundTasks*>(arg);
    Coordinator coordinator(t.options.threshold_ms * 1000ULL, pair_timeout_us);
    bool closed[2]{};
    auto now = t.start_us;
    auto refresh_clock = [&] {
        std::uint64_t current = 0;
        if (monotonic_us(current) && current >= now) {
            now = current;
            return true;
        }
        t.stop(error("coordinator_clock", -1));
        return false;
    };

    // Give both inputs a turn. A short blocking wait allows the other input
    // and timeout processing to make progress even when one camera goes quiet.
    while (!closed[0] || !closed[1]) {
        for (int i = 0; i < 2; ++i) {
            if (closed[i]) continue;
            CapturedFrame frame{};
            const auto status = t.input[i].pop(frame, 2ms);
            if (status == QueueResult::Closed) {
                closed[i] = true;
                continue;
            }
            if (!refresh_clock()) {
                if (status == QueueResult::Ok) ++t.clock_drops[i];
                continue;
            }
            if (status == QueueResult::Timeout) {
                coordinator.expire(now);
                t.stats.update_pairing(coordinator.stats());
                continue;
            }
            const auto side = i == 0 ? StereoSide::Left : StereoSide::Right;
            const auto arrival_us = frame.meta.arrival_us;
            auto pair = coordinator.submit(side, arrival_us, std::move(frame), now);
            t.stats.update_pairing(coordinator.stats());
            if (!pair) continue;

            t.stats.record(PipelineStage::PairDelta, pair->delta_us);
            // Two samples per pair, one for each camera's arrival-to-pair interval.
            t.stats.record(PipelineStage::PairWait, now - pair->left_us);
            t.stats.record(PipelineStage::PairWait, now - pair->right_us);
            if (t.options.block_output)
                t.output.push(std::move(*pair));
            else
                t.output.push_drop_oldest(std::move(*pair));
            if (t.options.pair_target &&
                coordinator.stats().paired == static_cast<unsigned>(t.options.pair_target))
                t.stop(); // Reject new pushes, then drain already accepted input.
        }
    }
    if (refresh_clock()) coordinator.expire(now);
    coordinator.close(now);
    t.stats.update_pairing(coordinator.stats());
    t.output.close();
    return nullptr;
}

int save_pair(const CapturedPair& pair, const RoundTasks& t, std::uint64_t pair_id)
{
    const CapturedFrame* frames[]{&pair.left, &pair.right};
    char bases[2][160];
    for (int i = 0; i < 2; ++i) {
        std::snprintf(bases[i], sizeof(bases[i]), "%s/%s_round%d_pair%06llu_dt%lluus_%s",
                      pair_directory, t.options.tag, t.round, number(pair_id),
                      number(pair.delta_us), t.configs[i].name);
    }

    for (int i = 0; i < 2; ++i) {
        const auto& frame = *frames[i];
        const int ret = save_frame(frame.ref.frame(), t.configs[i], bases[i], frame.meta.seq);
        if (ret) {
            remove_saved_frame(bases[0]);
            remove_saved_frame(bases[1]);
            return ret;
        }
    }
    return 0;
}

void* mock_consumer_task(void* arg)
{
    auto& t = *static_cast<RoundTasks*>(arg);
    std::uint64_t consumed = 0;
    for (;;) {
        CapturedPair pair{};
        if (t.output.pop(pair) != QueueResult::Ok) break;
        // Age at processing start, measured from the older frame's arrival.
        const auto arrival = std::min(pair.left_us, pair.right_us);
        std::uint64_t now = 0;
        const bool age_ok = monotonic_us(now) && now >= arrival && now >= pair.paired_us;
        if (!age_ok) t.stop(error("consumer_clock", -1));

        const auto consumed_id = consumed + 1;
        if (consumed_id == 1)
            std::printf("DUALCAM_FIRST_PAIR round=%d left_seq=%llu right_seq=%llu delta_us=%llu\n",
                        t.round, number(pair.left.meta.seq), number(pair.right.meta.seq),
                        number(pair.delta_us));
        if (t.options.save_pair && consumed_id == static_cast<unsigned>(t.options.save_pair)) {
            const int ret = save_pair(pair, t, consumed_id);
            t.pair_saved = ret == 0;
            if (ret) t.stop(error("save_pair", ret));
        }

        // Keep both leases during the simulated processing, as a real algorithm would.
        timespec delay{0, t.options.consumer_delay_ms * 1000000L};
        while (delay.tv_nsec != 0 && nanosleep(&delay, &delay) != 0) {
            if (errno == EINTR) continue;
            t.stop(error("consumer_delay", errno));
            break;
        }
        ++consumed;
        t.stats.complete_consume();
        if (age_ok) {
            t.stats.record(PipelineStage::Age, now - arrival);
            t.stats.record(PipelineStage::OutputWait, now - pair.paired_us);
        }
    }
    std::printf("DUALCAM_TASK_EXIT round=%d task=MockConsumerTask consumed=%llu\n",
                t.round, number(consumed));
    return nullptr;
}

void* monitor_task(void* arg)
{
    auto& t = *static_cast<RoundTasks*>(arg);
    const auto duration_us = static_cast<std::uint64_t>(t.options.seconds) * 1000000ULL;
    auto previous_us = t.start_us;
    auto window_start = t.start_us;
    std::uint64_t previous_frames[2]{};
    // A bounded sleep observes SIGINT safely. Queue closure wakes this wait early.
    do {
        if (stop_requested.load(std::memory_order_relaxed)) {
            t.stop();
            break;
        }
        std::uint64_t now = 0;
        if (!monotonic_us(now) || now < previous_us) {
            t.monitor_clock_ok = false;
            error("monitor_clock", -1);
            t.stop(-1);
            break;
        }
        previous_us = now;
        const auto dt = now - window_start;
        if (dt >= 5000000ULL) {
            double fps[2]{};
            const auto snapshot = t.snapshot();
            for (int i = 0; i < 2; ++i) {
                const auto frames = snapshot.cameras[i].acquired;
                fps[i] = (frames - previous_frames[i]) * 1000000.0 / dt;
                previous_frames[i] = frames;
            }
            PipelineStats::print_summary(t.round, false, (now - t.start_us) / 1000000.0,
                                         fps, snapshot);
            window_start = now;
        }
        if (now - t.start_us >= duration_us) {
            t.duration_complete = true;
            t.stop();
            break;
        }
    } while (!t.input[0].wait_closed_for(100ms));
    std::printf("DUALCAM_TASK_EXIT round=%d task=MonitorTask\n", t.round);
    return nullptr;
}

int capture_round(CameraChannel (&cameras)[2], const CameraConfig (&configs)[2],
                  const Options& o, int round, bool& run_complete)
{
    std::uint64_t start = 0;
    if (!monotonic_us(start)) return -1;
    RoundTasks t{cameras, configs, o, round, start};
    CaptureArgs capture_args[]{{t, 0}, {t, 1}};
    // Start downstream first, so a producer always has a consumer.
    struct Task {
        const char* name;
        void* (*entry)(void*);
        void* arg;
        pthread_t thread{};
    } tasks[]{
        {"MockConsumerTask", mock_consumer_task, &t},
        {"CoordinatorTask", coordinator_task, &t},
        {"LeftCaptureTask", capture_task, &capture_args[0]},
        {"RightCaptureTask", capture_task, &capture_args[1]},
        {"MonitorTask", monitor_task, &t},
    };
    pthread_attr_t attrs;
    int ret = pthread_attr_init(&attrs);
    std::size_t started = 0;
    if (ret == 0) {
        ret = pthread_attr_setstacksize(&attrs, task_stack_bytes);
        for (; !ret && started < sizeof(tasks) / sizeof(tasks[0]); ++started) {
            auto& task = tasks[started];
            ret = pthread_create(&task.thread, &attrs, task.entry, task.arg);
            if (ret) {
                std::printf("DUALCAM_TASK_START_ERROR round=%d task=%s ret=%d\n", round, task.name, ret);
                break;
            }
            std::printf("DUALCAM_TASK_START round=%d task=%s priority=inherit stack_bytes=%zu\n",
                        round, task.name, task_stack_bytes);
        }
        pthread_attr_destroy(&attrs);
    }
    if (ret) {
        t.stop(error("task_start", ret));
        if (started < 2) t.output.close(); // No coordinator owns the output queue.
    }

    // Join upstream first. No camera or queue may be destroyed while a worker uses it.
    constexpr std::size_t join_order[]{2, 3, 1, 0, 4};
    for (const auto i : join_order) {
        if (i >= started) continue;
        const int join_ret = pthread_join(tasks[i].thread, nullptr);
        if (join_ret) {
            error("pthread_join", join_ret);
            std::abort();
        }
        std::printf("DUALCAM_TASK_JOIN round=%d task=%s\n", round, tasks[i].name);
    }

    std::uint64_t end = 0;
    const bool clock_ok = monotonic_us(end) && end >= start && t.monitor_clock_ok &&
        !t.traces[0].clock_errors && !t.traces[1].clock_errors &&
        !t.traces[0].timestamp_backwards && !t.traces[1].timestamp_backwards;
    const double elapsed = clock_ok ? (end - start) / 1000000.0 : -1.0;
    const auto snapshot = t.snapshot();
    const auto& delta = snapshot.stage(PipelineStage::PairDelta);
    const auto& age = snapshot.stage(PipelineStage::Age);
    const auto paired = snapshot.pairing.paired;
    const bool target_reached = o.pair_target && paired >= static_cast<unsigned>(o.pair_target);
    run_complete = t.duration_complete || target_reached;
    int result = t.result.load();
    const auto& output = snapshot.output;
    bool drained = output.closed && output.depth == 0 && paired == output.pushed &&
        output.pushed == output.popped + output.dropped_oldest &&
        output.popped == snapshot.consumed;
    const auto acquired = std::max(snapshot.cameras[0].acquired, snapshot.cameras[1].acquired);
    bool fps_ok = true;
    double fps_by_side[2]{};
    for (int i = 0; i < 2; ++i) {
        const auto& input = snapshot.inputs[i];
        const auto& s = snapshot.cameras[i];
        const auto& get_time = snapshot.stage(
            i == 0 ? PipelineStage::GetLeft : PipelineStage::GetRight);
        const auto& trace = t.traces[i];
        // Consumer draining can continue after acquisition has stopped.
        // Keep that shutdown time out of the per-camera acquisition rate.
        const double capture_s = snapshot.capture_elapsed_us[i] / 1000000.0;
        const double fps = clock_ok && capture_s > 0 ? s.acquired / capture_s : -1.0;
        const auto dropped = i == 0 ? snapshot.pairing.left_dropped : snapshot.pairing.right_dropped;
        fps_by_side[i] = fps;
        fps_ok = fps_ok && fps >= 28.0;
        drained = drained && input.closed && input.depth == 0 &&
            input.pushed == input.popped && input.popped == paired + dropped + t.clock_drops[i];
        std::printf("DUALCAM_CAPTURE_SUMMARY round=%d cam=%s elapsed_s=%.3f avg_fps=%.2f fps_ge_28=%d "
                    "attempts=%llu acquired=%llu released=%llu get_failed=%llu release_failed=%llu "
                    "outstanding=%llu last_seq=%llu last_arrival_us=%llu get_samples=%llu "
                    "get_call_avg_us=%.2f get_call_max_us=%llu clock_ok=%d clock_errors=%llu "
                    "timestamp_backwards=%llu seq_errors=%llu queued=%llu drops_full=%llu "
                    "peak=%zu unmatched=%llu peak_held=%llu duplicate_releases=%llu leaks=%llu\n", round, configs[i].name, elapsed, fps, fps >= 28.0,
                    number(s.get_attempts), number(s.acquired), number(s.released), number(s.get_failed),
                    number(s.release_failed), number(s.outstanding()), number(trace.last.seq),
                    number(trace.last.arrival_us), number(trace.samples), get_time.average_us(),
                    number(get_time.max_us), clock_ok, number(trace.clock_errors),
                    number(trace.timestamp_backwards), number(trace.seq_errors), number(input.pushed),
                    number(input.push_timeouts), input.peak, number(dropped + t.clock_drops[i]),
                    number(s.peak_held), number(s.duplicate_releases), number(s.outstanding()));
        if (o.save_seq)
            std::printf("DUALCAM_FRAME_SAVE_SUMMARY cam=%s requested_seq=%d saved=%d\n",
                        configs[i].name, o.save_seq, t.saved[i]);
        if (!result && (s.get_failed || s.release_failed || s.outstanding() || s.duplicate_releases ||
                        trace.seq_errors || trace.samples != s.acquired || trace.last.seq != s.acquired ||
                        (run_complete && (!s.acquired || (o.save_seq && !t.saved[i]))))) result = -1;
    }
    if (!result && (!clock_ok || !drained || (run_complete &&
                   (!paired || (o.pair_target && !target_reached) ||
                    (o.save_pair && !t.pair_saved))))) result = -1;

    const auto rate = acquired ? paired * 100.0 / acquired : 0.0;
    const auto average_us = delta.average_us();
    const auto p95_us = delta.percentile_upper_us(95);
    const int p95_ms = p95_us < 0 ? -1 : static_cast<int>((p95_us + 999) / 1000);
    const bool quality_pass = !result && run_complete && !stop_requested && !o.save_pair &&
        !o.save_seq && !o.frame_log && paired >= acceptance_pairs && fps_ok &&
        rate >= 95.0 && average_us <= 8000.0 && p95_ms >= 0 && p95_ms <= 16 &&
        delta.max_us <= 33000;
    std::printf("DUALCAM_PAIR_SUMMARY round=%d pairs=%llu target=%d target_reached=%d "
                "threshold_ms=%d rate_pct=%.2f delta_avg_us=%.2f delta_p95_upper_ms=%d "
                "delta_max_us=%llu drop_l=%llu drop_r=%llu timed_out=%llu max_wait_us=%llu "
                "consumed=%llu peak_out=%zu drained=%d duration_complete=%d saved_pair=%d quality_pass=%d\n",
                round, number(paired), o.pair_target, target_reached, o.threshold_ms, rate,
                average_us, p95_ms, number(delta.max_us), number(snapshot.pairing.left_dropped),
                number(snapshot.pairing.right_dropped), number(snapshot.pairing.timed_out),
                number(snapshot.pairing.max_wait_us), number(snapshot.consumed), output.peak, drained,
                t.duration_complete, t.pair_saved, quality_pass);

    const auto consumed = snapshot.consumed;
    const auto& left = snapshot.cameras[0];
    const auto& right = snapshot.cameras[1];
    const double average_age_us = age.average_us();
    std::printf("DUALCAM_CONSUMER_SUMMARY round=%d policy=%s delay_ms=%d produced=%llu consumed=%llu "
                "dropped_out=%llu peak_out=%zu/%zu age_avg_us=%.2f age_max_us=%llu "
                "get_failed_l=%llu get_failed_r=%llu release_failed_l=%llu release_failed_r=%llu "
                "peak_held_l=%llu peak_held_r=%llu outstanding_l=%llu outstanding_r=%llu drained=%d\n",
                round, o.block_output ? "block" : "latest", o.consumer_delay_ms,
                number(output.pushed), number(consumed), number(output.dropped_oldest),
                output.peak, output_capacity,
                average_age_us,
                number(age.max_us), number(left.get_failed), number(right.get_failed),
                number(left.release_failed), number(right.release_failed),
                number(left.peak_held), number(right.peak_held),
                number(left.outstanding()), number(right.outstanding()), drained);
    PipelineStats::print_summary(round, true, elapsed, fps_by_side, snapshot);
    PipelineStats::print_latency(round, snapshot);
    return result;
}

// Finish each phase for BOTH devices before the next phase. Never short-circuit
// the healthy camera's cleanup just because the other camera failed.
bool cleanup(CameraChannel (&cameras)[2], const CameraConfig (&configs)[2], int round)
{
    int stopped[2]{}, deinitialized[2]{};
    for (int i = 1; i >= 0; --i) stopped[i] = cameras[i].stop();
    for (int i = 1; i >= 0; --i)
        deinitialized[i] = stopped[i] == 0 ? cameras[i].deinit() : -1;
    bool ok = true;
    for (int i = 0; i < 2; ++i) {
        const auto outstanding = cameras[i].stats().outstanding();
        std::printf("DUALCAM_CLEANUP round=%d cam=%s stop_ret=0x%08x "
                    "deinit_ret=0x%08x outstanding=%llu\n",
                    round, configs[i].name, static_cast<unsigned>(stopped[i]),
                    static_cast<unsigned>(deinitialized[i]), number(outstanding));
        if (stopped[i] || deinitialized[i] || outstanding) ok = false;
    }
    return ok;
}
} // namespace

int main(int argc, char** argv)
{
    Options options{};
    const int parsed = parse_options(argc, argv, options);
    if (parsed) {
        usage(argv[0]);
        return parsed == 1 ? 0 : 1;
    }
    if (std::signal(SIGINT, handle_signal) == SIG_ERR) {
        error("signal", errno);
        return 1;
    }
    CameraConfig configs[2]{};
    auto& left = configs[0];
    left.name = "L";
    left.csi_index = 0;
    left.dev_id = VICAP_DEV_ID_0;
    left.output_width = options.width;
    left.output_height = options.height;
    left.work_mode = VICAP_WORK_OFFLINE_MODE;
    left.ae_enable = K_FALSE;
    left.output_buffer_num = output_buffer_count;
    auto& right = configs[1];
    right = left;
    right.name = "R";
    right.csi_index = 1;
    right.dev_id = VICAP_DEV_ID_1;
    for (const auto& c : configs) {
        std::printf("DUALCAM_CAPTURE_CONFIG cam=%s csi=%u dev=%d chn=0 mode=OFFLINE "
                    "sensor=%ux%u@%u output=%ux%u input_buffers=%u output_buffers=%u ae=%d awb=%d dnr3=%d\n",
                    c.name, c.csi_index, static_cast<int>(c.dev_id),
                    c.sensor_width, c.sensor_height, c.sensor_fps,
                    c.output_width, c.output_height, c.buffer_num, c.output_buffer_num,
                    static_cast<int>(c.ae_enable), static_cast<int>(c.awb_enable),
                    static_cast<int>(c.dnr3_enable));
    }
    if (options.save_seq && !prepare_directory(frame_directory)) return 1;
    if (options.save_pair && !prepare_directory(pair_directory)) return 1;
    if (!measure_clock_cost()) return 1;
    if (init_vb()) return 1;
    int status = 0, completed_rounds = 0;
    bool cleanup_ok = true;
    for (int round = 1; round <= options.rounds && !stop_requested; ++round) {
        // Fresh objects prevent a not-yet-initialized side showing last round's stats.
        CameraChannel cameras[2];
        std::printf("DUALCAM_ROUND_BEGIN round=%d seconds=%d frame_log=%d threshold_ms=%d "
                    "pair_timeout_us=%llu pair_target=%d\n",
                    round, options.seconds, options.frame_log, options.threshold_ms,
                    number(pair_timeout_us), options.pair_target);
        int ret = 0;
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = cameras[i].init(configs[i]);
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = cameras[i].start();
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = set_manual_sensor(configs[i], options);
        bool run_complete = false;
        if (!ret && !stop_requested)
            ret = capture_round(cameras, configs, options, round, run_complete);
        cleanup_ok = cleanup(cameras, configs, round);
        std::printf("DUALCAM_ROUND_END round=%d run_ret=0x%08x cleanup_ok=%d "
                    "run_complete=%d interrupted=%d\n", round,
                    static_cast<unsigned>(ret), cleanup_ok ? 1 : 0,
                    run_complete ? 1 : 0, stop_requested ? 1 : 0);
        if (ret || !cleanup_ok) {
            status = 1;
            break;
        }
        if (run_complete && !stop_requested) ++completed_rounds;
    }
    if (cleanup_ok) {
        const int ret = kd_mpi_vb_exit();
        std::printf("DUALCAM_VB_EXIT ret=0x%08x\n", static_cast<unsigned>(ret));
        if (ret) status = 1;
    } else {
        std::puts("DUALCAM_CLEANUP_INCOMPLETE vb_exit_skipped=1");
    }
    // An interrupted run cannot be mistaken for a successful complete test.
    if (!status && stop_requested) status = 130;
    std::printf("DUALCAM_EXIT status=%d completed_rounds=%d requested_rounds=%d interrupted=%d\n",
                status, completed_rounds, options.rounds, stop_requested ? 1 : 0);
    return status;
}
