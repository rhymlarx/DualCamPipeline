// D4: both devices stream concurrently; this single thread retrieves L/R in turn.
// No frame pairing or exposure synchronization is implied by the retrieval order.
#include "camera_channel.hpp"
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
volatile sig_atomic_t stop_requested = 0;
struct Options {
    int seconds = 10;
    int rounds = 1;
    int width = 1280;
    int height = 720;
    int frame_log = 0;
    int save_seq = 0; // 0 disables saving; otherwise save this successful frame per side.
    const char* tag = "baseline";
    int exp_us = 10000;
    int gain = 1; // Integer analog gain multiplier, kept simple for D4.
};
unsigned long long number(std::uint64_t n)
{
    return static_cast<unsigned long long>(n);
}
void handle_signal(int) { stop_requested = 1; }
int error(const char* op, int ret)
{
    std::printf("D4_ERROR op=%s ret=0x%08x\n", op, static_cast<unsigned>(ret));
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
void usage(const char* program)
{
    std::printf(
        "Usage: %s [options]\n"
        "  Fixed mapping: L=CSI0/DEV0/CHN0, R=CSI1/DEV1/CHN0; OFFLINE\n"
        "  Sensor input: 1920x1080@30; AE disabled, common manual exposure/gain; AWB enabled\n"
        "  --seconds N    seconds per round: 1..86400 (default 10)\n"
        "  --rounds N     full restart rounds: 1..100 (default 1)\n"
        "  --width N      output width: 8..1920, multiple of 8 (default 1280)\n"
        "  --height N     output height: 2..1080, even (default 720)\n"
        "  --frame-log N  0=first frame only, 1=every frame (default 0)\n"
        "  --save-seq N   save one frame per side at seq N; 0=off (default 0)\n"
        "  --tag NAME     file label: 1..32 letters/digits/underscores (default baseline)\n"
        "  --exp-us N     common exposure: 1..33333 us (default 10000)\n"
        "  --gain N       common analog gain: integer 1..64 (default 1)\n"
        "  Images: /sdcard/app/d4/TAG_roundN_L/R_seqN.yuv420sp and .pgm\n"
        "  --help         show help without initializing hardware\n",
        program);
}
int parse_options(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i) {
        const char* key = argv[i];
        if (std::strcmp(key, "--help") == 0) return 1;
        if (++i >= argc) return -1;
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
        else if (std::strcmp(key, "--width") == 0) o.width = value;
        else if (std::strcmp(key, "--height") == 0) o.height = value;
        else if (std::strcmp(key, "--frame-log") == 0) o.frame_log = value;
        else if (std::strcmp(key, "--save-seq") == 0) o.save_seq = value;
        else if (std::strcmp(key, "--exp-us") == 0) o.exp_us = value;
        else if (std::strcmp(key, "--gain") == 0) o.gain = value;
        else return -1;
    }
    if (o.seconds < 1 || o.rounds < 1 || o.rounds > 100 || o.frame_log > 1 ||
        o.width < 8 || o.width > 1920 || o.width % 8 ||
        o.height < 2 || o.height > 1080 || o.height % 2 ||
        o.exp_us < 1 || o.exp_us > 33333 || o.gain < 1 || o.gain > 64) return -1;
    return 0;
}
int init_vb()
{
    // VICAP creates its own pools, as in the D3 application.
    k_vb_config config{};
    config.max_pool_cnt = 64;
    int ret = kd_mpi_vb_set_config(&config);
    if (ret) return error("vb_set_config", ret);
    k_vb_supplement_config supplement{};
    supplement.supplement_config = VB_SUPPLEMENT_JPEG_MASK;
    ret = kd_mpi_vb_set_supplement_config(&supplement);
    if (ret) return error("vb_set_supplement", ret);
    ret = kd_mpi_vb_init();
    std::printf("D4_VB_INIT ret=0x%08x\n", static_cast<unsigned>(ret));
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
    std::printf("D4_MANUAL cam=%s requested_exp_us=%d requested_again=%d "
                "readback_exp_us=%.1f readback_again=%.3f ret=0x%08x\n",
                c.name, o.exp_us, o.gain, exposure.intg_time[0] * 1000000.0,
                static_cast<double>(gain.gain[0]), static_cast<unsigned>(ret));
    return ret;
}

// Save packed YUV420SP plus a viewable grayscale PGM, without a full-frame copy.
// The caller still owns the frame and must release it even when saving fails.
int save_frame(const k_video_frame_info& frame, const CameraConfig& c,
               const Options& o, int round, std::uint64_t seq)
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
    char base[160], path[176];
    std::snprintf(base, sizeof(base), "/sdcard/app/d4/%s_round%d_%s_seq%06llu",
                  o.tag, round, c.name, number(seq));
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
    if (ret) {
        std::snprintf(path, sizeof(path), "%s.yuv420sp", base);
        std::remove(path);
        std::snprintf(path, sizeof(path), "%s.pgm", base);
        std::remove(path);
    }
    std::printf("D4_SAVE cam=%s seq=%llu base=%s raw_bytes=%llu ret=0x%08x\n",
                c.name, number(seq), base,
                number(static_cast<std::uint64_t>(v.width) * v.height * 3 / 2),
                static_cast<unsigned>(ret));
    return ret;
}

// A failed get does not transfer ownership. A successful get always reaches release,
// even if the frame layout is wrong. The descriptor is safe to print after release;
// its pixel addresses must never be dereferenced after release.
int capture_one(CameraChannel& camera, const CameraConfig& config,
                const Options& o, int round, int& consecutive_failures, bool& saved)
{
    k_video_frame_info frame{};
    int ret = camera.get_frame(frame, 1000);
    if (ret) {
        ++consecutive_failures;
        const auto failures = camera.stats().get_failed;
        if (failures <= 5 || failures % 30 == 0 || consecutive_failures >= 5) {
            std::printf("D4_GET_FAIL round=%d cam=%s consecutive=%d total=%llu "
                        "ret=0x%08x\n", round, config.name, consecutive_failures,
                        number(failures), static_cast<unsigned>(ret));
        }
        if (consecutive_failures >= 5) return ret;
        usleep(10000); // Avoid busy retry if the SDK returns immediately.
        return 0;     // The cumulative error still fails the round's final result.
    }
    consecutive_failures = 0;
    const bool layout_ok = frame.v_frame.width == config.output_width &&
        frame.v_frame.height == config.output_height &&
        frame.v_frame.pixel_format == PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    int save_ret = 0;
    if (layout_ok && o.save_seq && camera.stats().acquired == static_cast<unsigned>(o.save_seq)) {
        save_ret = save_frame(frame, config, o, round, camera.stats().acquired);
        saved = save_ret == 0;
    }
    ret = camera.release_frame(); // Always attempt release, including save failure.
    if (ret) return ret;
    if (save_ret) return save_ret;
    if (camera.stats().acquired == 1 || o.frame_log || !layout_ok) {
        std::printf("D4_FRAME round=%d cam=%s seq=%llu size=%ux%u fmt=%d "
                    "stride=[%u,%u,%u] pool=%u phys=[0x%llx,0x%llx]\n",
                    round, config.name, number(camera.stats().acquired),
                    frame.v_frame.width, frame.v_frame.height,
                    static_cast<int>(frame.v_frame.pixel_format),
                    frame.v_frame.stride[0], frame.v_frame.stride[1],
                    frame.v_frame.stride[2], static_cast<unsigned>(frame.pool_id),
                    number(frame.v_frame.phys_addr[0]), number(frame.v_frame.phys_addr[1]));
    }
    if (!layout_ok) {
        std::printf("D4_ERROR op=frame_layout cam=%s expected=%ux%u\n",
                    config.name, config.output_width, config.output_height);
        return -1;
    }
    return 0;
}

int capture_round(CameraChannel (&cameras)[2], const CameraConfig (&configs)[2],
                  const Options& o, int round, bool& duration_complete)
{
    std::uint64_t start = 0;
    bool clock_ok = monotonic_us(start);
    std::uint64_t now = start, window_start = start;
    std::uint64_t window_frames[2]{};
    int consecutive_failures[2]{};
    bool saved[2]{};
    int result = clock_ok ? 0 : -1;
    const auto duration = static_cast<std::uint64_t>(o.seconds) * 1000000ULL;
    duration_complete = false;
    while (result == 0 && !stop_requested) {
        // Check time and interruption before each blocking get, not just before L.
        for (int i = 0; i < 2 && !stop_requested; ++i) {
            if (!monotonic_us(now)) {
                clock_ok = false;
                result = -1;
                break;
            }
            if (now - start >= duration) {
                duration_complete = true;
                break;
            }
            result = capture_one(cameras[i], configs[i], o, round,
                                 consecutive_failures[i], saved[i]);
            if (result) break;
        }
        if (clock_ok && !monotonic_us(now)) {
            clock_ok = false;
            result = -1;
        }
        if (clock_ok && now - window_start >= 1000000ULL) {
            const auto dt = now - window_start;
            for (int i = 0; i < 2; ++i) {
                const auto& s = cameras[i].stats();
                const double fps = (s.acquired - window_frames[i]) * 1000000.0 / dt;
                std::printf("D4_FPS round=%d cam=%s dt_ms=%.1f fps=%.2f "
                            "acquired=%llu released=%llu get_failed=%llu "
                            "release_failed=%llu outstanding=%llu\n",
                            round, configs[i].name, dt / 1000.0, fps,
                            number(s.acquired), number(s.released), number(s.get_failed),
                            number(s.release_failed), number(s.outstanding()));
                window_frames[i] = s.acquired;
            }
            window_start = now;
        }
        if (clock_ok && now - start >= duration) duration_complete = true;
        if (duration_complete) break;
    }
    if (clock_ok && !monotonic_us(now)) {
        clock_ok = false;
        result = -1;
    }
    // Both averages use the same measured interval, excluding init/start/cleanup.
    const double elapsed = clock_ok ? (now - start) / 1000000.0 : -1.0;
    for (int i = 0; i < 2; ++i) {
        const auto& s = cameras[i].stats();
        const double fps = elapsed > 0 ? s.acquired / elapsed : -1.0;
        std::printf("D4_SUMMARY round=%d cam=%s elapsed_s=%.3f avg_fps=%.2f "
                    "fps_ge_28=%d attempts=%llu acquired=%llu released=%llu "
                    "get_failed=%llu release_failed=%llu outstanding=%llu "
                    "duration_complete=%d interrupted=%d clock_ok=%d\n",
                    round, configs[i].name, elapsed, fps, fps >= 28.0 ? 1 : 0,
                    number(s.get_attempts), number(s.acquired), number(s.released),
                    number(s.get_failed), number(s.release_failed), number(s.outstanding()),
                    duration_complete ? 1 : 0, stop_requested ? 1 : 0, clock_ok ? 1 : 0);
        if (o.save_seq) {
            std::printf("D4_SAVE_SUMMARY cam=%s requested_seq=%d saved=%d\n",
                        configs[i].name, o.save_seq, saved[i] ? 1 : 0);
            if (!saved[i]) result = -1;
        }
        // FPS is reported separately: status=0 alone is not the D4 acceptance result.
        if (!s.acquired || s.get_failed || s.release_failed || s.outstanding()) result = -1;
    }
    return result;
}

// Finish each phase for BOTH devices before the next phase. Never short-circuit
// the healthy camera's cleanup just because the other camera failed.
bool cleanup(CameraChannel (&cameras)[2], const CameraConfig (&configs)[2], int round)
{
    int released[2]{}, stopped[2]{}, deinitialized[2]{};
    for (int i = 1; i >= 0; --i) released[i] = cameras[i].release_frame();
    for (int i = 1; i >= 0; --i)
        stopped[i] = released[i] == 0 ? cameras[i].stop() : -1;
    for (int i = 1; i >= 0; --i)
        deinitialized[i] = stopped[i] == 0 ? cameras[i].deinit() : -1;
    bool ok = true;
    for (int i = 0; i < 2; ++i) {
        const auto outstanding = cameras[i].stats().outstanding();
        std::printf("D4_CLEANUP round=%d cam=%s release_ret=0x%08x "
                    "stop_ret=0x%08x deinit_ret=0x%08x outstanding=%llu\n",
                    round, configs[i].name, static_cast<unsigned>(released[i]),
                    static_cast<unsigned>(stopped[i]), static_cast<unsigned>(deinitialized[i]),
                    number(outstanding));
        if (released[i] || stopped[i] || deinitialized[i] || outstanding) ok = false;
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
    auto& right = configs[1];
    right = left;
    right.name = "R";
    right.csi_index = 1;
    right.dev_id = VICAP_DEV_ID_1;
    for (const auto& c : configs) {
        std::printf("D4_CONFIG cam=%s csi=%u dev=%d chn=0 mode=OFFLINE "
                    "sensor=%ux%u@%u output=%ux%u buffers=%u ae=%d awb=%d dnr3=%d\n",
                    c.name, c.csi_index, static_cast<int>(c.dev_id),
                    c.sensor_width, c.sensor_height, c.sensor_fps,
                    c.output_width, c.output_height, c.buffer_num,
                    static_cast<int>(c.ae_enable), static_cast<int>(c.awb_enable),
                    static_cast<int>(c.dnr3_enable));
    }
    if (options.save_seq) {
        // Check/create the output directory before initializing any hardware.
        if (mkdir("/sdcard/app/d4", 0777) != 0 && errno != EEXIST) {
            error("mkdir", errno);
            return 1;
        }
        struct stat info{};
        if (stat("/sdcard/app/d4", &info) != 0 || !S_ISDIR(info.st_mode)) {
            error("save_directory", -1);
            return 1;
        }
    }
    if (init_vb()) return 1;
    int status = 0, completed_rounds = 0;
    bool cleanup_ok = true;
    for (int round = 1; round <= options.rounds && !stop_requested; ++round) {
        // Fresh objects prevent a not-yet-initialized side showing last round's stats.
        CameraChannel cameras[2];
        std::printf("D4_ROUND_BEGIN round=%d seconds=%d frame_log=%d\n",
                    round, options.seconds, options.frame_log);
        int ret = 0;
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = cameras[i].init(configs[i]);
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = cameras[i].start();
        for (int i = 0; i < 2 && !ret && !stop_requested; ++i)
            ret = set_manual_sensor(configs[i], options);
        bool duration_complete = false;
        if (!ret && !stop_requested)
            ret = capture_round(cameras, configs, options, round, duration_complete);
        cleanup_ok = cleanup(cameras, configs, round);
        std::printf("D4_ROUND_END round=%d run_ret=0x%08x cleanup_ok=%d "
                    "duration_complete=%d interrupted=%d\n", round,
                    static_cast<unsigned>(ret), cleanup_ok ? 1 : 0,
                    duration_complete ? 1 : 0, stop_requested ? 1 : 0);
        if (ret || !cleanup_ok) {
            status = 1;
            break;
        }
        if (duration_complete && !stop_requested) ++completed_rounds;
    }
    if (cleanup_ok) {
        const int ret = kd_mpi_vb_exit();
        std::printf("D4_VB_EXIT ret=0x%08x\n", static_cast<unsigned>(ret));
        if (ret) status = 1;
    } else {
        std::puts("D4_CLEANUP_INCOMPLETE vb_exit_skipped=1");
    }
    // An interrupted run cannot be mistaken for a successful complete test.
    if (!status && stop_requested) status = 130;
    std::printf("D4_EXIT status=%d completed_rounds=%d requested_rounds=%d interrupted=%d\n",
                status, completed_rounds, options.rounds, stop_requested ? 1 : 0);
    return status;
}
