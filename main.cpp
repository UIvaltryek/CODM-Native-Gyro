#include <android/sensor.h>
#include <android/looper.h>
#include <dirent.h>
#include <dlfcn.h>
#include <malloc.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/prctl.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <atomic>
#include <mutex>
#include "dobby.h"
#include "zygisk.hpp"

namespace gl {

typedef double real;
struct D3 { real x, y, z; };

static inline D3 operator+(D3 a, D3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline D3 operator-(D3 a, D3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline D3 operator*(D3 a, real s) { return {a.x * s, a.y * s, a.z * s}; }
static inline real dot(D3 a, D3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline D3 cross(D3 a, D3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static inline real len(D3 a) { return sqrt(dot(a, a)); }
static inline real clamp01(real v) { return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v); }

struct Quat { real w, x, y, z; };
static inline Quat qmul(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static inline Quat qnorm(Quat a) {
    real n = sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
    if (n < 1e-300) return {1.0, 0.0, 0.0, 0.0};
    real s = 1.0 / n; return {a.w * s, a.x * s, a.y * s, a.z * s};
}
static inline Quat qexp(D3 rv) {
    real th = len(rv);
    if (th < 1e-9) return qnorm({1.0, rv.x * 0.5, rv.y * 0.5, rv.z * 0.5});
    real s = sin(th * 0.5) / th; return {cos(th * 0.5), rv.x * s, rv.y * s, rv.z * s};
}

static inline D3 row0(Quat q) { return {1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.w * q.z), 2 * (q.x * q.z + q.w * q.y)}; }
static inline D3 row1(Quat q) { return {2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.w * q.x)}; }
static inline D3 up_in_dev(Quat q) { return {2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)}; }

static Quat quat_from_rows(D3 r0, D3 r1, D3 r2) {
    real R00 = r0.x, R01 = r0.y, R02 = r0.z, R10 = r1.x, R11 = r1.y, R12 = r1.z, R20 = r2.x, R21 = r2.y, R22 = r2.z;
    real tr = R00 + R11 + R22; Quat q;
    if (tr > 0.0)                      { real S = sqrt(tr + 1.0) * 2.0;                 q = {0.25 * S, (R21 - R12) / S, (R02 - R20) / S, (R10 - R01) / S}; }
    else if (R00 > R11 && R00 > R22)   { real S = sqrt(1.0 + R00 - R11 - R22) * 2.0;   q = {(R21 - R12) / S, 0.25 * S, (R01 + R10) / S, (R02 + R20) / S}; }
    else if (R11 > R22)                { real S = sqrt(1.0 + R11 - R00 - R22) * 2.0;   q = {(R02 - R20) / S, (R01 + R10) / S, 0.25 * S, (R12 + R21) / S}; }
    else                               { real S = sqrt(1.0 + R22 - R00 - R11) * 2.0;   q = {(R10 - R01) / S, (R02 + R20) / S, (R12 + R21) / S, 0.25 * S}; }
    return qnorm(q);
}

static inline D3 rotvec_between(D3 u, D3 v) {
    D3 c = cross(u, v); real s = len(c);
    if (s < 1e-12) return {0.0, 0.0, 0.0};
    return c * (atan2(s, dot(u, v)) / s);
}
static inline real soft_gate(real dev, real tol) { real x = dev / tol; return x >= 1.0 ? 0.0 : 1.0 - x * x; }

struct Params {
    real sigma_tilt  = 0.08;
    real sigma_head  = 0.08;
    real hand_acc    = 80.0;
    real g_tol       = 35.0;
    real mag_tol     = 7.0;
    real dip_tol     = 3.14159;
    real jump_reject = 3.14159;
    real tilt_reject = 3.14159;
    real outage_tau  = 0.15;
    real lock_hz     = 0.0;
    real max_gap     = 1.0;
    real mag_wait    = 0.5;
};

class VirtualGyro {
public:
    std::atomic<float> out_x{0.0f}, out_y{0.0f}, out_z{0.0f};
    std::atomic<int64_t> latest_ts{0};
    std::atomic<uint64_t> seq{0};

    explicit VirtualGyro(Params p = Params()) : P(p) { restart(); }

    void on_accel(D3 a, int64_t t) {
        real n = len(a); if (!(n > 1e-3)) return;
        if (inited) advance(t);
        if (!inited) { a0 = a; ta0 = t; if (!have_a) { have_a = true; ta_first = t; } try_init(t); return; }
        real T = interval(t, t_acc, acc_seen); t_acc = t; acc_seen = true;
        D3 up = up_in_dev(q);
        D3 e = rotvec_between(a * (1.0 / n), up);
        if (len(e) > P.tilt_reject) {
            reject_tilt_t += T;
            if (reject_tilt_t > 0.3) { restart(); a0 = a; ta0 = t; have_a = true; ta_first = t; return; }
            decay(up, T, false); publish(t); return;
        }
        reject_tilt_t = 0.0;
        real wa = soft_gate(fabs(n - G), P.g_tol);
        if (wa < 0.02) { decay(up, T, false); publish(t); return; }
        correct(e, T, P.sigma_tilt / sqrt(wa));
        publish(t);
    }

    void on_mag(D3 m, int64_t t) {
        real nm = len(m); if (!(nm > 1e-3)) return;
        if (inited) advance(t);
        if (!inited) { m0 = m; tm0 = t; have_m = true; try_init(t); return; }
        real T = interval(t, t_mag, mag_seen); t_mag = t; mag_seen = true;
        Quat q0 = q; D3 up = up_in_dev(q0);
        real hx = dot(row0(q0), m), hy = dot(row1(q0), m);
        real hn = sqrt(hx * hx + hy * hy);
        real dip = acos(fmax(-1.0, fmin(1.0, dot(m, up) / nm)));
        if (!ref_valid) {
            if (hn >= 0.2 * nm) { h_refx = hx / hn; h_refy = hy / hn; m_ref = nm; dip_ref = dip; ref_valid = true; }
            return;
        }
        real wgt = soft_gate(fabs(nm - m_ref) / m_ref, P.mag_tol) * soft_gate(fabs(dip - dip_ref), P.dip_tol);
        if (hn < 0.2 * nm) wgt = 0.0;
        real psi = 0.0;
        if (wgt >= 0.02) {
            psi = atan2(hx * h_refy - hy * h_refx, hx * h_refx + hy * h_refy);
            if (fabs(psi) > P.jump_reject) wgt = 0.0;
        }
        if (wgt < 0.02) {
            reject_t += T;
            if (reject_t > 0.5 && hn >= 0.2 * nm) {
                h_refx = hx / hn; h_refy = hy / hn; m_ref = nm; dip_ref = dip; reject_t = 0.0;
            }
            decay(up, T, true); publish(t);
            return;
        }
        reject_t = 0.0;
        correct(up * psi, T, P.sigma_head / sqrt(wgt));
        if (wgt > 0.9) {
            real k = fmin(1.0, T * 0.05);
            m_ref += k * (nm - m_ref); dip_ref += k * (dip - dip_ref);
        }
        publish(t);
    }

private:
    static constexpr real G = 9.80665;
    static constexpr real kDeg = 57.29577951308232;
    static constexpr real kTwoPi = 6.283185307179586;

    Params P;
    Quat q{1.0, 0.0, 0.0, 0.0};
    D3 w{0.0, 0.0, 0.0}, lag{0.0, 0.0, 0.0}, a0{0.0, 0.0, 0.0}, m0{0.0, 0.0, 0.0};
    bool inited = false, have_a = false, have_m = false, ref_valid = false, acc_seen = false, mag_seen = false;
    int64_t t_last = 0, t_pub = 0, t_acc = 0, t_mag = 0, ta0 = 0, tm0 = 0, ta_first = 0;
    real m_ref = 0.0, dip_ref = 0.0, h_refx = 0.0, h_refy = 1.0, reject_t = 0.0, reject_tilt_t = 0.0;

    inline void publish(int64_t t) {
        int64_t prev_t = t_pub;
        if (t > prev_t) {
            real dt = (t - prev_t) * 1e-9;
            t_pub = t;
            if (dt > 1e-4 && dt < 0.1) {
                real spd_dps = len(w) * kDeg;
                real fc = 15.0 + 2.5 * spd_dps;
                real alpha = 1.0 - exp(-kTwoPi * fc * dt);
                lag = lag + w * dt;
                D3 dTheta = lag * alpha;
                lag = lag - dTheta;
                D3 w_out = dTheta * (1.0 / dt);

                out_x.store((float)w_out.x, std::memory_order_relaxed);
                out_y.store((float)w_out.y, std::memory_order_relaxed);
                out_z.store((float)w_out.z, std::memory_order_relaxed);
            } else {
                lag = {0.0, 0.0, 0.0};
                out_x.store((float)w.x, std::memory_order_relaxed);
                out_y.store((float)w.y, std::memory_order_relaxed);
                out_z.store((float)w.z, std::memory_order_relaxed);
            }
        }
        if (t > latest_ts.load(std::memory_order_relaxed)) {
            latest_ts.store(t, std::memory_order_relaxed);
        }
        seq.fetch_add(1, std::memory_order_release);
    }

    static inline real interval(int64_t t, int64_t prev, bool seen) {
        if (!seen) return 0.005;
        real T = (t - prev) * 1e-9;
        return T < 1e-3 ? 1e-3 : (T > 0.1 ? 0.1 : T);
    }

    inline void correct(D3 e, real T, real sigma_meas) {
        real err = len(e);
        real spd = len(w);
        real activity = clamp01((err - 0.004) * 40.0 + spd * 0.8);
        real dyn_acc = P.hand_acc * (0.18 + 1.62 * activity);

        real lam = dyn_acc * T * T / sigma_meas;
        real r = (4.0 + lam - sqrt(8.0 * lam + lam * lam)) * 0.25;

        real max_alpha = 0.85 + 0.10 * activity;
        real max_beta  = 0.70 + 0.22 * activity;
        real alpha = fmin(1.0 - r * r, max_alpha);
        real beta  = fmin(fmax(2.0 * (1.0 + r * r) - 4.0 * r, 0.0), max_beta);

        q = qnorm(qmul(q, qexp(e * alpha)));
        w = w + e * (beta / T);
    }

    inline void decay(D3 g, real T, bool along) {
        real k = exp(-T / P.outage_tau);
        D3 par = g * dot(w, g);
        w = along ? (par * k + (w - par)) : (par + (w - par) * k);
    }

    inline void advance(int64_t t) {
        if (t <= t_last) return;
        real dt = (t - t_last) * 1e-9;
        if (dt > P.max_gap) { restart(); return; }
        q = qnorm(qmul(q, qexp(w * dt)));
        t_last = t;
    }

    void restart() {
        inited = have_a = have_m = ref_valid = acc_seen = mag_seen = false;
        w = lag = {0.0, 0.0, 0.0}; reject_t = reject_tilt_t = 0.0; t_pub = 0;
        out_x.store(0.0f, std::memory_order_relaxed);
        out_y.store(0.0f, std::memory_order_relaxed);
        out_z.store(0.0f, std::memory_order_relaxed);
    }

    void start(int64_t t) {
        inited = true; w = lag = {0.0, 0.0, 0.0}; t_last = t_pub = t;
        acc_seen = mag_seen = false; reject_t = reject_tilt_t = 0.0;
        publish(t);
    }

    void try_init(int64_t t) {
        if (have_a && have_m) {
            real an = len(a0), mn = len(m0);
            D3 east = cross(m0, a0); real en = len(east);
            if (en < 1e-3 * an * mn) return;
            east = east * (1.0 / en);
            D3 up = a0 * (1.0 / an), north = cross(up, east);
            q = quat_from_rows(east, north, up);
            m_ref = mn; dip_ref = acos(fmax(-1.0, fmin(1.0, dot(m0, a0) / (mn * an))));
            h_refx = 0.0; h_refy = 1.0; ref_valid = true;
            start(ta0 > tm0 ? ta0 : tm0);
        } else if (have_a && (t - ta_first) * 1e-9 > P.mag_wait) {
            real an = len(a0); D3 up = a0 * (1.0 / an);
            D3 ex = {1.0, 0.0, 0.0};
            D3 r0 = ex - up * dot(ex, up);
            if (len(r0) < 0.3) { ex = {0.0, 1.0, 0.0}; r0 = ex - up * dot(ex, up); }
            r0 = r0 * (1.0 / len(r0));
            q = quat_from_rows(r0, cross(up, r0), up);
            ref_valid = false; start(ta0);
        }
    }
};

}  // namespace gl

// =====================================================================================================
// CODM PERFORMANCE OPTIMIZER (Zero inline hooks; Big/LITTLE Pinning + Load-Aware ADPF + Memory Tuning)
// =====================================================================================================

namespace codm_opt {

#ifndef M_DECAY_TIME
#define M_DECAY_TIME (-100)
#endif

static cpu_set_t g_big_mask;
static cpu_set_t g_little_mask;
static bool g_has_hetero_cores = false;
static std::atomic_flag g_opt_started = ATOMIC_FLAG_INIT;

static bool read_long_file(const char* path, long& out) {
    FILE* f = fopen(path, "r");
    if (!f) return false;
    long v = 0;
    bool ok = (fscanf(f, "%ld", &v) == 1 && v > 0);
    fclose(f);
    if (ok) out = v;
    return ok;
}

// Call in preAppSpecialize while sysfs cpufreq/cpu_capacity is readable
static void detect_cpu_topology() {
    CPU_ZERO(&g_big_mask);
    CPU_ZERO(&g_little_mask);
    g_has_hetero_cores = false;

    long ncpu = sysconf(_SC_NPROCESSORS_CONF);
    if (ncpu <= 1) return;
    if (ncpu > 32) ncpu = 32;

    long metric[32] = {0};
    long max_m = 0, min_m = 0x7fffffffL;
    int valid = 0;

    for (long i = 0; i < ncpu; ++i) {
        char path[96];
        long val = 0;
        snprintf(path, sizeof(path), "/sys/devices/system/cpu/cpu%ld/cpufreq/cpuinfo_max_freq", i);
        if (!read_long_file(path, val)) {
            snprintf(path, sizeof(path), "/sys/devices/system/cpu/cpu%ld/cpu_capacity", i);
            read_long_file(path, val);
        }
        if (val > 0) {
            metric[i] = val;
            if (val > max_m) max_m = val;
            if (val < min_m) min_m = val;
            valid++;
        }
    }

    if (valid == ncpu && max_m > min_m) {
        long threshold = min_m + ((max_m - min_m) / 2);
        for (long i = 0; i < ncpu; ++i) {
            if (metric[i] >= threshold) CPU_SET(i, &g_big_mask);
            else CPU_SET(i, &g_little_mask);
        }
    } else if (ncpu == 8) {
        // Fallback for standard 2+6 big.LITTLE SoCs (e.g., MT6835 / Dimensity 6400)
        for (long i = 0; i < 6; ++i) CPU_SET(i, &g_little_mask);
        for (long i = 6; i < 8; ++i) CPU_SET(i, &g_big_mask);
    }

    if (CPU_COUNT(&g_big_mask) >= 2 && CPU_COUNT(&g_little_mask) >= 2) {
        g_has_hetero_cores = true;
    }
}

static inline void pin_current_thread_little() {
    if (g_has_hetero_cores) {
        sched_setaffinity(0, sizeof(g_little_mask), &g_little_mask);
    }
}

static bool starts_with(const char* s, const char* prefix) {
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

static bool is_critical_game_thread(const char* name) {
    return strcmp(name, "UnityMain") == 0 ||
           starts_with(name, "UnityGfxDevice") ||
           strcmp(name, "RenderThread") == 0;
}

static bool is_background_noise_thread(const char* name) {
    return strcmp(name, "HeapTaskDaemon") == 0 ||
           strcmp(name, "FinalizerDaemon") == 0 ||
           strcmp(name, "ReferenceQueueD") == 0 ||
           strcmp(name, "FinalizerWatchd") == 0 ||
           strcmp(name, "Profile Saver") == 0 ||
           starts_with(name, "Jit thread pool") ||
           starts_with(name, "Binder:") ||
           starts_with(name, "CrashSight") ||
           starts_with(name, "TDataMaster") ||
           starts_with(name, "GCloud") ||
           starts_with(name, "MSDK") ||
           starts_with(name, "Firebase") ||
           starts_with(name, "AppsFlyer") ||
           starts_with(name, "Bugly") ||
           starts_with(name, "OkHttp") ||
           starts_with(name, "AsyncTask") ||
           starts_with(name, "AudioTrack") ||
           starts_with(name, "AK::") ||
           starts_with(name, "FMOD") ||
           starts_with(name, "hwuiTask") ||
           starts_with(name, "queued-work-loo") ||
           starts_with(name, "pool-");
}

static bool is_low_priority_daemon(const char* name) {
    return strcmp(name, "HeapTaskDaemon") == 0 ||
           strcmp(name, "Profile Saver") == 0 ||
           starts_with(name, "Jit thread pool") ||
           starts_with(name, "CrashSight") ||
           starts_with(name, "TDataMaster") ||
           starts_with(name, "Firebase") ||
           starts_with(name, "AppsFlyer") ||
           starts_with(name, "Bugly");
}

// Prefetch libunity.so executable/rodata pages once to prevent in-match page-fault hitches
static bool prefetch_libunity_once() {
    FILE* fp = fopen("/proc/self/maps", "r");
    if (!fp) return false;

    bool found = false;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        if (!strstr(line, "libunity.so")) continue;
        unsigned long long start = 0, end = 0;
        char perms[8] = {0};
        if (sscanf(line, "%llx-%llx %4s", &start, &end, perms) == 3) {
            if (perms[0] == 'r' && perms[1] == '-' && end > start) {
                size_t len = static_cast<size_t>(end - start);
                if (len <= 160u * 1024u * 1024u) {
                    madvise(reinterpret_cast<void*>(static_cast<uintptr_t>(start)), len, MADV_WILLNEED);
                    found = true;
                }
            }
        }
    }
    fclose(fp);
    return found;
}

static uint64_t read_tid_cpu_ticks(pid_t tid) {
    char path[64];
    snprintf(path, sizeof(path), "/proc/self/task/%d/stat", tid);
    FILE* f = fopen(path, "r");
    if (!f) return 0;

    char buf[512];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    if (n == 0) return 0;
    buf[n] = '\0';

    char* rp = strrchr(buf, ')');
    if (!rp) return 0;

    // After ") ": state(3) ppid(4) pgrp(5) sess(6) tty(7) tpgid(8) flags(9)
    // minflt(10) cminflt(11) majflt(12) cmajflt(13) utime(14) stime(15)
    unsigned long long utime = 0, stime = 0;
    if (sscanf(rp + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %llu %llu",
               &utime, &stime) == 2) {
        return static_cast<uint64_t>(utime + stime);
    }
    return 0;
}

// Dynamic ADPF (APerformanceHintManager) wrappers for API 29 NDK compatibility
struct APerformanceHintManager;
struct APerformanceHintSession;
using adpf_get_mgr_t = APerformanceHintManager* (*)();
using adpf_create_t  = APerformanceHintSession* (*)(APerformanceHintManager*, const int32_t*, size_t, int64_t);
using adpf_report_t  = int (*)(APerformanceHintSession*, int64_t);
using adpf_close_t   = void (*)(APerformanceHintSession*);

static void* optimizer_thread_main(void*) {
    pthread_setname_np(pthread_self(), "AsyncTask #9");
    pin_current_thread_little();
    setpriority(PRIO_PROCESS, gettid(), 10);

    // Keep Scudo allocator pages warm for 10s to cut combat mmap/page-fault churn
    mallopt(M_DECAY_TIME, 10);

    void* libandroid = dlopen("libandroid.so", RTLD_NOW);
    auto adpf_get_mgr = libandroid ? reinterpret_cast<adpf_get_mgr_t>(dlsym(libandroid, "APerformanceHint_getManager")) : nullptr;
    auto adpf_create  = libandroid ? reinterpret_cast<adpf_create_t>(dlsym(libandroid, "APerformanceHint_createSession")) : nullptr;
    auto adpf_report  = libandroid ? reinterpret_cast<adpf_report_t>(dlsym(libandroid, "APerformanceHint_reportActualWorkDuration")) : nullptr;
    auto adpf_close   = libandroid ? reinterpret_cast<adpf_close_t>(dlsym(libandroid, "APerformanceHint_closeSession")) : nullptr;

    APerformanceHintManager* hint_mgr = adpf_get_mgr ? adpf_get_mgr() : nullptr;
    APerformanceHintSession* hint_sess = nullptr;

    int32_t sess_tids[4] = {0};
    size_t sess_count = 0;

    bool prefetched_unity = false;
    pid_t unity_main_tid = -1;
    uint64_t prev_ticks = 0;
    long clk_tck = sysconf(_SC_CLK_TCK);
    if (clk_tck <= 0) clk_tck = 100;

    static constexpr unsigned int kScanSec = 3;
    static constexpr int64_t kTargetFrameNs = 11111111LL;  // 90 FPS target

    for (;;) {
        sleep(kScanSec);

        if (!prefetched_unity) {
            prefetched_unity = prefetch_libunity_once();
        }

        int32_t found_tids[4] = {0};
        size_t found_count = 0;
        pid_t current_unity_main = -1;

        DIR* dir = opendir("/proc/self/task");
        if (dir) {
            struct dirent* ent;
            while ((ent = readdir(dir)) != nullptr) {
                if (ent->d_name[0] < '0' || ent->d_name[0] > '9') continue;
                pid_t tid = static_cast<pid_t>(atoi(ent->d_name));
                if (tid <= 0) continue;

                char comm_path[64];
                snprintf(comm_path, sizeof(comm_path), "/proc/self/task/%d/comm", tid);
                FILE* cf = fopen(comm_path, "r");
                if (!cf) continue;

                char name[32] = {0};
                if (fgets(name, sizeof(name), cf)) {
                    size_t l = strlen(name);
                    while (l > 0 && (name[l - 1] == '\n' || name[l - 1] == '\r')) {
                        name[--l] = '\0';
                    }
                    if (is_critical_game_thread(name)) {
                        if (g_has_hetero_cores) {
                            sched_setaffinity(tid, sizeof(g_big_mask), &g_big_mask);
                        }
                        setpriority(PRIO_PROCESS, tid, -8);

                        if (found_count < 4) found_tids[found_count++] = static_cast<int32_t>(tid);
                        if (strcmp(name, "UnityMain") == 0) current_unity_main = tid;
                    } else if (is_background_noise_thread(name)) {
                        if (g_has_hetero_cores) {
                            sched_setaffinity(tid, sizeof(g_little_mask), &g_little_mask);
                        }
                        if (is_low_priority_daemon(name)) {
                            setpriority(PRIO_PROCESS, tid, 6);
                        }
                    }
                }
                fclose(cf);
            }
            closedir(dir);
        }

        // Maintain ADPF hint session for UnityMain + UnityGfxDeviceW + RenderThread
        if (hint_mgr && adpf_create && adpf_report && found_count > 0) {
            bool changed = (found_count != sess_count);
            for (size_t i = 0; !changed && i < found_count; ++i) {
                if (found_tids[i] != sess_tids[i]) changed = true;
            }
            if (changed) {
                if (hint_sess && adpf_close) {
                    adpf_close(hint_sess);
                    hint_sess = nullptr;
                }
                hint_sess = adpf_create(hint_mgr, found_tids, found_count, kTargetFrameNs);
                if (hint_sess) {
                    memcpy(sess_tids, found_tids, found_count * sizeof(int32_t));
                    sess_count = found_count;
                } else {
                    sess_count = 0;
                }
            }

            // Load-aware boost: pulse PowerHAL only while UnityMain is actively rendering (>30% core load)
            if (hint_sess && current_unity_main > 0) {
                uint64_t ticks = read_tid_cpu_ticks(current_unity_main);
                if (current_unity_main == unity_main_tid && ticks > prev_ticks) {
                    uint64_t delta = ticks - prev_ticks;
                    uint64_t active_threshold = static_cast<uint64_t>(clk_tck * kScanSec * 30 / 100);
                    if (delta >= active_threshold) {
                        adpf_report(hint_sess, 11800000LL);
                    }
                }
                unity_main_tid = current_unity_main;
                prev_ticks = ticks;
            }
        }
    }
    return nullptr;
}

static void start() {
    if (!g_opt_started.test_and_set(std::memory_order_relaxed)) {
        pthread_t th;
        if (pthread_create(&th, nullptr, optimizer_thread_main, nullptr) == 0) {
            pthread_detach(th);
        }
    }
}

}  // namespace codm_opt

// =====================================================================================================
// DUAL PIPELINE (ALL CALIBRATED SENSORS): NDK (CODM) & LIBSENSOR/JAVA (BGMI)
// =====================================================================================================

static gl::VirtualGyro vg;
static std::mutex vg_lock;

// NDK (libandroid.so) function types
typedef ssize_t (*getEvents_t)(ASensorEventQueue*, ASensorEvent*, size_t);
typedef int (*setEventRate_t)(ASensorEventQueue*, ASensor const*, int32_t);
typedef int (*registerSensor_t)(ASensorEventQueue*, ASensor const*, int32_t, int64_t);
typedef int (*enableSensor_t)(ASensorEventQueue*, ASensor const*);
typedef int (*getSensorType_t)(ASensor const*);
typedef int (*getSensorHandle_t)(ASensor const*);
typedef int (*getSensorList_t)(ASensorManager*, ASensorList*);

// Core C++ SensorEventQueue (libsensor.so) function types (for BGMI's Java SensorManager)
typedef ssize_t (*seq_read_t)(void*, ASensorEvent*, size_t);
typedef int (*seq_enableSensor_t)(const void*, int32_t, int32_t, int64_t, int);
typedef int (*seq_enableSensorPtr_t)(const void*, const void*, int32_t);
typedef int (*seq_setEventRate_t)(const void*, const void*, int64_t);

static getEvents_t orig_getEvents = nullptr;
static setEventRate_t orig_setEventRate = nullptr;
static registerSensor_t orig_registerSensor = nullptr;
static enableSensor_t orig_enableSensor = nullptr;
static getSensorType_t fn_getSensorType = nullptr;
static getSensorHandle_t fn_getSensorHandle = nullptr;

static seq_read_t orig_seq_read = nullptr;
static seq_enableSensor_t orig_seq_enableSensor = nullptr;
static seq_enableSensorPtr_t orig_seq_enableSensorPtr = nullptr;
static seq_setEventRate_t orig_seq_setEventRate = nullptr;

static const ASensor* g_hw_accel = nullptr;
static std::atomic<ASensorEventQueue*> g_ndk_gyro_queue{nullptr};
static std::atomic<void*> g_seq_gyro_queue{nullptr};

static std::atomic<bool> g_game_wants_accel_on_gyro_q{false};
static std::atomic<bool> g_hijacked_ndk_accel{false};
static std::atomic<bool> g_hijacked_seq_accel{false};

static std::atomic<int32_t> g_acc_handle{-1};
static std::atomic<int32_t> g_gyro_handle{-1};

static std::atomic<int> own_state{0};
static std::atomic_flag own_started = ATOMIC_FLAG_INIT;

static int64_t g_last_gyro_ts = 0;
static uint64_t g_last_emitted_seq = 0;
static bool g_pending_synth = false;

static thread_local bool g_is_own_thread = false;
static thread_local bool g_in_ndk_call = false;

static inline void feed_accel(const ASensorEvent& e) {
    vg.on_accel({e.acceleration.x, e.acceleration.y, e.acceleration.z}, e.timestamp);
}
static inline void feed_mag_cal(const ASensorEvent& e) {
    vg.on_mag({e.magnetic.x, e.magnetic.y, e.magnetic.z}, e.timestamp);
}

static inline void write_synthetic_gyro(ASensorEvent& dst, int32_t handle, float wx, float wy, float wz, int64_t base_ts) {
    memset(&dst, 0, sizeof(ASensorEvent));
    dst.version = sizeof(ASensorEvent);
    dst.sensor = handle;
    dst.type = ASENSOR_TYPE_GYROSCOPE;
    dst.gyro.status = ASENSOR_STATUS_ACCURACY_HIGH;

    int64_t latest = vg.latest_ts.load(std::memory_order_relaxed);
    int64_t ts = (latest > base_ts) ? latest : base_ts;
    if (ts <= g_last_gyro_ts) ts = g_last_gyro_ts + 100000;
    g_last_gyro_ts = ts;
    dst.timestamp = ts;

    dst.gyro.x = wx;
    dst.gyro.y = wy;
    dst.gyro.z = wz;
}

#define VG_LOOPER_ID 3

static void* sensor_thread_main(void*) {
    g_is_own_thread = true;

    pthread_setname_np(pthread_self(), "AudioTrack");
    prctl(PR_SET_TIMERSLACK, 1, 0, 0, 0);

    // Keep high-rate sensor fusion on LITTLE cores so it never preempts UnityMain/Render on big cores
    codm_opt::pin_current_thread_little();

    struct sched_param sp = {};
    sp.sched_priority = 2;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        pid_t tid = gettid();
        if (setpriority(PRIO_PROCESS, tid, -20) != 0 && setpriority(PRIO_PROCESS, tid, -16) != 0) {
            setpriority(PRIO_PROCESS, tid, -8);
        }
    }

    void* lib = dlopen("libandroid.so", RTLD_NOW);
    if (!lib) { own_state.store(-1, std::memory_order_relaxed); return nullptr; }

    auto getInstanceForPackage = (ASensorManager* (*)(const char*))dlsym(lib, "ASensorManager_getInstanceForPackage");
    auto getInstance           = (ASensorManager* (*)())dlsym(lib, "ASensorManager_getInstance");
    auto getDefaultSensor      = (const ASensor* (*)(ASensorManager*, int))dlsym(lib, "ASensorManager_getDefaultSensor");
    auto getSensorList         = (getSensorList_t)dlsym(lib, "ASensorManager_getSensorList");
    auto looperPrepare         = (ALooper* (*)(int))dlsym(lib, "ALooper_prepare");
    auto createEventQueue      = (ASensorEventQueue* (*)(ASensorManager*, ALooper*, int, ALooper_callbackFunc, void*))dlsym(lib, "ASensorManager_createEventQueue");
    auto pollOnce              = (int (*)(int, int*, int*, void**))dlsym(lib, "ALooper_pollOnce");
    if (!pollOnce) pollOnce    = (int (*)(int, int*, int*, void**))dlsym(lib, "ALooper_pollAll");

    auto enableSensor   = orig_enableSensor ? orig_enableSensor : (enableSensor_t)dlsym(lib, "ASensorEventQueue_enableSensor");
    auto setEventRate   = orig_setEventRate ? orig_setEventRate : (setEventRate_t)dlsym(lib, "ASensorEventQueue_setEventRate");
    auto registerSensor = orig_registerSensor ? orig_registerSensor : (registerSensor_t)dlsym(lib, "ASensorEventQueue_registerSensor");
    auto getEvents      = orig_getEvents ? orig_getEvents : (getEvents_t)dlsym(lib, "ASensorEventQueue_getEvents");

    if ((!getInstanceForPackage && !getInstance) || !getDefaultSensor || !looperPrepare || !createEventQueue || !enableSensor || !setEventRate || !pollOnce || !getEvents) {
        own_state.store(-1, std::memory_order_relaxed); return nullptr;
    }

    char pkg[256] = {0};
    if (FILE* f = fopen("/proc/self/cmdline", "r")) { size_t n = fread(pkg, 1, sizeof(pkg) - 1, f); pkg[n] = 0; fclose(f); }
    ASensorManager* mgr = (getInstanceForPackage && pkg[0]) ? getInstanceForPackage(pkg) : nullptr;
    if (!mgr && getInstance) mgr = getInstance();
    if (!mgr) { own_state.store(-1, std::memory_order_relaxed); return nullptr; }

    if (getSensorList && fn_getSensorType && fn_getSensorHandle) {
        ASensorList list = nullptr;
        int scount = getSensorList(mgr, &list);
        for (int i = 0; i < scount; i++) {
            int t = fn_getSensorType(list[i]);
            int h = fn_getSensorHandle(list[i]);
            if (t == ASENSOR_TYPE_ACCELEROMETER && g_acc_handle.load(std::memory_order_relaxed) == -1) {
                g_acc_handle.store(h, std::memory_order_relaxed);
            } else if ((t == ASENSOR_TYPE_GYROSCOPE || t == 4) && g_gyro_handle.load(std::memory_order_relaxed) == -1) {
                g_gyro_handle.store(h, std::memory_order_relaxed);
            }
        }
    }

    ALooper* looper = looperPrepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ASensorEventQueue* q = looper ? createEventQueue(mgr, looper, VG_LOOPER_ID, nullptr, nullptr) : nullptr;

    // Request calibrated Accelerometer (Type 1) and calibrated Magnetometer (Type 2)
    const ASensor* acc = getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER);
    const ASensor* mag = getDefaultSensor(mgr, ASENSOR_TYPE_MAGNETIC_FIELD);
    g_hw_accel = acc;

    if (!q || !acc || !mag) { own_state.store(-1, std::memory_order_relaxed); return nullptr; }

    if (registerSensor) {
        if (registerSensor(q, acc, 0, 0) < 0 || registerSensor(q, mag, 0, 0) < 0) {
            own_state.store(-1, std::memory_order_relaxed); return nullptr;
        }
    } else if (enableSensor(q, acc) < 0 || enableSensor(q, mag) < 0) {
        own_state.store(-1, std::memory_order_relaxed); return nullptr;
    }
    setEventRate(q, acc, 0);
    setEventRate(q, mag, 0);
    own_state.store(1, std::memory_order_release);

    void* seq_q = g_seq_gyro_queue.load(std::memory_order_relaxed);
    int32_t acc_h = g_acc_handle.load(std::memory_order_relaxed);
    if (seq_q && orig_seq_enableSensor && acc_h != -1 && !g_hijacked_seq_accel.exchange(true, std::memory_order_relaxed)) {
        orig_seq_enableSensor(seq_q, acc_h, 0, 0, 0);
    }

    ASensorEvent ev[64];
    for (;;) {
        int ident = pollOnce(500, nullptr, nullptr, nullptr);
        if (ident == ALOOPER_POLL_ERROR) break;
        if (ident != VG_LOOPER_ID) continue;
        ssize_t n;
        while ((n = getEvents(q, ev, 64)) > 0) {
            for (ssize_t i = 0; i < n; i++) {
                if (ev[i].type == ASENSOR_TYPE_ACCELEROMETER) {
                    if (__builtin_expect(g_acc_handle.load(std::memory_order_relaxed) == -1, 0)) {
                        g_acc_handle.store(ev[i].sensor, std::memory_order_relaxed);
                    }
                    feed_accel(ev[i]);
                } else if (ev[i].type == ASENSOR_TYPE_MAGNETIC_FIELD || ev[i].type == 2) {
                    feed_mag_cal(ev[i]);
                }
            }
        }
    }
    own_state.store(-1, std::memory_order_release);
    return nullptr;
}

static inline void ensure_sensor_thread_started() {
    if (__builtin_expect(!own_started.test_and_set(std::memory_order_relaxed), 0)) {
        pthread_t th;
        if (pthread_create(&th, nullptr, sensor_thread_main, nullptr) == 0) pthread_detach(th);
        else own_state.store(-1, std::memory_order_relaxed);
    }
}

// =====================================================================================================
// 1. NDK PIPELINE (CODM) — Calibrated ASensorEventQueue* in libandroid.so
// =====================================================================================================

ssize_t hook_ASensorEventQueue_getEvents(ASensorEventQueue* queue, ASensorEvent* events, size_t count) {
    if (g_is_own_thread) return orig_getEvents(queue, events, count);
    ensure_sensor_thread_started();

    if (__builtin_expect(g_pending_synth && queue == g_ndk_gyro_queue.load(std::memory_order_relaxed) && count >= 1, 0)) {
        g_pending_synth = false;
        int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
        if (handle != -1) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(events[0], handle, wx, wy, wz, vg.latest_ts.load(std::memory_order_relaxed));
            return 1;
        }
    }

    g_in_ndk_call = true;
    ssize_t n = orig_getEvents(queue, events, count);
    g_in_ndk_call = false;
    if (n <= 0) return n;

    const int state = own_state.load(std::memory_order_acquire);
    if (__builtin_expect(state == 1, 1)) {
        const float wx = vg.out_x.load(std::memory_order_relaxed);
        const float wy = vg.out_y.load(std::memory_order_relaxed);
        const float wz = vg.out_z.load(std::memory_order_relaxed);
        bool is_gyro_q = (queue == g_ndk_gyro_queue.load(std::memory_order_relaxed));
        const bool game_wants_acc = g_game_wants_accel_on_gyro_q.load(std::memory_order_relaxed);

        bool emitted_gyro_in_batch = false;
        int64_t batch_ts = 0;

        for (ssize_t i = 0; i < n; i++) {
            ASensorEvent& e = events[i];
            if (e.timestamp > batch_ts) batch_ts = e.timestamp;

            if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4) {
                if (__builtin_expect(g_gyro_handle.load(std::memory_order_relaxed) == -1, 0)) {
                    g_gyro_handle.store(e.sensor, std::memory_order_relaxed);
                    g_ndk_gyro_queue.store(queue, std::memory_order_relaxed);
                    is_gyro_q = true;
                }
                if (__builtin_expect(!g_hijacked_ndk_accel.load(std::memory_order_relaxed) && g_hw_accel != nullptr, 0)) {
                    g_hijacked_ndk_accel.store(true, std::memory_order_relaxed);
                    g_in_ndk_call = true;
                    if (orig_registerSensor) orig_registerSensor(queue, g_hw_accel, 0, 0);
                    else if (orig_enableSensor) orig_enableSensor(queue, g_hw_accel);
                    if (orig_setEventRate) orig_setEventRate(queue, g_hw_accel, 0);
                    g_in_ndk_call = false;
                }

                write_synthetic_gyro(e, e.sensor, wx, wy, wz, e.timestamp);
                emitted_gyro_in_batch = true;
                g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
            } else if (e.type == ASENSOR_TYPE_ACCELEROMETER && is_gyro_q && !game_wants_acc) {
                int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
                if (handle != -1) {
                    write_synthetic_gyro(e, handle, wx, wy, wz, e.timestamp);
                    emitted_gyro_in_batch = true;
                    g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
                }
            }
        }

        uint64_t cur_seq = vg.seq.load(std::memory_order_acquire);
        if (is_gyro_q && !emitted_gyro_in_batch && cur_seq != g_last_emitted_seq) {
            int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
            if (handle != -1) {
                g_last_emitted_seq = cur_seq;
                if ((size_t)n < count) {
                    write_synthetic_gyro(events[n], handle, wx, wy, wz, batch_ts);
                    n++;
                } else {
                    g_pending_synth = true;
                }
            }
        }
        return n;
    }

    std::lock_guard<std::mutex> lock(vg_lock);
    for (ssize_t i = 0; i < n; i++) {
        ASensorEvent& e = events[i];
        if (e.type == ASENSOR_TYPE_ACCELEROMETER) {
            feed_accel(e);
        } else if (e.type == ASENSOR_TYPE_MAGNETIC_FIELD || e.type == 2) {
            feed_mag_cal(e);
        } else if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(e, e.sensor, wx, wy, wz, e.timestamp);
        }
    }
    return n;
}

static void track_ndk_subscription(ASensorEventQueue* queue, ASensor const* sensor) {
    if (g_is_own_thread || !fn_getSensorType || !sensor) return;
    ensure_sensor_thread_started();
    int type = fn_getSensorType(sensor);
    if (type == ASENSOR_TYPE_GYROSCOPE || type == 4) {
        g_ndk_gyro_queue.store(queue, std::memory_order_relaxed);
    } else if (type == ASENSOR_TYPE_ACCELEROMETER) {
        if (queue == g_ndk_gyro_queue.load(std::memory_order_relaxed)) {
            g_game_wants_accel_on_gyro_q.store(true, std::memory_order_relaxed);
        }
    }
}

int hook_ASensorEventQueue_setEventRate(ASensorEventQueue* queue, ASensor const* sensor, int32_t) {
    track_ndk_subscription(queue, sensor);
    g_in_ndk_call = true;
    int res = orig_setEventRate(queue, sensor, 0);
    g_in_ndk_call = false;
    return res;
}

int hook_ASensorEventQueue_registerSensor(ASensorEventQueue* queue, ASensor const* sensor, int32_t, int64_t) {
    track_ndk_subscription(queue, sensor);
    g_in_ndk_call = true;
    int res = orig_registerSensor(queue, sensor, 0, 0);
    g_in_ndk_call = false;
    return res;
}

int hook_ASensorEventQueue_enableSensor(ASensorEventQueue* queue, ASensor const* sensor) {
    track_ndk_subscription(queue, sensor);
    g_in_ndk_call = true;
    int res = orig_enableSensor(queue, sensor);
    if (res >= 0 && orig_setEventRate) orig_setEventRate(queue, sensor, 0);
    g_in_ndk_call = false;
    return res;
}

// =====================================================================================================
// 2. LIBSENSOR / JAVA PIPELINE (BGMI) — Calibrated android::SensorEventQueue* in libsensor.so
// =====================================================================================================

ssize_t hook_SensorEventQueue_read(void* queue, ASensorEvent* events, size_t count) {
    if (g_is_own_thread || g_in_ndk_call) {
        return orig_seq_read(queue, events, count);
    }
    ensure_sensor_thread_started();

    if (__builtin_expect(g_pending_synth && queue == g_seq_gyro_queue.load(std::memory_order_relaxed) && count >= 1, 0)) {
        g_pending_synth = false;
        int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
        if (handle != -1) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(events[0], handle, wx, wy, wz, vg.latest_ts.load(std::memory_order_relaxed));
            return 1;
        }
    }

    ssize_t n = orig_seq_read(queue, events, count);
    if (n <= 0) return n;

    const int state = own_state.load(std::memory_order_acquire);
    if (__builtin_expect(state == 1, 1)) {
        const float wx = vg.out_x.load(std::memory_order_relaxed);
        const float wy = vg.out_y.load(std::memory_order_relaxed);
        const float wz = vg.out_z.load(std::memory_order_relaxed);
        bool is_gyro_q = (queue == g_seq_gyro_queue.load(std::memory_order_relaxed));
        const bool game_wants_acc = g_game_wants_accel_on_gyro_q.load(std::memory_order_relaxed);

        bool emitted_gyro_in_batch = false;
        int64_t batch_ts = 0;

        for (ssize_t i = 0; i < n; i++) {
            ASensorEvent& e = events[i];
            if (e.timestamp > batch_ts) batch_ts = e.timestamp;

            if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4) {
                g_gyro_handle.store(e.sensor, std::memory_order_relaxed);
                if (!is_gyro_q) {
                    g_seq_gyro_queue.store(queue, std::memory_order_relaxed);
                    is_gyro_q = true;
                }
                int32_t acc_h = g_acc_handle.load(std::memory_order_relaxed);
                if (__builtin_expect(!g_hijacked_seq_accel.load(std::memory_order_relaxed) && orig_seq_enableSensor && acc_h != -1, 0)) {
                    g_hijacked_seq_accel.store(true, std::memory_order_relaxed);
                    orig_seq_enableSensor(queue, acc_h, 0, 0, 0);
                }

                write_synthetic_gyro(e, e.sensor, wx, wy, wz, e.timestamp);
                emitted_gyro_in_batch = true;
                g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
            } else if (e.type == ASENSOR_TYPE_ACCELEROMETER && is_gyro_q && !game_wants_acc) {
                int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
                if (handle != -1) {
                    write_synthetic_gyro(e, handle, wx, wy, wz, e.timestamp);
                    emitted_gyro_in_batch = true;
                    g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
                }
            }
        }

        uint64_t cur_seq = vg.seq.load(std::memory_order_acquire);
        if (is_gyro_q && !emitted_gyro_in_batch && cur_seq != g_last_emitted_seq) {
            int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
            if (handle != -1) {
                g_last_emitted_seq = cur_seq;
                if ((size_t)n < count) {
                    write_synthetic_gyro(events[n], handle, wx, wy, wz, batch_ts);
                    n++;
                } else {
                    g_pending_synth = true;
                }
            }
        }
        return n;
    }

    std::lock_guard<std::mutex> lock(vg_lock);
    for (ssize_t i = 0; i < n; i++) {
        ASensorEvent& e = events[i];
        if (e.type == ASENSOR_TYPE_ACCELEROMETER) {
            feed_accel(e);
        } else if (e.type == ASENSOR_TYPE_MAGNETIC_FIELD || e.type == 2) {
            feed_mag_cal(e);
        } else if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(e, e.sensor, wx, wy, wz, e.timestamp);
        }
    }
    return n;
}

int hook_SensorEventQueue_enableSensor(const void* queue, int32_t handle, int32_t /*us*/, int64_t /*maxBatch*/, int reservedFlags) {
    if (g_is_own_thread || g_in_ndk_call) {
        return orig_seq_enableSensor(queue, handle, 0, 0, reservedFlags);
    }
    ensure_sensor_thread_started();

    if (handle == g_gyro_handle.load(std::memory_order_relaxed)) {
        g_seq_gyro_queue.store(const_cast<void*>(queue), std::memory_order_relaxed);
    } else if (handle == g_acc_handle.load(std::memory_order_relaxed)) {
        if (queue == g_seq_gyro_queue.load(std::memory_order_relaxed)) {
            g_game_wants_accel_on_gyro_q.store(true, std::memory_order_relaxed);
        }
    }

    int res = orig_seq_enableSensor(queue, handle, 0, 0, reservedFlags);
    int32_t acc_h = g_acc_handle.load(std::memory_order_relaxed);
    if (res >= 0 && queue == g_seq_gyro_queue.load(std::memory_order_relaxed) && acc_h != -1 &&
        !g_hijacked_seq_accel.exchange(true, std::memory_order_relaxed)) {
        orig_seq_enableSensor(queue, acc_h, 0, 0, 0);
    }
    return res;
}

int hook_SensorEventQueue_enableSensorPtr(const void* queue, const void* sensor, int32_t /*us*/) {
    return orig_seq_enableSensorPtr(queue, sensor, 0);
}

int hook_SensorEventQueue_setEventRate(const void* queue, const void* sensor, int64_t /*ns*/) {
    return orig_seq_setEventRate(queue, sensor, 0);
}

void install_hook(bool is_codm) {
    void* libandroid = dlopen("libandroid.so", RTLD_NOW);
    if (libandroid) {
        fn_getSensorType   = (getSensorType_t)dlsym(libandroid, "ASensor_getType");
        fn_getSensorHandle = (getSensorHandle_t)dlsym(libandroid, "ASensor_getHandle");
        void* target_get   = dlsym(libandroid, "ASensorEventQueue_getEvents");
        void* target_rate  = dlsym(libandroid, "ASensorEventQueue_setEventRate");
        void* target_reg   = dlsym(libandroid, "ASensorEventQueue_registerSensor");
        void* target_en    = dlsym(libandroid, "ASensorEventQueue_enableSensor");

        if (target_get)  DobbyHook(target_get,  (dobby_dummy_func_t)hook_ASensorEventQueue_getEvents,      (dobby_dummy_func_t*)&orig_getEvents);
        if (target_rate) DobbyHook(target_rate, (dobby_dummy_func_t)hook_ASensorEventQueue_setEventRate,   (dobby_dummy_func_t*)&orig_setEventRate);
        if (target_reg)  DobbyHook(target_reg,  (dobby_dummy_func_t)hook_ASensorEventQueue_registerSensor, (dobby_dummy_func_t*)&orig_registerSensor);
        if (target_en)   DobbyHook(target_en,   (dobby_dummy_func_t)hook_ASensorEventQueue_enableSensor,   (dobby_dummy_func_t*)&orig_enableSensor);
    }

    if (!is_codm) {
        void* libsensor = dlopen("libsensor.so", RTLD_NOW);
        if (libsensor) {
            void* seq_read = dlsym(libsensor, "_ZN7android16SensorEventQueue4readEP12ASensorEventm");
            if (!seq_read) seq_read = dlsym(libsensor, "_ZN7android16SensorEventQueue4readEP12ASensorEventj");

            void* seq_en = dlsym(libsensor, "_ZNK7android16SensorEventQueue12enableSensorEiiili");
            if (!seq_en) seq_en = dlsym(libsensor, "_ZNK7android16SensorEventQueue12enableSensorEiiixi");
            if (!seq_en) seq_en = dlsym(libsensor, "_ZNK7android16SensorEventQueue12enableSensorEiiil");

            void* seq_en_ptr = dlsym(libsensor, "_ZNK7android16SensorEventQueue12enableSensorEPKNS_6SensorEi");

            void* seq_rate = dlsym(libsensor, "_ZNK7android16SensorEventQueue12setEventRateEPKNS_6SensorEl");
            if (!seq_rate) seq_rate = dlsym(libsensor, "_ZNK7android16SensorEventQueue12setEventRateEPKNS_6SensorEx");

            if (seq_read)   DobbyHook(seq_read,   (dobby_dummy_func_t)hook_SensorEventQueue_read,            (dobby_dummy_func_t*)&orig_seq_read);
            if (seq_en)     DobbyHook(seq_en,     (dobby_dummy_func_t)hook_SensorEventQueue_enableSensor,    (dobby_dummy_func_t*)&orig_seq_enableSensor);
            if (seq_en_ptr) DobbyHook(seq_en_ptr, (dobby_dummy_func_t)hook_SensorEventQueue_enableSensorPtr, (dobby_dummy_func_t*)&orig_seq_enableSensorPtr);
            if (seq_rate)   DobbyHook(seq_rate,   (dobby_dummy_func_t)hook_SensorEventQueue_setEventRate,    (dobby_dummy_func_t*)&orig_seq_setEventRate);
        }
    }
}

class GyroModifier : public zygisk::ModuleBase {
public:
    void onLoad(zygisk::Api* api, JNIEnv* env) override { this->api = api; this->env = env; }

    void preAppSpecialize(zygisk::AppSpecializeArgs* args) override {
        if (!args || !args->nice_name) {
            api->setOption(zygisk::Option::DLCLOSE_MODULE_LIBRARY);
            return;
        }
        const char* process = env->GetStringUTFChars(args->nice_name, nullptr);
        if (!process) {
            api->setOption(zygisk::Option::DLCLOSE_MODULE_LIBRARY);
            return;
        }
        static const char* const codm_targets[] = {
            "com.activision.callofduty.shooter",
            "com.garena.game.codm",
            "com.tencent.tmgp.cod"
        };
        static const char* const pubg_targets[] = {
            "com.tencent.ig",
            "com.pubg.imobile",
            "com.pubg.krmobile",
            "com.vng.pubgmobile",
            "com.rekoo.pubgm"
        };
        for (const char* t : codm_targets) {
            if (strcmp(process, t) == 0) { enable_hack = true; is_codm = true; break; }
        }
        if (!enable_hack) {
            for (const char* t : pubg_targets) {
                if (strcmp(process, t) == 0) { enable_hack = true; is_codm = false; break; }
            }
        }
        env->ReleaseStringUTFChars(args->nice_name, process);

        if (!enable_hack) {
            api->setOption(zygisk::Option::DLCLOSE_MODULE_LIBRARY);
            return;
        }

        codm_opt::detect_cpu_topology();
    }

    void postAppSpecialize(const zygisk::AppSpecializeArgs*) override {
        if (enable_hack) {
            install_hook(is_codm);
            if (is_codm) {
                codm_opt::start();
            }
        }
    }

    void preServerSpecialize(zygisk::ServerSpecializeArgs*) override {
        api->setOption(zygisk::Option::DLCLOSE_MODULE_LIBRARY);
    }

private:
    zygisk::Api* api = nullptr;
    JNIEnv* env = nullptr;
    bool enable_hack = false;
    bool is_codm = false;
};
REGISTER_ZYGISK_MODULE(GyroModifier)
