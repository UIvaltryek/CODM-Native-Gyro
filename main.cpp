#include <android/dlext.h>
#include <android/sensor.h>
#include <android/looper.h>
#include <dlfcn.h>
#include <elf.h>
#include <errno.h>
#include <fcntl.h>
#include <link.h>
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/personality.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/sysmacros.h>
#include <sys/system_properties.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <sys/xattr.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <atomic>
#include <mutex>
#include <vector>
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
// ISOLATED CODM 32-BIT ABI SPOOF (VFS Mount-NS + COW /dev/__properties__ + PER_LINUX32; Clean libanogs/libc)
// =====================================================================================================

namespace codm_abi {

#if defined(__arm__)

#ifndef PER_LINUX32
#define PER_LINUX32 0x0008
#endif
#ifndef R_ARM_GLOB_DAT
#define R_ARM_GLOB_DAT 21
#endif
#ifndef R_ARM_JUMP_SLOT
#define R_ARM_JUMP_SLOT 22
#endif

static constexpr size_t kMaxPatches = 24;

struct RawPropInfo {
    uint32_t serial;
    char value[PROP_VALUE_MAX];
    char name[1];
};
static_assert(offsetof(RawPropInfo, name) == 96, "Unexpected Bionic prop_info layout");

struct PropPatch {
    char path[160];
    uint32_t file_off;
    char name[64];
    char value[PROP_VALUE_MAX];
};

struct CompanionReq {
    pid_t pid;
    uint32_t count;
    PropPatch patches[kMaxPatches];
};

struct PropVma {
    uintptr_t start;
    uintptr_t end;
    uint64_t file_off;
    char path[160];
};

struct TargetProp {
    const char* name;
    const char* value;
};

static constexpr TargetProp kTargetProps[] = {
    {"ro.product.cpu.abilist64",             ""},
    {"ro.system.product.cpu.abilist64",      ""},
    {"ro.vendor.product.cpu.abilist64",      ""},
    {"ro.odm.product.cpu.abilist64",         ""},
    {"ro.product.cpu.abilist",               "armeabi-v7a,armeabi"},
    {"ro.system.product.cpu.abilist",        "armeabi-v7a,armeabi"},
    {"ro.vendor.product.cpu.abilist",        "armeabi-v7a,armeabi"},
    {"ro.odm.product.cpu.abilist",           "armeabi-v7a,armeabi"},
    {"ro.product.cpu.abi",                   "armeabi-v7a"},
    {"ro.system.product.cpu.abi",            "armeabi-v7a"},
    {"ro.vendor.product.cpu.abi",            "armeabi-v7a"},
    {"ro.odm.product.cpu.abi",               "armeabi-v7a"},
    {"ro.product.cpu.abi2",                  "armeabi"},
    {"ro.zygote",                            "zygote32"},
    {"dalvik.vm.isa.arm64.features",         ""},
    {"dalvik.vm.isa.arm64.variant",          ""},
    {"ro.dalvik.vm.isa.arm64",               ""},
    {"init.svc.zygote_secondary",            ""},
    {"init.svc_debug_pid.zygote_secondary",  ""},
    {"ro.boottime.zygote_secondary",         ""},
};

static constexpr const char kFakeCpuInfo[] =
    "processor\t: 0\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 1\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 2\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 3\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 4\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 5\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 6\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "processor\t: 7\n"
    "model name\t: ARMv7 Processor rev 4 (v7l)\n"
    "BogoMIPS\t: 26.00\n"
    "Features\t: half thumb fastmult vfp edsp neon vfpv3 tls vfpv4 idiva idivt vfpd32 lpae evtstrm aes pmull sha1 sha2 crc32\n"
    "CPU implementer\t: 0x41\n"
    "CPU architecture: 7\n"
    "CPU variant\t: 0x1\n"
    "CPU part\t: 0xd05\n"
    "CPU revision\t: 0\n\n"
    "Hardware\t: MT6835\n";

static bool read_exact(int fd, void* buf, size_t len) {
    auto* p = static_cast<uint8_t*>(buf);
    while (len > 0) {
        ssize_t n = read(fd, p, len);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += n;
        len -= static_cast<size_t>(n);
    }
    return true;
}

static bool write_exact(int fd, const void* buf, size_t len) {
    const auto* p = static_cast<const uint8_t*>(buf);
    while (len > 0) {
        ssize_t n = write(fd, p, len);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        p += n;
        len -= static_cast<size_t>(n);
    }
    return true;
}

static bool patch_prop_at(void* base, size_t region_len, uint32_t off,
                          const char* expected_name, const char* fake_val) {
    if (!base || !expected_name || !fake_val) return false;
    size_t name_len = strlen(expected_name);
    if (static_cast<size_t>(off) + 96 + name_len + 1 > region_len) return false;

    auto* pi = reinterpret_cast<RawPropInfo*>(static_cast<uint8_t*>(base) + off);
    if (strcmp(pi->name, expected_name) != 0) return false;

    uint32_t old_serial = __atomic_load_n(&pi->serial, __ATOMIC_RELAXED);
    if ((old_serial & (1u << 16)) != 0) return false;  // Skip long properties

    size_t new_len = strlen(fake_val);
    if (new_len >= PROP_VALUE_MAX) new_len = PROP_VALUE_MAX - 1;
    memcpy(pi->value, fake_val, new_len);
    memset(pi->value + new_len, 0, PROP_VALUE_MAX - new_len);

    uint32_t new_serial = (static_cast<uint32_t>(new_len) << 24) | ((old_serial + 2u) & 0x00FFFFFEu);
    __atomic_store_n(&pi->serial, new_serial, __ATOMIC_RELEASE);
    return true;
}

// =====================================================================================================
// Companion (Runs as root in daemon context; forks before setns so daemon namespace stays untouched)
// =====================================================================================================

static void companion_apply_mounts(const CompanionReq& req) {
    if (req.pid <= 1) return;

    char ns_path[64];
    snprintf(ns_path, sizeof(ns_path), "/proc/%d/ns/mnt", req.pid);
    int ns_fd = open(ns_path, O_RDONLY);
    if (ns_fd < 0) return;

    if (setns(ns_fd, CLONE_NEWNS) != 0) {
        close(ns_fd);
        return;
    }
    close(ns_fd);

    char stage[64];
    snprintf(stage, sizeof(stage), "/dev/.vg_%d", req.pid);
    mkdir(stage, 0755);
    if (mount("tmpfs", stage, "tmpfs", MS_NOSUID | MS_NODEV, "mode=0755,size=8m") != 0) {
        rmdir(stage);
        return;
    }

    static constexpr const char kSysFileCtx[] = "u:object_r:system_file:s0";

    // 1. Bind-mount fake 32-bit ARMv7 /proc/cpuinfo
    {
        char cpu_dst[96];
        snprintf(cpu_dst, sizeof(cpu_dst), "%s/cpuinfo", stage);
        int fd = open(cpu_dst, O_CREAT | O_WRONLY | O_TRUNC, 0444);
        if (fd >= 0) {
            bool ok = write_exact(fd, kFakeCpuInfo, sizeof(kFakeCpuInfo) - 1);
            close(fd);
            if (ok) {
                chmod(cpu_dst, 0444);
                lsetxattr(cpu_dst, "security.selinux", kSysFileCtx, sizeof(kSysFileCtx), 0);
                mount(cpu_dst, "/proc/cpuinfo", nullptr, MS_BIND, nullptr);
                mount(nullptr, "/proc/cpuinfo", nullptr, MS_BIND | MS_REMOUNT | MS_RDONLY, nullptr);
            }
        }
    }

    // 2. Copy, patch, relabel, and bind-mount each targeted /dev/__properties__/* file
    std::vector<std::string_view> seen_paths;
    uint32_t count = req.count > kMaxPatches ? kMaxPatches : req.count;
    for (uint32_t i = 0; i < count; ++i) {
        const char* src = req.patches[i].path;
        if (!src[0]) continue;

        bool already = false;
        for (uint32_t j = 0; j < i; ++j) {
            if (strcmp(req.patches[j].path, src) == 0) { already = true; break; }
        }
        if (already) continue;

        struct stat st{};
        if (stat(src, &st) != 0 || st.st_size <= 0 || st.st_size > 4 * 1024 * 1024) continue;

        int sfd = open(src, O_RDONLY);
        if (sfd < 0) continue;

        std::vector<uint8_t> buf(static_cast<size_t>(st.st_size));
        bool rok = read_exact(sfd, buf.data(), buf.size());
        close(sfd);
        if (!rok) continue;

        bool patched_any = false;
        for (uint32_t k = i; k < count; ++k) {
            if (strcmp(req.patches[k].path, src) == 0) {
                if (patch_prop_at(buf.data(), buf.size(), req.patches[k].file_off,
                                  req.patches[k].name, req.patches[k].value)) {
                    patched_any = true;
                }
            }
        }
        if (!patched_any) continue;

        char dst[96];
        snprintf(dst, sizeof(dst), "%s/prop_%u", stage, i);
        int dfd = open(dst, O_CREAT | O_WRONLY | O_TRUNC, 0444);
        if (dfd < 0) continue;
        bool wok = write_exact(dfd, buf.data(), buf.size());
        close(dfd);
        if (!wok) continue;

        chmod(dst, st.st_mode & 07777);
        char se_ctx[256] = {0};
        ssize_t se_len = lgetxattr(src, "security.selinux", se_ctx, sizeof(se_ctx) - 1);
        if (se_len > 0) {
            lsetxattr(dst, "security.selinux", se_ctx, static_cast<size_t>(se_len), 0);
        } else {
            lsetxattr(dst, "security.selinux", kSysFileCtx, sizeof(kSysFileCtx), 0);
        }

        mount(dst, src, nullptr, MS_BIND, nullptr);
        mount(nullptr, src, nullptr, MS_BIND | MS_REMOUNT | MS_RDONLY, nullptr);
    }

    // 3. Hide 64-bit library directories behind empty read-only tmpfs mounts
    static constexpr const char* kLib64Dirs[] = {
        "/system/lib64",
        "/vendor/lib64",
        "/system_ext/lib64",
        "/odm/lib64",
    };
    for (const char* dir : kLib64Dirs) {
        struct stat st{};
        if (lstat(dir, &st) == 0 && S_ISDIR(st.st_mode)) {
            if (mount("tmpfs", dir, "tmpfs", MS_NOSUID | MS_NODEV, "mode=0555,size=4k") == 0) {
                lsetxattr(dir, "security.selinux", kSysFileCtx, sizeof(kSysFileCtx), 0);
                mount(nullptr, dir, nullptr, MS_REMOUNT | MS_RDONLY | MS_NOSUID | MS_NODEV, nullptr);
            }
        }
    }

    // Detach staging tmpfs and remove temporary mountpoint from /dev
    umount2(stage, MNT_DETACH);
    rmdir(stage);
}

static void companion_entry(int client) {
    CompanionReq req{};
    uint8_t ack = 0;
    if (read_exact(client, &req, sizeof(req))) {
        pid_t child = fork();
        if (child == 0) {
            companion_apply_mounts(req);
            _exit(0);
        } else if (child > 0) {
            int status = 0;
            waitpid(child, &status, 0);
            ack = 1;
        }
    }
    write_exact(client, &ack, 1);
}

// =====================================================================================================
// Pre-Specialize (Runs as UID 0 in CODM's forked child: isolate mount-NS + COW property remap + PER_LINUX32)
// =====================================================================================================

static bool find_prop_vma(uintptr_t addr, PropVma& out) {
    FILE* fp = fopen("/proc/self/maps", "r");
    if (!fp) return false;

    bool found = false;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        unsigned long long start = 0, end = 0, foff = 0;
        char perms[8] = {0};
        char path[256] = {0};
        if (sscanf(line, "%llx-%llx %4s %llx %*x:%*x %*u %255s",
                   &start, &end, perms, &foff, path) == 5) {
            if (addr >= static_cast<uintptr_t>(start) && addr < static_cast<uintptr_t>(end)) {
                if (strncmp(path, "/dev/__properties__/", 20) == 0) {
                    out.start = static_cast<uintptr_t>(start);
                    out.end = static_cast<uintptr_t>(end);
                    out.file_off = foff;
                    strncpy(out.path, path, sizeof(out.path) - 1);
                    out.path[sizeof(out.path) - 1] = '\0';
                    found = true;
                }
                break;
            }
        }
    }
    fclose(fp);
    return found;
}

static void prepare_pre_specialize(zygisk::Api* api) {
    // 1. Resolve target properties so Bionic maps their backing /dev/__properties__/* files
    CompanionReq req{};
    req.pid = getpid();
    req.count = 0;

    std::vector<PropVma> vmas;
    for (const auto& tp : kTargetProps) {
        if (req.count >= kMaxPatches) break;
        const prop_info* pi = __system_property_find(tp.name);
        if (!pi) continue;

        const auto* raw = reinterpret_cast<const RawPropInfo*>(pi);
        if (strcmp(raw->name, tp.name) != 0) continue;

        PropVma vma{};
        if (!find_prop_vma(reinterpret_cast<uintptr_t>(pi), vma)) continue;

        PropPatch& p = req.patches[req.count++];
        strncpy(p.path, vma.path, sizeof(p.path) - 1);
        p.path[sizeof(p.path) - 1] = '\0';
        p.file_off = static_cast<uint32_t>((reinterpret_cast<uintptr_t>(pi) - vma.start) + vma.file_off);
        strncpy(p.name, tp.name, sizeof(p.name) - 1);
        p.name[sizeof(p.name) - 1] = '\0';
        strncpy(p.value, tp.value, sizeof(p.value) - 1);
        p.value[sizeof(p.value) - 1] = '\0';

        bool seen = false;
        for (const auto& existing : vmas) {
            if (existing.start == vma.start) { seen = true; break; }
        }
        if (!seen) vmas.push_back(vma);
    }

    // 2. Create private mount namespace for CODM and let root companion apply VFS mounts
    if (unshare(CLONE_NEWNS) == 0) {
        mount(nullptr, "/", nullptr, MS_REC | MS_SLAVE, nullptr);
        if (api) {
            int cfd = api->connectCompanion();
            if (cfd >= 0) {
                uint8_t ack = 0;
                if (write_exact(cfd, &req, sizeof(req))) {
                    read_exact(cfd, &ack, 1);
                }
                close(cfd);
            }
        }
    }

    // 3. Remap already-mapped /dev/__properties__ VMAs privately (COW) and ensure all target props are patched
    for (const auto& vma : vmas) {
        size_t len = vma.end - vma.start;
        if (len == 0) continue;

        int fd = open(vma.path, O_RDONLY);
        if (fd < 0) continue;

        void* mapped = mmap(reinterpret_cast<void*>(vma.start), len,
                            PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_FIXED,
                            fd, static_cast<off_t>(vma.file_off));
        close(fd);
        if (mapped == MAP_FAILED) continue;

        for (uint32_t i = 0; i < req.count; ++i) {
            const PropPatch& p = req.patches[i];
            if (strcmp(p.path, vma.path) != 0) continue;
            if (p.file_off < vma.file_off) continue;
            uint32_t rel_off = static_cast<uint32_t>(p.file_off - vma.file_off);
            patch_prop_at(mapped, len, rel_off, p.name, p.value);
        }
        mprotect(mapped, len, PROT_READ);
    }

    // 4. Switch kernel uname() execution personality to 32-bit for raw syscalls
    personality(PER_LINUX32);
}

// =====================================================================================================
// Post-Specialize (JNI Build + os.arch + Clean Unity/GCloud-only GOT hooks; libanogs.so untouched)
// =====================================================================================================

using uname_t = int (*)(struct utsname*);
using android_dlopen_ext_t = void* (*)(const char*, int, const android_dlextinfo*);
using dlopen_t = void* (*)(const char*, int);

static std::atomic<bool> post_hooked{false};
static std::mutex patch_mtx;

static uname_t orig_javacore_uname = nullptr;
static android_dlopen_ext_t orig_android_dlopen_ext = nullptr;
static dlopen_t orig_art_dlopen = nullptr;

static bool is_64bit_bin_path(const char* path) {
    if (!path) return false;
    return strcmp(path, "/system/bin/app_process64") == 0 ||
           strcmp(path, "/system/bin/linker64") == 0 ||
           strcmp(path, "/apex/com.android.runtime/bin/linker64") == 0;
}

static int hooked_uname(struct utsname* buf) {
    int ret = orig_javacore_uname ? orig_javacore_uname(buf) : ::uname(buf);
    if (ret == 0 && buf) {
        strncpy(buf->machine, "armv7l", sizeof(buf->machine) - 1);
        buf->machine[sizeof(buf->machine) - 1] = '\0';
    }
    return ret;
}

static int hooked_access(const char* pathname, int mode) {
    if (is_64bit_bin_path(pathname)) {
        errno = ENOENT;
        return -1;
    }
    return ::access(pathname, mode);
}

static int hooked_faccessat(int dirfd, const char* pathname, int mode, int flags) {
    if (is_64bit_bin_path(pathname)) {
        errno = ENOENT;
        return -1;
    }
    return ::faccessat(dirfd, pathname, mode, flags);
}

static int hooked_stat(const char* pathname, struct stat* st) {
    if (is_64bit_bin_path(pathname)) {
        errno = ENOENT;
        return -1;
    }
    return ::stat(pathname, st);
}

static int hooked_lstat(const char* pathname, struct stat* st) {
    if (is_64bit_bin_path(pathname)) {
        errno = ENOENT;
        return -1;
    }
    return ::lstat(pathname, st);
}

static void patch_loaded_game_libs();
static void* hooked_game_dlopen(const char* filename, int flags);

// Strictly Unity/GCloud libraries — NEVER touch libanogs.so or libanort.so
static bool is_target_game_lib(const char* name) {
    if (!name) return false;
    return strstr(name, "libunity.so") != nullptr ||
           strstr(name, "libgcloud.so") != nullptr ||
           strstr(name, "libgcloudcore.so") != nullptr ||
           strstr(name, "libtgpa.so") != nullptr;
}

static int get_page_prot(uintptr_t addr) {
    FILE* fp = fopen("/proc/self/maps", "r");
    if (!fp) return PROT_READ | PROT_WRITE;

    int prot = PROT_READ | PROT_WRITE;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        unsigned long long start = 0, end = 0;
        char perms[8] = {0};
        if (sscanf(line, "%llx-%llx %4s", &start, &end, perms) == 3) {
            if (addr >= static_cast<uintptr_t>(start) && addr < static_cast<uintptr_t>(end)) {
                prot = 0;
                if (perms[0] == 'r') prot |= PROT_READ;
                if (perms[1] == 'w') prot |= PROT_WRITE;
                if (perms[2] == 'x') prot |= PROT_EXEC;
                break;
            }
        }
    }
    fclose(fp);
    return prot;
}

static void* resolve_replacement(const char* sym) {
    if (!sym) return nullptr;
    if (strcmp(sym, "uname") == 0)     return reinterpret_cast<void*>(hooked_uname);
    if (strcmp(sym, "access") == 0)    return reinterpret_cast<void*>(hooked_access);
    if (strcmp(sym, "faccessat") == 0) return reinterpret_cast<void*>(hooked_faccessat);
    if (strcmp(sym, "stat") == 0)      return reinterpret_cast<void*>(hooked_stat);
    if (strcmp(sym, "lstat") == 0)     return reinterpret_cast<void*>(hooked_lstat);
    if (strcmp(sym, "dlopen") == 0)    return reinterpret_cast<void*>(hooked_game_dlopen);
    return nullptr;
}

static void patch_rel_table(uintptr_t base, const Elf32_Rel* rels, size_t count,
                            const Elf32_Sym* symtab, const char* strtab, uintptr_t pagesize) {
    if (!rels || !symtab || !strtab) return;
    for (size_t i = 0; i < count; ++i) {
        uint32_t rtype = ELF32_R_TYPE(rels[i].r_info);
        if (rtype != R_ARM_JUMP_SLOT && rtype != R_ARM_GLOB_DAT) continue;
        uint32_t sym_idx = ELF32_R_SYM(rels[i].r_info);
        const char* sym_name = strtab + symtab[sym_idx].st_name;
        void* rep = resolve_replacement(sym_name);
        if (!rep) continue;

        auto** slot = reinterpret_cast<void**>(base + rels[i].r_offset);
        if (*slot == rep) continue;

        uintptr_t page = reinterpret_cast<uintptr_t>(slot) & ~(pagesize - 1);
        int orig_prot = get_page_prot(page);
        if ((orig_prot & PROT_WRITE) == 0) {
            if (mprotect(reinterpret_cast<void*>(page), pagesize, orig_prot | PROT_WRITE) != 0) {
                continue;
            }
        }
        *slot = rep;
        if ((orig_prot & PROT_WRITE) == 0) {
            mprotect(reinterpret_cast<void*>(page), pagesize, orig_prot);
        }
    }
}

static int dl_phdr_patch_cb(struct dl_phdr_info* info, size_t, void*) {
    if (!info || !info->dlpi_name || !is_target_game_lib(info->dlpi_name)) return 0;

    uintptr_t base = static_cast<uintptr_t>(info->dlpi_addr);
    const Elf32_Dyn* dyn = nullptr;
    for (Elf32_Half i = 0; i < info->dlpi_phnum; ++i) {
        if (info->dlpi_phdr[i].p_type == PT_DYNAMIC) {
            dyn = reinterpret_cast<const Elf32_Dyn*>(base + info->dlpi_phdr[i].p_vaddr);
            break;
        }
    }
    if (!dyn) return 0;

    uintptr_t symtab_v = 0, strtab_v = 0, jmprel_v = 0, rel_v = 0;
    size_t pltrelsz = 0, relsz = 0;
    bool plt_is_rel = true;

    for (const Elf32_Dyn* d = dyn; d->d_tag != DT_NULL; ++d) {
        switch (d->d_tag) {
            case DT_SYMTAB:   symtab_v = d->d_un.d_ptr; break;
            case DT_STRTAB:   strtab_v = d->d_un.d_ptr; break;
            case DT_JMPREL:   jmprel_v = d->d_un.d_ptr; break;
            case DT_PLTRELSZ: pltrelsz = d->d_un.d_val; break;
            case DT_PLTREL:   plt_is_rel = (d->d_un.d_val == DT_REL); break;
            case DT_REL:      rel_v    = d->d_un.d_ptr; break;
            case DT_RELSZ:    relsz    = d->d_un.d_val; break;
            default: break;
        }
    }
    if (!symtab_v || !strtab_v) return 0;

    auto fix_ptr = [base](uintptr_t v) -> uintptr_t {
        return (v < base) ? (base + v) : v;
    };

    const auto* symtab = reinterpret_cast<const Elf32_Sym*>(fix_ptr(symtab_v));
    const auto* strtab = reinterpret_cast<const char*>(fix_ptr(strtab_v));
    uintptr_t pagesize = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE));

    if (plt_is_rel && jmprel_v && pltrelsz >= sizeof(Elf32_Rel)) {
        const auto* jmprel = reinterpret_cast<const Elf32_Rel*>(fix_ptr(jmprel_v));
        patch_rel_table(base, jmprel, pltrelsz / sizeof(Elf32_Rel), symtab, strtab, pagesize);
    }
    if (rel_v && relsz >= sizeof(Elf32_Rel)) {
        const auto* rel = reinterpret_cast<const Elf32_Rel*>(fix_ptr(rel_v));
        patch_rel_table(base, rel, relsz / sizeof(Elf32_Rel), symtab, strtab, pagesize);
    }
    return 0;
}

static void patch_loaded_game_libs() {
    std::lock_guard<std::mutex> lock(patch_mtx);
    dl_iterate_phdr(dl_phdr_patch_cb, nullptr);
}

static void* hooked_android_dlopen_ext(const char* filename, int flags, const android_dlextinfo* extinfo) {
    void* handle = orig_android_dlopen_ext
                       ? orig_android_dlopen_ext(filename, flags, extinfo)
                       : ::android_dlopen_ext(filename, flags, extinfo);
    if (handle && is_target_game_lib(filename)) {
        patch_loaded_game_libs();
    }
    return handle;
}

static void* hooked_art_dlopen(const char* filename, int flags) {
    void* handle = orig_art_dlopen ? orig_art_dlopen(filename, flags) : ::dlopen(filename, flags);
    if (handle && is_target_game_lib(filename)) {
        patch_loaded_game_libs();
    }
    return handle;
}

static void* hooked_game_dlopen(const char* filename, int flags) {
    void* handle = ::dlopen(filename, flags);
    if (handle && is_target_game_lib(filename)) {
        patch_loaded_game_libs();
    }
    return handle;
}

template <typename ApiT>
static auto register_plt_sym(ApiT* api, dev_t dev, ino_t ino, const char*,
                             const char* sym, void* rep, void** orig, int)
    -> decltype(api->pltHookRegister(dev, ino, sym, rep, orig), void()) {
    api->pltHookRegister(dev, ino, sym, rep, orig);
}

template <typename ApiT>
static void register_plt_sym(ApiT* api, dev_t, ino_t, const char* regex,
                             const char* sym, void* rep, void** orig, long) {
    api->pltHookRegister(regex, sym, rep, orig);
}

static void install_startup_plt_hooks(zygisk::Api* api) {
    if (!api) return;
    FILE* fp = fopen("/proc/self/maps", "r");
    if (!fp) return;

    bool did_javacore = false, did_nativeloader = false, did_art = false;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        unsigned int maj = 0, min = 0;
        unsigned long long ino = 0;
        char path[256] = {0};
        if (sscanf(line, "%*llx-%*llx %*4s %*llx %x:%x %llu %255s",
                   &maj, &min, &ino, path) != 4) {
            continue;
        }
        dev_t dev = static_cast<dev_t>(makedev(maj, min));
        ino_t inode = static_cast<ino_t>(ino);

        if (!did_javacore && strstr(path, "libjavacore.so")) {
            did_javacore = true;
            register_plt_sym(api, dev, inode, ".*libjavacore\\.so$", "uname",
                             reinterpret_cast<void*>(hooked_uname),
                             reinterpret_cast<void**>(&orig_javacore_uname), 0);
        } else if (!did_nativeloader && strstr(path, "libnativeloader.so")) {
            did_nativeloader = true;
            register_plt_sym(api, dev, inode, ".*libnativeloader\\.so$", "android_dlopen_ext",
                             reinterpret_cast<void*>(hooked_android_dlopen_ext),
                             reinterpret_cast<void**>(&orig_android_dlopen_ext), 0);
        } else if (!did_art && strstr(path, "libart.so")) {
            did_art = true;
            register_plt_sym(api, dev, inode, ".*libart\\.so$", "dlopen",
                             reinterpret_cast<void*>(hooked_art_dlopen),
                             reinterpret_cast<void**>(&orig_art_dlopen), 0);
        }
    }
    fclose(fp);
    api->pltHookCommit();
}

static void set_static_string(JNIEnv* env, jclass cls, const char* field, const char* val) {
    jfieldID fid = env->GetStaticFieldID(cls, field, "Ljava/lang/String;");
    if (!fid || env->ExceptionCheck()) { env->ExceptionClear(); return; }
    jstring s = env->NewStringUTF(val);
    if (s) {
        env->SetStaticObjectField(cls, fid, s);
        env->DeleteLocalRef(s);
    }
    if (env->ExceptionCheck()) env->ExceptionClear();
}

static void set_static_string_array(JNIEnv* env, jclass cls, const char* field,
                                    const char* const* items, jsize count) {
    jfieldID fid = env->GetStaticFieldID(cls, field, "[Ljava/lang/String;");
    if (!fid || env->ExceptionCheck()) { env->ExceptionClear(); return; }
    jclass str_cls = env->FindClass("java/lang/String");
    if (!str_cls || env->ExceptionCheck()) { env->ExceptionClear(); return; }
    jobjectArray arr = env->NewObjectArray(count, str_cls, nullptr);
    if (arr) {
        for (jsize i = 0; i < count; ++i) {
            jstring s = env->NewStringUTF(items[i]);
            env->SetObjectArrayElement(arr, i, s);
            env->DeleteLocalRef(s);
        }
        env->SetStaticObjectField(cls, fid, arr);
        env->DeleteLocalRef(arr);
    }
    env->DeleteLocalRef(str_cls);
    if (env->ExceptionCheck()) env->ExceptionClear();
}

static void spoof_java_build(JNIEnv* env) {
    if (!env) return;

    jclass build_cls = env->FindClass("android/os/Build");
    if (build_cls && !env->ExceptionCheck()) {
        static const char* const abis32[] = {"armeabi-v7a", "armeabi"};
        set_static_string(env, build_cls, "CPU_ABI", "armeabi-v7a");
        set_static_string(env, build_cls, "CPU_ABI2", "armeabi");
        set_static_string_array(env, build_cls, "SUPPORTED_ABIS", abis32, 2);
        set_static_string_array(env, build_cls, "SUPPORTED_32_BIT_ABIS", abis32, 2);
        set_static_string_array(env, build_cls, "SUPPORTED_64_BIT_ABIS", nullptr, 0);
        env->DeleteLocalRef(build_cls);
    }
    if (env->ExceptionCheck()) env->ExceptionClear();

    jclass sys_cls = env->FindClass("java/lang/System");
    if (sys_cls && !env->ExceptionCheck()) {
        jmethodID set_prop = env->GetStaticMethodID(
            sys_cls, "setProperty", "(Ljava/lang/String;Ljava/lang/String;)Ljava/lang/String;");
        if (set_prop && !env->ExceptionCheck()) {
            jstring k = env->NewStringUTF("os.arch");
            jstring v = env->NewStringUTF("armv7l");
            jobject prev = env->CallStaticObjectMethod(sys_cls, set_prop, k, v);
            if (prev) env->DeleteLocalRef(prev);
            env->DeleteLocalRef(k);
            env->DeleteLocalRef(v);
        }
        env->DeleteLocalRef(sys_cls);
    }
    if (env->ExceptionCheck()) env->ExceptionClear();
}

static void install_post_hooks(zygisk::Api* api, JNIEnv* env) {
    if (post_hooked.exchange(true, std::memory_order_acq_rel)) return;
    spoof_java_build(env);
    install_startup_plt_hooks(api);
}

#else

static void companion_entry(int client) {
    uint8_t ack = 0;
    write(client, &ack, 1);
}
static void prepare_pre_specialize(zygisk::Api*) {}
static void install_post_hooks(zygisk::Api*, JNIEnv*) {}

#endif

}  // namespace codm_abi

// =====================================================================================================
// DUAL PIPELINE: NDK (CODM) & LIBSENSOR/JAVA (BGMI)
// =====================================================================================================

// Calibrated magnetometer (type 2) is used everywhere; hard-iron offsets are no longer applied.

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

// Separated NDK vs libsensor queue pointers so they are never mixed across APIs
static const ASensor* g_hw_accel = nullptr;
static std::atomic<ASensorEventQueue*> g_ndk_gyro_queue{nullptr};
static std::atomic<void*> g_seq_gyro_queue{nullptr};

static std::atomic<bool> g_game_wants_accel_on_gyro_q{false};
static std::atomic<bool> g_hijacked_ndk_accel{false};
static std::atomic<bool> g_hijacked_seq_accel{false};

static std::atomic<int32_t> g_acc_handle{-1};
static std::atomic<int32_t> g_gyro4_handle{-1};
static std::atomic<int32_t> g_gyro16_handle{-1};
static std::atomic<int32_t> g_gyro_handle{-1};
static std::atomic<int32_t> g_gyro_type{ASENSOR_TYPE_GYROSCOPE};

static std::atomic<int> own_state{0};
static std::atomic_flag own_started = ATOMIC_FLAG_INIT;

static int64_t g_last_gyro_ts = 0;
static uint64_t g_last_emitted_seq = 0;
static bool g_pending_synth = false;

// Thread-local guards prevent our private thread or nested NDK calls from triggering hooks
static thread_local bool g_is_own_thread = false;
static thread_local bool g_in_ndk_call = false;

static inline void feed_accel(const ASensorEvent& e) {
    vg.on_accel({e.acceleration.x, e.acceleration.y, e.acceleration.z}, e.timestamp);
}
static inline void feed_mag_cal(const ASensorEvent& e) {
    vg.on_mag({e.magnetic.x, e.magnetic.y, e.magnetic.z}, e.timestamp);
}

static inline void write_synthetic_gyro(ASensorEvent& dst, int32_t handle, int32_t type, float wx, float wy, float wz, int64_t base_ts) {
    memset(&dst, 0, sizeof(ASensorEvent));
    dst.version = sizeof(ASensorEvent);
    dst.sensor = handle;
    dst.type = type;
    dst.gyro.status = ASENSOR_STATUS_ACCURACY_HIGH;

    int64_t latest = vg.latest_ts.load(std::memory_order_relaxed);
    int64_t ts = (latest > base_ts) ? latest : base_ts;
    if (ts <= g_last_gyro_ts) ts = g_last_gyro_ts + 100000;
    g_last_gyro_ts = ts;
    dst.timestamp = ts;

    if (type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || type == 16) {
        dst.uncalibrated_gyro.x_uncalib = wx;
        dst.uncalibrated_gyro.y_uncalib = wy;
        dst.uncalibrated_gyro.z_uncalib = wz;
        dst.uncalibrated_gyro.x_bias = 0.0f;
        dst.uncalibrated_gyro.y_bias = 0.0f;
        dst.uncalibrated_gyro.z_bias = 0.0f;
    } else {
        dst.gyro.x = wx;
        dst.gyro.y = wy;
        dst.gyro.z = wz;
    }
}

#define VG_LOOPER_ID 3

static void* sensor_thread_main(void*) {
    g_is_own_thread = true;

    pthread_setname_np(pthread_self(), "AudioTrack");
    prctl(PR_SET_TIMERSLACK, 1, 0, 0, 0);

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
            } else if ((t == ASENSOR_TYPE_GYROSCOPE || t == 4) && g_gyro4_handle.load(std::memory_order_relaxed) == -1) {
                g_gyro4_handle.store(h, std::memory_order_relaxed);
                if (g_gyro_handle.load(std::memory_order_relaxed) == -1) g_gyro_handle.store(h, std::memory_order_relaxed);
            } else if ((t == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || t == 16) && g_gyro16_handle.load(std::memory_order_relaxed) == -1) {
                g_gyro16_handle.store(h, std::memory_order_relaxed);
            }
        }
    }

    ALooper* looper = looperPrepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ASensorEventQueue* q = looper ? createEventQueue(mgr, looper, VG_LOOPER_ID, nullptr, nullptr) : nullptr;
    const ASensor* acc = getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER);
    g_hw_accel = acc;
    // Calibrated magnetic field (type 2) only
    const ASensor* mag = getDefaultSensor(mgr, ASENSOR_TYPE_MAGNETIC_FIELD);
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

    // If BGMI registered its libsensor gyro queue before this thread finished starting, attach hardware Accel clock now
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
                } else if (ev[i].type == ASENSOR_TYPE_MAGNETIC_FIELD) {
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
// 1. NDK PIPELINE (CODM) — Uses strictly ASensorEventQueue* and libandroid.so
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
            write_synthetic_gyro(events[0], handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, vg.latest_ts.load(std::memory_order_relaxed));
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

            if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4 || e.type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || e.type == 16) {
                if (__builtin_expect(g_gyro_handle.load(std::memory_order_relaxed) == -1, 0)) {
                    g_gyro_handle.store(e.sensor, std::memory_order_relaxed);
                    g_gyro_type.store(e.type, std::memory_order_relaxed);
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

                write_synthetic_gyro(e, e.sensor, e.type, wx, wy, wz, e.timestamp);
                emitted_gyro_in_batch = true;
                g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
            } else if (e.type == ASENSOR_TYPE_ACCELEROMETER && is_gyro_q && !game_wants_acc) {
                int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
                if (handle != -1) {
                    write_synthetic_gyro(e, handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, e.timestamp);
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
                    write_synthetic_gyro(events[n], handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, batch_ts);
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
        } else if (e.type == ASENSOR_TYPE_MAGNETIC_FIELD) {
            feed_mag_cal(e);
        } else if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4 || e.type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || e.type == 16) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(e, e.sensor, e.type, wx, wy, wz, e.timestamp);
        }
    }
    return n;
}

static void track_ndk_subscription(ASensorEventQueue* queue, ASensor const* sensor) {
    if (g_is_own_thread || !fn_getSensorType || !sensor) return;
    ensure_sensor_thread_started();
    int type = fn_getSensorType(sensor);
    if (type == ASENSOR_TYPE_GYROSCOPE || type == 4 || type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || type == 16) {
        g_ndk_gyro_queue.store(queue, std::memory_order_relaxed);
        g_gyro_type.store(type, std::memory_order_relaxed);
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
// 2. LIBSENSOR / JAVA PIPELINE (BGMI) — Uses strictly android::SensorEventQueue* in libsensor.so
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
            write_synthetic_gyro(events[0], handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, vg.latest_ts.load(std::memory_order_relaxed));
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

            if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4 || e.type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || e.type == 16) {
                g_gyro_handle.store(e.sensor, std::memory_order_relaxed);
                g_gyro_type.store(e.type, std::memory_order_relaxed);
                if (!is_gyro_q) {
                    g_seq_gyro_queue.store(queue, std::memory_order_relaxed);
                    is_gyro_q = true;
                }
                int32_t acc_h = g_acc_handle.load(std::memory_order_relaxed);
                if (__builtin_expect(!g_hijacked_seq_accel.load(std::memory_order_relaxed) && orig_seq_enableSensor && acc_h != -1, 0)) {
                    g_hijacked_seq_accel.store(true, std::memory_order_relaxed);
                    orig_seq_enableSensor(queue, acc_h, 0, 0, 0);
                }

                write_synthetic_gyro(e, e.sensor, e.type, wx, wy, wz, e.timestamp);
                emitted_gyro_in_batch = true;
                g_last_emitted_seq = vg.seq.load(std::memory_order_relaxed);
            } else if (e.type == ASENSOR_TYPE_ACCELEROMETER && is_gyro_q && !game_wants_acc) {
                int32_t handle = g_gyro_handle.load(std::memory_order_relaxed);
                if (handle != -1) {
                    write_synthetic_gyro(e, handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, e.timestamp);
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
                    write_synthetic_gyro(events[n], handle, g_gyro_type.load(std::memory_order_relaxed), wx, wy, wz, batch_ts);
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
        } else if (e.type == ASENSOR_TYPE_MAGNETIC_FIELD) {
            feed_mag_cal(e);
        } else if (e.type == ASENSOR_TYPE_GYROSCOPE || e.type == 4 || e.type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED || e.type == 16) {
            const float wx = vg.out_x.load(std::memory_order_relaxed);
            const float wy = vg.out_y.load(std::memory_order_relaxed);
            const float wz = vg.out_z.load(std::memory_order_relaxed);
            write_synthetic_gyro(e, e.sensor, e.type, wx, wy, wz, e.timestamp);
        }
    }
    return n;
}

int hook_SensorEventQueue_enableSensor(const void* queue, int32_t handle, int32_t /*us*/, int64_t /*maxBatch*/, int reservedFlags) {
    if (g_is_own_thread || g_in_ndk_call) {
        return orig_seq_enableSensor(queue, handle, 0, 0, reservedFlags);
    }
    ensure_sensor_thread_started();

    if (handle == g_gyro4_handle.load(std::memory_order_relaxed)) {
        g_gyro_handle.store(handle, std::memory_order_relaxed);
        g_gyro_type.store(ASENSOR_TYPE_GYROSCOPE, std::memory_order_relaxed);
        g_seq_gyro_queue.store(const_cast<void*>(queue), std::memory_order_relaxed);
    } else if (handle == g_gyro16_handle.load(std::memory_order_relaxed)) {
        g_gyro_handle.store(handle, std::memory_order_relaxed);
        g_gyro_type.store(ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED, std::memory_order_relaxed);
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

    // Only hook libsensor.so for BGMI / PUBG (Java SensorManager pipeline)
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

        if (is_codm) {
            codm_abi::prepare_pre_specialize(api);
        }
    }

    void postAppSpecialize(const zygisk::AppSpecializeArgs*) override {
        if (enable_hack) {
            install_hook(is_codm);
            if (is_codm) {
                codm_abi::install_post_hooks(api, env);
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
REGISTER_ZYGISK_COMPANION(codm_abi::companion_entry)
