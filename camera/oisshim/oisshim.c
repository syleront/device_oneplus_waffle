// OIS data shim for the OnePlus 12 (YAAP) camera provider, 2026-12-16.
//
// Loaded as /odm/lib64/hw/camera.oemlayer.so in front of the real OPlus module, which moves to
// /odm/lib64/hw/oisshim/camera.oemlayer.so (a ROM build renames the blob there; without one, a tmpfs over
// /odm/lib64/hw does it). It checks the camera blobs' build ids first (kCoreBlobs, kNodeIds): with any other blobs it
// passes the real module through unchanged. Otherwise it:
//  - advertises Android's OIS data keys on the back cameras that are or include a lens with OIS: the main lens
//    (physical id 2) or the tele (4); a logical camera's results carry the active lens's samples (none while the
//    ultra-wide is active);
//  - remembers android.statistics.oisDataMode per request;
//  - adds android.statistics.oisTimestamps / oisXShifts / oisYShifts to the final result of each request that asked;
//  - fills android.statistics.lensIntrinsicTimestamps / lensIntrinsicSamples (Android 15) on every final result
//    while a lens with OIS is active: the HAL lists those keys but never fills them, and apps that prefer them (the
//    PhotonCamera fork's EIS+) then never ask for OIS data. Each sample is the camera's own static intrinsic
//    calibration with cx/cy moved by the OIS shift (in that calibration's pixels), at the OIS sample times.
// The samples come from CamX's NCS, read through the CHI node data interface of any streaming node session: the main
// lens's from the "hybrid" OIS+gyro stream (source type 10, 500 Hz), the tele's from the plain OIS provider (type 6,
// sensor 3, 500 Hz; see kLens). The node stubs (nodestub.c) report sessions and that interface to the
// oisshim_node_* functions below. Layouts and units: in the comments where they are used.
#include <android/log.h>
#include <dlfcn.h>
#include <elf.h>
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/system_properties.h>
#include <time.h>
#include <unistd.h>

#define TAG "OisShim"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)
#define EXPORT __attribute__((visibility("default")))

#define REAL_MODULE "/odm/lib64/hw/oisshim/camera.oemlayer.so"
#define MAIN_ID 2
#define TELE_ID 4
// The lenses with OIS, their NCS source and their hall codes per degree of rotation, per axis, signed so that
// pixels = focal length in pixels * pi / 180 * hall / codes. A camera's result gets the samples of its active lens.
//  - Main (physical camera 2): the hybrid OIS+gyro stream, type 10 (sensor field ignored), hall f3/f4. The gyro fit
//    gave d(hall)/dt about +1090..1200 x the gyro rate in deg/s on both axes; 1200 used. Checked by eye on 2026-12-16
//    (GAIN_PROP 0 / 1 / 1.5 / -1 in the PhotonCamera fork's EIS+: 1 is best), not measured on images. Up to
//    2026-12-16 the shim used 47.2 / 1200 px per code for every camera: the main lens in half-resolution pixels.
//  - Tele (physical camera 4, CamX index 3, SEM1217S OIS): the plain OIS provider, type 6 sensor 3, window in QTimer
//    nanoseconds, hall f0/f1. Gyro fit 2026-12-17 (tools/TeleFit.java, hand-held, samples beyond +-600 codes
//    skipped: the end stops are about +-1050): x = -1048 x the gyro f0 rate (R^2 0.994), y = +960 x f1 (0.986,
//    945..970 by the limit), lag 0..2 ms. Same axes as the main lens, x the other way round. Checked by eye
//    2026-12-17 in the fork's EIS+ at 3x: 1 best; 0 worse; -1 much worse; x alone flipped shakes up-down in
//    portrait, y alone flipped shakes left-right.
#define NLENS 2
typedef struct {
    int phys_id;
    uint32_t type, sensor;
    float codes_x, codes_y;
    const char* name;
} Lens;
static const Lens kLens[NLENS] = {
    {MAIN_ID, 10, 0, 1200.0f, 1200.0f, "main"},
    {TELE_ID, 6, 3, -1048.0f, 960.0f, "tele"},
};
static int lens_of(int phys_id) {
    for (int l = 0; l < NLENS; l++)
        if (kLens[l].phys_id == phys_id) return l;
    return -1;
}
#define RAD_PER_DEG 0.017453293f
#define MAX_PER_RESULT 512
#define FIRST_SPAN_NS 300000000LL  // a device's first result (or one after a gap) gets at most this much history
#define WANT_HOLD_NS 1500000000LL  // keep the NCS source this long after the last request that asked
#define INTRINSICS 1  // fill the lens intrinsics samples (see the top); also needs the property below
// vendor.oisshim.intrinsics, read when a camera opens: 1 or unset = add the samples, 2 = read OIS as for 1 but add
// nothing (to tell the effect of reading from the effect on the app), 0 = off.
#define INTR_PROP "vendor.oisshim.intrinsics"
// vendor.oisshim.gain, read when a camera opens: "g" or "gx gy", multiplies the hall codes before they become
// pixels (OIS shifts and intrinsics alike). Unset = 1 1. For checking the sign and scale against the picture: 0
// shows a consumer without the OIS term, -1 flips the sign.
#define GAIN_PROP "vendor.oisshim.gain"
// Camera metadata tags and values (Camera2's, as in the NDK's NdkCameraMetadataTags.h), written out so the file
// builds both with the NDK (build.sh) and in a platform tree, where vendor code has no NDK camera headers.
#define ACAMERA_LENS_FACING 0x80005
#define ACAMERA_LENS_FACING_BACK 1
#define ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS 0x90002
#define ACAMERA_REQUEST_PARTIAL_RESULT_COUNT 0xC000B
#define ACAMERA_REQUEST_AVAILABLE_REQUEST_KEYS 0xC000D
#define ACAMERA_REQUEST_AVAILABLE_RESULT_KEYS 0xC000E
#define ACAMERA_REQUEST_AVAILABLE_CHARACTERISTICS_KEYS 0xC000F
#define ACAMERA_SENSOR_INFO_PHYSICAL_SIZE 0xF0005
#define ACAMERA_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE 0xF000A
#define ACAMERA_STATISTICS_OIS_DATA_MODE 0x110011
#define ACAMERA_STATISTICS_OIS_DATA_MODE_OFF 0
#define ACAMERA_STATISTICS_OIS_DATA_MODE_ON 1
#define ACAMERA_STATISTICS_OIS_TIMESTAMPS 0x110012
#define ACAMERA_STATISTICS_OIS_X_SHIFTS 0x110013
#define ACAMERA_STATISTICS_OIS_Y_SHIFTS 0x110014
#define ACAMERA_STATISTICS_INFO_AVAILABLE_OIS_DATA_MODES 0x120008
#define ACAMERA_LOGICAL_MULTI_CAMERA_PHYSICAL_IDS 0x1A0000
#define ACAMERA_LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID 0x1A0002
// Android 15 tags.
#define TAG_LENS_INTRINSIC_CALIBRATION 0x8000A  // float[5]: fx, fy, cx, cy, s
#define TAG_LENS_INTRINSIC_TIMESTAMPS 0x110015  // int64[n]
#define TAG_LENS_INTRINSIC_SAMPLES 0x110016     // float[5n]

// ---- libcamera_metadata (the oemlayer links it; no NDK headers, so resolved at run time) ----
typedef struct camera_metadata camera_metadata_t;
typedef struct {
    size_t index;
    uint32_t tag;
    uint8_t type;
    size_t count;
    union { const uint8_t* u8; const int32_t* i32; const float* f; const int64_t* i64; const void* v; } data;
} md_entry;
static camera_metadata_t* (*md_alloc)(size_t entries, size_t data);
static int (*md_append)(camera_metadata_t* dst, const camera_metadata_t* src);
static size_t (*md_entry_count)(const camera_metadata_t*);
static size_t (*md_data_count)(const camera_metadata_t*);
static int (*md_find)(const camera_metadata_t*, uint32_t tag, md_entry* out);
static int (*md_add)(camera_metadata_t*, uint32_t tag, const void* data, size_t count);
static int (*md_update)(camera_metadata_t*, size_t index, const void* data, size_t count, md_entry* updated);
static void (*md_free)(camera_metadata_t*);
static uint64_t (*md_get_vendor_id)(const camera_metadata_t*);
static void (*md_set_vendor_id)(camera_metadata_t*, uint64_t);

static int load_metadata_lib(void) {
    void* h = dlopen("libcamera_metadata.so", RTLD_NOW);
    if (!h) { LOGE("libcamera_metadata: %s", dlerror()); return -1; }
    md_alloc = dlsym(h, "allocate_camera_metadata");
    md_append = dlsym(h, "append_camera_metadata");
    md_entry_count = dlsym(h, "get_camera_metadata_entry_count");
    md_data_count = dlsym(h, "get_camera_metadata_data_count");
    md_find = dlsym(h, "find_camera_metadata_ro_entry");
    md_add = dlsym(h, "add_camera_metadata_entry");
    md_update = dlsym(h, "update_camera_metadata_entry");
    md_free = dlsym(h, "free_camera_metadata");
    md_get_vendor_id = dlsym(h, "get_camera_metadata_vendor_id");
    md_set_vendor_id = dlsym(h, "set_camera_metadata_vendor_id");
    if (!md_alloc || !md_append || !md_entry_count || !md_data_count || !md_find || !md_add || !md_update ||
        !md_free) {
        LOGE("libcamera_metadata: missing symbols");
        return -1;
    }
    return 0;
}

// A copy of src with room for `entries` more entries and `data` more bytes.
static camera_metadata_t* md_grow(const camera_metadata_t* src, size_t entries, size_t data) {
    camera_metadata_t* m = md_alloc(md_entry_count(src) + entries, md_data_count(src) + data);
    if (!m) return NULL;
    if (md_append(m, src) != 0) { md_free(m); return NULL; }
    if (md_get_vendor_id && md_set_vendor_id) md_set_vendor_id(m, md_get_vendor_id(src));
    return m;
}

// ---- clocks ----
static int64_t boot_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
static uint64_t qtick(void) {
    uint64_t c;
    __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(c));
    return c;
}
static uint64_t qfreq(void) {
    uint64_t f;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f;
}
static int64_t tick_ns(uint64_t t) { return (int64_t)((__uint128_t)t * 1000000000ull / qfreq()); }
// boot time = tick_ns(tick) + offset; the tightest of three bracketed reads.
static int64_t boot_offset(void) {
    int64_t best = 0, span = INT64_MAX;
    for (int i = 0; i < 3; i++) {
        int64_t b1 = boot_ns();
        uint64_t c = qtick();
        int64_t b2 = boot_ns();
        if (b2 - b1 < span) { span = b2 - b1; best = b1 + (b2 - b1) / 2 - tick_ns(c); }
    }
    return best;
}

// ---- CHI node data interface (offsets from com.qti.node.eisv3.so) ----
typedef int32_t CDKResult;
typedef struct { uint32_t type; uint32_t pad; void* handle; } DataSource;
typedef struct { uint32_t size; uint32_t pad; uint32_t type; uint32_t sensor; float rate; uint32_t mode; } NcsConfig;
typedef struct { uint32_t type; uint32_t pad; void* config; } SourceConfig;
typedef struct { uint32_t size; uint32_t pad; uint64_t t0; uint64_t t1; void* p18; void* p20; } Window;
typedef struct { uint32_t type; uint32_t pad; void* params; uint32_t index; uint32_t pad2; } Request;
typedef CDKResult (*PfnGetDataSource)(void* session, DataSource* out, SourceConfig* config);
typedef void* (*PfnGetData)(void* session, DataSource* src, Request* req, uint32_t* count);
typedef CDKResult (*PfnPutDataSource)(void* session, DataSource* src);
typedef CDKResult (*PfnPutData)(void* session, DataSource* src, void* data);
static PfnGetDataSource if_getsrc;
static PfnGetData if_getdata;
static PfnPutDataSource if_putsrc;
static PfnPutData if_putdata;

#define MAX_SESS 64
typedef struct { void* session; void* node; int streaming; char name[40]; } Sess;
static Sess g_sess[MAX_SESS];
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;  // sessions, source, ring
static int g_thread;

static void* g_src_session;  // the session the sources are registered on (set when the main lens's source is)
static const char* g_src_name;
static DataSource g_src[NLENS];
static int g_src_ok[NLENS];
static uint64_t g_last[NLENS];  // newest record per lens: QTimer ticks (type 10) or QTimer ns (type 6)
static int64_t g_wanted_until;  // boot ns; set by requests that ask for OIS data (atomic)

#define RING 8192  // 16 s at 500 Hz
typedef struct { int64_t ts; float x, y; } Sample;  // ts boot ns; x, y hall codes
static Sample g_ring[NLENS][RING];
static uint64_t g_ring_n[NLENS];  // samples ever written
static float g_hmin[NLENS][2], g_hmax[NLENS][2];  // hall travel since the last log line
static void reset_travel(void) {
    for (int l = 0; l < NLENS; l++) {
        g_hmin[l][0] = g_hmin[l][1] = 1e9f;
        g_hmax[l][0] = g_hmax[l][1] = -1e9f;
    }
}

// Probe (PROBE_PROP = 1, read when the source is registered): also register NCS type 6 (the plain OIS provider that
// CamX's kernel OIS read thread posts to) for sensors 0..7 and type 10 for sensors 1..7 on the same session, and log
// once a second what each returns. For finding other lenses' OIS (the tele). Costs nothing when off.
#define PROBE_PROP "vendor.oisshim.probe"
#define NPROBE 15
static DataSource g_probe[NPROBE];
static uint32_t g_probe_type[NPROBE], g_probe_sensor[NPROBE];
static int g_probe_ok[NPROBE], g_probe_on;
// Probe dumps (for fitting a lens's hall codes against the gyro): every new hybrid record (32 bytes raw: f0..f5,
// u64 QTimer tick at +0x18) and every new type-6 sensor-3 record (24 bytes raw: f0 f1, 8 bytes, u64 QTimer ns at
// +0x10), appended while the probe is on. The provider may write /data/vendor/camera. Delete them afterwards.
#define DUMP_HYB "/data/vendor/camera/oisshim_hyb.bin"
#define DUMP_TELE "/data/vendor/camera/oisshim_tele.bin"
static FILE *g_dump_hyb, *g_dump_tele;
static uint64_t g_t6_last;  // newest type-6 timestamp dumped (QTimer ns)

static void probe_release_locked(void) {
    for (int i = 0; i < NPROBE; i++)
        if (g_probe_ok[i]) {
            if_putsrc(g_src_session, &g_probe[i]);
            g_probe_ok[i] = 0;
        }
    g_probe_on = 0;
    if (g_dump_hyb) fclose(g_dump_hyb);
    if (g_dump_tele) fclose(g_dump_tele);
    g_dump_hyb = g_dump_tele = NULL;
}

static void probe_register_locked(void* session) {
    char pv[PROP_VALUE_MAX] = "";
    g_probe_on = __system_property_get(PROBE_PROP, pv) > 0 && atoi(pv) == 1;
    if (!g_probe_on) return;
    g_dump_hyb = fopen(DUMP_HYB, "ab");
    g_dump_tele = fopen(DUMP_TELE, "ab");
    g_t6_last = 0;
    LOGI("probe: dumps %s %p, %s %p", DUMP_HYB, g_dump_hyb, DUMP_TELE, g_dump_tele);
    for (int i = 0; i < NPROBE; i++) {
        g_probe_type[i] = i < 8 ? 6 : 10;
        g_probe_sensor[i] = i < 8 ? (uint32_t)i : (uint32_t)(i - 7);
        NcsConfig nc = {sizeof(NcsConfig), 0, g_probe_type[i], g_probe_sensor[i], 500.0f, 0};
        SourceConfig sc = {g_probe_type[i], 0, &nc};
        memset(&g_probe[i], 0, sizeof(DataSource));
        CDKResult r = if_getsrc(session, &g_probe[i], &sc);
        g_probe_ok[i] = r == 0 && g_probe[i].handle;
        LOGI("probe: type %u sensor %u -> %d handle %p", g_probe_type[i], g_probe_sensor[i], r, g_probe[i].handle);
    }
}

// The last second of each probed source: the count and the first and last records, raw.
static void probe_fetch_locked(void) {
    uint64_t now = qtick();
    for (int i = 0; i < NPROBE; i++) {
        if (!g_probe_ok[i]) {
            // A provider may appear later (CamX registers a lens's OIS provider when that lens starts): retry.
            NcsConfig nc = {sizeof(NcsConfig), 0, g_probe_type[i], g_probe_sensor[i], 500.0f, 0};
            SourceConfig sc = {g_probe_type[i], 0, &nc};
            memset(&g_probe[i], 0, sizeof(DataSource));
            CDKResult r = if_getsrc(g_src_session, &g_probe[i], &sc);
            g_probe_ok[i] = r == 0 && g_probe[i].handle;
            if (g_probe_ok[i])
                LOGI("probe: type %u sensor %u registered late -> handle %p", g_probe_type[i], g_probe_sensor[i],
                     g_probe[i].handle);
            continue;
        }
        // Type 10 takes QTimer ticks. Type 6: CamX's OIS thread posts samples stamped in QTimer nanoseconds
        // ("OIS[3] posted to NCS, Total:7, tStart: 267787148186860", CamX's own log, 2026-12-17).
        uint64_t now_ns = (uint64_t)tick_ns(now);
        Window w = {sizeof(Window), 0, g_probe_type[i] == 6 ? now_ns - 1000000000ull : now - qfreq(),
                    g_probe_type[i] == 6 ? now_ns : now, NULL, NULL};
        Request rq = {0, 0, &w, 0, 0};
        uint32_t n = 0;
        void* h = if_getdata(g_src_session, &g_probe[i], &rq, &n);
        if (g_probe_type[i] == 6)
            LOGI("probe: type 6 sensor %u window ns %llu..%llu -> handle %p, %u records", g_probe_sensor[i],
                 (unsigned long long)w.t0, (unsigned long long)w.t1, h, n);
        if (!h) continue;
        float hmin[2] = {1e9f, 1e9f}, hmax[2] = {-1e9f, -1e9f};
        for (uint32_t k = 0; k < n; k++) {
            DataSource it = {g_probe[i].type, 0, h};
            Request ri = {1, 0, NULL, k, 0};
            const uint8_t* p = (const uint8_t*)if_getdata(g_src_session, &it, &ri, NULL);
            if (!p) continue;
            float f[8];
            uint64_t u[4];
            memcpy(f, p, sizeof(f));
            memcpy(u, p, sizeof(u));
            for (int j = 0; j < 2; j++) {
                if (f[j] < hmin[j]) hmin[j] = f[j];
                if (f[j] > hmax[j]) hmax[j] = f[j];
            }
            if (g_probe_type[i] == 6 && g_probe_sensor[i] == 3 && g_dump_tele && u[2] > g_t6_last) {
                fwrite(p, 1, 24, g_dump_tele);
                g_t6_last = u[2];
            }
            if (k == 0 || k == n - 1)
                LOGI("probe: type %u sensor %u n %u rec %u: f %.3f %.3f %.3f %.3f %.3f %.3f | u64@8 %llu u64@16 %llu "
                     "u64@24 %llu (now %llu)", g_probe_type[i], g_probe_sensor[i], n, k, f[0], f[1], f[2], f[3], f[4],
                     f[5], (unsigned long long)u[1], (unsigned long long)u[2], (unsigned long long)u[3],
                     (unsigned long long)now);
        }
        if (n) LOGI("probe: type %u sensor %u: %u records in 1 s, f0 %.2f..%.2f f1 %.2f..%.2f", g_probe_type[i],
                    g_probe_sensor[i], n, hmin[0], hmax[0], hmin[1], hmax[1]);
        if_putdata(g_src_session, &g_probe[i], h);
    }
    if (g_dump_tele) fflush(g_dump_tele);
    if (g_dump_hyb) fflush(g_dump_hyb);
}

static void release_locked(const char* why) {
    if (!g_src_session) return;
    probe_release_locked();
    for (int l = 0; l < NLENS; l++) {
        if (!g_src_ok[l]) continue;
        CDKResult r = if_putsrc(g_src_session, &g_src[l]);
        LOGI("%s source released (%s, %s) -> %d", kLens[l].name, g_src_name, why, r);
        g_src_ok[l] = 0;
    }
    g_src_session = NULL;
    memset(g_src, 0, sizeof(g_src));
}

static int register_lens_locked(void* session, int l, int log_fail) {
    NcsConfig nc = {sizeof(NcsConfig), 0, kLens[l].type, kLens[l].sensor, 500.0f, 0};
    SourceConfig sc = {kLens[l].type, 0, &nc};
    memset(&g_src[l], 0, sizeof(g_src[l]));
    CDKResult r = if_getsrc(session, &g_src[l], &sc);
    g_src_ok[l] = r == 0 && g_src[l].handle;
    g_last[l] = 0;
    if (g_src_ok[l] || log_fail)
        LOGI("%s source (type %u sensor %u) -> %d handle %p", kLens[l].name, kLens[l].type, kLens[l].sensor, r,
             g_src[l].handle);
    return g_src_ok[l];
}

// The main lens's source decides the session; the others join it now or later (a lens's provider may only exist
// once its pipeline runs).
static void register_locked(Sess* s) {
    if (register_lens_locked(s->session, 0, 1)) {
        g_src_session = s->session;
        g_src_name = s->name;
        for (int l = 1; l < NLENS; l++) register_lens_locked(s->session, l, 1);
        probe_register_locked(s->session);
    }
    LOGI("sources on %s session %p", s->name, s->session);
}

static void fetch_lens_locked(int l, int64_t off) {
    const int hyb = kLens[l].type == 10;
    uint64_t now = qtick();
    uint64_t now_t = hyb ? now : (uint64_t)tick_ns(now);
    uint64_t span = hyb ? qfreq() / 5 : 200000000ull;  // 200 ms back on the first fetch
    uint64_t from = g_last[l] ? g_last[l] + 1 : now_t - span;
    Window w = {sizeof(Window), 0, from, now_t, NULL, NULL};
    Request rq = {0, 0, &w, 0, 0};
    uint32_t n = 0;
    void* h = if_getdata(g_src_session, &g_src[l], &rq, &n);
    if (!h) return;
    for (uint32_t i = 0; i < n; i++) {
        DataSource it = {g_src[l].type, 0, h};
        Request ri = {1, 0, NULL, i, 0};
        const uint8_t* p = (const uint8_t*)if_getdata(g_src_session, &it, &ri, NULL);
        if (!p) continue;
        uint64_t t;
        float f[6];
        int64_t ts;
        float x, y;
        if (hyb) {  // 32 bytes: f0..f5 (f3/f4 hall), u64 QTimer tick at +0x18
            memcpy(&t, p + 0x18, 8);
            memcpy(f, p, sizeof(f));
            ts = tick_ns(t) + off;
            x = f[3];
            y = f[4];
        } else {  // 24 bytes: f0/f1 hall, 8 bytes, u64 QTimer ns at +0x10
            memcpy(&t, p + 0x10, 8);
            memcpy(f, p, 8);
            ts = (int64_t)t + off;
            x = f[0];
            y = f[1];
        }
        if (t <= g_last[l]) continue;
        g_last[l] = t;
        if (hyb && g_dump_hyb) fwrite(p, 1, 32, g_dump_hyb);
        Sample* s = &g_ring[l][g_ring_n[l] % RING];
        s->ts = ts;
        s->x = x;
        s->y = y;
        if (x < g_hmin[l][0]) g_hmin[l][0] = x;
        if (x > g_hmax[l][0]) g_hmax[l][0] = x;
        if (y < g_hmin[l][1]) g_hmin[l][1] = y;
        if (y > g_hmax[l][1]) g_hmax[l][1] = y;
        g_ring_n[l]++;
    }
    if_putdata(g_src_session, &g_src[l], h);
}

static void fetch_locked(void) {
    int64_t off = boot_offset();
    for (int l = 0; l < NLENS; l++)
        if (g_src_ok[l]) fetch_lens_locked(l, off);
}

static void* fetch_thread(void* arg) {
    (void)arg;
    uint64_t logged_n[NLENS] = {0};
    int64_t next_log = 0, no_sess_logged = 0, next_probe = 0, next_retry = 0;
    reset_travel();
    int was_wanted = 0;
    int64_t prev_fetch = 0, st_age = 0, st_age_max = 0, st_gap_max = 0, st_dur_max = 0, st_fetches = 0;
    for (;;) {
        int64_t now = boot_ns();
        int want = now < __atomic_load_n(&g_wanted_until, __ATOMIC_RELAXED);
        if (want != was_wanted) { LOGI("OIS data %s", want ? "asked for" : "no longer asked for"); was_wanted = want; }
        pthread_mutex_lock(&g_lock);
        if (!want) {
            release_locked("not asked");
        } else if (if_getsrc) {
            Sess* pick = NULL;
            for (int i = 0; i < MAX_SESS; i++) {
                Sess* s = &g_sess[i];
                if (!s->session || !s->streaming) continue;
                if (s->session == g_src_session) { pick = s; break; }
                if (!pick) pick = s;
            }
            if (!pick) {
                if (now - no_sess_logged > 5000000000LL) {
                    LOGW("asked for OIS data, but no streaming node session to read it from");
                    no_sess_logged = now;
                }
            } else {
                if (pick->session != g_src_session) {
                    release_locked("switch");
                    register_locked(pick);
                }
                if (g_src_session && now > next_retry) {
                    for (int l = 1; l < NLENS; l++)
                        if (!g_src_ok[l]) register_lens_locked(g_src_session, l, 0);
                    next_retry = now + 1000000000LL;
                }
                if (g_src_session) {
                    fetch_locked();
                    // How old is the newest sample right after a fetch, and how long between fetches?
                    int64_t t1 = boot_ns(), newest = 0;
                    for (int l = 0; l < NLENS; l++)
                        if (g_ring_n[l] && g_ring[l][(g_ring_n[l] - 1) % RING].ts > newest)
                            newest = g_ring[l][(g_ring_n[l] - 1) % RING].ts;
                    if (newest) {
                        int64_t age = t1 - newest;
                        st_age += age;
                        st_fetches++;
                        if (age > st_age_max) st_age_max = age;
                    }
                    if (prev_fetch && t1 - prev_fetch > st_gap_max) st_gap_max = t1 - prev_fetch;
                    if (t1 - now > st_dur_max) st_dur_max = t1 - now;
                    prev_fetch = t1;
                    if (g_probe_on && now > next_probe) {
                        probe_fetch_locked();
                        next_probe = now + 1000000000LL;
                    }
                }
                if (now > next_log) {
                    char lens[160];
                    int o = 0;
                    for (int l = 0; l < NLENS && o < (int)sizeof(lens) - 1; l++) {
                        unsigned long long cnt = g_ring_n[l] - logged_n[l];
                        o += cnt ? snprintf(lens + o, sizeof(lens) - o, "%s%s %llu, hall x %.0f..%.0f y %.0f..%.0f",
                                            l ? "; " : "", kLens[l].name, cnt, g_hmin[l][0], g_hmax[l][0],
                                            g_hmin[l][1], g_hmax[l][1])
                                 : snprintf(lens + o, sizeof(lens) - o, "%s%s 0%s", l ? "; " : "", kLens[l].name,
                                            g_src_ok[l] ? "" : " (no source)");
                        logged_n[l] = g_ring_n[l];
                    }
                    LOGI("reading from %s, samples in the last 5 s: %s; newest sample %.1f ms old after a fetch "
                         "(max %.1f), fetches up to %.1f ms apart, a fetch up to %.1f ms",
                         g_src_name, lens, st_fetches ? st_age / 1e6 / st_fetches : 0.0, st_age_max / 1e6,
                         st_gap_max / 1e6, st_dur_max / 1e6);
                    reset_travel();
                    next_log = now + 5000000000LL;
                    st_age = st_age_max = st_gap_max = st_dur_max = 0;
                    st_fetches = 0;
                }
            }
        }
        pthread_mutex_unlock(&g_lock);
        usleep(want ? 4000 : 100000);  // 4 ms: results should find samples past the next frame
    }
    return NULL;
}

static Sess* find_node_locked(void* node) {
    for (int i = 0; i < MAX_SESS; i++)
        if (g_sess[i].session && g_sess[i].node == node) return &g_sess[i];
    return NULL;
}

EXPORT void oisshim_node_iface(void* getsrc, void* getdata, void* putsrc, void* putdata) {
    pthread_mutex_lock(&g_lock);
    if (!if_getsrc) LOGI("node data interface %p %p %p %p", getsrc, getdata, putsrc, putdata);
    if_getsrc = (PfnGetDataSource)getsrc;
    if_getdata = (PfnGetData)getdata;
    if_putsrc = (PfnPutDataSource)putsrc;
    if_putdata = (PfnPutData)putdata;
    pthread_mutex_unlock(&g_lock);
}

EXPORT void oisshim_node_create(void* session, void* node, const char* name) {
    pthread_mutex_lock(&g_lock);
    int i;
    for (i = 0; i < MAX_SESS && g_sess[i].session; i++) {}
    if (i < MAX_SESS) {
        g_sess[i].session = session;
        g_sess[i].node = node;
        g_sess[i].streaming = 0;
        snprintf(g_sess[i].name, sizeof(g_sess[i].name), "%s", name);
    }
    LOGI("node %s created (session %p)%s", name, session, i < MAX_SESS ? "" : ", table full");
    if (!g_thread) {
        pthread_t th;
        g_thread = pthread_create(&th, NULL, fetch_thread, NULL) == 0;
    }
    pthread_mutex_unlock(&g_lock);
}

EXPORT void oisshim_node_stream(void* node, int on) {
    pthread_mutex_lock(&g_lock);
    Sess* s = find_node_locked(node);
    if (s) {
        s->streaming = on;
        if (!on && s->session == g_src_session) release_locked("stream off");
    }
    pthread_mutex_unlock(&g_lock);
}

EXPORT void oisshim_node_destroy(void* node) {
    pthread_mutex_lock(&g_lock);
    Sess* s = find_node_locked(node);
    if (s) {
        if (s->session == g_src_session) release_locked("destroy");
        memset(s, 0, sizeof(*s));
    }
    pthread_mutex_unlock(&g_lock);
}

// ---- blob check ----
// The shim depends on layouts inside OPlus's and Qualcomm's blobs: the real module's HMI and device ops
// (camera.oemlayer.so, camx.device-impl.so), the CHI node callbacks, node data interface and NCS sources and records
// (camera.qcom.so, libcamxncsdatafactory.so), and each wrapped node's callbacks (its own library). A blob update may
// move them, and a wrong offset crashes the provider. So the shim runs only on the blobs it was checked against,
// identified by their GNU build ids (YAAP waffle, 2026-12-17). With any other it passes the real module through
// unchanged and the node stubs only forward: the cameras work as without it, with no OIS data. After checking a new
// blob version, add its ids here. vendor.oisshim.unchecked = 1 (read at load) skips the check, for that testing.
#define UNCHECKED_PROP "vendor.oisshim.unchecked"
typedef struct { const char* path; const char* id; } Blob;
static const Blob kCoreBlobs[] = {
    {REAL_MODULE, "e9b8aa095f10d31eaa02504fbd9ecd86"},
    {"/vendor/lib64/camx.device-impl.so", "81ffc6719adbbe3aa89d5a29a83c7a93"},
    {"/vendor/lib64/hw/camera.qcom.so", "e24b7764cc9785e21aea6e5a293cb408"},
    {"/vendor/lib64/libcamxncsdatafactory.so", "ea251eab5bbad4e6d3eb9fb6a42351b0"},
};
static const char* const kNodeIds[] = {
    "f4056710c36659f85e54044202b2be8a",  // com.oplus.node.mvgsat
    "2136ca8b0866e2cffca56d30bf5182c7",  // com.oplus.node.sstabrealt
    "695b733aef459054f4d7d76f7d827225",  // com.qti.node.gme
    "6fe540d21005292ab8f9fe027b9d9448",  // com.oplus.node.preview
    "5ddaf329b2be151f378f2d852456ec9f",  // com.qti.node.eisv3
    "93ed8123b180179b673f72c282165871",  // com.qti.node.dewarp
};
static int g_active;     // the module wrapper is in place
static int g_unchecked;  // UNCHECKED_PROP was set

// The GNU build id of an ELF64 file, as lowercase hex ("" if it has none or can't be read).
static void build_id(const char* path, char* out, size_t n) {
    out[0] = 0;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return;
    Elf64_Ehdr eh;
    if (pread(fd, &eh, sizeof(eh), 0) == (ssize_t)sizeof(eh) && memcmp(eh.e_ident, ELFMAG, SELFMAG) == 0 &&
        eh.e_ident[EI_CLASS] == ELFCLASS64 && eh.e_phentsize == sizeof(Elf64_Phdr)) {
        uint8_t buf[1024];
        for (int i = 0; i < eh.e_phnum && !out[0]; i++) {
            Elf64_Phdr ph;
            if (pread(fd, &ph, sizeof(ph), (off_t)(eh.e_phoff + (uint64_t)i * sizeof(ph))) != (ssize_t)sizeof(ph)) break;
            if (ph.p_type != PT_NOTE || ph.p_filesz > sizeof(buf)) continue;
            if (pread(fd, buf, ph.p_filesz, (off_t)ph.p_offset) != (ssize_t)ph.p_filesz) break;
            for (size_t off = 0; off + 12 <= ph.p_filesz;) {
                uint32_t namesz, descsz, type;
                memcpy(&namesz, buf + off, 4);
                memcpy(&descsz, buf + off + 4, 4);
                memcpy(&type, buf + off + 8, 4);
                size_t name = off + 12, desc = name + ((namesz + 3u) & ~3u), next = desc + ((descsz + 3u) & ~3u);
                if (next > ph.p_filesz) break;
                if (type == NT_GNU_BUILD_ID && namesz == 4 && memcmp(buf + name, "GNU", 4) == 0 && descsz * 2 < n) {
                    for (uint32_t k = 0; k < descsz; k++) snprintf(out + 2 * k, 3, "%02x", buf[desc + k]);
                    break;
                }
                off = next;
            }
        }
    }
    close(fd);
}

static int core_blobs_known(void) {
    char pv[PROP_VALUE_MAX] = "";
    g_unchecked = __system_property_get(UNCHECKED_PROP, pv) > 0 && atoi(pv) == 1;
    int ok = 1;
    for (size_t i = 0; i < sizeof(kCoreBlobs) / sizeof(kCoreBlobs[0]); i++) {
        char id[64];
        build_id(kCoreBlobs[i].path, id, sizeof(id));
        if (strcmp(id, kCoreBlobs[i].id) != 0) {
            LOGW("%s: build id %s, checked against %s", kCoreBlobs[i].path, id[0] ? id : "(none)", kCoreBlobs[i].id);
            ok = 0;
        }
    }
    if (!ok && g_unchecked) LOGW("%s = 1: running on unchecked blobs", UNCHECKED_PROP);
    return ok || g_unchecked;
}

// For the node stubs, before they wrap a node: 1 if the core is active and the node's real library is one the shim
// was checked against.
EXPORT int oisshim_node_ok(const char* real_path) {
    if (!g_active) return 0;
    char id[64];
    build_id(real_path, id, sizeof(id));
    for (size_t i = 0; i < sizeof(kNodeIds) / sizeof(kNodeIds[0]); i++)
        if (strcmp(id, kNodeIds[i]) == 0) return 1;
    LOGW("%s: build id %s is not one the shim was checked against%s", real_path, id[0] ? id : "(none)",
         g_unchecked ? "; unchecked mode: wrapping anyway" : "; not wrapped");
    return g_unchecked;
}

// ---- the camera module wrapper ----
// hw_module_t is 248 bytes on LP64; camera_module_t's functions follow. Offsets used:
#define M_METHODS 32
#define M_GET_CAMERA_INFO 256
#define M_GET_PHYSICAL_INFO 304
#define HMI_SIZE 376  // the real HMI's symbol size
EXPORT uint8_t HMI[HMI_SIZE] __attribute__((aligned(16)));
static uint8_t* g_real_hmi;

typedef int (*PfnOpen)(const void* module, const char* id, void** device);
typedef int (*PfnGetInfo)(int id, void* info);
typedef int (*PfnGetPhysInfo)(int id, camera_metadata_t** meta);
static PfnOpen real_open;
static PfnGetInfo real_get_info;
static PfnGetPhysInfo real_get_phys;

#define MAX_CAM 32
typedef struct {
    const camera_metadata_t* real;  // what the HAL gave last
    camera_metadata_t* ours;        // our copy with the OIS keys (never freed: the framework may hold it)
    int eligible, logical, partial;
    int has_lens[NLENS];  // which lenses with OIS this camera is or contains
    float fx;             // this camera's focal length in its array pixels
    float sx[NLENS], sy[NLENS];  // OIS shift: pixels of this camera's array per hall code, per lens (signed)
    float intr[5];        // this camera's own LENS_INTRINSIC_CALIBRATION
    float isx[NLENS], isy[NLENS];  // intrinsics samples: pixels of that calibration per hall code, per lens
    int intr_ok;
    float gx, gy;  // GAIN_PROP at open
} CamInfo;
static CamInfo g_cam[MAX_CAM], g_phys[MAX_CAM];
static pthread_mutex_t g_cam_lock = PTHREAD_MUTEX_INITIALIZER;

static int find_entry(const camera_metadata_t* m, uint32_t tag, md_entry* e) {
    return m && md_find(m, tag, e) == 0;
}

// Which lenses with OIS does this camera have, is it logical, and how many pixels is one hall code per lens?
// Scales come from each camera's own static data, never from another camera's: the OPlus HAL's physical cameras 2
// and 3 give LENS_INTRINSIC_CALIBRATION in half-resolution pixels (camera 2: fx 2813.8, cx 2030 for an 8192-wide
// array), while the logical cameras 0 and 5 and the tele (4: fx 18880.5, 9248-wide array) give it in array pixels.
// Measured 2026-12-16/17. A logical camera's frames stay on its own grid whichever lens is active, and an angle maps
// to that grid through its own focal length: so its pixels per code for the tele are its fx (the main lens's) over
// the tele's codes per degree, not the tele's fx.
static int inspect(int id, const camera_metadata_t* m, CamInfo* ci) {
    md_entry e;
    ci->logical = 0;
    ci->eligible = 0;
    ci->intr_ok = 0;
    memset(ci->has_lens, 0, sizeof(ci->has_lens));
    if (find_entry(m, ACAMERA_LENS_FACING, &e) && e.count && e.data.u8[0] != ACAMERA_LENS_FACING_BACK) return 0;
    if (lens_of(id) >= 0) {
        ci->has_lens[lens_of(id)] = 1;
    } else if (find_entry(m, ACAMERA_LOGICAL_MULTI_CAMERA_PHYSICAL_IDS, &e)) {
        // NUL-separated ids
        const char* p = (const char*)e.data.u8;
        size_t i = 0;
        while (i < e.count) {
            if (p[i] >= '0' && p[i] <= '9' && lens_of(atoi(p + i)) >= 0) ci->has_lens[lens_of(atoi(p + i))] = 1;
            while (i < e.count && p[i]) i++;
            i++;
        }
        ci->logical = 1;
    }
    for (int l = 0; l < NLENS; l++) ci->eligible |= ci->has_lens[l];
    ci->partial = 1;
    if (find_entry(m, ACAMERA_REQUEST_PARTIAL_RESULT_COUNT, &e) && e.count) ci->partial = e.data.i32[0];
    // Focal length in array pixels = focal length / sensor width * array width (the main lens for the logical
    // cameras: they report its focal length and sensor size).
    float focal = 0, sensor_w = 0, width = 0;
    if (find_entry(m, ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS, &e) && e.count) focal = e.data.f[0];
    if (find_entry(m, ACAMERA_SENSOR_INFO_PHYSICAL_SIZE, &e) && e.count == 2) sensor_w = e.data.f[0];
    if (find_entry(m, ACAMERA_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE, &e) && e.count == 4)
        width = (float)e.data.i32[2];
    ci->fx = focal > 0 && sensor_w > 0 && width > 0 ? focal / sensor_w * width : 0;
    if (find_entry(m, TAG_LENS_INTRINSIC_CALIBRATION, &e) && e.count == 5 && e.data.f[0] > 0 && e.data.f[1] > 0) {
        memcpy(ci->intr, e.data.f, sizeof(ci->intr));
        ci->intr_ok = 1;
    }
    for (int l = 0; l < NLENS; l++) {
        ci->sx[l] = ci->fx * RAD_PER_DEG / kLens[l].codes_x;
        ci->sy[l] = ci->fx * RAD_PER_DEG / kLens[l].codes_y;
        ci->isx[l] = ci->intr[0] * RAD_PER_DEG / kLens[l].codes_x;
        ci->isy[l] = ci->intr[1] * RAD_PER_DEG / kLens[l].codes_y;
        if (ci->has_lens[l])
            LOGI("camera %d, %s lens: focal %.2f mm, sensor %.3f mm, array %.0f px -> fx %.1f px, %.4f / %.4f px per "
                 "code (x / y); intrinsics fx %.1f fy %.1f cx %.1f cy %.1f -> %.4f / %.4f px per code", id,
                 kLens[l].name, focal, sensor_w, width, ci->fx, ci->sx[l], ci->sy[l], ci->intr[0], ci->intr[1],
                 ci->intr[2], ci->intr[3], ci->isx[l], ci->isy[l]);
    }
    if (!ci->fx) ci->eligible = 0;  // no geometry: leave the camera alone
    return ci->eligible;
}

// Add `extra` to an int32 key list (skipping keys already there).
static int add_keys(camera_metadata_t* m, uint32_t list, const int32_t* extra, int n) {
    md_entry e;
    int32_t buf[1024];
    size_t cnt = 0;
    if (find_entry(m, list, &e)) {
        if (e.count + n > 1024) return -1;
        memcpy(buf, e.data.i32, e.count * 4);
        cnt = e.count;
    }
    for (int k = 0; k < n; k++) {
        int have = 0;
        for (size_t j = 0; j < cnt; j++) have |= buf[j] == extra[k];
        if (!have) buf[cnt++] = extra[k];
    }
    if (find_entry(m, list, &e)) return md_update(m, e.index, buf, cnt, NULL);
    return md_add(m, list, buf, cnt);
}

static camera_metadata_t* patch_static(const camera_metadata_t* src) {
    camera_metadata_t* m = md_grow(src, 8, 4096);
    if (!m) return NULL;
    static const uint8_t modes[2] = {ACAMERA_STATISTICS_OIS_DATA_MODE_OFF, ACAMERA_STATISTICS_OIS_DATA_MODE_ON};
    static const int32_t req[] = {ACAMERA_STATISTICS_OIS_DATA_MODE};
    static const int32_t res[] = {ACAMERA_STATISTICS_OIS_DATA_MODE, ACAMERA_STATISTICS_OIS_TIMESTAMPS,
                                  ACAMERA_STATISTICS_OIS_X_SHIFTS, ACAMERA_STATISTICS_OIS_Y_SHIFTS,
                                  TAG_LENS_INTRINSIC_TIMESTAMPS, TAG_LENS_INTRINSIC_SAMPLES};
    static const int32_t chr[] = {ACAMERA_STATISTICS_INFO_AVAILABLE_OIS_DATA_MODES};
    md_entry e;
    int r = find_entry(m, ACAMERA_STATISTICS_INFO_AVAILABLE_OIS_DATA_MODES, &e)
                ? md_update(m, e.index, modes, 2, NULL)
                : md_add(m, ACAMERA_STATISTICS_INFO_AVAILABLE_OIS_DATA_MODES, modes, 2);
    r |= add_keys(m, ACAMERA_REQUEST_AVAILABLE_REQUEST_KEYS, req, 1);
    r |= add_keys(m, ACAMERA_REQUEST_AVAILABLE_RESULT_KEYS, res, INTRINSICS ? 6 : 4);
    r |= add_keys(m, ACAMERA_REQUEST_AVAILABLE_CHARACTERISTICS_KEYS, chr, 1);
    if (r) { md_free(m); return NULL; }
    return m;
}

// Returns the metadata to hand out for camera `id` (ours if eligible, else the HAL's).
static const camera_metadata_t* patched(CamInfo* tab, int id, const camera_metadata_t* real, const char* kind) {
    if (!real || id < 0 || id >= MAX_CAM) return real;
    pthread_mutex_lock(&g_cam_lock);
    CamInfo* ci = &tab[id];
    if (ci->real != real) {
        ci->real = real;
        ci->ours = NULL;
        if (inspect(id, real, ci)) {
            ci->ours = patch_static(real);
            LOGI("%s %d: OIS keys %s (logical %d, partial results %d, lenses main %d tele %d)", kind, id,
                 ci->ours ? "added" : "NOT added", ci->logical, ci->partial, ci->has_lens[0], ci->has_lens[1]);
        }
    }
    const camera_metadata_t* out = ci->ours ? ci->ours : real;
    pthread_mutex_unlock(&g_cam_lock);
    return out;
}

static int my_get_info(int id, void* info) {
    int r = real_get_info(id, info);
    if (r == 0) {
        const camera_metadata_t** sp = (const camera_metadata_t**)((uint8_t*)info + 16);
        *sp = patched(g_cam, id, *sp, "camera");
    }
    return r;
}

static int my_get_phys(int id, camera_metadata_t** meta) {
    int r = real_get_phys(id, meta);
    if (r == 0 && meta && *meta) *meta = (camera_metadata_t*)patched(g_phys, id, *meta, "physical camera");
    return r;
}

// ---- the device wrapper ----
// hw_device_t: close at +112 (120 bytes); camera3_device_t: ops +120, priv +128.
// camera3_callback_ops: 4 functions.
#define OP_COUNT 18
typedef struct Dev {
    void* cb[4];             // our camera3_callback_ops: must stay first
    const void* const* real_cb;
    uint8_t dev[136];        // our camera3_device_t
    void* ops[OP_COUNT];     // our camera3_device_ops
    uint8_t* real;           // the HAL's camera3_device_t
    void* const* real_ops;
    int id, logical, partial;
    int has_lens[NLENS];
    float sx[NLENS], sy[NLENS];  // CamInfo's
    volatile uint8_t mode[256];  // oisDataMode by frame_number & 255
    volatile int active_lens;    // index into kLens of the active lens, -1 for a lens without OIS (the ultra-wide)
    int active_id;  // the logical camera's active physical camera (-1 unknown)
    int probe;      // PROBE_PROP at open
    uint8_t cur_mode;  // the last non-NULL settings' oisDataMode
    uint32_t last_fn;  // the highest frame given samples (under g_lock)
    int64_t shutter[256];        // start of exposure by frame_number & 255 (notify)
    uint32_t shutter_fn[256];
    int logged, logged_hal;
    uint32_t probe_seen[4], probe_frames;  // probe: results carrying each OPlus OIS/gyro tag, results seen
    int intr_mode;  // INTR_PROP at open
    float intr[5], isx[NLENS], isy[NLENS];  // this camera's own calibration and its pixels per code (CamInfo)
    int intr_ok;
    float gx, gy;  // GAIN_PROP at open
    int st_n, st_past, st_ooo;  // stats over 300 results with samples
    int64_t st_t0, st_reach, st_reach_min, st_delay, st_delay_max, st_cb_ns, st_cb_max;
} Dev;
#define DEV(d) ((Dev*)((uint8_t*)(d) - offsetof(Dev, dev)))

// This HAL's camera3_device_ops is not AOSP's: from camx.device-impl's call sites (2026-12-16) it is initialize 0,
// configure_streams 1, register_stream_buffers 2, construct_default_request_settings 3, an extra entry 4,
// process_capture_request 5 (+0x28), get_metadata_vendor_tag_ops 6, dump 7, flush 8, signal_stream_flush 9,
// is_reconfiguration_required 10, repeating_request_end 11. So every slot gets a forwarder that passes all eight
// argument registers through (no op takes floats or structs by value); only initialize and the request are ours.
#define OP_INIT 0
#define OP_REQUEST 5
typedef uint64_t (*Fwd)(void*, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
#define FWD(i)                                                                                     \
    static uint64_t fwd##i(void* dev, uint64_t a, uint64_t b, uint64_t c, uint64_t e, uint64_t f, \
                           uint64_t g, uint64_t h) {                                                \
        Dev* d = DEV(dev);                                                                          \
        return ((Fwd)d->real_ops[i])(d->real, a, b, c, e, f, g, h);                                 \
    }

typedef void (*PfnResult)(const void* cb, const void* result);
typedef void (*PfnNotify)(const void* cb, const void* msg);
typedef int (*PfnReqBufs)(const void* cb, uint32_t n, const void* reqs, uint32_t* nret, void* rets);
typedef void (*PfnRetBufs)(const void* cb, uint32_t n, const void* const* bufs);

// Set a tag, replacing the entry if the HAL already has one (it may list a key with an empty entry).
static int md_set(camera_metadata_t* m, uint32_t tag, const void* data, size_t count) {
    md_entry e;
    if (find_entry(m, tag, &e)) return md_update(m, e.index, data, count, NULL);
    return md_add(m, tag, data, count);
}

// Frame `fn`'s samples: from three frame periods (at least 60 ms) before its shutter up to the newest sample fetched,
// so neighbouring results overlap (consumers drop samples they already have, by timestamp). Two lessons from 2026-12-16 (PhotonCamera
// fork's EIS+, 60 fps fell to 15 and EIS+ gave up):
//  - Go to the newest sample, not "shutter + one period": the fork only processes frame N once the samples reach
//    frame N+1's start, so a window that stops short holds every frame until a later result.
//  - Don't make windows contiguous by remembering where the last one ended: CamX sends final results from several
//    threads, so frame N+1's result can take its samples before frame N's. The framework then delivers N (with the
//    newer samples) first, the app drops N+1's older ones as stale, and leaves a hole. Overlap has no such order.
// `ois`: add the OIS samples (the request asked); `intr`: add the lens intrinsics samples.
// `l`: the lens whose samples (the active one).
static camera_metadata_t* add_samples(Dev* d, const camera_metadata_t* md, uint32_t fn, int ois, int intr, int l) {
    static __thread float intr_buf[MAX_PER_RESULT * 5];
    int64_t ts[MAX_PER_RESULT];
    float xs[MAX_PER_RESULT], ys[MAX_PER_RESULT], hx[MAX_PER_RESULT], hy[MAX_PER_RESULT];
    int n = 0;
    int64_t t0 = d->shutter_fn[fn & 255] == fn ? d->shutter[fn & 255] : 0;
    int64_t period = 33333333;
    if (t0 && d->shutter_fn[(fn - 1) & 255] == fn - 1 && d->shutter[(fn - 1) & 255]) {
        int64_t p = t0 - d->shutter[(fn - 1) & 255];
        if (p >= 4000000 && p <= 250000000) period = p;
    }
    pthread_mutex_lock(&g_lock);
    const Sample* ring = g_ring[l];
    uint64_t rn = g_ring_n[l];
    if (rn) {
        uint64_t lo = rn > RING ? rn - RING : 0;
        int64_t newest = ring[(rn - 1) % RING].ts;
        int64_t hi = newest;
        int64_t back = 3 * period > 60000000 ? 3 * period : 60000000;  // margin for a late fetch
        int64_t from = t0 ? t0 - back : newest - FIRST_SPAN_NS;
        uint64_t i = rn;
        while (i > lo && ring[(i - 1) % RING].ts > from) i--;
        for (; i < rn && n < MAX_PER_RESULT; i++) {
            const Sample* s = &ring[i % RING];
            if (s->ts > hi) break;
            ts[n] = s->ts;
            hx[n] = s->x * d->gx;
            hy[n] = s->y * d->gy;
            xs[n] = hx[n] * d->sx[l];
            ys[n] = hy[n] * d->sy[l];
            n++;
        }
        if ((int32_t)(fn - d->last_fn) < 0) d->st_ooo++;  // this frame's result came after a later frame's
        else d->last_fn = fn;
    }
    pthread_mutex_unlock(&g_lock);
    if (t0 && n) {
        int64_t reach = ts[n - 1] - t0, delay = boot_ns() - t0;
        if (!d->st_n++) {
            d->st_t0 = t0;
            d->st_reach_min = reach;
        }
        d->st_reach += reach;
        if (reach < d->st_reach_min) d->st_reach_min = reach;
        d->st_delay += delay;
        if (delay > d->st_delay_max) d->st_delay_max = delay;
        d->st_past += reach >= period;  // reaches the next frame's start
        if (d->st_n == 300) {
            LOGI("camera %d frame %u: %.1f fps; result %.1f ms after the shutter (max %.1f); samples reach %.1f ms "
                 "past the shutter (min %+.1f), past the next frame's start in %d of 300; %d results out of frame "
                 "order; shim %.0f us per result (max %.0f)",
                 d->id, fn, 299e9 / (double)(t0 - d->st_t0), d->st_delay / 300e6, d->st_delay_max / 1e6,
                 d->st_reach / 300e6, d->st_reach_min / 1e6, d->st_past, d->st_ooo, d->st_cb_ns / 300e3,
                 d->st_cb_max / 1e3);
            d->st_n = 0;
            d->st_reach = d->st_cb_ns = d->st_cb_max = d->st_delay = d->st_delay_max = 0;
            d->st_past = d->st_ooo = 0;
        }
    }
    if (!n) return NULL;
    camera_metadata_t* m = md_grow(md, 5, (size_t)n * 48 + 256);
    if (!m) return NULL;
    int r = 0;
    if (ois)
        r |= md_set(m, ACAMERA_STATISTICS_OIS_TIMESTAMPS, ts, n) || md_set(m, ACAMERA_STATISTICS_OIS_X_SHIFTS, xs, n) ||
             md_set(m, ACAMERA_STATISTICS_OIS_Y_SHIFTS, ys, n);
    if (intr && !r) {
        // This camera's own calibration and pixels: what the API says the samples match (a logical camera's result
        // gets the logical camera's calibration, not the active physical one's).
        for (int i = 0; i < n; i++) {
            float* v = &intr_buf[i * 5];
            v[0] = d->intr[0];
            v[1] = d->intr[1];
            v[2] = d->intr[2] + hx[i] * d->isx[l];
            v[3] = d->intr[3] + hy[i] * d->isy[l];
            v[4] = d->intr[4];
        }
        r |= md_set(m, TAG_LENS_INTRINSIC_TIMESTAMPS, ts, n) || md_set(m, TAG_LENS_INTRINSIC_SAMPLES, intr_buf, n * 5);
    }
    if (r) {
        md_free(m);
        return NULL;
    }
    return m;
}

// Probe: do OPlus's OIS-to-EIS vendor tags (ids from this build's vendor tag dump) come in any result or physical
// result, on whatever lens is active? Logs the first time each shows up and a count every 300 final results.
static const uint32_t kProbeTags[4] = {0x80ec0023, 0x80ec006a, 0x80ec0024, 0x80ec0073};
static const char* const kProbeNames[4] = {"ois.value.oistoeis", "dualois.value.oistoeis", "gyro.value.gyrotoeis",
                                           "gyro.data"};
static void probe_one(Dev* d, const camera_metadata_t* m, const char* where, uint32_t fn) {
    md_entry e;
    for (int t = 0; t < 4; t++) {
        if (!m || !find_entry(m, kProbeTags[t], &e) || !e.count) continue;
        if (d->probe_seen[t]++ < 3) {
            char buf[256];
            int o = 0;
            for (size_t i = 0; i < e.count && i < 24 && o < 230; i++)
                o += e.type == 0   ? snprintf(buf + o, sizeof(buf) - o, " %u", e.data.u8[i])
                     : e.type == 2 ? snprintf(buf + o, sizeof(buf) - o, " %.3f", e.data.f[i])
                                   : snprintf(buf + o, sizeof(buf) - o, " %d", e.data.i32[i]);
            buf[o] = 0;
            LOGI("probe: camera %d frame %u (%s, active %d): %s type %u count %zu:%s", d->id, fn, where, d->active_id,
                 kProbeNames[t], e.type, e.count, buf);
        }
    }
}
static void probe_result(Dev* d, const uint8_t* res, const camera_metadata_t* md, uint32_t fn, uint32_t partial) {
    probe_one(d, md, partial == (uint32_t)d->partial ? "final" : "partial", fn);
    uint32_t nphys = *(const uint32_t*)(res + 44);
    const camera_metadata_t* const* phys = *(const camera_metadata_t* const* const*)(res + 56);
    for (uint32_t i = 0; phys && i < nphys; i++) probe_one(d, phys[i], "physical", fn);
    if (md && partial == (uint32_t)d->partial && ++d->probe_frames % 300 == 0)
        LOGI("probe: camera %d: %u results, active %d; oistoeis %u, dualois %u, gyrotoeis %u, gyro.data %u", d->id,
             d->probe_frames, d->active_id, d->probe_seen[0], d->probe_seen[1], d->probe_seen[2], d->probe_seen[3]);
}

static void cb_result(const void* cb, const uint8_t* res) {
    Dev* d = (Dev*)cb;
    PfnResult real = (PfnResult)d->real_cb[0];
    const camera_metadata_t* md = *(const camera_metadata_t* const*)(res + 8);
    uint32_t fn = *(const uint32_t*)res, partial = *(const uint32_t*)(res + 40);
    md_entry e;
    if (md && d->logical && find_entry(md, ACAMERA_LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID, &e) && e.count) {
        int act = atoi((const char*)e.data.u8);
        if (act != d->active_id) LOGI("camera %d frame %u: active physical camera %d", d->id, fn, act);
        d->active_id = act;
        d->active_lens = lens_of(act);
        if (d->active_lens >= 0 && !d->has_lens[d->active_lens]) d->active_lens = -1;
    }
    if (d->probe) probe_result(d, res, md, fn, partial);
    int ois = d->mode[fn & 255] == ACAMERA_STATISTICS_OIS_DATA_MODE_ON;
    int intr = d->intr_mode == 1 && d->intr_ok;
    if (md && (int)partial == d->partial && !d->logged_hal) {
        // Once per device: does the HAL itself put the intrinsics samples in its final result or physical results?
        uint32_t nphys = *(const uint32_t*)(res + 44);
        const camera_metadata_t* const* phys = *(const camera_metadata_t* const* const*)(res + 56);
        int in_phys = 0;
        for (uint32_t i = 0; phys && i < nphys; i++) in_phys += find_entry(phys[i], TAG_LENS_INTRINSIC_SAMPLES, &e);
        LOGI("camera %d frame %u: HAL result has intrinsics samples %d, physical results %u (%d with them)", d->id,
             fn, find_entry(md, TAG_LENS_INTRINSIC_SAMPLES, &e) ? (int)e.count : -1, nphys, in_phys);
        d->logged_hal = 1;
    }
    int lens = d->active_lens;
    if (md && (int)partial == d->partial && (ois || intr) && lens >= 0) {
        int64_t c0 = boot_ns();
        camera_metadata_t* out = add_samples(d, md, fn, ois, intr, lens);
        int64_t c1 = boot_ns() - c0;
        d->st_cb_ns += c1;
        if (c1 > d->st_cb_max) d->st_cb_max = c1;
        if (out) {
            if (!d->logged) {
                LOGI("camera %d: first result with samples (frame %u, OIS %d, intrinsics %d)", d->id, fn, ois, intr);
                d->logged = 1;
            }
            uint8_t copy[64];
            memcpy(copy, res, sizeof(copy));
            *(const camera_metadata_t**)(copy + 8) = out;
            real(d->real_cb, copy);
            md_free(out);
            return;
        }
    }
    real(d->real_cb, res);
}
static void cb_notify(const void* cb, const void* msg) {
    Dev* d = (Dev*)cb;
    if (*(const int32_t*)msg == 2) {  // CAMERA3_MSG_SHUTTER: frame_number +8, timestamp +16
        uint32_t fn = *(const uint32_t*)((const uint8_t*)msg + 8);
        d->shutter[fn & 255] = *(const int64_t*)((const uint8_t*)msg + 16);
        d->shutter_fn[fn & 255] = fn;
    }
    ((PfnNotify)d->real_cb[1])(d->real_cb, msg);
}
// camx.device-impl fills its request/return_stream_buffers slots after initialize (its constructor leaves them
// NULL), so these read the slot at call time.
static int cb_req_bufs(const void* cb, uint32_t n, const void* reqs, uint32_t* nret, void* rets) {
    Dev* d = (Dev*)cb;
    PfnReqBufs f = (PfnReqBufs)__atomic_load_n(&d->real_cb[2], __ATOMIC_ACQUIRE);
    if (!f) { LOGE("camera %d: request_stream_buffers with no framework callback", d->id); return 4; }
    return f(d->real_cb, n, reqs, nret, rets);
}
static void cb_ret_bufs(const void* cb, uint32_t n, const void* const* bufs) {
    Dev* d = (Dev*)cb;
    PfnRetBufs f = (PfnRetBufs)__atomic_load_n(&d->real_cb[3], __ATOMIC_ACQUIRE);
    if (!f) { LOGE("camera %d: return_stream_buffers with no framework callback", d->id); return; }
    f(d->real_cb, n, bufs);
}

FWD(1) FWD(2) FWD(3) FWD(4) FWD(6) FWD(7) FWD(8) FWD(9) FWD(10) FWD(11) FWD(12) FWD(13) FWD(14) FWD(15) FWD(16)
FWD(17)

static int op_init(void* dev, const void* const* cb) {
    Dev* d = DEV(dev);
    d->real_cb = cb;
    d->cb[0] = (void*)cb_result;
    d->cb[1] = (void*)cb_notify;
    d->cb[2] = (void*)cb_req_bufs;  // always: see cb_req_bufs
    d->cb[3] = (void*)cb_ret_bufs;
    return ((int (*)(void*, const void*))d->real_ops[OP_INIT])(d->real, d->cb);
}
static int op_request(void* dev, void* req) {
    Dev* d = DEV(dev);
    uint32_t fn = *(uint32_t*)req;
    const camera_metadata_t* settings = *(const camera_metadata_t**)((uint8_t*)req + 8);
    if (settings) {  // NULL repeats the previous request's settings
        md_entry e;
        uint8_t m = find_entry(settings, ACAMERA_STATISTICS_OIS_DATA_MODE, &e) && e.count ? e.data.u8[0] : 0;
        if (m != d->cur_mode) LOGI("camera %d: oisDataMode %u from frame %u", d->id, m, fn);
        d->cur_mode = m;
    }
    d->mode[fn & 255] = d->cur_mode;
    // The intrinsics samples have no request key: every request with a lens with OIS active wants the sources.
    if (((d->mode[fn & 255] == ACAMERA_STATISTICS_OIS_DATA_MODE_ON || (d->intr_mode && d->intr_ok)) &&
         d->active_lens >= 0) ||
        d->probe)  // the probe reads whatever lens is active
        __atomic_store_n(&g_wanted_until, boot_ns() + WANT_HOLD_NS, __ATOMIC_RELAXED);
    return ((int (*)(void*, void*))d->real_ops[OP_REQUEST])(d->real, req);
}
static int dev_close(void* dev) {
    Dev* d = DEV(dev);
    int (*close)(void*) = *(int (**)(void*))(d->real + 112);
    int r = close(d->real);
    LOGI("camera %d closed", d->id);
    free(d);
    return r;
}

static int my_open(const void* module, const char* id, void** device) {
    (void)module;
    int r = real_open(g_real_hmi, id, device);
    if (r != 0 || !device || !*device) return r;
    int cid = atoi(id);
    CamInfo ci = {0};
    pthread_mutex_lock(&g_cam_lock);
    if (cid >= 0 && cid < MAX_CAM) ci = g_cam[cid];
    pthread_mutex_unlock(&g_cam_lock);
    if (!ci.ours) return r;  // not one of ours: hand out the HAL's device untouched
    Dev* d = calloc(1, sizeof(Dev));
    if (!d) return r;
    d->real = (uint8_t*)*device;
    d->real_ops = *(void* const**)(d->real + 120);
    d->id = cid;
    d->logical = ci.logical;
    d->partial = ci.partial;
    memcpy(d->has_lens, ci.has_lens, sizeof(d->has_lens));
    memcpy(d->sx, ci.sx, sizeof(d->sx));
    memcpy(d->sy, ci.sy, sizeof(d->sy));
    memcpy(d->intr, ci.intr, sizeof(d->intr));
    memcpy(d->isx, ci.isx, sizeof(d->isx));
    memcpy(d->isy, ci.isy, sizeof(d->isy));
    d->intr_ok = ci.intr_ok;
    // A physical camera is its own lens; a logical one starts on the main lens until a result says otherwise.
    d->active_lens = ci.logical ? (ci.has_lens[0] ? 0 : -1) : lens_of(cid);
    d->active_id = -1;
    char pv[PROP_VALUE_MAX] = "";
    d->intr_mode = INTRINSICS ? 1 : 0;
    if (INTRINSICS && __system_property_get(INTR_PROP, pv) > 0) d->intr_mode = atoi(pv);
    pv[0] = 0;
    d->probe = __system_property_get(PROBE_PROP, pv) > 0 && atoi(pv) == 1;
    d->gx = d->gy = 1.0f;
    pv[0] = 0;
    if (__system_property_get(GAIN_PROP, pv) > 0) {
        int k = sscanf(pv, "%f%*[ ,]%f", &d->gx, &d->gy);
        if (k == 1) d->gy = d->gx;
        if (k < 1) d->gx = d->gy = 1.0f;
    }
    memcpy(d->dev, d->real, sizeof(d->dev));
    static void* const wrap[OP_COUNT] = {(void*)op_init, (void*)fwd1, (void*)fwd2, (void*)fwd3, (void*)fwd4,
        (void*)op_request, (void*)fwd6, (void*)fwd7, (void*)fwd8, (void*)fwd9, (void*)fwd10, (void*)fwd11, (void*)fwd12,
        (void*)fwd13, (void*)fwd14, (void*)fwd15, (void*)fwd16, (void*)fwd17};
    for (int i = 0; i < OP_COUNT; i++) d->ops[i] = d->real_ops[i] ? wrap[i] : NULL;
    *(void**)(d->dev + 112) = (void*)dev_close;
    *(void**)(d->dev + 120) = d->ops;
    *device = d->dev;
    LOGI("camera %d opened, wrapped (logical %d, partial results %d, intrinsics mode %d, gain x %.2f y %.2f%s)", cid,
         d->logical, d->partial, d->intr_mode, d->gx, d->gy, d->probe ? ", probe on" : "");
    return r;
}

static void* g_methods[1] = {(void*)my_open};

// Pass-through: the HMI copy still needs its own open. Through the real methods table libhardware would hand the
// real open our copy as the module; forward with the real module so the HAL sees exactly what it would without us.
// (open is the only module call that takes the module pointer; the others in camera_module_t don't.)
static int passthru_open(const void* module, const char* id, void** device) {
    (void)module;
    return real_open(g_real_hmi, id, device);
}
static void* g_methods_passthru[1] = {(void*)passthru_open};

__attribute__((constructor)) static void shim_init(void) {
    void* h = dlopen(REAL_MODULE, RTLD_NOW | RTLD_LOCAL);
    uint8_t* real = h ? (uint8_t*)dlsym(h, "HMI") : NULL;
    if (!real) {
        LOGE("can't load %s: %s", REAL_MODULE, dlerror());
        return;  // HMI stays zero: libhardware refuses the module (wrong id), the provider gets no cameras
    }
    g_real_hmi = real;
    memcpy(HMI, real, HMI_SIZE);
    void** methods = *(void***)(real + M_METHODS);
    real_open = (PfnOpen)methods[0];
    real_get_info = *(PfnGetInfo*)(real + M_GET_CAMERA_INFO);
    real_get_phys = *(PfnGetPhysInfo*)(real + M_GET_PHYSICAL_INFO);
    if (!core_blobs_known()) {
        LOGW("the camera blobs differ from the ones the shim was checked against: passing the real module through "
             "unchanged (no OIS data)");
        *(void**)(HMI + M_METHODS) = g_methods_passthru;  // the rest of HMI is the real module's; the stubs forward
        return;
    }
    if (load_metadata_lib() != 0) {
        LOGE("passing the real module through unchanged");
        *(void**)(HMI + M_METHODS) = g_methods_passthru;
        return;
    }
    *(void**)(HMI + M_METHODS) = g_methods;
    if (real_get_info) *(void**)(HMI + M_GET_CAMERA_INFO) = (void*)my_get_info;
    if (real_get_phys) *(void**)(HMI + M_GET_PHYSICAL_INFO) = (void*)my_get_phys;
    g_active = 1;
    LOGI("module wrapper loaded over %s (pid %d), blobs checked%s", REAL_MODULE, getpid(),
         g_unchecked ? " (or skipped: unchecked mode)" : "");
}
