// CHI node stub for the OIS shim (2026-12-16). Sits at a CamX node library's path
// (/{odm,vendor}/lib64/camera/components/<name>.so: a ROM installs it there, the research setup bind-mounts it);
// forwards everything to the real library, which is moved to /odm/lib64/hw/oisshim/<name>.so or
// /vendor/lib64/hw/oisshim/<name>.so, and reports the node's sessions, stream state and CamX's node data interface to
// the shim core (oisshim_node_* in /odm/lib64/hw/camera.oemlayer.so, see oisshim.c). One copy per node: each copy is
// its own instance with its own real callbacks. Without the core, or if the core's blob check refuses this node
// (oisshim_node_ok), it only forwards.
#include <android/log.h>
#include <dlfcn.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TAG "OisShim"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

#define CORE "/odm/lib64/hw/camera.oemlayer.so"
static const char* const kRealDirs[] = {"/odm/lib64/hw/oisshim", "/vendor/lib64/hw/oisshim"};
// ChiNodeCallbacks byte offsets (ChiNodeEntry in com.qti.node.eisv3.so).
#define CB_CREATE 0x20
#define CB_DESTROY 0x28
#define CB_SETIFACE 0x68
#define CB_STREAMON 0x88
#define CB_STREAMOFF 0x90
// ChiNodeInterface byte offsets (copied 1:1 by ChiNodeUtils::SetNodeInterface).
#define IF_GETDATASOURCE 0x70
#define IF_PUTDATA 0x88

typedef int32_t CDKResult;
typedef void (*PfnEntry)(void* callbacks);
typedef CDKResult (*PfnInfo)(void* info);
typedef void (*PfnSetIface)(void* iface);

static char g_name[64];
static PfnInfo real_create, real_destroy, real_streamon, real_streamoff;
static PfnSetIface real_setiface;
static void (*core_iface)(void*, void*, void*, void*);
static void (*core_create)(void*, void*, const char*);
static void (*core_stream)(void*, int);
static void (*core_destroy)(void*);

static CDKResult my_create(void* info) {
    CDKResult r = real_create(info);
    if (r == 0 && core_create) core_create(*(void**)((uint8_t*)info + 0x08), *(void**)((uint8_t*)info + 0x10), g_name);
    return r;
}

// The destroy / stream-on / stream-off infos carry the node's session at +0x08.
static CDKResult my_destroy(void* info) {
    if (core_destroy) core_destroy(*(void**)((uint8_t*)info + 0x08));
    return real_destroy(info);
}

static CDKResult my_streamon(void* info) {
    CDKResult r = real_streamon ? real_streamon(info) : 0;
    if (core_stream) core_stream(*(void**)((uint8_t*)info + 0x08), 1);
    return r;
}

static CDKResult my_streamoff(void* info) {
    if (core_stream) core_stream(*(void**)((uint8_t*)info + 0x08), 0);
    return real_streamoff ? real_streamoff(info) : 0;
}

static void my_setiface(void* iface) {
    uint8_t* p = (uint8_t*)iface;
    if (core_iface && *(uint32_t*)p >= IF_PUTDATA + 8)
        core_iface(*(void**)(p + IF_GETDATASOURCE), *(void**)(p + IF_GETDATASOURCE + 8),
                   *(void**)(p + IF_GETDATASOURCE + 16), *(void**)(p + IF_PUTDATA));
    real_setiface(iface);
}

static void no_core(void) {
    core_iface = NULL;
    core_create = NULL;
    core_stream = NULL;
    core_destroy = NULL;
}

__attribute__((visibility("default"))) void ChiNodeEntry(void* callbacks) {
    Dl_info di;
    const char* base = "?";
    if (dladdr((void*)ChiNodeEntry, &di) && di.dli_fname) {
        base = strrchr(di.dli_fname, '/');
        base = base ? base + 1 : di.dli_fname;
    }
    snprintf(g_name, sizeof(g_name), "%s", base);
    char real[256] = "";
    void* h = NULL;
    for (size_t i = 0; i < sizeof(kRealDirs) / sizeof(kRealDirs[0]) && !h; i++) {
        snprintf(real, sizeof(real), "%s/%s", kRealDirs[i], base);
        h = dlopen(real, RTLD_NOW | RTLD_LOCAL);
    }
    PfnEntry entry = h ? (PfnEntry)dlsym(h, "ChiNodeEntry") : NULL;
    if (!entry) {
        LOGE("%s: can't load the real library from %s or %s: %s", g_name, kRealDirs[0], kRealDirs[1], dlerror());
        return;  // leaves the callbacks empty: CamX treats the node as unavailable
    }
    entry(callbacks);
    void* core = dlopen(CORE, RTLD_NOW | RTLD_NOLOAD);
    if (!core) core = dlopen(CORE, RTLD_NOW);  // same path, same instance as libhardware's
    int (*node_ok)(const char*) = NULL;
    if (core) {
        core_iface = dlsym(core, "oisshim_node_iface");
        core_create = dlsym(core, "oisshim_node_create");
        core_stream = dlsym(core, "oisshim_node_stream");
        core_destroy = dlsym(core, "oisshim_node_destroy");
        node_ok = dlsym(core, "oisshim_node_ok");
    }
    if (!core_iface || !core_create || !core_stream || !core_destroy || !node_ok) {
        LOGE("%s: no shim core in %s; forwarding only", g_name, CORE);
        no_core();
        return;
    }
    if (!node_ok(real)) {
        LOGW("%s: the shim core is off or doesn't know this node's library; forwarding only", g_name);
        no_core();
        return;
    }
    uint8_t* cb = (uint8_t*)callbacks;
    real_create = *(PfnInfo*)(cb + CB_CREATE);
    real_destroy = *(PfnInfo*)(cb + CB_DESTROY);
    real_setiface = *(PfnSetIface*)(cb + CB_SETIFACE);
    real_streamon = *(PfnInfo*)(cb + CB_STREAMON);
    real_streamoff = *(PfnInfo*)(cb + CB_STREAMOFF);
    if (!real_create || !real_destroy || !real_setiface) {
        LOGE("%s: callbacks missing; forwarding only", g_name);
        no_core();
        return;
    }
    *(PfnInfo*)(cb + CB_CREATE) = my_create;
    *(PfnInfo*)(cb + CB_DESTROY) = my_destroy;
    *(PfnSetIface*)(cb + CB_SETIFACE) = my_setiface;
    *(PfnInfo*)(cb + CB_STREAMON) = my_streamon;
    *(PfnInfo*)(cb + CB_STREAMOFF) = my_streamoff;
    LOGI("%s wrapped (real %s)", g_name, real);
}
