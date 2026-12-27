/*
 * DualSensePS4 - Direct FreeBSD/Orbis Syscalls & Dynamic PRX Loader
 */

#include "daemon_syscalls.h"
#include "log.h"
#include <stdio.h>
#include <string.h>

__asm__(
    ".global _start\n"
    "_start:\n"
    "  pushq %rbp\n"
    "  movq %rsp, %rbp\n"
    "  andq $-16, %rsp\n"
    "  xorl %edi, %edi\n"
    "  xorl %esi, %esi\n"
    "  callq main\n"
    "  movq %rbp, %rsp\n"
    "  popq %rbp\n"
    "  retq\n"
    "\n"
    ".global daemon_syscall\n"
    "daemon_syscall:\n"
    "  movq %rdi, %rax\n"
    "  movq %rsi, %rdi\n"
    "  movq %rdx, %rsi\n"
    "  movq %rcx, %rdx\n"
    "  movq %r8, %r10\n"
    "  movq %r9, %r8\n"
    "  movq 8(%rsp), %r9\n"
    "  syscall\n"
    "  jnc 1f\n"
    "  negq %rax\n"
    "1:\n"
    "  retq\n"
);

int daemon_sys_open(const char *path, int flags, int mode) {
    return (int)daemon_syscall(5, path, flags, mode);
}

int daemon_sys_read(int fd, void *buf, size_t count) {
    return (int)daemon_syscall(3, fd, buf, count);
}

int daemon_sys_write(int fd, const void *buf, size_t count) {
    return (int)daemon_syscall(4, fd, buf, count);
}

int daemon_sys_close(int fd) {
    return (int)daemon_syscall(6, fd);
}

int daemon_sys_unlink(const char *path) {
    return (int)daemon_syscall(10, path);
}

int daemon_sys_mkdir(const char *path, int mode) {
    return (int)daemon_syscall(136, path, mode);
}

void daemon_sys_ensure_data_dirs(void) {
    daemon_sys_mkdir("/data", 0777);
    daemon_sys_mkdir("/data/dualsenseps4", 0777);
    daemon_sys_mkdir("/user", 0777);
    daemon_sys_mkdir("/user/data", 0777);
    daemon_sys_mkdir("/user/data/dualsenseps4", 0777);
}

int daemon_sys_kqueue(void) {
    return (int)daemon_syscall(362L);
}

long daemon_sys_kevent(int kq, const void *changelist, int nchanges,
                       void *eventlist, int nevents, const void *timeout) {
    return daemon_syscall(363L, (long)kq, (long)changelist, (long)nchanges,
                          (long)eventlist, (long)nevents, (long)timeout);
}

int daemon_sys_nanosleep(uint64_t ns) {
    struct {
        int64_t tv_sec;
        int64_t tv_nsec;
    } req;
    req.tv_sec  = (int64_t)(ns / 1000000000ULL);
    req.tv_nsec = (int64_t)(ns % 1000000000ULL);
    return (int)daemon_syscall(240, &req, 0);
}

int daemon_sys_usleep(uint32_t us) {
    return daemon_sys_nanosleep((uint64_t)us * 1000ULL);
}

uint64_t daemon_sys_time_us(void) {
    struct {
        int64_t sec;
        long    nsec;
    } ts;
    daemon_syscall(232, 4 /* CLOCK_MONOTONIC */, &ts);
    return (uint64_t)ts.sec * 1000000ULL + (uint64_t)ts.nsec / 1000ULL;
}

uint64_t daemon_sys_time_ns(void) {
    struct {
        int64_t sec;
        long    nsec;
    } ts;
    daemon_syscall(232, 4 /* CLOCK_MONOTONIC */, &ts);
    return (uint64_t)ts.sec * 1000000000ULL + (uint64_t)ts.nsec;
}

static int s_dummy_errno = 0;
int *__error(void) {
    return &s_dummy_errno;
}

void *__tls_get_addr(void *m) {
    (void)m;
    return NULL;
}

int daemon_sys_load_prx(const char *name, int *out_handle) {
    int h = 0;
    long ret = daemon_syscall(594, name, 0, &h, 0);
    if (ret >= 0 && h != 0) {
        if (out_handle) *out_handle = h;
        return 0;
    }
    return (int)ret;
}

int daemon_sys_load_prx_common(const char *name, int *out_handle) {
    if (!name || !out_handle) return -1;
    char path[256];
    int h = 0;
    snprintf(path, sizeof(path), "/system/common/lib/%s", name);
    if (daemon_sys_load_prx(path, &h) == 0 && h != 0) {
        *out_handle = h;
        return 0;
    }
    if (daemon_sys_load_prx(name, &h) == 0 && h != 0) {
        *out_handle = h;
        return 0;
    }
    return -1;
}

int daemon_sys_dlsym(int handle, const char *symbol, void **out_addr) {
    void *addr = NULL;
    long ret = daemon_syscall(591, handle, symbol, &addr);
    if (ret >= 0 && addr != NULL) {
        if (out_addr) *out_addr = addr;
        return 0;
    }
    return (int)ret;
}

long daemon_sys_kexec(void *fn, void *req) {
    return daemon_syscall(11 /* SYS_KEXEC */, (long)fn, (long)req, 0);
}

// -------------------------------------------------------------
// Runtime Resolution from libkernel.sprx
// -------------------------------------------------------------

typedef struct {
    int32_t       type;
    int32_t       reqId;
    int32_t       priority;
    int32_t       msgId;
    int32_t       targetId;
    int32_t       userId;
    int32_t       unk1;
    int32_t       unk2;
    int32_t       appId;
    int32_t       errorNum;
    int32_t       unk3;
    unsigned char useIconImageUri;
    char          message[1024];
    char          iconUri[1024];
    char          unk[1024];
} KernelNotificationRequest;

typedef int   (*sceKernelSendNotificationRequest_t)(int, KernelNotificationRequest *, size_t, int);
typedef int   (*scePthreadCreate_t)(void *, const void *, void *(*)(void *), void *, const char *);
typedef int   (*scePthreadJoin_t)(void *, void **);
typedef int   (*scePthreadSetprio_t)(void *, int);
typedef void *(*scePthreadSelf_t)(void);
typedef int   (*scePthreadMutexInit_t)(void **, const void *, const char *);
typedef int   (*scePthreadMutexDestroy_t)(void **);
typedef int   (*scePthreadMutexLock_t)(void **);
typedef int   (*scePthreadMutexUnlock_t)(void **);
typedef int   (*scePthreadCondInit_t)(void **, const void *, const char *);
typedef int   (*scePthreadCondDestroy_t)(void **);
typedef int   (*scePthreadCondWait_t)(void **, void **);
typedef int   (*scePthreadCondTimedwait_t)(void **, void **, uint32_t);
typedef int   (*scePthreadCondSignal_t)(void **);

static int                                s_hKernel        = 0;
static sceKernelSendNotificationRequest_t p_send_notif     = NULL;
static scePthreadCreate_t                 p_pthread_create = NULL;
static scePthreadJoin_t                   p_pthread_join   = NULL;
static scePthreadSetprio_t                p_pthread_setprio = NULL;
static scePthreadSelf_t                   p_pthread_self   = NULL;
static scePthreadMutexInit_t              p_mtx_init       = NULL;
static scePthreadMutexDestroy_t           p_mtx_destroy    = NULL;
static scePthreadMutexLock_t              p_mtx_lock       = NULL;
static scePthreadMutexUnlock_t            p_mtx_unlock     = NULL;
static scePthreadCondInit_t               p_cond_init      = NULL;
static scePthreadCondDestroy_t            p_cond_destroy   = NULL;
static scePthreadCondWait_t               p_cond_wait      = NULL;
static scePthreadCondTimedwait_t          p_cond_timedwait = NULL;
static scePthreadCondSignal_t             p_cond_signal    = NULL;

static void resolve_sync_syms(int h) {
    if (!h) return;
    if (!p_mtx_init)       daemon_sys_dlsym(h, "scePthreadMutexInit", (void **)&p_mtx_init);
    if (!p_mtx_destroy)    daemon_sys_dlsym(h, "scePthreadMutexDestroy", (void **)&p_mtx_destroy);
    if (!p_mtx_lock)       daemon_sys_dlsym(h, "scePthreadMutexLock", (void **)&p_mtx_lock);
    if (!p_mtx_unlock)     daemon_sys_dlsym(h, "scePthreadMutexUnlock", (void **)&p_mtx_unlock);
    if (!p_cond_init)      daemon_sys_dlsym(h, "scePthreadCondInit", (void **)&p_cond_init);
    if (!p_cond_destroy)   daemon_sys_dlsym(h, "scePthreadCondDestroy", (void **)&p_cond_destroy);
    if (!p_cond_wait)      daemon_sys_dlsym(h, "scePthreadCondWait", (void **)&p_cond_wait);
    if (!p_cond_timedwait) daemon_sys_dlsym(h, "scePthreadCondTimedwait", (void **)&p_cond_timedwait);
    if (!p_cond_signal)    daemon_sys_dlsym(h, "scePthreadCondSignal", (void **)&p_cond_signal);
}

void daemon_kernel_init(void) {
    if (s_hKernel != 0 && p_send_notif != NULL && p_pthread_create != NULL) return;

    // Reuse the host process's already-loaded libkernel so scePthreadCreate uses initialized TLS state
    uint32_t handles[256];
    size_t count = 0;
    if (daemon_syscall(592, handles, (size_t)256, &count) == 0 && count > 0) {
        if (count > 256) count = 256;
        for (size_t i = 0; i < count; i++) {
            int h = (int)handles[i];
            scePthreadCreate_t pc = NULL;
            scePthreadJoin_t   pj = NULL;
            if (daemon_sys_dlsym(h, "scePthreadCreate", (void **)&pc) == 0 &&
                daemon_sys_dlsym(h, "scePthreadJoin", (void **)&pj) == 0) {
                s_hKernel        = h;
                p_pthread_create = pc;
                p_pthread_join   = pj;
                daemon_sys_dlsym(h, "scePthreadSetprio", (void **)&p_pthread_setprio);
                daemon_sys_dlsym(h, "scePthreadSelf", (void **)&p_pthread_self);
                daemon_sys_dlsym(h, "sceKernelSendNotificationRequest", (void **)&p_send_notif);
                resolve_sync_syms(h);
                break;
            }
        }
        if (!p_send_notif) {
            for (size_t i = 0; i < count; i++) {
                if (daemon_sys_dlsym((int)handles[i], "sceKernelSendNotificationRequest",
                                     (void **)&p_send_notif) == 0) {
                    break;
                }
            }
        }
    }

    if (!p_send_notif || !p_pthread_create) {
        int h = 0;
        daemon_sys_load_prx_common("libkernel.sprx", &h);
        if (h == 0) daemon_sys_load_prx_common("libkernel_sys.sprx", &h);
        if (h != 0) {
            if (!s_hKernel) s_hKernel = h;
            if (!p_send_notif)      daemon_sys_dlsym(h, "sceKernelSendNotificationRequest", (void **)&p_send_notif);
            if (!p_pthread_create)  daemon_sys_dlsym(h, "scePthreadCreate", (void **)&p_pthread_create);
            if (!p_pthread_join)    daemon_sys_dlsym(h, "scePthreadJoin", (void **)&p_pthread_join);
            if (!p_pthread_setprio) daemon_sys_dlsym(h, "scePthreadSetprio", (void **)&p_pthread_setprio);
            if (!p_pthread_self)    daemon_sys_dlsym(h, "scePthreadSelf", (void **)&p_pthread_self);
            resolve_sync_syms(h);
        }
    }

    daemon_log(LOG_LEVEL_INFO, "Kernel Subsystem: s_hKernel=0x%X, notif=%p, pthread=%p, join=%p",
               s_hKernel, (void *)p_send_notif, (void *)p_pthread_create, (void *)p_pthread_join);
}

int daemon_kernel_get_handle(void) {
    daemon_kernel_init();
    return s_hKernel;
}

uint32_t daemon_kernel_get_fw_bcd(char *out_text, size_t out_text_size) {
    daemon_kernel_init();
    struct {
        uint64_t size;
        char     text[28];
        uint32_t version;
    } sw_info;
    memset(&sw_info, 0, sizeof(sw_info));
    sw_info.size = 40;

    int (*get_sw_version)(void *) = NULL;
    if (s_hKernel != 0) {
        daemon_sys_dlsym(s_hKernel, "sceKernelGetSystemSwVersion", (void **)&get_sw_version);
    }
    if (!get_sw_version) {
        daemon_syscall(591, 0x2001, (long)"sceKernelGetSystemSwVersion", (long)&get_sw_version);
    }
    if (!get_sw_version || get_sw_version(&sw_info) != 0) {
        if (out_text && out_text_size > 0) out_text[0] = '\0';
        return 0;
    }
    if (out_text && out_text_size > 0) {
        strncpy(out_text, sw_info.text, out_text_size - 1);
        out_text[out_text_size - 1] = '\0';
    }
    return sw_info.version >> 16;
}

int daemon_kernel_notify(const char *message) {
    daemon_kernel_init();
    if (!p_send_notif || !message) return -1;

    KernelNotificationRequest req;
    memset(&req, 0, sizeof(req));
    req.type     = 0;
    req.targetId = -1;
    strncpy(req.message, message, sizeof(req.message) - 1);

    return p_send_notif(0, &req, sizeof(req), 0);
}

int daemon_kernel_thread_create(void *out_thread, void *(*func)(void *), void *arg, const char *name) {
    daemon_kernel_init();
    if (!p_pthread_create) return -1;
    return p_pthread_create(out_thread, NULL, func, arg, name);
}

int daemon_kernel_thread_join(void *thread) {
    daemon_kernel_init();
    if (!p_pthread_join || !thread) return -1;
    return p_pthread_join(thread, NULL);
}

int daemon_kernel_thread_setprio(void *thread, int prio) {
    daemon_kernel_init();
    if (!p_pthread_setprio || !thread) return -1;
    return p_pthread_setprio(thread, prio);
}

int daemon_kernel_self_setprio(int prio) {
    daemon_kernel_init();
    if (!p_pthread_setprio || !p_pthread_self) return -1;
    void *self = p_pthread_self();
    if (!self) return -1;
    return p_pthread_setprio(self, prio);
}

int daemon_kernel_mutex_init(void **out_mtx, const char *name) {
    daemon_kernel_init();
    if (!p_mtx_init || !out_mtx) return -1;
    return p_mtx_init(out_mtx, NULL, name);
}

void daemon_kernel_mutex_destroy(void **mtx) {
    if (p_mtx_destroy && mtx && *mtx) {
        p_mtx_destroy(mtx);
        *mtx = NULL;
    }
}

int daemon_kernel_mutex_lock(void **mtx) {
    if (!p_mtx_lock || !mtx || !*mtx) return -1;
    return p_mtx_lock(mtx);
}

int daemon_kernel_mutex_unlock(void **mtx) {
    if (!p_mtx_unlock || !mtx || !*mtx) return -1;
    return p_mtx_unlock(mtx);
}

int daemon_kernel_cond_init(void **out_cond, const char *name) {
    daemon_kernel_init();
    if (!p_cond_init || !out_cond) return -1;
    return p_cond_init(out_cond, NULL, name);
}

void daemon_kernel_cond_destroy(void **cond) {
    if (p_cond_destroy && cond && *cond) {
        p_cond_destroy(cond);
        *cond = NULL;
    }
}

int daemon_kernel_cond_wait(void **cond, void **mtx) {
    if (!p_cond_wait || !cond || !*cond || !mtx || !*mtx) return -1;
    return p_cond_wait(cond, mtx);
}

int daemon_kernel_cond_timedwait(void **cond, void **mtx, uint32_t timeout_us) {
    if (!p_cond_timedwait || !cond || !*cond || !mtx || !*mtx) return -1;
    return p_cond_timedwait(cond, mtx, timeout_us);
}

int daemon_kernel_cond_signal(void **cond) {
    if (!p_cond_signal || !cond || !*cond) return -1;
    return p_cond_signal(cond);
}
