#ifndef DAEMON_SYSCALLS_H
#define DAEMON_SYSCALLS_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

long daemon_syscall(long num, ...);

int      daemon_sys_open(const char *path, int flags, int mode);
int      daemon_sys_read(int fd, void *buf, size_t count);
int      daemon_sys_write(int fd, const void *buf, size_t count);
int      daemon_sys_close(int fd);
int      daemon_sys_unlink(const char *path);
int      daemon_sys_mkdir(const char *path, int mode);
void     daemon_sys_ensure_data_dirs(void);
int      daemon_sys_kqueue(void);
long     daemon_sys_kevent(int kq, const void *changelist, int nchanges,
                           void *eventlist, int nevents, const void *timeout);
int      daemon_sys_nanosleep(uint64_t ns);
int      daemon_sys_usleep(uint32_t us);
uint64_t daemon_sys_time_us(void);
uint64_t daemon_sys_time_ns(void);
int      daemon_sys_load_prx(const char *name, int *out_handle);
int      daemon_sys_load_prx_common(const char *name, int *out_handle);
int      daemon_sys_dlsym(int handle, const char *symbol, void **out_addr);
long     daemon_sys_kexec(void *fn, void *req);

// Dynamic libkernel wrappers (reuses host process libkernel handle)
void     daemon_kernel_init(void);
int      daemon_kernel_get_handle(void);
uint32_t daemon_kernel_get_fw_bcd(char *out_text, size_t out_text_size);
int      daemon_kernel_notify(const char *message);
int      daemon_kernel_thread_create(void *out_thread, void *(*func)(void *), void *arg, const char *name);
int      daemon_kernel_thread_join(void *thread);
int      daemon_kernel_thread_setprio(void *thread, int prio);
int      daemon_kernel_self_setprio(int prio);
int      daemon_kernel_mutex_init(void **out_mtx, const char *name);
void     daemon_kernel_mutex_destroy(void **mtx);
int      daemon_kernel_mutex_lock(void **mtx);
int      daemon_kernel_mutex_unlock(void **mtx);
int      daemon_kernel_cond_init(void **out_cond, const char *name);
void     daemon_kernel_cond_destroy(void **cond);
int      daemon_kernel_cond_wait(void **cond, void **mtx);
int      daemon_kernel_cond_timedwait(void **cond, void **mtx, uint32_t timeout_us);
int      daemon_kernel_cond_signal(void **cond);

#ifdef __cplusplus
}
#endif

#endif // DAEMON_SYSCALLS_H
