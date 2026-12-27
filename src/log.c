/*
 * DualSensePS4 - Thread-Safe Logging & PS4 Toast Notifications
 */

#include "log.h"
#include "daemon_syscalls.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <fcntl.h>

#define DAEMON_LOG_PATH_PRIMARY  "/data/dualsenseps4/dualsenseps4.log"
#define DAEMON_LOG_PATH_FALLBACK "/user/data/dualsenseps4/dualsenseps4.log"
#define DAEMON_LOG_MAX_BYTES     (256 * 1024)
#define SYS_LSEEK                478

static int   g_log_fd  = -1;
static void *g_log_mtx = NULL;

static int open_log_with_cap(const char *path) {
    int fd = daemon_sys_open(path, O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd < 0) return -1;
    long sz = daemon_syscall(SYS_LSEEK, fd, 0, 2 /* SEEK_END */);
    if (sz > DAEMON_LOG_MAX_BYTES) {
        daemon_sys_close(fd);
        fd = daemon_sys_open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    }
    return fd;
}

void daemon_log_init(void) {
    if (g_log_fd >= 0) return;
    daemon_sys_ensure_data_dirs();
    g_log_fd = open_log_with_cap(DAEMON_LOG_PATH_PRIMARY);
    if (g_log_fd < 0) {
        g_log_fd = open_log_with_cap(DAEMON_LOG_PATH_FALLBACK);
    }
}

void daemon_log_enable_lock(void) {
    if (!g_log_mtx) {
        daemon_kernel_mutex_init(&g_log_mtx, "ds_log_m");
    }
}

void daemon_log_close(void) {
    if (g_log_mtx) daemon_kernel_mutex_lock(&g_log_mtx);
    if (g_log_fd >= 0) {
        daemon_sys_close(g_log_fd);
        g_log_fd = -1;
    }
    if (g_log_mtx) {
        daemon_kernel_mutex_unlock(&g_log_mtx);
        daemon_kernel_mutex_destroy(&g_log_mtx);
    }
}

static const char *level_to_str(int level) {
    switch (level) {
        case LOG_LEVEL_DEBUG: return "DEBUG";
        case LOG_LEVEL_INFO:  return "INFO";
        case LOG_LEVEL_WARN:  return "WARN";
        case LOG_LEVEL_ERROR: return "ERROR";
        default:              return "LOG";
    }
}

void daemon_log(int level, const char *fmt, ...) {
    char buffer[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    char full_msg[600];
    int n = snprintf(full_msg, sizeof(full_msg), "[%s] %s\n", level_to_str(level), buffer);
    if (n <= 0) return;
    if ((size_t)n >= sizeof(full_msg)) n = (int)(sizeof(full_msg) - 1);

    if (g_log_mtx) daemon_kernel_mutex_lock(&g_log_mtx);
    if (g_log_fd < 0) {
        daemon_log_init();
    }
    if (g_log_fd >= 0) {
        daemon_sys_write(g_log_fd, full_msg, (size_t)n);
    }
    if (g_log_mtx) daemon_kernel_mutex_unlock(&g_log_mtx);
}

void daemon_notify(const char *fmt, ...) {
    char buffer[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    daemon_log(LOG_LEVEL_INFO, "%s", buffer);
    daemon_kernel_notify(buffer);
}
