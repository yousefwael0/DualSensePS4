#ifndef DUALSENSEPS4_LOG_H
#define DUALSENSEPS4_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_LEVEL_DEBUG 0
#define LOG_LEVEL_INFO  1
#define LOG_LEVEL_WARN  2
#define LOG_LEVEL_ERROR 3

void daemon_log_init(void);
void daemon_log_enable_lock(void);
void daemon_log_close(void);
void daemon_log(int level, const char *fmt, ...);
void daemon_notify(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif // DUALSENSEPS4_LOG_H
