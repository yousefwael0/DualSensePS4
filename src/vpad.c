/*
 * DualSensePS4 - Virtual DualShock 4 Bridge (libScePad)
 */

#include "vpad.h"
#include "bt_driver.h"
#include "log.h"
#include "daemon_syscalls.h"
#include "ds4.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint32_t size;
    uint32_t type;
    uint32_t flags;
    uint32_t reserved;
} ScePadVirtualDeviceParam;

// libScePad APIs
typedef int (*scePadInit_t)(void);
typedef int (*scePadMbusInit_t)(void);
typedef int (*scePadSetProcessPrivilege_t)(int);
typedef int (*scePadSetConnection_t)(int handle, int connection);
typedef int (*scePadVirtualDeviceAddDevice_t)(const ScePadVirtualDeviceParam *param, int *out_handle);
typedef int (*scePadVirtualDeviceInsertData_t)(int handle, const void *data);
typedef int (*scePadVirtualDeviceDeleteDevice_t)(int handle);
typedef int (*scePadVirtualDeviceGetRemoteSetting_t)(int handle, void *out_setting);

// libSceMbus APIs
typedef int (*sceMbusInit_t)(void);
typedef int (*sceMbusDisconnectDevice_t)(int deviceId);

// libSceUserService APIs
#define SCE_USER_SERVICE_MAX_LOGIN_USERS 4
#define SCE_USER_SERVICE_USER_ID_INVALID (-1)

typedef int32_t SceUserServiceUserId;

typedef struct {
    SceUserServiceUserId userId[SCE_USER_SERVICE_MAX_LOGIN_USERS];
} SceUserServiceLoginUserIdList;

typedef int (*sceUserServiceInitialize_t)(void *params);
typedef int (*sceUserServiceGetLoginUserIdList_t)(SceUserServiceLoginUserIdList *userIdList);

static int g_hMbus = 0;
static int g_hPad = 0;
static int g_hUserService = 0;

typedef struct {
    int handle;
    bool active;
    VPadSource source;
    uint64_t device_key;
    uint64_t last_send_time_us;
    OrbisPadData last_sent_data;
    bool has_sent_first;
    uint8_t last_rumble_lg;
    uint8_t last_rumble_sm;
    uint8_t last_color_r;
    uint8_t last_color_g;
    uint8_t last_color_b;
    uint8_t last_brightness;
    bool has_sent_output;
    uint64_t last_rumble_send_us;
    int stop_retries_remaining;
    int assigned_slot;
} VPadSlotState;

static VPadSlotState g_slots[VPAD_MAX_SLOTS];
static int s_last_login_count = -1;

static scePadInit_t                          p_scePadInit = NULL;
static scePadMbusInit_t                      p_scePadMbusInit = NULL;
static scePadSetProcessPrivilege_t           p_scePadSetProcessPrivilege = NULL;
static scePadSetConnection_t                 p_scePadSetConnection = NULL;
static scePadVirtualDeviceAddDevice_t        p_scePadVirtualDeviceAddDevice = NULL;
static scePadVirtualDeviceInsertData_t       p_scePadVirtualDeviceInsertData = NULL;
static scePadVirtualDeviceDeleteDevice_t     p_scePadVirtualDeviceDeleteDevice = NULL;
static scePadVirtualDeviceGetRemoteSetting_t p_scePadVirtualDeviceGetRemoteSetting = NULL;

static sceMbusInit_t                         p_sceMbusInit = NULL;
static sceMbusDisconnectDevice_t             p_sceMbusDisconnectDevice = NULL;

static sceUserServiceInitialize_t            p_sceUserServiceInitialize = NULL;
static sceUserServiceGetLoginUserIdList_t    p_sceUserServiceGetLoginUserIdList = NULL;

struct ElevateArgs {
    uint64_t target_authid;
    uint64_t original_authid;
    uint8_t target_caps[16];
    uint8_t original_caps[16];
    int restore;
    int rc;
};

static int kernel_elevate_ucred(void *thread, struct ElevateArgs *args) {
    if (!thread || !args) return 22;
    uint8_t *td = (uint8_t *)thread;
    uint8_t *proc = *(uint8_t **)(td + 8);
    if (!proc || ((uint64_t)proc >> 48) != 0xFFFF) return 2;

    uint8_t *ucred = *(uint8_t **)(td + 0x140);
    if (!ucred || ((uint64_t)ucred >> 48) != 0xFFFF) {
        ucred = *(uint8_t **)(proc + 0x140);
        if (!ucred || ((uint64_t)ucred >> 48) != 0xFFFF) return 3;
    }

    uint64_t *authid_ptr = (uint64_t *)(ucred + 0x58);
    uint64_t *caps_ptr   = (uint64_t *)(ucred + 0x60);
    uint8_t  *attr_ptr   = (uint8_t *)(ucred + 0x83);

    if (args->restore) {
        if (args->original_authid != 0) {
            *authid_ptr = args->original_authid;
            memcpy(caps_ptr, args->original_caps, 16);
        }
    } else {
        args->original_authid = *authid_ptr;
        memcpy(args->original_caps, caps_ptr, 16);
        if (args->target_authid != 0) {
            *authid_ptr = args->target_authid;
        }
        caps_ptr[0] = 0xFFFFFFFFFFFFFFFFULL;
        caps_ptr[1] = 0xFFFFFFFFFFFFFFFFULL;
        *attr_ptr |= 0x80;
    }
    args->rc = 0;
    return 0;
}

static int vpad_elevate_creds(int restore) {
    static uint64_t s_orig_authid = 0;
    static uint8_t s_orig_caps[16];
    static bool s_is_elevated = false;

    if (restore) {
        if (!s_is_elevated) return 0;
        struct ElevateArgs args;
        memset(&args, 0, sizeof(args));
        args.restore = 1;
        args.original_authid = s_orig_authid;
        memcpy(args.original_caps, s_orig_caps, 16);
        long ret = daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_elevate_ucred, (long)&args, 0);
        if (ret == 0 && args.rc == 0) {
            s_is_elevated = false;
            return 0;
        }
        return -1;
    }

    if (s_is_elevated) return 0;

    struct ElevateArgs args;
    memset(&args, 0, sizeof(args));
    args.target_authid = 0x3800000000010003ULL; // SceShellCore authority
    args.restore = 0;
    long ret = daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_elevate_ucred, (long)&args, 0);
    if (ret == 0 && args.rc == 0) {
        s_orig_authid = args.original_authid;
        memcpy(s_orig_caps, args.original_caps, 16);
        s_is_elevated = true;
        daemon_log(LOG_LEVEL_INFO, "vpad: Elevated credentials (0x%llX -> 0x%llX)",
                   (unsigned long long)s_orig_authid, (unsigned long long)args.target_authid);
        return 0;
    }
    return -1;
}

static inline int abs_diff(int a, int b) {
    int d = a - b;
    return d < 0 ? -d : d;
}

static int load_prx(const char *name, int *out_h) {
    char path[256];
    int h = 0;
    snprintf(path, sizeof(path), "/system/common/lib/%s", name);
    if (daemon_sys_load_prx(path, &h) >= 0 && h != 0) {
        *out_h = h;
        return 0;
    }
    if (daemon_sys_load_prx(name, &h) >= 0 && h != 0) {
        *out_h = h;
        return 0;
    }
    return -1;
}

static void init_user_service(void) {
    if (g_hUserService != 0) return;
    if (load_prx("libSceUserService.sprx", &g_hUserService) == 0 && g_hUserService != 0) {
        daemon_sys_dlsym(g_hUserService, "sceUserServiceInitialize", (void **)&p_sceUserServiceInitialize);
        daemon_sys_dlsym(g_hUserService, "sceUserServiceGetLoginUserIdList", (void **)&p_sceUserServiceGetLoginUserIdList);
        if (p_sceUserServiceInitialize) {
            p_sceUserServiceInitialize(NULL);
        }
    }
}

static int vpad_ensure_subsystem(void) {
    vpad_elevate_creds(0);

    if (g_hMbus == 0) {
        if (load_prx("libSceMbus.sprx", &g_hMbus) == 0 && g_hMbus != 0) {
            daemon_sys_dlsym(g_hMbus, "sceMbusInit", (void **)&p_sceMbusInit);
            daemon_sys_dlsym(g_hMbus, "sceMbusDisconnectDevice", (void **)&p_sceMbusDisconnectDevice);
            if (p_sceMbusInit) {
                int r = p_sceMbusInit();
                daemon_log(LOG_LEVEL_INFO, "sceMbusInit() = 0x%08X", r);
            }
        }
    }

    if (g_hPad == 0) {
        if (load_prx("libScePad.sprx", &g_hPad) < 0) {
            daemon_log(LOG_LEVEL_ERROR, "Failed to load libScePad.sprx");
            return -1;
        }
        daemon_sys_dlsym(g_hPad, "scePadInit", (void **)&p_scePadInit);
        daemon_sys_dlsym(g_hPad, "scePadMbusInit", (void **)&p_scePadMbusInit);
        daemon_sys_dlsym(g_hPad, "scePadSetProcessPrivilege", (void **)&p_scePadSetProcessPrivilege);
        daemon_sys_dlsym(g_hPad, "scePadSetConnection", (void **)&p_scePadSetConnection);
        daemon_sys_dlsym(g_hPad, "scePadVirtualDeviceAddDevice", (void **)&p_scePadVirtualDeviceAddDevice);
        daemon_sys_dlsym(g_hPad, "scePadVirtualDeviceInsertData", (void **)&p_scePadVirtualDeviceInsertData);
        daemon_sys_dlsym(g_hPad, "scePadVirtualDeviceDeleteDevice", (void **)&p_scePadVirtualDeviceDeleteDevice);
        daemon_sys_dlsym(g_hPad, "scePadVirtualDeviceGetRemoteSetting", (void **)&p_scePadVirtualDeviceGetRemoteSetting);

        if (p_scePadInit) {
            int r = p_scePadInit();
            if (r != 0) {
                vpad_elevate_creds(1);
                r = p_scePadInit();
                vpad_elevate_creds(0);
            }
            daemon_log(LOG_LEVEL_INFO, "scePadInit() = 0x%08X", r);
        }
        if (p_scePadMbusInit) {
            int r = p_scePadMbusInit();
            daemon_log(LOG_LEVEL_INFO, "scePadMbusInit() = 0x%08X", r);
        }
        if (p_scePadSetProcessPrivilege) {
            int r = p_scePadSetProcessPrivilege(1);
            daemon_log(LOG_LEVEL_INFO, "scePadSetProcessPrivilege(1) = 0x%08X", r);
        }
    }

    init_user_service();

    if (!p_scePadVirtualDeviceAddDevice || !p_scePadVirtualDeviceInsertData) {
        daemon_log(LOG_LEVEL_ERROR, "VirtualDevice APIs not exported by libScePad");
        return -2;
    }
    return 0;
}

int vpad_slot_open_dev(VPadSource source, uint64_t device_key, int *out_slot) {
    if (vpad_ensure_subsystem() != 0) return -1;

    for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
        if (g_slots[i].active && g_slots[i].source == source && g_slots[i].device_key == device_key) {
            if (out_slot) *out_slot = i;
            return 0;
        }
    }

    int slot = -1;
    for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
        if (!g_slots[i].active) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        daemon_log(LOG_LEVEL_WARN, "vpad: All %d virtual pad slots occupied", VPAD_MAX_SLOTS);
        return -1;
    }

    ScePadVirtualDeviceParam param;
    memset(&param, 0, sizeof(param));
    param.size = sizeof(param);
    param.type = 1; // DualShock 4
    param.flags = 0;

    int vHandle = -1;
    int ret = p_scePadVirtualDeviceAddDevice(&param, &vHandle);
    if (ret < 0 || vHandle < 0) {
        daemon_log(LOG_LEVEL_ERROR, "scePadVirtualDeviceAddDevice failed: 0x%08X", ret);
        return ret;
    }

    memset(&g_slots[slot], 0, sizeof(VPadSlotState));
    g_slots[slot].handle = vHandle;
    g_slots[slot].active = true;
    g_slots[slot].source = source;
    g_slots[slot].device_key = device_key;
    g_slots[slot].assigned_slot = slot + 1;

    daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d created (handle=0x%X)", slot, vHandle);

    // Send one clean neutral frame so the virtual pad is registered live with the PS4
    OrbisPadData neutral;
    memset(&neutral, 0, sizeof(neutral));
    neutral.leftStick.x = 128;
    neutral.leftStick.y = 128;
    neutral.rightStick.x = 128;
    neutral.rightStick.y = 128;
    neutral.quat.w = 1.0f;
    neutral.vel.z = 1.0f;
    neutral.connected = 1;
    neutral.count = 1;
    neutral.timestamp = daemon_sys_time_us();
    p_scePadVirtualDeviceInsertData(vHandle, &neutral);
    g_slots[slot].last_sent_data = neutral;
    g_slots[slot].last_send_time_us = neutral.timestamp;
    g_slots[slot].has_sent_first = true;

    // Snapshot current logged-in user count so we can detect future Log Out events
    if (p_sceUserServiceGetLoginUserIdList) {
        SceUserServiceLoginUserIdList ulist;
        memset(&ulist, 0, sizeof(ulist));
        for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; i++) ulist.userId[i] = SCE_USER_SERVICE_USER_ID_INVALID;
        if (p_sceUserServiceGetLoginUserIdList(&ulist) == 0) {
            int n = 0;
            for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; i++) {
                if (ulist.userId[i] != SCE_USER_SERVICE_USER_ID_INVALID && ulist.userId[i] != 0 && (uint32_t)ulist.userId[i] != 0xFFFFFFFFU) n++;
            }
            s_last_login_count = n;
        }
    }

    if (out_slot) *out_slot = slot;
    return 0;
}

void vpad_slot_close(int slot) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active) return;

    int handle = g_slots[slot].handle;
    daemon_log(LOG_LEVEL_INFO, "vpad: Closing Slot %d (handle=0x%X)", slot, handle);

    if (handle >= 0) {
        if (p_scePadSetConnection) {
            p_scePadSetConnection(handle, 0);
        }
        if (p_sceMbusDisconnectDevice) {
            p_sceMbusDisconnectDevice(handle);
        }
        daemon_sys_usleep(20000);
        if (p_scePadVirtualDeviceDeleteDevice) {
            p_scePadVirtualDeviceDeleteDevice(handle);
        }
    }

    memset(&g_slots[slot], 0, sizeof(VPadSlotState));
    g_slots[slot].handle = -1;
}

bool vpad_slot_is_active(int slot) {
    return (slot >= 0 && slot < VPAD_MAX_SLOTS) ? g_slots[slot].active : false;
}

int vpad_get_assigned_slot_num(int slot) {
    if (slot >= 0 && slot < VPAD_MAX_SLOTS && g_slots[slot].active) {
        return g_slots[slot].assigned_slot;
    }
    return 1;
}

void vpad_shutdown(void) {
    for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
        if (g_slots[i].active) vpad_slot_close(i);
    }
    vpad_elevate_creds(1);
}

int vpad_send_data_slot(int slot, const OrbisPadData *data) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active ||
        g_slots[slot].handle < 0 || !p_scePadVirtualDeviceInsertData || !data) {
        return -1;
    }

    VPadSlotState *s = &g_slots[slot];
    uint64_t now = daemon_sys_time_us();

    bool has_touch = (data->touch.fingers > 0) || ((data->buttons & DS4_BUTTON_TOUCHPAD) != 0);
    bool has_motion = (data->acell.x > 0.05f || data->acell.x < -0.05f ||
                       data->acell.y > 0.05f || data->acell.y < -0.05f ||
                       data->acell.z > 0.05f || data->acell.z < -0.05f);

    bool is_neutral = (data->buttons == 0 &&
                       !has_touch && !has_motion &&
                       data->analogButtons.l2 == 0 &&
                       data->analogButtons.r2 == 0 &&
                       abs_diff(data->leftStick.x, 128) <= 4 &&
                       abs_diff(data->leftStick.y, 128) <= 4 &&
                       abs_diff(data->rightStick.x, 128) <= 4 &&
                       abs_diff(data->rightStick.y, 128) <= 4);

    bool state_changed = !s->has_sent_first ||
        (data->buttons != s->last_sent_data.buttons) ||
        (data->leftStick.x != s->last_sent_data.leftStick.x) ||
        (data->leftStick.y != s->last_sent_data.leftStick.y) ||
        (data->rightStick.x != s->last_sent_data.rightStick.x) ||
        (data->rightStick.y != s->last_sent_data.rightStick.y) ||
        (data->analogButtons.l2 != s->last_sent_data.analogButtons.l2) ||
        (data->analogButtons.r2 != s->last_sent_data.analogButtons.r2) ||
        (data->touch.fingers != s->last_sent_data.touch.fingers) ||
        (data->touch.fingers > 0 && (data->touch.touch[0].x != s->last_sent_data.touch.touch[0].x ||
                                     data->touch.touch[0].y != s->last_sent_data.touch.touch[0].y)) ||
        has_motion;

    // Rate-limit to 60 Hz only when completely unchanged and idle; full 250 Hz on any change
    if (is_neutral && !state_changed) {
        if ((now - s->last_send_time_us) < 16666ULL) return 0;
    }

    OrbisPadData send_data = *data;
    send_data.count = 1;
    send_data.connected = 1;
    if (send_data.timestamp == 0) send_data.timestamp = now;

    // Default identity quaternion & resting gravity on vel (offset 0x20), never overwrite gyro acell (offset 0x2C)
    if (send_data.quat.x == 0.0f && send_data.quat.y == 0.0f &&
        send_data.quat.z == 0.0f && send_data.quat.w == 0.0f) {
        send_data.quat.w = 1.0f;
    }
    if (send_data.vel.x == 0.0f && send_data.vel.y == 0.0f && send_data.vel.z == 0.0f) {
        send_data.vel.z = 1.0f;
    }

    int ret = p_scePadVirtualDeviceInsertData(s->handle, &send_data);
    s->last_send_time_us = now;
    s->last_sent_data = send_data;
    s->has_sent_first = true;

    return ret;
}

void vpad_poll_rumble(void) {
    if (!p_scePadVirtualDeviceGetRemoteSetting) return;

    uint64_t now = daemon_sys_time_us();

    for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
        if (!g_slots[i].active || g_slots[i].handle < 0) continue;

        uint8_t setting[32];
        memset(setting, 0, sizeof(setting));
        if (p_scePadVirtualDeviceGetRemoteSetting(g_slots[i].handle, setting) != 0) continue;

        // Pure 1:1 passthrough of PS4 rumble motors, RGB, and per-slot brightness (0=Bright, 1=Medium, 2=Dim)
        uint8_t lg = setting[3];
        uint8_t sm = setting[4];
        uint8_t cr = setting[5];
        uint8_t cg = setting[6];
        uint8_t cb = setting[7];
        uint8_t brightness = (setting[12] <= 2) ? setting[12] : 0;

        if (lg > 0 || sm > 0) {
            g_slots[i].stop_retries_remaining = 0;
        }

        bool rumble_changed = !g_slots[i].has_sent_output ||
                              (lg != g_slots[i].last_rumble_lg || sm != g_slots[i].last_rumble_sm);
        bool color_changed  = !g_slots[i].has_sent_output ||
                              (cr != g_slots[i].last_color_r || cg != g_slots[i].last_color_g ||
                               cb != g_slots[i].last_color_b || brightness != g_slots[i].last_brightness);
        // DualSense MCU has a ~5s hardware rumble timeout, so refresh active rumble every 100ms
        bool keepalive      = ((lg > 0 || sm > 0) && (now - g_slots[i].last_rumble_send_us >= 100000ULL));

        bool should_send = false;
        if (rumble_changed) {
            if (lg == 0 && sm == 0) {
                should_send = true;
                g_slots[i].stop_retries_remaining = g_slots[i].has_sent_output ? 3 : 0;
            } else if (!g_slots[i].has_sent_output || (now - g_slots[i].last_rumble_send_us >= 15000ULL)) {
                should_send = true;
            }
        } else if (lg == 0 && sm == 0 && g_slots[i].stop_retries_remaining > 0) {
            if (now - g_slots[i].last_rumble_send_us >= 50000ULL) {
                should_send = true;
                g_slots[i].stop_retries_remaining--;
            }
        } else if (color_changed) {
            if (!g_slots[i].has_sent_output || (now - g_slots[i].last_rumble_send_us >= 20000ULL)) {
                should_send = true;
            }
        } else if (keepalive) {
            should_send = true;
        }

        if (should_send) {
            g_slots[i].last_rumble_lg = lg;
            g_slots[i].last_rumble_sm = sm;
            g_slots[i].last_color_r = cr;
            g_slots[i].last_color_g = cg;
            g_slots[i].last_color_b = cb;
            g_slots[i].last_brightness = brightness;
            g_slots[i].has_sent_output = true;
            g_slots[i].last_rumble_send_us = now;

            // Bright (0): raw 1:1 RGB; Medium (1): 50%; Dim (2): ~17%
            uint8_t color[3] = { cr, cg, cb };
            if (brightness == 1) {
                color[0] = (uint8_t)(cr / 2);
                color[1] = (uint8_t)(cg / 2);
                color[2] = (uint8_t)(cb / 2);
            } else if (brightness == 2) {
                color[0] = (uint8_t)(cr / 6);
                color[1] = (uint8_t)(cg / 6);
                color[2] = (uint8_t)(cb / 6);
            }
            bt_driver_send_rumble_slot(i, lg, sm, color, brightness);
        }
    }
}

void vpad_check_logout(void) {
    if (!p_sceUserServiceGetLoginUserIdList) return;

    bool any_active = false;
    for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
        if (g_slots[i].active) { any_active = true; break; }
    }
    if (!any_active) {
        s_last_login_count = -1;
        return;
    }

    SceUserServiceLoginUserIdList list;
    memset(&list, 0, sizeof(list));
    for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; i++) {
        list.userId[i] = SCE_USER_SERVICE_USER_ID_INVALID;
    }
    if (p_sceUserServiceGetLoginUserIdList(&list) != 0) return;

    int num_logged_in = 0;
    for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; i++) {
        if (list.userId[i] != SCE_USER_SERVICE_USER_ID_INVALID &&
            list.userId[i] != 0 &&
            (uint32_t)list.userId[i] != 0xFFFFFFFFU) {
            num_logged_in++;
        }
    }

    if (s_last_login_count < 0) {
        s_last_login_count = num_logged_in;
        return;
    }

    // Only react when a user logs OUT (count decreases). Never interfere on Switch User (count increases).
    if (num_logged_in < s_last_login_count) {
        daemon_log(LOG_LEVEL_INFO, "vpad: User logged out (%d -> %d) - disconnecting DualSense to match native DS4",
                   s_last_login_count, num_logged_in);
        s_last_login_count = num_logged_in;
        for (int i = 0; i < VPAD_MAX_SLOTS; i++) {
            if (g_slots[i].active) {
                bt_driver_disconnect_slot(i, "PS4 user logout");
            }
        }
    } else if (num_logged_in != s_last_login_count) {
        daemon_log(LOG_LEVEL_INFO, "vpad: Logged-in user count changed (%d -> %d)", s_last_login_count, num_logged_in);
        s_last_login_count = num_logged_in;
    }
}
