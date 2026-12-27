/*
 * DualSensePS4 - Virtual DualShock 4 Bridge (libScePad / libSceMbus / libSceUserService)
 *
 * Native PS4 FW 13.52 integrations:
 *  - /dev/hid d_ioctl observer (zero extra syscalls / zero SYS_KEXEC polling):
 *      * 0x80084824 (sceHidControlSetUserColor)     -> real user binding & P1..P4 slot
 *      * 0x8010483D (sceHidControlSetJediVolumeGain)-> native Quick Menu headphone volume
 *      * 0x80044828 (scePadSetAutoPowerOffCount)    -> native Power Save controller-off timer
 *      * 0x80384830 (GetRemoteSetting from daemon)  -> copyout snapshot directly to userspace
 *  - Minimal 3-byte kernel HID patch (2B battery filter + 1B virtual btAddr bit62) for native
 *    battery icon/alerts and native bus=8 MBus 3.5mm headphone jack routing.
 *  - Push-driven libSceUserService event callback for per-user logout disconnect.
 */

#include "vpad.h"
#include "daemon_syscalls.h"
#include "kernel.h"
#include "log.h"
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
#define SCE_USER_SERVICE_EVENT_LOGIN     0
#define SCE_USER_SERVICE_EVENT_LOGOUT    1

typedef int32_t SceUserServiceUserId;

typedef struct {
    SceUserServiceUserId userId[SCE_USER_SERVICE_MAX_LOGIN_USERS];
} SceUserServiceLoginUserIdList;

typedef struct {
    int32_t event;
    int32_t userId;
} SceUserServiceEvent;

typedef void (*SceUserServiceEventCallback)(const SceUserServiceEvent *event, void *userdata);

typedef int (*sceUserServiceInitialize_t)(void *params);
typedef int (*sceUserServiceGetLoginUserIdList_t)(SceUserServiceLoginUserIdList *userIdList);
typedef int (*sceUserServiceGetUserColor_t)(SceUserServiceUserId userId, int32_t *outColor);
typedef int (*sceUserServiceRegisterEventCallback_t)(SceUserServiceEventCallback cb, void *userdata);
typedef int (*sceUserServiceUnregisterEventCallback_t)(SceUserServiceEventCallback cb, void *userdata);

// /dev/hid ioctl codes verified in PS4 FW 13.52 kdump_hid.elf
#define HID_IOCTL_SET_AUTO_POWER_OFF  0x80044828UL
#define HID_IOCTL_SET_USER_COLOR      0x80084824UL
#define HID_IOCTL_SET_JEDI_VOL_GAIN   0x8010483DUL
#define HID_IOCTL_GET_REMOTE_SETTING  0x80384830UL

#define HID_OBS_ALLOC_SIZE            0x4000ULL // 16 KB (1 PS4 page)
#define HID_OBS_MAGIC_PTR             0x2233445566778899ULL
#define HID_OBS_RECENT_MAX            8U

typedef int (*hid_d_ioctl_fn_t)(void *dev, uint64_t cmd, void *data, int fflag, void *td);

typedef struct {
    uint8_t  user_color[VPAD_MAX_SLOTS];  // 0 = unbound, 1..4 = P1..P4 (Blue/Red/Green/Pink)
    uint8_t  hp_vol[VPAD_MAX_SLOTS];      // 0..127 PS4 native Quick Menu headphone gain
    uint32_t hp_vol_seq[VPAD_MAX_SLOTS];  // bumped on every SetJediVolumeGain
    uint32_t auto_off_sec;                // PS4 native auto-off timeout in seconds
    uint32_t auto_off_seq;                // bumped on every SetAutoPowerOffCount
} HidObsSnapshot;

typedef struct {
    uint64_t          orig_d_ioctl;
    uint64_t          copyin_fn;
    uint64_t          copyout_fn;
    void             *daemon_proc;                  // td->td_proc (+0x08) of our daemon
    uint64_t          u_obs_ptr;                    // userspace &s_hid_obs
    volatile uint32_t active_cnt;
    volatile int32_t  slot_dev_ids[VPAD_MAX_SLOTS]; // -1 = unused
    int32_t           recent_dev[HID_OBS_RECENT_MAX];
    uint8_t           recent_col[HID_OBS_RECENT_MAX];
    uint32_t          recent_wr;
    HidObsSnapshot    obs;
    uint8_t           pad[0x100];
    uint8_t           code[0x1000];
} HidObsShared;

static HidObsSnapshot s_hid_obs;
static VPadCallbacks  s_cbs;

static int g_hMbus        = 0;
static int g_hPad         = 0;
static int g_hUserService = 0;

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

static sceUserServiceInitialize_t              p_sceUserServiceInitialize = NULL;
static sceUserServiceGetLoginUserIdList_t      p_sceUserServiceGetLoginUserIdList = NULL;
static sceUserServiceGetUserColor_t            p_sceUserServiceGetUserColor = NULL;
static sceUserServiceRegisterEventCallback_t   p_sceUserServiceRegisterEventCallback = NULL;
static sceUserServiceUnregisterEventCallback_t p_sceUserServiceUnregisterEventCallback = NULL;

// Push-driven user login/logout tracking (indexed by PS4 color 1..4)
static bool                 s_us_cb_registered = false;
static SceUserServiceUserId s_user_by_color[5];         // [1..4] -> userId, INVALID if empty
static volatile uint32_t    s_pending_logout_colors = 0; // bit (1 << color) set on callback thread

typedef struct {
    int        handle;
    bool       active;
    VPadSource source;
    uint64_t   device_key;
    uint8_t    last_rumble_lg;
    uint8_t    last_rumble_sm;
    uint8_t    last_color_r;
    uint8_t    last_color_g;
    uint8_t    last_color_b;
    uint8_t    last_brightness;
    bool       has_sent_output;
    uint64_t   last_rumble_send_us;
    int        assigned_slot;      // 1..4 (starts at slot+1, updated to real PS4 userColor on bind)
    bool       user_bound;
    uint8_t    last_batt_status;
    uint8_t    last_batt_pct;
    bool       has_set_battery;
    uint8_t    last_jack_type;
    uint32_t   seen_hp_vol_seq;
    bool       has_motion_cfg;
    bool       last_tilt_corr;
    bool       last_gyro_deadband;
} VPadSlotState;

static VPadSlotState g_slots[VPAD_MAX_SLOTS];
static uint32_t      s_seen_auto_off_seq = 0;

// -------------------------------------------------------------
// Relocatable /dev/hid d_ioctl Observer Wrapper
// -------------------------------------------------------------

RING0_FN __attribute__((noinline, used))
static int hid_ioctl_wrapper_template(void *dev, uint64_t cmd, void *data, int fflag, void *td) {
    uint64_t sh_addr;
    __asm__ volatile("movabsq $0x2233445566778899, %0" : "=r"(sh_addr));
    HidObsShared *sh = (HidObsShared *)sh_addr;

    if (cmd == HID_IOCTL_SET_USER_COLOR && data != NULL) {
        __sync_add_and_fetch(&sh->active_cnt, 1);
        int32_t dev_id = *(const volatile int32_t *)data;
        int32_t raw_c  = *(const volatile int32_t *)((const uint8_t *)data + 4);
        uint8_t col    = (raw_c >= 1 && raw_c <= 4) ? (uint8_t)raw_c : 0;

        // Cache recent SetUserColor in case SceSysCore fires right as slot opens
        uint32_t ridx = sh->recent_wr & (HID_OBS_RECENT_MAX - 1U);
        sh->recent_dev[ridx] = dev_id;
        sh->recent_col[ridx] = col;
        sh->recent_wr = sh->recent_wr + 1U;

        for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
            if (sh->slot_dev_ids[i] == dev_id && dev_id >= 0) {
                sh->obs.user_color[i] = col;
                break;
            }
        }
        __sync_sub_and_fetch(&sh->active_cnt, 1);
    } else if (cmd == HID_IOCTL_SET_JEDI_VOL_GAIN && data != NULL) {
        __sync_add_and_fetch(&sh->active_cnt, 1);
        int32_t dev_id = *(const volatile int32_t *)data;
        for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
            if (sh->slot_dev_ids[i] == dev_id && dev_id >= 0) {
                uint64_t u_gain = *(const volatile uint64_t *)((const uint8_t *)data + 8);
                if (u_gain != 0 && sh->copyin_fn != 0) {
                    uint8_t gain[4];
                    kernel_copyin_fn_t cpy = (kernel_copyin_fn_t)sh->copyin_fn;
                    if (cpy((const void *)u_gain, gain, 4) == 0 && (int8_t)gain[1] >= 0) {
                        sh->obs.hp_vol[i] = gain[1];
                        __asm__ volatile("" ::: "memory");
                        sh->obs.hp_vol_seq[i] = sh->obs.hp_vol_seq[i] + 1U;
                    }
                }
                break;
            }
        }
        __sync_sub_and_fetch(&sh->active_cnt, 1);
    } else if (cmd == HID_IOCTL_SET_AUTO_POWER_OFF && data != NULL) {
        __sync_add_and_fetch(&sh->active_cnt, 1);
        sh->obs.auto_off_sec = *(const volatile uint32_t *)data;
        __asm__ volatile("" ::: "memory");
        sh->obs.auto_off_seq = sh->obs.auto_off_seq + 1U;
        __sync_sub_and_fetch(&sh->active_cnt, 1);
    } else if (cmd == HID_IOCTL_GET_REMOTE_SETTING && td != NULL) {
        void *proc = *(void *const volatile *)((const uint8_t *)td + 0x08);
        if (proc == sh->daemon_proc && sh->u_obs_ptr != 0 && sh->copyout_fn != 0) {
            __sync_add_and_fetch(&sh->active_cnt, 1);
            kernel_copyout_fn_t cpo = (kernel_copyout_fn_t)sh->copyout_fn;
            cpo((const void *)&sh->obs, (void *)sh->u_obs_ptr, sizeof(sh->obs));
            __sync_sub_and_fetch(&sh->active_cnt, 1);
        }
    }

    hid_d_ioctl_fn_t orig = (hid_d_ioctl_fn_t)sh->orig_d_ioctl;
    __attribute__((musttail)) return orig(dev, cmd, data, fflag, td);
}

RING0_FN __attribute__((noinline, used))
static void hid_ioctl_wrapper_end(void) {
    __asm__ volatile("nop");
}

// -------------------------------------------------------------
// Native /dev/hid Kernel Patch + Observer State
// -------------------------------------------------------------

typedef struct {
    bool             resolved;
    bool             patched;
    bool             obs_installed;
    uint64_t         kbase;
    uint64_t         hid_cdevsw;
    uint64_t         orig_hid_ioctl;
    KernelMemHelpers mem;
    uint64_t         obs_kaddr;
    uint32_t         obs_wrapper_len;
    uint64_t         patch_addr;        // 2-byte `and $0xFE, %al` (24 FE <-> 90 90)
    uint64_t         jedi_table;        // 16-entry JediDevice* table
    uint64_t         find_device;       // JediDevice *find_device(int devId, void *table, int count)
    uint64_t         notify_status;     // int jedi_notify_mbus_status(JediDevice *dev, int type, void *arg)
    uint32_t         dev_state_off;     // offset of JediState* in JediDevice (0x130)
    uint32_t         batt_off;          // offset of { uint32_t chargeStatus; uint8_t level; } in JediState (0x5EA0)
    uint64_t         vaddr_bit62_patch; // 1-byte `0x40` <-> `0x00` in movabs $0x4000000000000000, %rcx
    uint64_t         mbus_bt_notify;    // int mbus_bt_notify(uint64_t btAddr, uint32_t cmd, uint32_t unused, uint32_t jackType)
    uint32_t         mbus_jack_cmd;
    uint32_t         mbus_jack_val_off;
    uint32_t         mbus_jack_val_hp;
} VPadKernelState;

static VPadKernelState s_vkern;

RING0_FN static bool vpad_find_jedi_battery(const KernelLayout *kl, uint64_t scan_lo, uint64_t scan_hi,
                                            VPadKernelState *info) {
    uint64_t anchor = 0;
    for (uint64_t a = scan_lo; a + 0x140ULL <= scan_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] != 0x41 || p[1] != 0xC7 || p[2] != 0x07 || p[3] != 0x05) continue;
        if (p[4] != 0x00 || p[5] != 0x00 || p[6] != 0x00) continue;
        if (p[7] != 0x45 || p[8] != 0x31 || p[9] != 0xF6) continue;
        if (p[10] != 0x8A || p[11] != 0x43 || p[12] != 0x18) continue;
        bool is_orig  = (p[13] == 0x24 && p[14] == 0xFE);
        bool is_patch = (p[13] == 0x90 && p[14] == 0x90);
        if (!is_orig && !is_patch) continue;
        if (p[15] != 0x3C || p[16] != 0x02 || p[17] != 0x0F || p[18] != 0x84) continue;
        if (p[23] != 0x48 || p[24] != 0x8B || p[25] != 0x83) continue;
        anchor = a;
        break;
    }
    if (!anchor) return false;

    uint32_t dev_state_off = *(const volatile uint32_t *)(anchor + 26);

    uint64_t jedi_table = 0, find_device = 0;
    for (int back = 16; back <= 0x48; ++back) {
        const volatile uint8_t *q = (const volatile uint8_t *)(anchor - (uint64_t)back);
        if (q[0] == 0x48 && q[1] == 0x8D && q[2] == 0x35 &&
            q[7] == 0xBA && q[8] == 0x10 && q[9] == 0x00 && q[10] == 0x00 && q[11] == 0x00 &&
            q[12] == 0xE8) {
            int32_t disp = *(const volatile int32_t *)(q + 3);
            int32_t rel  = *(const volatile int32_t *)(q + 13);
            jedi_table  = (anchor - (uint64_t)back + 7ULL)  + (uint64_t)(int64_t)disp;
            find_device = (anchor - (uint64_t)back + 17ULL) + (uint64_t)(int64_t)rel;
            break;
        }
    }

    uint32_t batt_off = 0;
    for (int fwd = 0x80; fwd <= 0x130; ++fwd) {
        const volatile uint8_t *q = (const volatile uint8_t *)(anchor + (uint64_t)fwd);
        if (q[0] == 0x48 && q[1] == 0x8B && q[2] == 0x80 &&
            q[7] == 0x49 && q[8] == 0x89 && q[9] == 0x07) {
            batt_off = *(const volatile uint32_t *)(q + 3);
            break;
        }
    }

    if (!jedi_table || !find_device || !batt_off ||
        !kernel_in_range(jedi_table, kl->rw_lo, kl->rw_hi) ||
        !kernel_in_range(find_device, kl->rx_lo, kl->rx_hi)) {
        return false;
    }

    uint64_t notify_status = 0;
    for (uint64_t a = scan_lo; a + 24ULL <= scan_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] == 0x39 && p[1] == 0x01 && p[2] == 0x75 && p[3] == 0x0B &&
            p[4] == 0x8A && p[5] == 0x85 &&
            p[10] == 0x38 && p[11] == 0x41 && p[12] == 0x04 &&
            p[13] == 0x74 && p[15] == 0x31 && p[16] == 0xF6 &&
            p[17] == 0x31 && p[18] == 0xD2 && p[19] == 0xE8) {
            int32_t rel = *(const volatile int32_t *)(p + 20);
            uint64_t cand = (a + 24ULL) + (uint64_t)(int64_t)rel;
            if (kernel_in_range(cand, kl->rx_lo, kl->rx_hi) && *(const volatile uint8_t *)cand == 0x55) {
                notify_status = cand;
                break;
            }
        }
    }

    info->patch_addr    = anchor + 13ULL;
    info->jedi_table    = jedi_table;
    info->find_device   = find_device;
    info->notify_status = notify_status;
    info->dev_state_off = dev_state_off;
    info->batt_off      = batt_off;
    return true;
}

RING0_FN static uint64_t vpad_find_vaddr_bit62(uint64_t scan_lo, uint64_t scan_hi) {
    for (uint64_t a = scan_lo; a + 16ULL <= scan_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] == 0x48 && p[1] == 0xB9 &&
            p[2] == 0x00 && p[3] == 0x00 && p[4] == 0x00 && p[5] == 0x00 &&
            p[6] == 0x00 && p[7] == 0x00 && p[8] == 0x00 &&
            (p[9] == 0x40 || p[9] == 0x00) &&
            p[10] == 0x8B && p[11] == 0x70 && p[12] == 0x04 &&
            p[13] == 0x48 && p[14] == 0x09 && p[15] == 0xF1) {
            return a + 9ULL;
        }
    }
    return 0;
}

RING0_FN static bool vpad_find_mbus_jack(const KernelLayout *kl, uint64_t scan_lo, uint64_t scan_hi,
                                         VPadKernelState *info) {
    uint64_t mbus_bt_notify    = 0;
    uint32_t mbus_jack_cmd     = 0;
    uint32_t mbus_jack_val_off = 0xFF;
    uint32_t mbus_jack_val_hp  = 0xFF;

    for (uint64_t a = scan_lo; a + 26ULL <= scan_hi; ++a) {
        const volatile uint8_t *p = (const volatile uint8_t *)a;
        if (p[0] != 0x55 || p[1] != 0x48 || p[2] != 0x89 || p[3] != 0xE5 ||
            p[4] != 0x48 || p[5] != 0x89 || p[6] != 0xF8 ||
            p[7] != 0x89 || p[8] != 0xCA ||
            p[9] != 0xBF || p[10] != 0x08 || p[11] != 0x00 || p[12] != 0x00 || p[13] != 0x00 ||
            p[14] != 0x45 || p[15] != 0x31 || p[16] != 0xC0 ||
            p[21] != 0xE9) {
            continue;
        }

        mbus_bt_notify = a;
        int32_t jrel = *(const volatile int32_t *)(p + 22);
        uint64_t notify_ev = (a + 26ULL) + (uint64_t)(int64_t)jrel;
        if (!kernel_in_range(notify_ev, kl->rx_lo, kl->rx_hi - 0x700ULL)) break;

        for (uint32_t k = 0x40; k < 0x280; ++k) {
            const volatile uint8_t *q = (const volatile uint8_t *)(notify_ev + k);
            if (q[0] == 0x8D && q[1] == 0x41 && q[2] == 0xFB) {
                for (uint32_t s = 3; s < 32; ++s) {
                    if (q[s] == 0x48 && q[s + 1] == 0x8D && q[s + 2] == 0x35) {
                        int32_t disp = *(const volatile int32_t *)(q + s + 3);
                        uint64_t tbl1 = (notify_ev + k + s + 7ULL) + (uint64_t)(int64_t)disp;
                        if (kernel_in_range(tbl1, kl->ro_lo, kl->ro_hi - 64ULL)) {
                            for (uint32_t i = 0; i < 16; ++i) {
                                int32_t ent = *(const volatile int32_t *)(tbl1 + i * 4ULL);
                                uint64_t tgt = tbl1 + (uint64_t)(int64_t)ent;
                                if (kernel_in_range(tgt, kl->rx_lo, kl->rx_hi - 8ULL)) {
                                    const volatile uint8_t *t = (const volatile uint8_t *)tgt;
                                    if (t[0] == 0x66 && t[1] == 0x41 && t[2] == 0xBB &&
                                        t[3] == 0x07 && t[4] == 0x00) {
                                        mbus_jack_cmd = 5 + i;
                                        break;
                                    }
                                }
                            }
                        }
                        break;
                    }
                }
                if (mbus_jack_cmd) break;
            }
        }

        for (uint32_t k = 0x300; k < 0x700; ++k) {
            const volatile uint8_t *q = (const volatile uint8_t *)(notify_ev + k);
            if (q[0] == 0x83 && q[1] == 0xE1 && q[2] == 0x07) {
                for (uint32_t s = 3; s < 24; ++s) {
                    if (q[s] == 0x48 && q[s + 1] == 0x8D && q[s + 2] == 0x05) {
                        int32_t disp = *(const volatile int32_t *)(q + s + 3);
                        uint64_t tbl3 = (notify_ev + k + s + 7ULL) + (uint64_t)(int64_t)disp;
                        if (kernel_in_range(tbl3, kl->ro_lo, kl->ro_hi - 32ULL)) {
                            for (uint32_t j = 0; j < 8; ++j) {
                                int32_t ent = *(const volatile int32_t *)(tbl3 + j * 4ULL);
                                uint64_t tgt = tbl3 + (uint64_t)(int64_t)ent;
                                if (!kernel_in_range(tgt, kl->rx_lo, kl->rx_hi - 16ULL)) continue;
                                const volatile uint8_t *t = (const volatile uint8_t *)tgt;
                                if (t[0] == 0x41 && t[1] == 0xC7 && t[2] == 0x47 && t[3] == 0x04) {
                                    uint32_t ev = *(const volatile uint32_t *)(t + 4);
                                    uint32_t jt = (t[8] == 0x41 && t[9] == 0xC7 && t[10] == 0x47 && t[11] == 0x14)
                                                  ? *(const volatile uint32_t *)(t + 12) : 0xFF;
                                    if (ev == 6 && mbus_jack_val_off == 0xFF) mbus_jack_val_off = j;
                                    if (ev == 7 && jt == 1 && mbus_jack_val_hp == 0xFF) mbus_jack_val_hp = j;
                                }
                            }
                        }
                        break;
                    }
                }
                break;
            }
        }
        break;
    }

    if (!mbus_bt_notify) return false;
    info->mbus_bt_notify    = mbus_bt_notify;
    info->mbus_jack_cmd     = mbus_jack_cmd;
    info->mbus_jack_val_off = mbus_jack_val_off;
    info->mbus_jack_val_hp  = mbus_jack_val_hp;
    return true;
}

struct VPadSetupReq {
    int             restore;
    VPadKernelState info;
    const uint8_t  *wrapper_src;
    uint32_t        wrapper_len;
    uint64_t        u_obs_ptr;
    int             rc;
};

RING0_FN static int kernel_vpad_setup(void *thread, KernelExecArgs *args) {
    if (!args || !args->request) return 22;
    struct VPadSetupReq *req = (struct VPadSetupReq *)args->request;

    KernelLayout kl;
    if (!kernel_get_layout(&kl)) { req->rc = -1; return 22; }

    if (!req->info.resolved) {
        req->info.kbase             = kl.kbase;
        req->info.mbus_jack_val_off = 0xFF;
        req->info.mbus_jack_val_hp  = 0xFF;

        uint64_t hid_cdevsw = 0, hid_anchor = 0;
        uint64_t win_lo = kl.rx_lo, win_hi = kl.rx_hi;
        if (kernel_find_cdevsw(&kl, "hid", &hid_cdevsw, &hid_anchor)) {
            req->info.hid_cdevsw = hid_cdevsw;
            kernel_make_rx_window(&kl, hid_anchor, 0x40000ULL, 0x40000ULL, &win_lo, &win_hi);
        }

        if (!vpad_find_jedi_battery(&kl, win_lo, win_hi, &req->info) &&
            !(win_lo != kl.rx_lo && vpad_find_jedi_battery(&kl, kl.rx_lo, kl.rx_hi, &req->info))) {
            req->rc = -2;
            return 0;
        }

        uint64_t vaddr = vpad_find_vaddr_bit62(win_lo, win_hi);
        if (!vaddr && win_lo != kl.rx_lo) vaddr = vpad_find_vaddr_bit62(kl.rx_lo, kl.rx_hi);
        req->info.vaddr_bit62_patch = vaddr;

        if (!vpad_find_mbus_jack(&kl, win_lo, win_hi, &req->info) && win_lo != kl.rx_lo) {
            vpad_find_mbus_jack(&kl, kl.rx_lo, kl.rx_hi, &req->info);
        }

        kernel_find_mem_helpers(&kl, &req->info.mem);
        req->info.resolved = true;
    }

    volatile uint8_t *patch = (volatile uint8_t *)req->info.patch_addr;
    bool cur_orig  = (patch[0] == 0x24 && patch[1] == 0xFE);
    bool cur_patch = (patch[0] == 0x90 && patch[1] == 0x90);
    if (!cur_orig && !cur_patch) { req->rc = -4; return 0; }

    volatile uint8_t *vpatch = (volatile uint8_t *)req->info.vaddr_bit62_patch;
    bool has_vpatch = (vpatch != NULL && (*vpatch == 0x40 || *vpatch == 0x00));

    uint64_t flags, cr0;
    kernel_wp_begin(&flags, &cr0);
    if (req->restore) {
        patch[0] = 0x24;
        patch[1] = 0xFE;
        if (has_vpatch) *vpatch = 0x40;
    } else {
        patch[0] = 0x90;
        patch[1] = 0x90;
        if (has_vpatch) *vpatch = 0x00;
    }
    kernel_wp_end(flags, cr0);
    req->info.patched = !req->restore;

    // Install /dev/hid d_ioctl observer on setup
    if (!req->restore && !req->info.obs_installed &&
        req->info.hid_cdevsw != 0 && req->info.mem.kmem_alloc_fn != 0 &&
        req->info.mem.copyin_fn != 0 && req->info.mem.copyout_fn != 0 &&
        req->wrapper_src != NULL && req->wrapper_len > 0 &&
        req->wrapper_len <= sizeof(((HidObsShared *)0)->code) && thread != NULL) {

        uint64_t orig_ioctl = *(const volatile uint64_t *)(req->info.hid_cdevsw + 0x38);
        void *kmap = *(void *const volatile *)req->info.mem.kernel_map_ptr;
        if (kernel_in_range(orig_ioctl, kl.rx_lo, kl.rx_hi - 16ULL) &&
            kmap && kernel_is_ptr((uint64_t)kmap)) {

            kernel_kmem_alloc_fn_t kalloc = (kernel_kmem_alloc_fn_t)req->info.mem.kmem_alloc_fn;
            uint64_t kaddr = kalloc(kmap, HID_OBS_ALLOC_SIZE);
            if (kaddr && kernel_is_ptr(kaddr)) {
                volatile uint8_t *kp = (volatile uint8_t *)kaddr;
                for (uint64_t i = 0; i < HID_OBS_ALLOC_SIZE; ++i) kp[i] = 0;

                HidObsShared *sh = (HidObsShared *)kaddr;
                sh->orig_d_ioctl = orig_ioctl;
                sh->copyin_fn    = req->info.mem.copyin_fn;
                sh->copyout_fn   = req->info.mem.copyout_fn;
                sh->daemon_proc  = *(void *const volatile *)((const uint8_t *)thread + 0x08);
                sh->u_obs_ptr    = req->u_obs_ptr;
                for (int i = 0; i < VPAD_MAX_SLOTS; ++i) sh->slot_dev_ids[i] = -1;
                for (uint32_t i = 0; i < HID_OBS_RECENT_MAX; ++i) sh->recent_dev[i] = -1;

                int patched_magic = 0;
                volatile uint8_t *code_dst = sh->code;
                for (uint32_t i = 0; i < req->wrapper_len; ++i) code_dst[i] = req->wrapper_src[i];
                for (uint32_t i = 0; i + 8 <= req->wrapper_len; ++i) {
                    uint64_t v = 0;
                    for (int b = 0; b < 8; ++b) v |= ((uint64_t)code_dst[i + b]) << (b * 8);
                    if (v == HID_OBS_MAGIC_PTR) {
                        for (int b = 0; b < 8; ++b) code_dst[i + b] = (uint8_t)((kaddr >> (b * 8)) & 0xFF);
                        patched_magic++;
                    }
                }

                if (patched_magic == 1) {
                    __asm__ volatile("mfence" ::: "memory");
                    *(volatile uint64_t *)(req->info.hid_cdevsw + 0x38) = (uint64_t)&sh->code[0];
                    __asm__ volatile("mfence" ::: "memory");

                    req->info.orig_hid_ioctl  = orig_ioctl;
                    req->info.obs_kaddr       = kaddr;
                    req->info.obs_wrapper_len = req->wrapper_len;
                    req->info.obs_installed   = true;
                } else {
                    ((kernel_kmem_free_fn_t)req->info.mem.kmem_free_fn)(kmap, kaddr, HID_OBS_ALLOC_SIZE);
                }
            }
        }
    }

    req->rc = 0;
    return 0;
}

struct HidObsCtlReq {
    VPadKernelState info;
    uint32_t        op;     // 0=bind_slot, 1=unhook, 2=free
    int32_t         slot;
    int32_t         dev_id; // -1 to unbind
    uint32_t        active_cnt;
    int             rc;
};

RING0_FN static int kernel_hid_obs_ctl(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct HidObsCtlReq *req = (struct HidObsCtlReq *)args->request;
    if (!req->info.obs_installed || !req->info.obs_kaddr) { req->rc = -1; return 0; }

    HidObsShared *sh = (HidObsShared *)req->info.obs_kaddr;

    if (req->op == 0) {
        if (req->slot < 0 || req->slot >= VPAD_MAX_SLOTS) { req->rc = -2; return 0; }
        sh->slot_dev_ids[req->slot]   = req->dev_id;
        sh->obs.user_color[req->slot] = 0;
        sh->obs.hp_vol[req->slot]     = 0;
        if (req->dev_id >= 0) {
            // Check recent SetUserColor cache in case SceSysCore fired before bind completed
            uint32_t wr = sh->recent_wr;
            for (uint32_t k = 0; k < HID_OBS_RECENT_MAX; ++k) {
                uint32_t idx = (wr - 1U - k) & (HID_OBS_RECENT_MAX - 1U);
                if (sh->recent_dev[idx] == req->dev_id) {
                    sh->obs.user_color[req->slot] = sh->recent_col[idx];
                    break;
                }
            }
        }
        req->rc = 0;
        return 0;
    }

    if (req->op == 1) {
        sh->u_obs_ptr = 0;
        __asm__ volatile("mfence" ::: "memory");
        *(volatile uint64_t *)(req->info.hid_cdevsw + 0x38) = req->info.orig_hid_ioctl;
        __asm__ volatile("mfence" ::: "memory");
        req->active_cnt = sh->active_cnt;
        req->rc = 0;
        return 0;
    }

    if (req->op == 2) {
        req->active_cnt = sh->active_cnt;
        if (sh->active_cnt != 0) { req->rc = -3; return 0; }
        void *kmap = *(void *const volatile *)req->info.mem.kernel_map_ptr;
        ((kernel_kmem_free_fn_t)req->info.mem.kmem_free_fn)(kmap, req->info.obs_kaddr, HID_OBS_ALLOC_SIZE);
        req->rc = 0;
        return 0;
    }

    req->rc = -4;
    return 0;
}

typedef void *(*jedi_find_device_t)(int dev_id, void *table, int count);
typedef int   (*jedi_notify_status_t)(void *dev, int event_type, void *arg);
typedef int   (*mbus_bt_notify_t)(uint64_t bt_addr, uint32_t cmd, uint32_t unused, uint32_t jack_type);

struct BattWriteReq {
    VPadKernelState info;
    int             dev_id;
    uint32_t        charge_status;
    uint8_t         battery_pct;
    int             rc;
};

RING0_FN static int kernel_write_jedi_battery(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BattWriteReq *req = (struct BattWriteReq *)args->request;
    if (!req->info.resolved || !req->info.find_device || !req->info.jedi_table) { req->rc = -1; return 0; }

    jedi_find_device_t find_dev = (jedi_find_device_t)req->info.find_device;
    uint8_t *dev = (uint8_t *)find_dev(req->dev_id, (void *)req->info.jedi_table, 16);
    if (!dev || !kernel_is_ptr((uint64_t)dev) || dev[0x18] != 3) { req->rc = -2; return 0; }

    uint8_t *state = *(uint8_t **)(dev + req->info.dev_state_off);
    if (!state || !kernel_is_ptr((uint64_t)state)) { req->rc = -3; return 0; }

    uint64_t packed = (uint64_t)req->charge_status | ((uint64_t)req->battery_pct << 32);
    *(volatile uint64_t *)(state + req->info.batt_off) = packed;

    if (req->charge_status != 5 && req->info.notify_status) {
        jedi_notify_status_t notify_fn = (jedi_notify_status_t)req->info.notify_status;
        req->rc = notify_fn(dev, 0, NULL);
        return 0;
    }
    req->rc = 0;
    return 0;
}

struct JackNotifyReq {
    VPadKernelState info;
    uint64_t        bt_addr;
    uint32_t        jack_type;
    int             rc;
};

RING0_FN static int kernel_notify_mbus_jack(void *thread, KernelExecArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct JackNotifyReq *req = (struct JackNotifyReq *)args->request;
    if (!req->info.resolved || !req->info.mbus_bt_notify || !req->info.mbus_jack_cmd) { req->rc = -1; return 0; }

    mbus_bt_notify_t fn = (mbus_bt_notify_t)req->info.mbus_bt_notify;
    req->rc = fn(req->bt_addr, req->info.mbus_jack_cmd, 0, req->jack_type);
    return 0;
}

static void vpad_obs_bind_slot(int slot, int32_t dev_id) {
    if (!s_vkern.obs_installed) return;
    struct HidObsCtlReq req;
    memset(&req, 0, sizeof(req));
    req.info   = s_vkern;
    req.op     = 0;
    req.slot   = slot;
    req.dev_id = dev_id;
    daemon_sys_kexec(kernel_hid_obs_ctl, &req);
}

static void vpad_kernel_apply(int restore) {
    if (restore) {
        if (s_vkern.obs_installed) {
            struct HidObsCtlReq ureq;
            memset(&ureq, 0, sizeof(ureq));
            ureq.info = s_vkern;
            ureq.op   = 1;
            daemon_sys_kexec(kernel_hid_obs_ctl, &ureq);

            bool freed = false;
            for (int tries = 0; tries < 10; ++tries) {
                daemon_sys_usleep(5000);
                struct HidObsCtlReq freq;
                memset(&freq, 0, sizeof(freq));
                freq.info = s_vkern;
                freq.op   = 2;
                if (daemon_sys_kexec(kernel_hid_obs_ctl, &freq) == 0 && freq.rc == 0) {
                    freed = true;
                    break;
                }
            }
            daemon_log(LOG_LEVEL_INFO, "vpad: /dev/hid observer unhooked (freed=%d)", freed ? 1 : 0);
            s_vkern.obs_installed = false;
            s_vkern.obs_kaddr     = 0;
        }
        if (!s_vkern.resolved) return;
    } else if (s_vkern.patched) {
        return;
    }

    uintptr_t w_start = (uintptr_t)&hid_ioctl_wrapper_template;
    uintptr_t w_end   = (uintptr_t)&hid_ioctl_wrapper_end;
    uint32_t  w_len   = (w_end > w_start && (w_end - w_start) <= 0xF00U) ? (uint32_t)(w_end - w_start) : 0U;

    struct VPadSetupReq req;
    memset(&req, 0, sizeof(req));
    req.restore     = restore;
    req.info        = s_vkern;
    req.wrapper_src = (const uint8_t *)w_start;
    req.wrapper_len = w_len;
    req.u_obs_ptr   = (uint64_t)(uintptr_t)&s_hid_obs;

    long ret = daemon_sys_kexec(kernel_vpad_setup, &req);
    if (ret == 0 && req.rc == 0) {
        s_vkern = req.info;
        daemon_log(LOG_LEVEL_INFO,
                   "vpad: kernel HID setup (restore=%d) ok (batt=+0x%llX vaddr=+0x%llX mbus_bt=+0x%llX obs=%d w=%uB)",
                   restore,
                   (unsigned long long)(s_vkern.patch_addr - s_vkern.kbase),
                   s_vkern.vaddr_bit62_patch ? (unsigned long long)(s_vkern.vaddr_bit62_patch - s_vkern.kbase) : 0ULL,
                   s_vkern.mbus_bt_notify ? (unsigned long long)(s_vkern.mbus_bt_notify - s_vkern.kbase) : 0ULL,
                   s_vkern.obs_installed ? 1 : 0,
                   s_vkern.obs_wrapper_len);
    } else {
        daemon_log(LOG_LEVEL_WARN, "vpad: kernel HID setup (restore=%d) skipped (ret=%ld rc=%d)",
                   restore, ret, req.rc);
    }
}

// -------------------------------------------------------------
// Push-Driven libSceUserService Login / Logout Callback
// -------------------------------------------------------------

static void user_service_snapshot_colors(void) {
    for (int c = 0; c <= 4; ++c) s_user_by_color[c] = SCE_USER_SERVICE_USER_ID_INVALID;
    if (!p_sceUserServiceGetLoginUserIdList || !p_sceUserServiceGetUserColor) return;

    SceUserServiceLoginUserIdList list;
    for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; ++i) {
        list.userId[i] = SCE_USER_SERVICE_USER_ID_INVALID;
    }
    if (p_sceUserServiceGetLoginUserIdList(&list) != 0) return;

    for (int i = 0; i < SCE_USER_SERVICE_MAX_LOGIN_USERS; ++i) {
        SceUserServiceUserId uid = list.userId[i];
        if (uid == SCE_USER_SERVICE_USER_ID_INVALID || uid == 0 || (uint32_t)uid == 0xFFFFFFFFU) continue;
        int32_t raw_color = -1;
        if (p_sceUserServiceGetUserColor(uid, &raw_color) == 0 && raw_color >= 0 && raw_color <= 3) {
            s_user_by_color[raw_color + 1] = uid;
        }
    }
}

static void on_user_service_event(const SceUserServiceEvent *ev, void *userdata) {
    (void)userdata;
    if (!ev) return;

    if (ev->event == SCE_USER_SERVICE_EVENT_LOGIN) {
        int32_t raw_color = -1;
        if (p_sceUserServiceGetUserColor &&
            p_sceUserServiceGetUserColor(ev->userId, &raw_color) == 0 &&
            raw_color >= 0 && raw_color <= 3) {
            s_user_by_color[raw_color + 1] = ev->userId;
            daemon_log(LOG_LEVEL_INFO, "vpad: user login uid=0x%X -> color=%d",
                       (unsigned)ev->userId, raw_color + 1);
        }
    } else if (ev->event == SCE_USER_SERVICE_EVENT_LOGOUT) {
        // Sony removes ev->userId from its login list before calling callbacks (libSceUserService 0x2045..0x2151),
        // so look up the user's color in our cached table and signal the main thread cleanly.
        int matched_color = 0;
        for (int c = 1; c <= 4; ++c) {
            if (s_user_by_color[c] == ev->userId) {
                matched_color = c;
                s_user_by_color[c] = SCE_USER_SERVICE_USER_ID_INVALID;
                break;
            }
        }
        daemon_log(LOG_LEVEL_INFO, "vpad: user logout event uid=0x%X (color=%d)",
                   (unsigned)ev->userId, matched_color);
        if (matched_color >= 1 && matched_color <= 4) {
            __sync_fetch_and_or(&s_pending_logout_colors, (1U << (unsigned)matched_color));
        }
    }
}

static void init_user_service(void) {
    if (g_hUserService != 0) return;
    if (daemon_sys_load_prx_common("libSceUserService.sprx", &g_hUserService) == 0 && g_hUserService != 0) {
        daemon_sys_dlsym(g_hUserService, "sceUserServiceInitialize", (void **)&p_sceUserServiceInitialize);
        daemon_sys_dlsym(g_hUserService, "sceUserServiceGetLoginUserIdList", (void **)&p_sceUserServiceGetLoginUserIdList);
        daemon_sys_dlsym(g_hUserService, "sceUserServiceGetUserColor", (void **)&p_sceUserServiceGetUserColor);
        daemon_sys_dlsym(g_hUserService, "sceUserServiceRegisterEventCallback", (void **)&p_sceUserServiceRegisterEventCallback);
        daemon_sys_dlsym(g_hUserService, "sceUserServiceUnregisterEventCallback", (void **)&p_sceUserServiceUnregisterEventCallback);

        if (p_sceUserServiceInitialize) {
            p_sceUserServiceInitialize(NULL);
        }
        user_service_snapshot_colors();
        if (p_sceUserServiceRegisterEventCallback) {
            int r = p_sceUserServiceRegisterEventCallback(on_user_service_event, NULL);
            s_us_cb_registered = (r == 0);
            daemon_log(LOG_LEVEL_INFO, "vpad: sceUserServiceRegisterEventCallback = 0x%08X", (unsigned)r);
        }
    }
}

// -------------------------------------------------------------
// Public Subsystem API
// -------------------------------------------------------------

int vpad_init(const VPadCallbacks *cbs) {
    memset(&s_cbs, 0, sizeof(s_cbs));
    if (cbs) s_cbs = *cbs;
    memset(&s_hid_obs, 0, sizeof(s_hid_obs));
    s_seen_auto_off_seq     = 0;
    s_pending_logout_colors = 0;

    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        memset(&g_slots[i], 0, sizeof(g_slots[i]));
        g_slots[i].handle = -1;
    }

    if (g_hMbus == 0) {
        if (daemon_sys_load_prx_common("libSceMbus.sprx", &g_hMbus) == 0 && g_hMbus != 0) {
            daemon_sys_dlsym(g_hMbus, "sceMbusInit", (void **)&p_sceMbusInit);
            daemon_sys_dlsym(g_hMbus, "sceMbusDisconnectDevice", (void **)&p_sceMbusDisconnectDevice);
            if (p_sceMbusInit) {
                int r = p_sceMbusInit();
                daemon_log(LOG_LEVEL_INFO, "vpad: sceMbusInit() = 0x%08X", (unsigned)r);
            }
        }
    }

    if (g_hPad == 0) {
        if (daemon_sys_load_prx_common("libScePad.sprx", &g_hPad) < 0) {
            daemon_log(LOG_LEVEL_ERROR, "vpad: failed to load libScePad.sprx");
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
            daemon_log(LOG_LEVEL_INFO, "vpad: scePadInit() = 0x%08X", (unsigned)r);
        }
        if (p_scePadMbusInit) {
            int r = p_scePadMbusInit();
            daemon_log(LOG_LEVEL_INFO, "vpad: scePadMbusInit() = 0x%08X", (unsigned)r);
        }
        if (p_scePadSetProcessPrivilege) {
            int r = p_scePadSetProcessPrivilege(1);
            daemon_log(LOG_LEVEL_INFO, "vpad: scePadSetProcessPrivilege(1) = 0x%08X", (unsigned)r);
        }
    }

    init_user_service();
    vpad_kernel_apply(0);

    if (!p_scePadVirtualDeviceAddDevice || !p_scePadVirtualDeviceInsertData) {
        daemon_log(LOG_LEVEL_ERROR, "vpad: VirtualDevice APIs not exported by libScePad");
        return -2;
    }
    return 0;
}

void vpad_shutdown(void) {
    if (s_us_cb_registered && p_sceUserServiceUnregisterEventCallback) {
        p_sceUserServiceUnregisterEventCallback(on_user_service_event, NULL);
        s_us_cb_registered = false;
    }
    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        if (g_slots[i].active) vpad_slot_close(i);
    }
    vpad_kernel_apply(1);
}

int vpad_slot_open_dev(VPadSource source, uint64_t device_key, int *out_slot) {
    if (!p_scePadVirtualDeviceAddDevice || !p_scePadVirtualDeviceInsertData) return -1;

    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        if (g_slots[i].active && g_slots[i].source == source && g_slots[i].device_key == device_key) {
            if (out_slot) *out_slot = i;
            return 0;
        }
    }

    int slot = -1;
    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        if (!g_slots[i].active) { slot = i; break; }
    }
    if (slot < 0) {
        daemon_log(LOG_LEVEL_WARN, "vpad: all %d virtual pad slots occupied", VPAD_MAX_SLOTS);
        return -1;
    }

    ScePadVirtualDeviceParam param;
    memset(&param, 0, sizeof(param));
    param.size = sizeof(param);
    param.type = 1; // DualShock 4

    int vHandle = -1;
    int ret = p_scePadVirtualDeviceAddDevice(&param, &vHandle);
    if (ret < 0 || vHandle < 0) {
        daemon_log(LOG_LEVEL_ERROR, "vpad: scePadVirtualDeviceAddDevice failed: 0x%08X", (unsigned)ret);
        return ret;
    }

    memset(&g_slots[slot], 0, sizeof(VPadSlotState));
    g_slots[slot].handle          = vHandle;
    g_slots[slot].active          = true;
    g_slots[slot].source          = source;
    g_slots[slot].device_key      = device_key;
    g_slots[slot].assigned_slot   = slot + 1;
    g_slots[slot].seen_hp_vol_seq = s_hid_obs.hp_vol_seq[slot];

    vpad_obs_bind_slot(slot, vHandle);
    daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d created (handle=0x%X)", slot, vHandle);

    // Initialize kernel battery state to Invalid (5) until the first 0x31 report arrives
    vpad_set_battery_slot(slot, 5, 0);

    // Neutral initial frame matching Sony NPXS21006 @ 0x109BE8 (quat=(0,0,0,1), vel=(0,1,0))
    OrbisPadData neutral;
    memset(&neutral, 0, sizeof(neutral));
    neutral.leftStick.x  = 128;
    neutral.leftStick.y  = 128;
    neutral.rightStick.x = 128;
    neutral.rightStick.y = 128;
    neutral.quat.w       = 1.0f;
    neutral.vel.y        = 1.0f;
    neutral.connected    = 1;
    neutral.count        = 1;
    neutral.timestamp    = daemon_sys_time_us();
    p_scePadVirtualDeviceInsertData(vHandle, &neutral);

    if (out_slot) *out_slot = slot;
    return 0;
}

void vpad_slot_close(int slot) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active) return;

    int handle = g_slots[slot].handle;
    if (g_slots[slot].last_jack_type != 0) {
        vpad_set_jack_slot(slot, 0);
    }
    vpad_obs_bind_slot(slot, -1);
    daemon_log(LOG_LEVEL_INFO, "vpad: Closing Slot %d (handle=0x%X)", slot, handle);

    if (handle >= 0) {
        if (p_scePadSetConnection) p_scePadSetConnection(handle, 0);
        if (p_sceMbusDisconnectDevice) p_sceMbusDisconnectDevice(handle);
        daemon_sys_usleep(20000);
        if (p_scePadVirtualDeviceDeleteDevice) p_scePadVirtualDeviceDeleteDevice(handle);
    }

    memset(&g_slots[slot], 0, sizeof(VPadSlotState));
    g_slots[slot].handle = -1;
}

uint64_t vpad_get_bt_id_slot(int slot) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active || g_slots[slot].handle < 0) return 0;
    return (uint64_t)(uint32_t)g_slots[slot].handle;
}

int vpad_get_assigned_slot_num(int slot) {
    if (slot >= 0 && slot < VPAD_MAX_SLOTS && g_slots[slot].active) {
        return g_slots[slot].assigned_slot;
    }
    return 1;
}

bool vpad_is_user_bound_slot(int slot) {
    if (slot >= 0 && slot < VPAD_MAX_SLOTS && g_slots[slot].active) {
        return g_slots[slot].user_bound;
    }
    return false;
}

int vpad_set_jack_slot(int slot, uint8_t jack_type) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active || g_slots[slot].handle < 0) return -1;
    if (!s_vkern.patched || !s_vkern.mbus_bt_notify || !s_vkern.mbus_jack_cmd ||
        s_vkern.mbus_jack_val_off == 0xFF || s_vkern.mbus_jack_val_hp == 0xFF) return -1;

    VPadSlotState *s = &g_slots[slot];
    if (s->last_jack_type == jack_type) return 0;

    struct JackNotifyReq req;
    memset(&req, 0, sizeof(req));
    req.info      = s_vkern;
    req.bt_addr   = (uint64_t)(uint32_t)s->handle;
    req.jack_type = jack_type ? s_vkern.mbus_jack_val_hp : s_vkern.mbus_jack_val_off;

    long ret = daemon_sys_kexec(kernel_notify_mbus_jack, &req);
    if (ret == 0 && req.rc >= 0) {
        s->last_jack_type = jack_type;
        daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d (bt_id=0x%llX) native MBus jack -> %u (rc=%d)",
                   slot, (unsigned long long)req.bt_addr, (unsigned)jack_type, req.rc);
        return 0;
    }
    daemon_log(LOG_LEVEL_WARN, "vpad: Slot %d native MBus jack -> %u failed (ret=%ld rc=%d)",
               slot, (unsigned)jack_type, ret, req.rc);
    return -1;
}

int vpad_set_battery_slot(int slot, uint8_t charge_status, uint8_t battery_pct) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active || g_slots[slot].handle < 0) return -1;
    if (!s_vkern.patched) return -1;

    VPadSlotState *s = &g_slots[slot];
    if (battery_pct > 100) battery_pct = 100;
    if (s->has_set_battery && s->last_batt_status == charge_status && s->last_batt_pct == battery_pct) {
        return 0;
    }

    struct BattWriteReq req;
    memset(&req, 0, sizeof(req));
    req.info          = s_vkern;
    req.dev_id        = s->handle;
    req.charge_status = charge_status;
    req.battery_pct   = battery_pct;

    long ret = daemon_sys_kexec(kernel_write_jedi_battery, &req);
    if (ret == 0 && req.rc >= 0) {
        s->last_batt_status = charge_status;
        s->last_batt_pct    = battery_pct;
        s->has_set_battery  = true;
        daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d (handle=0x%X) battery -> %u%% (chargeStatus=%u, notify_rc=0x%X)",
                   slot, s->handle, battery_pct, charge_status, (unsigned)req.rc);
        return 0;
    }
    daemon_log(LOG_LEVEL_WARN, "vpad: Slot %d battery write failed (ret=%ld rc=0x%X)",
               slot, ret, (unsigned)req.rc);
    return -1;
}

int vpad_send_data_slot(int slot, const OrbisPadData *data) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active ||
        g_slots[slot].handle < 0 || !p_scePadVirtualDeviceInsertData || !data) {
        return -1;
    }

    OrbisPadData send_data = *data;
    send_data.count     = 1;
    send_data.connected = 1;
    if (send_data.timestamp == 0) send_data.timestamp = daemon_sys_time_us();

    // Default identity quaternion & resting +Y gravity matching Sony libScePad / NPXS21006
    if (send_data.quat.x == 0.0f && send_data.quat.y == 0.0f &&
        send_data.quat.z == 0.0f && send_data.quat.w == 0.0f) {
        send_data.quat.w = 1.0f;
    }
    if (send_data.vel.x == 0.0f && send_data.vel.y == 0.0f && send_data.vel.z == 0.0f) {
        send_data.vel.y = 1.0f;
    }

    return p_scePadVirtualDeviceInsertData(g_slots[slot].handle, &send_data);
}

void vpad_poll_remote_settings(void) {
    if (!p_scePadVirtualDeviceGetRemoteSetting) return;

    uint64_t now = daemon_sys_time_us();
    bool polled_any = false;
    bool pending_unbind[VPAD_MAX_SLOTS] = { false, false, false, false };

    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        VPadSlotState *s = &g_slots[i];
        if (!s->active || s->handle < 0) continue;

        uint8_t setting[32];
        memset(setting, 0, sizeof(setting));
        // Automatically triggers /dev/hid observer copyout into s_hid_obs (zero extra syscalls)
        if (p_scePadVirtualDeviceGetRemoteSetting(s->handle, setting) != 0) continue;
        polled_any = true;

        // 1. Real PS4 user binding & player slot from SceSysCore SetUserColor (0x80084824)
        //    Defer clearing user_bound on obs_col==0 until after logout check to avoid losing the logout race.
        bool slot_changed = false;
        if (s_vkern.obs_installed) {
            uint8_t obs_col = s_hid_obs.user_color[i];
            if (obs_col >= 1 && obs_col <= 4) {
                if (!s->user_bound || s->assigned_slot != (int)obs_col) {
                    daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d bound to PS4 Player %u (SetUserColor)",
                               i, (unsigned)obs_col);
                    s->user_bound    = true;
                    s->assigned_slot = (int)obs_col;
                    slot_changed     = true;
                }
            } else if (s->user_bound && obs_col == 0) {
                pending_unbind[i] = true;
            }
        }

        // 2. Native Quick Menu headphone volume from orbis_audiod SetJediVolumeGain (0x8010483D)
        if (s_vkern.obs_installed && s_hid_obs.hp_vol_seq[i] != s->seen_hp_vol_seq) {
            s->seen_hp_vol_seq = s_hid_obs.hp_vol_seq[i];
            if (s_cbs.on_hp_volume) {
                s_cbs.on_hp_volume(i, s_hid_obs.hp_vol[i]);
            }
        }

        // 3. Native PS4 motion sensor flags (libScePad.sprx @ 0x615c..0x616f)
        bool reset_orient  = (setting[0] != 0);
        bool tilt_corr     = (setting[1] != 0);
        bool gyro_deadband = (setting[2] != 0);
        if (reset_orient || !s->has_motion_cfg ||
            tilt_corr != s->last_tilt_corr || gyro_deadband != s->last_gyro_deadband) {
            s->has_motion_cfg     = true;
            s->last_tilt_corr     = tilt_corr;
            s->last_gyro_deadband = gyro_deadband;
            if (s_cbs.on_motion_config) {
                s_cbs.on_motion_config(i, reset_orient, tilt_corr, gyro_deadband);
            }
        }

        // 4. Rumble (respecting PS4 Enable Vibration setting[16]), lightbar RGB & brightness (1:1)
        uint8_t lg = setting[16] ? setting[3] : 0;
        uint8_t sm = setting[16] ? setting[4] : 0;
        uint8_t cr = setting[5];
        uint8_t cg = setting[6];
        uint8_t cb = setting[7];
        uint8_t brightness = (setting[12] <= 2) ? setting[12] : 0;

        bool rumble_changed = !s->has_sent_output ||
                              (lg != s->last_rumble_lg || sm != s->last_rumble_sm);
        bool color_changed  = !s->has_sent_output || slot_changed ||
                              (cr != s->last_color_r || cg != s->last_color_g ||
                               cb != s->last_color_b || brightness != s->last_brightness);
        // Sony PS5 0xBC18B6: 1-second state refresh while active rumble is non-zero
        bool keepalive      = ((lg > 0 || sm > 0) && (now - s->last_rumble_send_us >= 1000000ULL));

        if (rumble_changed || color_changed || keepalive) {
            bool is_keepalive = (!rumble_changed && !color_changed && keepalive);
            s->last_rumble_lg      = lg;
            s->last_rumble_sm      = sm;
            s->last_color_r        = cr;
            s->last_color_g        = cg;
            s->last_color_b        = cb;
            s->last_brightness     = brightness;
            s->has_sent_output     = true;
            s->last_rumble_send_us = now;

            // Sony PS5 0xBC230F + 0xBCC9E0 rounded brightness scaling: 100% / 50% / 25%
            uint8_t color[3] = { cr, cg, cb };
            if (brightness == 1) {
                color[0] = (uint8_t)(((uint32_t)cr * 50U + 50U) / 100U);
                color[1] = (uint8_t)(((uint32_t)cg * 50U + 50U) / 100U);
                color[2] = (uint8_t)(((uint32_t)cb * 50U + 50U) / 100U);
            } else if (brightness == 2) {
                color[0] = (uint8_t)(((uint32_t)cr * 25U + 50U) / 100U);
                color[1] = (uint8_t)(((uint32_t)cg * 25U + 50U) / 100U);
                color[2] = (uint8_t)(((uint32_t)cb * 25U + 50U) / 100U);
            }

            if (s_cbs.on_output) {
                s_cbs.on_output(i, lg, sm, color, brightness, (uint8_t)s->assigned_slot, is_keepalive);
            }
        }
    }

    // 5. Native PS4 Auto Power-Off timer update (0x80044828, observed on /dev/hid)
    if (polled_any && s_vkern.obs_installed && s_hid_obs.auto_off_seq != s_seen_auto_off_seq) {
        s_seen_auto_off_seq = s_hid_obs.auto_off_seq;
        if (s_cbs.on_auto_power_off) {
            s_cbs.on_auto_power_off(s_hid_obs.auto_off_sec);
        }
    }

    // 6. Push-driven per-user logout disconnect (evaluated BEFORE clearing pending_unbind)
    uint32_t logout_mask = __sync_fetch_and_and(&s_pending_logout_colors, 0);
    if (logout_mask != 0 && s_cbs.on_disconnect) {
        for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
            if (!g_slots[i].active || !g_slots[i].user_bound) continue;
            int col = g_slots[i].assigned_slot;
            if (col >= 1 && col <= 4 && (logout_mask & (1U << (unsigned)col))) {
                daemon_log(LOG_LEVEL_INFO,
                           "vpad: Player %d logged out -> disconnecting DualSense on Slot %d",
                           col, i);
                pending_unbind[i] = false;
                s_cbs.on_disconnect(i, "PS4 user logout");
            }
        }
    }

    // Apply deferred user_bound=false transitions for slots that weren't just disconnected by logout
    for (int i = 0; i < VPAD_MAX_SLOTS; ++i) {
        if (pending_unbind[i] && g_slots[i].active) {
            g_slots[i].user_bound = false;
        }
    }
}
