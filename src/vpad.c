/*
 * DualSensePS4 - Virtual DualShock 4 Bridge (libScePad)
 */

#include "vpad.h"
#include "bt_driver.h"
#include "bt_audio.h"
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
    uint8_t last_batt_status;
    uint8_t last_batt_pct;
    bool has_set_battery;
    uint8_t last_jack_type;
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

// Native /dev/hid battery & 3.5mm jack bridge:
// 1. Lets virtual DS4 (conn_type == 3) expose real DualSense battery state via jedi_get_battery_state().
// 2. Clears bit 62 on virtual DS4's synthetic btAddr (0x4000000000000000 | handle -> 48-bit handle)
//    so SceSysCore matches bus=8 BT JACK_CONNECTED / JACK_DISCONNECTED events natively.
typedef struct {
    bool     resolved;
    bool     patched;
    uint64_t kbase;
    uint64_t patch_addr;        // 2-byte `and $0xFE, %al` (24 FE <-> 90 90)
    uint64_t jedi_table;        // 16-entry JediDevice* table
    uint64_t find_device;       // JediDevice *find_device(int devId, void *table, int count)
    uint64_t notify_status;     // int jedi_notify_mbus_status(JediDevice *dev, int type, void *arg)
    uint32_t dev_state_off;     // offset of JediState* in JediDevice (0x130)
    uint32_t batt_off;          // offset of { uint32_t chargeStatus; uint8_t level; } in JediState (0x5EA0)
    uint64_t vaddr_bit62_patch; // 1-byte `0x40` <-> `0x00` in movabs $0x4000000000000000, %rcx
    uint64_t mbus_bt_notify;    // int mbus_bt_notify(uint64_t btAddr, uint32_t cmd, uint32_t unused, uint32_t jackType)
    uint32_t mbus_jack_cmd;     // cmd value in bus=8 table for BT jack event (sets r11w=7)
    uint32_t mbus_jack_val_off; // arg4 value in tbl3 that maps to event=6 (JACK_DISCONNECTED)
    uint32_t mbus_jack_val_hp;  // arg4 value in tbl3 that maps to event=7, type=1 (JACK_CONNECTED HP)
    uint64_t vol_cmp3_patch;    // 1-byte `0x03` <-> `0x02` in jedi_set_volume_gain
    uint64_t vol_test0_patch;   // 3-byte `84 C0 74` <-> `3C 01 75` in jedi_set_volume_gain
    uint64_t vol_je_patch;      // 2-byte `74 rel8` <-> `90 90` (skip 0x1c4 check for virtual DS4)
    uint8_t  vol_je_rel8;       // original rel8 byte for vol_je_patch
    uint32_t vol_flag_off;      // offset of dirty flags in JediState (0x274)
    uint32_t vol_hp_off;        // offset of headphone volume byte in JediState (0x299)
} VPadBattKernel;

static VPadBattKernel s_batt_kern;

struct BattPatchReq {
    int            restore;
    VPadBattKernel info;
    int            rc;
};

struct BattPatchArgs {
    void               *function;
    struct BattPatchReq *request;
};

static int kernel_patch_jedi_battery(void *thread, struct BattPatchArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BattPatchReq *req = args->request;

    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(0xC0000082));
    uint64_t base = (((uint64_t)hi << 32) | lo) - 0x1C0;
    if ((base >> 48) != 0xFFFF || (base & 0x3FFF)) {
        req->rc = -1;
        return 22;
    }

    if (!req->info.resolved) {
        // Scan kernel .text for jedi_get_battery_state virtual-device filter:
        //   41 C7 07 05 00 00 00  movl $5, (%r15)
        //   45 31 F6              xorl %r14d, %r14d
        //   8A 43 18              movb 0x18(%rbx), %al
        //   [24 FE | 90 90]       andb $0xFE, %al (or patched NOPs)
        //   3C 02                 cmpb $2, %al
        //   0F 84                 je   ...
        const uint64_t scan_start = 0x00500000ULL;
        const uint64_t scan_end   = 0x006C0000ULL;
        uint64_t anchor = 0;

        for (uint64_t off = scan_start; off + 0x140 <= scan_end; off++) {
            const volatile uint8_t *p = (const volatile uint8_t *)(base + off);
            if (p[0] != 0x41 || p[1] != 0xC7 || p[2] != 0x07 || p[3] != 0x05) continue;
            if (p[4] != 0x00 || p[5] != 0x00 || p[6] != 0x00) continue;
            if (p[7] != 0x45 || p[8] != 0x31 || p[9] != 0xF6) continue;
            if (p[10] != 0x8A || p[11] != 0x43 || p[12] != 0x18) continue;
            bool is_orig  = (p[13] == 0x24 && p[14] == 0xFE);
            bool is_patch = (p[13] == 0x90 && p[14] == 0x90);
            if (!is_orig && !is_patch) continue;
            if (p[15] != 0x3C || p[16] != 0x02 || p[17] != 0x0F || p[18] != 0x84) continue;
            if (p[23] != 0x48 || p[24] != 0x8B || p[25] != 0x83) continue;
            anchor = base + off;
            break;
        }

        if (!anchor) {
            req->rc = -2;
            return 0;
        }

        uint32_t dev_state_off = *(const volatile uint32_t *)(anchor + 26);

        // Decode jedi_table (`48 8D 35 disp32`) and find_device (`BA 10 00 00 00 E8 rel32`) before anchor
        uint64_t jedi_table = 0;
        uint64_t find_device = 0;
        for (int back = 16; back <= 0x48; back++) {
            const volatile uint8_t *q = (const volatile uint8_t *)(anchor - back);
            if (q[0] == 0x48 && q[1] == 0x8D && q[2] == 0x35 &&
                q[7] == 0xBA && q[8] == 0x10 && q[9] == 0x00 && q[10] == 0x00 && q[11] == 0x00 &&
                q[12] == 0xE8) {
                int32_t disp = *(const volatile int32_t *)(q + 3);
                int32_t rel  = *(const volatile int32_t *)(q + 13);
                jedi_table  = (anchor - back + 7) + (int64_t)disp;
                find_device = (anchor - back + 17) + (int64_t)rel;
                break;
            }
        }

        // Decode battery struct offset (`48 8B 80 off32 49 89 07`) after anchor
        uint32_t batt_off = 0;
        for (int fwd = 0x80; fwd <= 0x130; fwd++) {
            const volatile uint8_t *q = (const volatile uint8_t *)(anchor + fwd);
            if (q[0] == 0x48 && q[1] == 0x8B && q[2] == 0x80 &&
                q[7] == 0x49 && q[8] == 0x89 && q[9] == 0x07) {
                batt_off = *(const volatile uint32_t *)(q + 3);
                break;
            }
        }

        if (!jedi_table || !find_device || !batt_off || (jedi_table >> 48) != 0xFFFF || (find_device >> 48) != 0xFFFF) {
            req->rc = -3;
            return 0;
        }

        // Optional: locate jedi_notify_mbus_status(dev, 0, 0) called on battery change:
        //   39 01                cmpl %eax, (%rcx)
        //   75 0B                jne  +0x0b
        //   8A 85 ?? ?? ?? ??    movb disp(%rbp), %al
        //   38 41 04             cmpb %al, 0x4(%rcx)
        //   74 ??                je   ...
        //   31 F6                xorl %esi, %esi
        //   31 D2                xorl %edx, %edx
        //   E8 [rel32]           callq jedi_notify_mbus_status
        uint64_t notify_status = 0;
        for (uint64_t off = scan_start; off + 24 <= scan_end; off++) {
            const volatile uint8_t *p = (const volatile uint8_t *)(base + off);
            if (p[0] == 0x39 && p[1] == 0x01 && p[2] == 0x75 && p[3] == 0x0B &&
                p[4] == 0x8A && p[5] == 0x85 &&
                p[10] == 0x38 && p[11] == 0x41 && p[12] == 0x04 &&
                p[13] == 0x74 && p[15] == 0x31 && p[16] == 0xF6 &&
                p[17] == 0x31 && p[18] == 0xD2 && p[19] == 0xE8) {
                int32_t rel = *(const volatile int32_t *)(p + 20);
                uint64_t cand = (base + off + 24) + (int64_t)rel;
                if ((cand >> 48) == 0xFFFF && *(const volatile uint8_t *)cand == 0x55) {
                    notify_status = cand;
                    break;
                }
            }
        }

        // Optional: locate virtual DS4 btAddr bit-62 stamp:
        //   48 B9 00 00 00 00 00 00 00 [40|00]  movabsq $0x4000000000000000, %rcx
        //   8B 70 04                            movl    0x4(%rax), %esi
        //   48 09 F1                            orq     %rsi, %rcx
        uint64_t vaddr_bit62_patch = 0;
        for (uint64_t off = scan_start; off + 16 <= scan_end; off++) {
            const volatile uint8_t *p = (const volatile uint8_t *)(base + off);
            if (p[0] == 0x48 && p[1] == 0xB9 &&
                p[2] == 0x00 && p[3] == 0x00 && p[4] == 0x00 && p[5] == 0x00 &&
                p[6] == 0x00 && p[7] == 0x00 && p[8] == 0x00 &&
                (p[9] == 0x40 || p[9] == 0x00) &&
                p[10] == 0x8B && p[11] == 0x70 && p[12] == 0x04 &&
                p[13] == 0x48 && p[14] == 0x09 && p[15] == 0xF1) {
                vaddr_bit62_patch = base + off + 9;
                break;
            }
        }

        // Optional: locate mbus_bt_notify wrapper + dynamic bus=8 BT jack cmd (r11w=7) & jack arg values
        uint64_t mbus_bt_notify    = 0;
        uint32_t mbus_jack_cmd     = 0;
        uint32_t mbus_jack_val_off = 0xFF;
        uint32_t mbus_jack_val_hp  = 0xFF;
        for (uint64_t off = scan_start; off + 26 <= scan_end; off++) {
            const volatile uint8_t *p = (const volatile uint8_t *)(base + off);
            if (p[0] == 0x55 && p[1] == 0x48 && p[2] == 0x89 && p[3] == 0xE5 &&
                p[4] == 0x48 && p[5] == 0x89 && p[6] == 0xF8 &&
                p[7] == 0x89 && p[8] == 0xCA &&
                p[9] == 0xBF && p[10] == 0x08 && p[11] == 0x00 && p[12] == 0x00 && p[13] == 0x00 &&
                p[14] == 0x45 && p[15] == 0x31 && p[16] == 0xC0 &&
                p[21] == 0xE9) {
                mbus_bt_notify = base + off;
                int32_t jrel = *(const volatile int32_t *)(p + 22);
                uint64_t notify_ev = (base + off + 26) + (int64_t)jrel;
                if ((notify_ev >> 48) == 0xFFFF) {
                    // Step A: find bus=8 jump table `8D 41 FB` (leal -5(%rcx), %eax) -> `48 8D 35 disp32`
                    // and locate the cmd (5..20) whose target sets `movw $7, %r11w` (66 41 BB 07 00)
                    for (uint32_t k = 0xA0; k < 0x200; ++k) {
                        const volatile uint8_t *q = (const volatile uint8_t *)(notify_ev + k);
                        if (q[0] == 0x8D && q[1] == 0x41 && q[2] == 0xFB) {
                            for (uint32_t s = 3; s < 32; ++s) {
                                if (q[s] == 0x48 && q[s + 1] == 0x8D && q[s + 2] == 0x35) {
                                    int32_t disp = *(const volatile int32_t *)(q + s + 3);
                                    uint64_t tbl1 = (notify_ev + k + s + 7) + (int64_t)disp;
                                    if ((tbl1 >> 48) == 0xFFFF) {
                                        for (uint32_t i = 0; i < 16; ++i) {
                                            int32_t ent = *(const volatile int32_t *)(tbl1 + i * 4);
                                            uint64_t tgt = tbl1 + (int64_t)ent;
                                            if ((tgt >> 48) == 0xFFFF) {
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

                    // Step B: find r11w=7 jack-type switch `83 E1 07` (andl $7, %ecx) -> `48 8D 05 disp32`
                    // and read which value in [0..7] sets event=6 (unplugged) and event=7,type=1 (HP)
                    for (uint32_t k = 0x400; k < 0x580; ++k) {
                        const volatile uint8_t *q = (const volatile uint8_t *)(notify_ev + k);
                        if (q[0] == 0x83 && q[1] == 0xE1 && q[2] == 0x07) {
                            for (uint32_t s = 3; s < 24; ++s) {
                                if (q[s] == 0x48 && q[s + 1] == 0x8D && q[s + 2] == 0x05) {
                                    int32_t disp = *(const volatile int32_t *)(q + s + 3);
                                    uint64_t tbl3 = (notify_ev + k + s + 7) + (int64_t)disp;
                                    if ((tbl3 >> 48) == 0xFFFF) {
                                        for (uint32_t j = 0; j < 8; ++j) {
                                            int32_t ent = *(const volatile int32_t *)(tbl3 + j * 4);
                                            uint64_t tgt = tbl3 + (int64_t)ent;
                                            if ((tgt >> 48) != 0xFFFF) continue;
                                            const volatile uint8_t *t = (const volatile uint8_t *)tgt;
                                            // `41 C7 47 04 06 00 00 00` -> movl $6, 4(%r15) (JACK_DISCONNECTED)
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
                }
                break;
            }
        }

        // Optional: locate jedi_set_volume_gain() so PS4 Quick Menu headphone volume
        // writes its native gain byte into JediState for our virtual DS4 (conn_type == 3).
        uint64_t vol_cmp3_patch  = 0;
        uint64_t vol_test0_patch = 0;
        uint64_t vol_je_patch    = 0;
        uint8_t  vol_je_rel8     = 0;
        uint32_t vol_flag_off    = 0;
        uint32_t vol_hp_off      = 0;
        for (uint64_t off = scan_start; off + 0x110 <= scan_end; off++) {
            const volatile uint8_t *p = (const volatile uint8_t *)(base + off);
            if (p[0] != 0x8A || p[1] != 0x43 || p[2] != 0x18) continue;
            if (p[3] != 0x3C || (p[4] != 0x03 && p[4] != 0x02)) continue;
            if (p[5] != 0x75 || p[6] != 0x2B) continue;
            if (p[7] != 0x45 || p[8] != 0x31 || p[9] != 0xFF || p[10] != 0xEB || p[11] != 0x06) continue;
            bool t_orig = (p[0x32] == 0x84 && p[0x33] == 0xC0 && p[0x34] == 0x74);
            bool t_pat  = (p[0x32] == 0x3C && p[0x33] == 0x01 && p[0x34] == 0x75);
            if (!t_orig && !t_pat) continue;

            // Find `cmpl $0, off32(%rax); je/nop; testl %r13d, %r13d; je; addq $imm32, %rax`
            for (uint32_t k = 0x78; k <= 0xA0; ++k) {
                if (p[k] == 0x83 && p[k + 1] == 0xB8 && p[k + 6] == 0x00 &&
                    ((p[k + 7] == 0x74) || (p[k + 7] == 0x90 && p[k + 8] == 0x90)) &&
                    p[k + 9] == 0x45 && p[k + 10] == 0x85 && p[k + 11] == 0xED &&
                    p[k + 12] == 0x74 && p[k + 14] == 0x48 && p[k + 15] == 0x05) {
                    uint32_t vbase = *(const volatile uint32_t *)(p + k + 16);
                    uint64_t je_addr = base + off + k + 7;
                    uint8_t  rel8 = (p[k + 7] == 0x74) ? p[k + 8]
                                                       : (uint8_t)((base + off + 0x12) - (je_addr + 2));
                    // Find `80 48 [flag] 04 41 8A 4E 01 88 48 [hp]`
                    for (uint32_t j = k + 24; j <= k + 0x80; ++j) {
                        if (p[j] == 0x80 && p[j + 1] == 0x48 && p[j + 3] == 0x04 &&
                            p[j + 4] == 0x41 && p[j + 5] == 0x8A && p[j + 6] == 0x4E && p[j + 7] == 0x01 &&
                            p[j + 8] == 0x88 && p[j + 9] == 0x48) {
                            vol_cmp3_patch  = base + off + 4;
                            vol_test0_patch = base + off + 0x32;
                            vol_je_patch    = je_addr;
                            vol_je_rel8     = rel8;
                            vol_flag_off    = vbase + p[j + 2];
                            vol_hp_off      = vbase + p[j + 10];
                            break;
                        }
                    }
                    break;
                }
            }
            if (vol_cmp3_patch) break;
        }

        req->info.kbase             = base;
        req->info.patch_addr        = anchor + 13;
        req->info.jedi_table        = jedi_table;
        req->info.find_device       = find_device;
        req->info.notify_status     = notify_status;
        req->info.dev_state_off     = dev_state_off;
        req->info.batt_off          = batt_off;
        req->info.vaddr_bit62_patch = vaddr_bit62_patch;
        req->info.mbus_bt_notify    = mbus_bt_notify;
        req->info.mbus_jack_cmd     = mbus_jack_cmd;
        req->info.mbus_jack_val_off = mbus_jack_val_off;
        req->info.mbus_jack_val_hp  = mbus_jack_val_hp;
        req->info.vol_cmp3_patch    = vol_cmp3_patch;
        req->info.vol_test0_patch   = vol_test0_patch;
        req->info.vol_je_patch      = vol_je_patch;
        req->info.vol_je_rel8       = vol_je_rel8;
        req->info.vol_flag_off      = vol_flag_off;
        req->info.vol_hp_off        = vol_hp_off;
        req->info.resolved          = true;
    }

    volatile uint8_t *patch = (volatile uint8_t *)req->info.patch_addr;
    bool cur_orig  = (patch[0] == 0x24 && patch[1] == 0xFE);
    bool cur_patch = (patch[0] == 0x90 && patch[1] == 0x90);
    if (!cur_orig && !cur_patch) {
        req->rc = -4;
        return 0;
    }

    volatile uint8_t *vpatch = (volatile uint8_t *)req->info.vaddr_bit62_patch;
    bool has_vpatch = (vpatch != NULL && (*vpatch == 0x40 || *vpatch == 0x00));

    volatile uint8_t *vcmp  = (volatile uint8_t *)req->info.vol_cmp3_patch;
    volatile uint8_t *vtst  = (volatile uint8_t *)req->info.vol_test0_patch;
    volatile uint8_t *vje   = (volatile uint8_t *)req->info.vol_je_patch;
    bool has_vol_patch = (vcmp != NULL && vtst != NULL && vje != NULL &&
                          (*vcmp == 0x03 || *vcmp == 0x02));

    uint64_t flags, cr0;
    __asm__ volatile("pushfq; popq %0; cli; mov %%cr0, %1" : "=r"(flags), "=r"(cr0) :: "memory");
    uint64_t writable = cr0 & ~(1ULL << 16);
    __asm__ volatile("mov %0, %%cr0" :: "r"(writable) : "memory");

    if (req->restore) {
        patch[0] = 0x24;
        patch[1] = 0xFE;
        if (has_vpatch) *vpatch = 0x40;
        if (has_vol_patch) {
            *vcmp   = 0x03;
            vtst[0] = 0x84; vtst[1] = 0xC0; vtst[2] = 0x74;
            vje[0]  = 0x74; vje[1]  = req->info.vol_je_rel8;
        }
    } else {
        patch[0] = 0x90;
        patch[1] = 0x90;
        if (has_vpatch) *vpatch = 0x00;
        if (has_vol_patch) {
            *vcmp   = 0x02;
            vtst[0] = 0x3C; vtst[1] = 0x01; vtst[2] = 0x75;
            vje[0]  = 0x90; vje[1]  = 0x90;
        }
    }

    __asm__ volatile("mov %0, %%cr0; pushq %1; popfq" :: "r"(cr0), "r"(flags) : "memory", "cc");
    req->info.patched = !req->restore;
    req->rc = 0;
    return 0;
}

struct BattWriteReq {
    VPadBattKernel info;
    int            dev_id;
    uint32_t       charge_status;
    uint8_t        battery_pct;
    int            rc;
};

struct BattWriteArgs {
    void               *function;
    struct BattWriteReq *request;
};

typedef void *(*jedi_find_device_t)(int dev_id, void *table, int count);
typedef int (*jedi_notify_status_t)(void *dev, int event_type, void *arg);

static int kernel_write_jedi_battery(void *thread, struct BattWriteArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct BattWriteReq *req = args->request;
    if (!req->info.resolved || !req->info.find_device || !req->info.jedi_table) {
        req->rc = -1;
        return 0;
    }

    jedi_find_device_t find_dev = (jedi_find_device_t)req->info.find_device;
    uint8_t *dev = (uint8_t *)find_dev(req->dev_id, (void *)req->info.jedi_table, 16);
    if (!dev || ((uint64_t)dev >> 48) != 0xFFFF) {
        req->rc = -2;
        return 0;
    }

    // Only touch our virtual DualShock 4 (conn_type == 3)
    if (dev[0x18] != 3) {
        req->rc = -3;
        return 0;
    }

    uint8_t *state = *(uint8_t **)(dev + req->info.dev_state_off);
    if (!state || ((uint64_t)state >> 48) != 0xFFFF) {
        req->rc = -4;
        return 0;
    }

    uint64_t packed = (uint64_t)req->charge_status | ((uint64_t)req->battery_pct << 32);
    *(volatile uint64_t *)(state + req->info.batt_off) = packed;

    // Push native MBus BATTERY_STATUS_CHANGED event so SceShellUI updates & fires native low-battery alerts
    if (req->charge_status != 5 && req->info.notify_status) {
        jedi_notify_status_t notify_fn = (jedi_notify_status_t)req->info.notify_status;
        req->rc = notify_fn(dev, 0, NULL);
        return 0;
    }

    req->rc = 0;
    return 0;
}

struct JackNotifyReq {
    VPadBattKernel info;
    uint64_t       bt_addr;
    uint32_t       jack_type;
    int            rc;
};

struct JackNotifyArgs {
    void                 *function;
    struct JackNotifyReq *request;
};

typedef int (*mbus_bt_notify_t)(uint64_t bt_addr, uint32_t cmd, uint32_t unused, uint32_t jack_type);

static int kernel_notify_mbus_jack(void *thread, struct JackNotifyArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct JackNotifyReq *req = args->request;
    if (!req->info.resolved || !req->info.mbus_bt_notify || !req->info.mbus_jack_cmd) {
        req->rc = -1;
        return 0;
    }
    mbus_bt_notify_t fn = (mbus_bt_notify_t)req->info.mbus_bt_notify;
    req->rc = fn(req->bt_addr, req->info.mbus_jack_cmd, 0, req->jack_type);
    return 0;
}

struct HpVolReq {
    VPadBattKernel info;
    int            dev_id;
    uint8_t        hp_vol;
    uint8_t        changed;
    int            rc;
};

struct HpVolArgs {
    void            *function;
    struct HpVolReq *request;
};

static int kernel_read_jedi_hp_vol(void *thread, struct HpVolArgs *args) {
    (void)thread;
    if (!args || !args->request) return 22;
    struct HpVolReq *req = args->request;
    if (!req->info.resolved || !req->info.find_device || !req->info.jedi_table ||
        !req->info.vol_flag_off || !req->info.vol_hp_off) {
        req->rc = -1;
        return 0;
    }
    jedi_find_device_t find_dev = (jedi_find_device_t)req->info.find_device;
    uint8_t *dev = (uint8_t *)find_dev(req->dev_id, (void *)req->info.jedi_table, 16);
    if (!dev || ((uint64_t)dev >> 48) != 0xFFFF || dev[0x18] != 3) {
        req->rc = -2;
        return 0;
    }
    uint8_t *state = *(uint8_t **)(dev + req->info.dev_state_off);
    if (!state || ((uint64_t)state >> 48) != 0xFFFF) {
        req->rc = -3;
        return 0;
    }
    uint8_t flags = *(volatile uint8_t *)(state + req->info.vol_flag_off);
    if (flags & 0x04) {
        req->hp_vol  = *(volatile uint8_t *)(state + req->info.vol_hp_off);
        req->changed = 1;
        *(volatile uint8_t *)(state + req->info.vol_flag_off) = (uint8_t)(flags & ~0x04);
    }
    req->rc = 0;
    return 0;
}

static void vpad_battery_patch_apply(int restore) {
    if (restore && !s_batt_kern.resolved) return;
    if (!restore && s_batt_kern.patched) return;

    struct BattPatchReq req;
    memset(&req, 0, sizeof(req));
    req.restore = restore;
    req.info = s_batt_kern;
    long ret = daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_patch_jedi_battery, (long)&req, 0);
    if (ret == 0 && req.rc == 0) {
        s_batt_kern = req.info;
        daemon_log(LOG_LEVEL_INFO,
                   "vpad: Kernel HID patch (restore=%d) ok (batt=+0x%llX vaddr=+0x%llX mbus_bt=+0x%llX jack_cmd=%u off=%u hp=%u vol=+0x%llX hp_off=0x%X)",
                   restore,
                   (unsigned long long)(s_batt_kern.patch_addr - s_batt_kern.kbase),
                   s_batt_kern.vaddr_bit62_patch ? (unsigned long long)(s_batt_kern.vaddr_bit62_patch - s_batt_kern.kbase) : 0ULL,
                   s_batt_kern.mbus_bt_notify ? (unsigned long long)(s_batt_kern.mbus_bt_notify - s_batt_kern.kbase) : 0ULL,
                   s_batt_kern.mbus_jack_cmd, s_batt_kern.mbus_jack_val_off, s_batt_kern.mbus_jack_val_hp,
                   s_batt_kern.vol_cmp3_patch ? (unsigned long long)(s_batt_kern.vol_cmp3_patch - s_batt_kern.kbase) : 0ULL,
                   s_batt_kern.vol_hp_off);
    } else {
        daemon_log(LOG_LEVEL_WARN, "vpad: Kernel HID patch (restore=%d) skipped (ret=%ld rc=%d)", restore, ret, req.rc);
    }
}

int vpad_set_jack_slot(int slot, uint8_t jack_type) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active || g_slots[slot].handle < 0) {
        return -1;
    }
    if (!s_batt_kern.patched || !s_batt_kern.mbus_bt_notify || !s_batt_kern.mbus_jack_cmd ||
        s_batt_kern.mbus_jack_val_off == 0xFF || s_batt_kern.mbus_jack_val_hp == 0xFF) return -1;

    VPadSlotState *s = &g_slots[slot];
    if (s->last_jack_type == jack_type) return 0;

    struct JackNotifyReq req;
    memset(&req, 0, sizeof(req));
    req.info      = s_batt_kern;
    req.bt_addr   = (uint64_t)(uint32_t)s->handle;
    req.jack_type = jack_type ? s_batt_kern.mbus_jack_val_hp : s_batt_kern.mbus_jack_val_off;

    if (jack_type) {
        uint64_t ds_mac = bt_driver_get_mac_for_slot(slot);
        bt_audio_set_target(req.bt_addr, ds_mac, true);
    }

    long ret = daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_notify_mbus_jack, (long)&req, 0);
    if (ret == 0 && req.rc >= 0) {
        s->last_jack_type = jack_type;
        if (!jack_type) {
            bt_audio_set_target(0, 0, false);
        }
        daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d (bt_id=0x%llX) native MBus jack -> %u (rc=%d)",
                   slot, (unsigned long long)req.bt_addr, (unsigned)jack_type, req.rc);
        return 0;
    }
    if (jack_type) {
        bt_audio_set_target(0, 0, false);
    }
    daemon_log(LOG_LEVEL_WARN, "vpad: Slot %d native MBus jack -> %u failed (ret=%ld rc=%d)",
               slot, (unsigned)jack_type, ret, req.rc);
    return -1;
}

int vpad_set_battery_slot(int slot, uint8_t charge_status, uint8_t battery_pct) {
    if (slot < 0 || slot >= VPAD_MAX_SLOTS || !g_slots[slot].active || g_slots[slot].handle < 0) {
        return -1;
    }
    if (!s_batt_kern.patched) return -1;

    VPadSlotState *s = &g_slots[slot];
    if (battery_pct > 100) battery_pct = 100;
    if (s->has_set_battery && s->last_batt_status == charge_status && s->last_batt_pct == battery_pct) {
        return 0;
    }

    struct BattWriteReq req;
    memset(&req, 0, sizeof(req));
    req.info          = s_batt_kern;
    req.dev_id        = s->handle;
    req.charge_status = charge_status;
    req.battery_pct   = battery_pct;

    long ret = daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_write_jedi_battery, (long)&req, 0);
    if (ret == 0 && req.rc >= 0) {
        s->last_batt_status = charge_status;
        s->last_batt_pct    = battery_pct;
        s->has_set_battery  = true;
        daemon_log(LOG_LEVEL_INFO, "vpad: Slot %d (handle=0x%X) battery -> %u%% (chargeStatus=%u, notify_rc=0x%X)",
                   slot, s->handle, battery_pct, charge_status, req.rc);
        return 0;
    }
    daemon_log(LOG_LEVEL_WARN, "vpad: Slot %d battery write failed (ret=%ld rc=0x%X)", slot, ret, req.rc);
    return -1;
}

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
    vpad_battery_patch_apply(0);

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

    // Initialize kernel battery state to Invalid (5) until the first 0x31 report arrives
    vpad_set_battery_slot(slot, 5, 0);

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
    if (g_slots[slot].last_jack_type != 0) {
        vpad_set_jack_slot(slot, 0);
    }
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
    vpad_battery_patch_apply(1);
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

        // Poll native PS4 Quick Menu Volume Control (Headphones) when 3.5mm jack is plugged in
        static uint64_t s_last_vol_poll_us = 0;
        if (g_slots[i].last_jack_type != 0 && s_batt_kern.patched && s_batt_kern.vol_hp_off &&
            (now - s_last_vol_poll_us >= 25000ULL)) {
            s_last_vol_poll_us = now;
            struct HpVolReq vreq;
            memset(&vreq, 0, sizeof(vreq));
            vreq.info   = s_batt_kern;
            vreq.dev_id = g_slots[i].handle;
            if (daemon_syscall(11 /* SYS_KEXEC */, (long)kernel_read_jedi_hp_vol, (long)&vreq, 0) == 0 &&
                vreq.rc == 0 && vreq.changed) {
                bt_audio_set_volume(vreq.hp_vol);
            }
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
