/*
 * DualSensePS4 - SceBtDriver Ring-0 Kernel Operations
 *
 * Firmware-agnostic allowlist patch, deterministic symbol resolution,
 * 547-byte link capacity, PS5 on-demand HCI audio link tuning, and
 * direct kernel bt_l2cap_send (flags = 0x10000000).
 */

#ifndef BT_KERNEL_H
#define BT_KERNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

int  bt_kernel_patch_allowlist(bool restore);
void bt_kernel_resolve_syms_once(void);
bool bt_kernel_has_l2cap_send(void);

int  bt_kernel_set_capacity(uint64_t mac, bool restore, uint32_t *io_original);
void bt_kernel_set_audio_link_mode(uint64_t mac, bool audio_active);

// Send a complete HID output report (e.g. 78B 0x31 or 547B 0x39) directly via
// SceBtDriver's bt_l2cap_send (flags = 0x10000000), bypassing the userspace
// single-slot busy flag (0x802F3707). Returns 0 on success or kernel error code.
long bt_kernel_l2cap_send(uint64_t mac, const uint8_t *buf, size_t len);

#endif // BT_KERNEL_H
