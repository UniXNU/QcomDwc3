/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Clean-room USB Type-C role, orientation, SuperSpeed self-recovery, DisplayPort Alt-Mode lane protection,
 * clock-mux sequencing and platform sleep/wake state machine for SM8550 DWC3 + PS5169 + QMP combo PHY.
 * Pure freestanding C11/C++17 (-mgeneral-regs-only safe, zero floating-point/SIMD, zero IOKit dependencies). */
#ifndef QCOM_USB_POLICY_H
#define QCOM_USB_POLICY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum QusbRole {
    QUSB_ROLE_NONE = 0,
    QUSB_ROLE_DEVICE = 1,
    QUSB_ROLE_HOST = 2
};

enum QusbRoleMode {
    QUSB_MODE_AUTO = -1,
    QUSB_MODE_NONE = 0,
    QUSB_MODE_DEVICE = 1,
    QUSB_MODE_HOST = 2
};

enum QusbPhyOp {
    QUSB_PHY_KEEP = 0,
    QUSB_PHY_REINIT_SS = 1,
    QUSB_PHY_HOLD_DP_ALT_UTMI = 2
};

/* SM8550 GCC / QSCRATCH / DWC3 / xHCI hardware register bit masks. */
enum : uint32_t {
    QUSB_GCC_PIPE_SRC_MASK = 3u,
    QUSB_GCC_PIPE_SRC_PHY = 0u,
    QUSB_GCC_PIPE_SRC_XO = 2u,
    QUSB_QSCRATCH_UTMI_SEL = (1u << 0) | (1u << 3),
    QUSB_QSCRATCH_CLK_DIS = 1u << 8,
    QUSB_PIPECTL_SUSPHY = 1u << 17,
    QUSB_PIPECTL_PHY_SOFTRST = 1u << 31,
    QUSB_XHCI_STS_HCH = 1u << 0,
    QUSB_XHCI_STS_HSE = 1u << 2,
    QUSB_XHCI_STS_HCE = 1u << 12
};

struct QusbPolicyState {
    int role_mode;
    uint8_t ss_active;
    uint8_t utmi_selected;
    uint8_t applied_reverse;
    uint8_t ss_ever_up;
    uint8_t dp_alt_utmi_hold;
    uint8_t sleeping;
    uint8_t sleep_reverse;
    uint8_t wake_rebounce;
    uint32_t sleep_generation;
    uint32_t orientation_flips;
    uint32_t ss_reinits;
    uint32_t ss_recoveries;
    uint32_t ss_fallbacks;
    uint32_t core_resyncs;
    uint32_t altmode_holds;
    uint32_t sleep_entries;
    uint32_t wake_resumes;
    uint32_t wake_rebounces;
};

struct QusbPhyPlan {
    int phy_op;
    uint8_t target_reverse;
    uint8_t need_utmi_mux;
    uint8_t need_pipe_mux;
    uint8_t force_core_reset;
};

struct QusbPhyCommit {
    uint8_t select_utmi;
    uint8_t select_pipe;
    uint8_t force_core_reset;
};

struct QusbDiagSnapshot {
    int32_t stage;
    int applied_role;
    int wanted_role;
    int core_role;
    int role_mode;
    uint8_t ss_active;
    uint8_t dp_alt_utmi_hold;
    uint8_t applied_reverse;
    uint8_t ucsi_state;
    uint8_t ucsi_connected;
    uint8_t ucsi_partner;
    uint8_t ucsi_usb;
    uint8_t ucsi_alt_mode;
    uint8_t ucsi_pwr_opmode;
    uint8_t ucsi_pwr_direction;
    uint32_t ucsi_generation;
    uint32_t orientation_flips;
    uint32_t ss_reinits;
    uint32_t ss_recoveries;
    uint32_t ss_fallbacks;
    uint32_t core_resyncs;
    uint32_t altmode_holds;
    uint32_t xhci_devices;
    uint32_t xhci_last_vid_pid;
    uint32_t sleep_entries;
    uint32_t wake_resumes;
    uint32_t wake_rebounces;
};

static inline void qusb_policy_init(struct QusbPolicyState *p) {
    if (!p) return;
    const uint8_t *end = (const uint8_t *)p + sizeof(*p);
    for (uint8_t *at = (uint8_t *)p; at < end; ++at) *at = 0;
    p->role_mode = QUSB_MODE_AUTO;
}

static inline int qusb_mode_valid(int mode) {
    return mode >= QUSB_MODE_AUTO && mode <= QUSB_MODE_HOST;
}

static inline void qusb_policy_record_boot_phy(struct QusbPolicyState *p, int ss_ok, uint32_t reverse) {
    if (!p) return;
    p->applied_reverse = (uint8_t)(reverse & 1u);
    if (ss_ok) {
        p->ss_active = 1;
        p->utmi_selected = 0;
        p->ss_ever_up = 1;
    } else {
        p->ss_active = 0;
        p->utmi_selected = 1;
        p->ss_fallbacks++;
    }
}

/* Resolve target USB role from boot override, runtime sysctl override, UCSI partner state, or charger VBUS fallback.
 * - DFP (1): requires UCSI USB partner flag so wall chargers (usb=0) stay in QUSB_ROLE_NONE while Mac/PC hosts enter DEVICE.
 * - UFP (2) / Powered Cable + UFP (4): enters HOST whenever USB or Alternate Mode (DisplayPort dock/monitor with USB 2.0 hub/HID)
 *   is flagged, while pure MiPPS wall-charger SET_UOR swaps (usb=0, alt_mode=0) remain in QUSB_ROLE_NONE. */
static inline int qusb_resolve_role(const struct QusbPolicyState *p, int force_host_boot, int vbus_on,
                                    int ucsi_valid, int ucsi_connected, int ucsi_partner,
                                    int ucsi_usb, int ucsi_alt_mode) {
    if (force_host_boot) return QUSB_ROLE_HOST;
    if (p && p->role_mode != QUSB_MODE_AUTO) return p->role_mode;
    if (ucsi_valid) {
        if (!ucsi_connected) return QUSB_ROLE_NONE;
        if (ucsi_partner == 1) return ucsi_usb ? QUSB_ROLE_DEVICE : QUSB_ROLE_NONE;
        if (ucsi_partner == 2 || ucsi_partner == 4) return (ucsi_usb || ucsi_alt_mode) ? QUSB_ROLE_HOST : QUSB_ROLE_NONE;
        if (ucsi_partner == 6) return ucsi_usb ? QUSB_ROLE_HOST : QUSB_ROLE_NONE;
        return QUSB_ROLE_NONE;
    }
    return vbus_on > 0 ? QUSB_ROLE_DEVICE : QUSB_ROLE_NONE;
}

/* When a Type-C partner enters 4-lane DisplayPort Alternate Mode (alt_mode=1, usb=0) in automatic mode, all four high-speed
 * lanes belong to DP; PS5169 and QMP must not be overwritten with USB3-only mode, while eUSB2 (UTMI) continues serving USB 2.0. */
static inline int qusb_wants_superspeed(const struct QusbPolicyState *p, int ucsi_valid, int ucsi_connected,
                                        int ucsi_usb, int ucsi_alt_mode) {
    if ((!p || p->role_mode == QUSB_MODE_AUTO) && ucsi_valid && ucsi_connected && ucsi_alt_mode && !ucsi_usb) return 0;
    return 1;
}

static inline struct QusbPhyPlan qusb_plan_enter_role(const struct QusbPolicyState *p, int target_role,
                                                      uint32_t gpio_reverse, int ucsi_valid, int ucsi_connected,
                                                      int ucsi_usb, int ucsi_alt_mode) {
    struct QusbPhyPlan plan = {QUSB_PHY_KEEP, 0, 0, 0, 0};
    if (!p || target_role == QUSB_ROLE_NONE) return plan;
    const uint8_t rev = (uint8_t)(gpio_reverse & 1u);
    plan.target_reverse = rev;
    if (!qusb_wants_superspeed(p, ucsi_valid, ucsi_connected, ucsi_usb, ucsi_alt_mode)) {
        plan.phy_op = QUSB_PHY_HOLD_DP_ALT_UTMI;
        plan.need_utmi_mux = p->utmi_selected ? 0 : 1;
        plan.force_core_reset = (p->ss_active || plan.need_utmi_mux) ? 1 : 0;
        return plan;
    }
    if (!p->ss_active || p->dp_alt_utmi_hold || rev != p->applied_reverse) {
        plan.phy_op = QUSB_PHY_REINIT_SS;
        plan.force_core_reset = 1;
        return plan;
    }
    if (p->utmi_selected) {
        plan.need_pipe_mux = 1;
        plan.force_core_reset = 1;
    }
    return plan;
}

static inline struct QusbPhyCommit qusb_commit_phy_result(struct QusbPolicyState *p, const struct QusbPhyPlan *plan,
                                                          int ss_init_ok, int same_core_role) {
    struct QusbPhyCommit out = {0, 0, 0};
    if (!p || !plan) return out;
    if (plan->phy_op == QUSB_PHY_HOLD_DP_ALT_UTMI) {
        p->ss_active = 0;
        p->dp_alt_utmi_hold = 1;
        p->altmode_holds++;
        if (!p->utmi_selected) {
            out.select_utmi = 1;
            p->utmi_selected = 1;
        }
        out.force_core_reset = plan->force_core_reset;
    } else if (plan->phy_op == QUSB_PHY_REINIT_SS) {
        const uint8_t was_ss = p->ss_active;
        p->ss_reinits++;
        if (plan->target_reverse != p->applied_reverse) p->orientation_flips++;
        p->dp_alt_utmi_hold = 0;
        if (ss_init_ok) {
            if (!was_ss) p->ss_recoveries++;
            p->ss_active = 1;
            p->ss_ever_up = 1;
            p->applied_reverse = plan->target_reverse;
            if (p->utmi_selected) {
                out.select_pipe = 1;
                p->utmi_selected = 0;
            }
        } else {
            p->ss_active = 0;
            p->ss_fallbacks++;
            if (!p->utmi_selected) {
                out.select_utmi = 1;
                p->utmi_selected = 1;
            }
        }
        out.force_core_reset = 1;
    } else if (plan->need_pipe_mux) {
        out.select_pipe = 1;
        p->utmi_selected = 0;
        out.force_core_reset = 1;
    }
    if (out.force_core_reset && same_core_role) p->core_resyncs++;
    return out;
}

/* Glitch-free 3-write QSCRATCH_GENERAL_CFG (+0x08) clock mux transition between QMP PIPE3 (utmi=0) and eUSB2 UTMI (utmi=1). */
static inline void qusb_qscratch_clock_steps(uint32_t general_cfg, int utmi, uint32_t steps[3]) {
    steps[0] = general_cfg | QUSB_QSCRATCH_CLK_DIS;
    steps[1] = utmi ? (steps[0] | QUSB_QSCRATCH_UTMI_SEL) : (steps[0] & ~QUSB_QSCRATCH_UTMI_SEL);
    steps[2] = steps[1] & ~QUSB_QSCRATCH_CLK_DIS;
}

static inline void qusb_policy_sleep_enter(struct QusbPolicyState *p, uint32_t ucsi_generation) {
    if (!p) return;
    p->sleeping = 1;
    p->sleep_reverse = p->applied_reverse;
    p->sleep_generation = ucsi_generation;
    p->sleep_entries++;
}

/* Evaluates post-wake recovery when the role stayed non-none across sleep:
 * triggers a clean role/PHY rebounce if the Type-C plug orientation flipped while asleep,
 * if UCSI recorded a disconnect/reconnect generation bump while asleep, or if xHCI latched HSE/HCE. */
static inline int qusb_policy_wake_check(struct QusbPolicyState *p, int applied_role, int target_role,
                                         uint32_t live_reverse, uint32_t live_generation,
                                         int wants_ss, uint32_t xhci_usbsts) {
    if (!p) return 0;
    p->sleeping = 0;
    p->wake_resumes++;
    if (applied_role == QUSB_ROLE_NONE || applied_role != target_role) return 0;
    const int flipped_asleep = wants_ss && ((uint8_t)(live_reverse & 1u) != p->applied_reverse);
    const int reconnected_asleep = live_generation != p->sleep_generation;
    const int xhci_fault = (applied_role == QUSB_ROLE_HOST) &&
                           ((xhci_usbsts & (QUSB_XHCI_STS_HSE | QUSB_XHCI_STS_HCE)) != 0u);
    if (flipped_asleep || reconnected_asleep || xhci_fault) {
        p->wake_rebounce = 1;
        p->wake_rebounces++;
        return 1;
    }
    return 0;
}

/* Minimal freestanding formatter helpers (avoiding libc float/locale bloat in kernel/freestanding builds). */
static inline unsigned qusb_append_str(char *buf, unsigned pos, unsigned cap, const char *s) {
    if (!buf || !cap || !s) return pos;
    while (*s && pos + 1 < cap) buf[pos++] = *s++;
    buf[pos < cap ? pos : cap - 1] = '\0';
    return pos;
}

static inline unsigned qusb_append_u32(char *buf, unsigned pos, unsigned cap, uint32_t v) {
    char tmp[12];
    unsigned n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v);
    while (n && pos + 1 < cap) buf[pos++] = tmp[--n];
    if (buf && cap) buf[pos < cap ? pos : cap - 1] = '\0';
    return pos;
}

static inline unsigned qusb_append_i32(char *buf, unsigned pos, unsigned cap, int32_t v) {
    if (v < 0) {
        if (pos + 1 < cap) buf[pos++] = '-';
        const uint32_t mag = (uint32_t)(-(v + 1)) + 1u;
        return qusb_append_u32(buf, pos, cap, mag);
    }
    return qusb_append_u32(buf, pos, cap, (uint32_t)v);
}

static inline unsigned qusb_append_hex16(char *buf, unsigned pos, unsigned cap, uint16_t v) {
    static const char hex[] = "0123456789abcdef";
    for (int shift = 12; shift >= 0; shift -= 4) {
        if (pos + 1 < cap) buf[pos++] = hex[(v >> shift) & 0xfu];
    }
    if (buf && cap) buf[pos < cap ? pos : cap - 1] = '\0';
    return pos;
}

static inline const char *qusb_role_name(int role) {
    switch (role) {
    case QUSB_ROLE_DEVICE: return "device";
    case QUSB_ROLE_HOST: return "host";
    default: return "none";
    }
}

static inline const char *qusb_mode_name(int mode) {
    switch (mode) {
    case QUSB_MODE_AUTO: return "auto";
    case QUSB_MODE_NONE: return "off";
    case QUSB_MODE_DEVICE: return "device";
    case QUSB_MODE_HOST: return "host";
    default: return "invalid";
    }
}

static inline const char *qusb_partner_name(uint8_t connected, uint8_t partner) {
    if (!connected) return "none";
    switch (partner) {
    case 1: return "dfp";
    case 2: return "ufp";
    case 3: return "cable";
    case 4: return "cable-ufp";
    case 5: return "debug";
    case 6: return "audio";
    default: return "other";
    }
}

static inline unsigned qusb_format_diag(const struct QusbDiagSnapshot *s, char *buf, unsigned cap) {
    if (!s || !buf || cap < 2) return 0;
    buf[0] = '\0';
    unsigned p = 0;
    p = qusb_append_str(buf, p, cap, "st=");
    p = qusb_append_i32(buf, p, cap, s->stage);
    p = qusb_append_str(buf, p, cap, " role=");
    p = qusb_append_str(buf, p, cap, qusb_role_name(s->applied_role));
    p = qusb_append_str(buf, p, cap, "(");
    p = qusb_append_str(buf, p, cap, qusb_mode_name(s->role_mode));
    p = qusb_append_str(buf, p, cap, ") spd=");
    p = qusb_append_str(buf, p, cap, s->ss_active ? "ss-10g" : (s->dp_alt_utmi_hold ? "dp4-hs" : "hs-480m"));
    p = qusb_append_str(buf, p, cap, " rev=");
    p = qusb_append_u32(buf, p, cap, s->applied_reverse);
    p = qusb_append_str(buf, p, cap, " flips=");
    p = qusb_append_u32(buf, p, cap, s->orientation_flips);
    p = qusb_append_str(buf, p, cap, " reinit=");
    p = qusb_append_u32(buf, p, cap, s->ss_reinits);
    p = qusb_append_str(buf, p, cap, " rec=");
    p = qusb_append_u32(buf, p, cap, s->ss_recoveries);
    p = qusb_append_str(buf, p, cap, " fb=");
    p = qusb_append_u32(buf, p, cap, s->ss_fallbacks);
    p = qusb_append_str(buf, p, cap, " resync=");
    p = qusb_append_u32(buf, p, cap, s->core_resyncs);
    p = qusb_append_str(buf, p, cap, " ucsi=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_state);
    p = qusb_append_str(buf, p, cap, "/");
    p = qusb_append_str(buf, p, cap, qusb_partner_name(s->ucsi_connected, s->ucsi_partner));
    p = qusb_append_str(buf, p, cap, " usb=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_usb);
    p = qusb_append_str(buf, p, cap, " alt=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_alt_mode);
    p = qusb_append_str(buf, p, cap, " op=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_pwr_opmode);
    p = qusb_append_str(buf, p, cap, " dir=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_pwr_direction);
    p = qusb_append_str(buf, p, cap, " gen=");
    p = qusb_append_u32(buf, p, cap, s->ucsi_generation);
    p = qusb_append_str(buf, p, cap, " hold=");
    p = qusb_append_u32(buf, p, cap, s->altmode_holds);
    p = qusb_append_str(buf, p, cap, " dev=");
    p = qusb_append_u32(buf, p, cap, s->xhci_devices);
    p = qusb_append_str(buf, p, cap, " last=");
    p = qusb_append_hex16(buf, p, cap, (uint16_t)(s->xhci_last_vid_pid >> 16));
    p = qusb_append_str(buf, p, cap, ":");
    p = qusb_append_hex16(buf, p, cap, (uint16_t)(s->xhci_last_vid_pid & 0xffffu));
    p = qusb_append_str(buf, p, cap, " slp=");
    p = qusb_append_u32(buf, p, cap, s->sleep_entries);
    p = qusb_append_str(buf, p, cap, "/");
    p = qusb_append_u32(buf, p, cap, s->wake_resumes);
    p = qusb_append_str(buf, p, cap, "/");
    p = qusb_append_u32(buf, p, cap, s->wake_rebounces);
    return p;
}

#ifdef __cplusplus
}
#endif

#endif
