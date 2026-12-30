// SPDX-License-Identifier: BSD-2-Clause-Patent
// Freestanding SM8550 DWC3 RPMh idle-suspend vote state machine (xo.lvl + SN2 BCM).
//
// Candidate sleep-quiesce path for SM8550 boards: QcomDwc3 holds active APSS RSC DRV
// votes on xo.lvl (3) and SN2 (qnm_aggre1_noc, 2500 MB/s). When USB and DisplayPort
// alt-mode are completely idle (publish finished, no active/pending role, no role
// transition, device XDCI powered off, no in-flight XDCI/diag sleep holds, no xHCI
// host, no DP alt-mode, no active retimer, and not usb-host-only), dropping SN2 with
// the Linux bcm-voter zero-vote encoding (commit=1, valid=0, vote=0 -> 0x40000000u)
// followed by xo.lvl=0 releases QcomDwc3's APSS votes; restoring xo.lvl=3 followed by
// the saved active SN2 vote re-enables them before wake, role transitions, XDCI
// power/reset, retimer, or QMP DP operations.
//
// APSS DRV ordering contract: RPMh aggregates across RSC DRVs/EEs, not across XNU
// drivers sharing the APSS DRV. Board PM hooks MUST call qcom_dwc3_sleep_quiesce()
// only during system sleep after other APSS consumers that depend on xo.lvl/SN2 have
// quiesced, and MUST call qcom_dwc3_sleep_wake() on wake/abort before resuming them.
// Both exported sleep functions (as well as qcom_dwc3_format_diag() and
// qcom_dwc3_usb_host_attached(), which acquire gSleepLock via SleepReadGuard) require
// sleepable thread context (never call from IRQ/spinlock/panic context).
// Return values: 1 = transitioned, 0 = no-op / skipped (busy or already in target state),
// -1 = RPMh error. Physical SM8550 CXSD/DDR sleep residency and USB/DP resume verification
// are pending.
#ifndef QCOM_DWC3_SLEEP_H
#define QCOM_DWC3_SLEEP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_DWC3_RPMH_XO_ACTIVE   3u
#define QCOM_DWC3_RPMH_XO_SLEEP    0u
/* Mainline Linux drivers/interconnect/qcom/bcm-voter.c (tcs_cmd_gen) and
 * include/soc/qcom/tcs.h BCM_TCS_CMD(commit=1, valid=0, vote_x=0, vote_y=0):
 * bit 30 (commit) MUST be 1 and bit 29 (valid) MUST be 0 when releasing a BCM vote. */
#define QCOM_DWC3_BCM_COMMIT_BIT   (1u << 30)
#define QCOM_DWC3_BCM_VALID_BIT    (1u << 29)
#define QCOM_DWC3_BCM_ZERO_VOTE    QCOM_DWC3_BCM_COMMIT_BIT
#define QCOM_DWC3_BCM_HDR_MASK     0xf0000000u
#define QCOM_DWC3_BCM_VOTE_MASK    0x0fffffffu

static inline uint32_t qcom_dwc3_bcm_active_vote(uint32_t vote) {
    if (vote < 1u) vote = 1u;
    if (vote > 0x3fffu) vote = 0x3fffu;
    return QCOM_DWC3_BCM_COMMIT_BIT | QCOM_DWC3_BCM_VALID_BIT | (vote << 14) | vote;
}

static inline bool qcom_dwc3_bcm_cmd_valid_active(uint32_t cmd) {
    if ((cmd & QCOM_DWC3_BCM_HDR_MASK) != (QCOM_DWC3_BCM_COMMIT_BIT | QCOM_DWC3_BCM_VALID_BIT))
        return false;
    return (cmd & QCOM_DWC3_BCM_VOTE_MASK) != 0u;
}

struct qcom_dwc3_rpmh_pair {
    uint32_t address;
    uint32_t value;
};

struct qcom_dwc3_sleep_snapshot {
    int      role_applied;
    int      role_wanted;
    bool     publish_complete;
    bool     core_transitioning;
    bool     host_active;
    bool     device_powered;
    bool     dp_active;
    bool     retimer_active;
    bool     host_only;
    uint32_t active_holds;
};

struct qcom_dwc3_sleep_state {
    uint32_t xo_addr;
    uint32_t sn2_addr;
    uint32_t sn2_active_cmd;
    uint8_t  rails_saved;
    uint8_t  quiesced;
    uint32_t quiesce_count;
    uint32_t wake_count;
    uint32_t skip_busy_count;
    uint32_t restore_fail_count;
    uint32_t quiesce_fail_count;
};

static inline void qcom_dwc3_sleep_init(struct qcom_dwc3_sleep_state *st) {
    if (!st) return;
    st->xo_addr = 0u;
    st->sn2_addr = 0u;
    st->sn2_active_cmd = 0u;
    st->rails_saved = 0u;
    st->quiesced = 0u;
    st->quiesce_count = 0u;
    st->wake_count = 0u;
    st->skip_busy_count = 0u;
    st->restore_fail_count = 0u;
    st->quiesce_fail_count = 0u;
}

/* Re-synchronizes software state to awake after powerRails() actively reprogrammed
 * xo.lvl=3 and SN2=active on hardware, preserving existing telemetry counters. */
static inline void qcom_dwc3_sleep_reset_awake(struct qcom_dwc3_sleep_state *st) {
    if (!st) return;
    st->quiesced = 0u;
}

static inline bool qcom_dwc3_sleep_save_rails(struct qcom_dwc3_sleep_state *st,
                                              uint32_t xo_addr,
                                              uint32_t sn2_addr,
                                              uint32_t sn2_active_cmd) {
    if (!st || !xo_addr || !sn2_addr || xo_addr == sn2_addr || st->quiesced != 0u) return false;
    if (!qcom_dwc3_bcm_cmd_valid_active(sn2_active_cmd)) return false;
    st->xo_addr = xo_addr;
    st->sn2_addr = sn2_addr;
    st->sn2_active_cmd = sn2_active_cmd;
    st->rails_saved = 1u;
    return true;
}

static inline bool qcom_dwc3_sleep_can_quiesce(const struct qcom_dwc3_sleep_state *st,
                                               const struct qcom_dwc3_sleep_snapshot *snap) {
    if (!st || !snap || !st->rails_saved || st->quiesced) return false;
    if (!snap->publish_complete || snap->active_holds != 0u) return false;
    if (snap->role_applied != 0 || snap->role_wanted != 0) return false;
    if (snap->core_transitioning || snap->host_active || snap->device_powered ||
        snap->dp_active || snap->retimer_active || snap->host_only) {
        return false;
    }
    return true;
}

/* Two-phase quiesce: plan emits SN2 zero-vote FIRST, xo.lvl=0 SECOND without mutating
 * quiesced/quiesce_count. Caller MUST invoke either qcom_dwc3_sleep_commit_quiesce() on
 * full hardware completion or qcom_dwc3_sleep_abort_quiesce() on any failure. */
static inline unsigned qcom_dwc3_sleep_plan_quiesce(struct qcom_dwc3_sleep_state *st,
                                                    const struct qcom_dwc3_sleep_snapshot *snap,
                                                    struct qcom_dwc3_rpmh_pair out[2]) {
    if (!st || !snap || !out || !st->rails_saved || st->quiesced) return 0u;
    if (!qcom_dwc3_sleep_can_quiesce(st, snap)) {
        st->skip_busy_count++;
        return 0u;
    }
    out[0].address = st->sn2_addr;
    out[0].value = QCOM_DWC3_BCM_ZERO_VOTE;
    out[1].address = st->xo_addr;
    out[1].value = QCOM_DWC3_RPMH_XO_SLEEP;
    return 2u;
}

static inline void qcom_dwc3_sleep_commit_quiesce(struct qcom_dwc3_sleep_state *st) {
    if (!st || !st->rails_saved || st->quiesced) return;
    st->quiesced = 1u;
    st->quiesce_count++;
}

/* Abort a planned quiesce after RPMh error.
 * If rails_confirmed_awake is true (pre-trigger failure before SN2 fired, or full
 * rollback confirmed completed), quiesced stays 0. Otherwise (indeterminate post-trigger
 * timeout or failed rollback), quiesced is forced to 1 so the next wake idempotently
 * restores both xo.lvl=3 and SN2=active. */
static inline void qcom_dwc3_sleep_abort_quiesce(struct qcom_dwc3_sleep_state *st,
                                                 bool rails_confirmed_awake) {
    if (!st || !st->rails_saved) return;
    st->quiesce_fail_count++;
    st->quiesced = rails_confirmed_awake ? 0u : 1u;
}

/* Two-phase wake: plan emits xo.lvl=3 FIRST, saved SN2 active vote SECOND without mutating
 * quiesced/wake_count. Caller MUST invoke either qcom_dwc3_sleep_commit_wake() on full
 * hardware completion or qcom_dwc3_sleep_mark_restore_failed() on failure. */
static inline unsigned qcom_dwc3_sleep_plan_wake(const struct qcom_dwc3_sleep_state *st,
                                                 struct qcom_dwc3_rpmh_pair out[2]) {
    if (!st || !out || !st->rails_saved || !st->quiesced) return 0u;
    out[0].address = st->xo_addr;
    out[0].value = QCOM_DWC3_RPMH_XO_ACTIVE;
    out[1].address = st->sn2_addr;
    out[1].value = st->sn2_active_cmd;
    return 2u;
}

static inline void qcom_dwc3_sleep_commit_wake(struct qcom_dwc3_sleep_state *st) {
    if (!st || !st->rails_saved || !st->quiesced) return;
    st->quiesced = 0u;
    st->wake_count++;
}

static inline void qcom_dwc3_sleep_mark_restore_failed(struct qcom_dwc3_sleep_state *st) {
    if (!st || !st->rails_saved) return;
    st->quiesced = 1u;
    st->restore_fail_count++;
}

/* Optional board PM entrypoints exported by QcomDwc3.cpp (sleepable thread context only). */
int qcom_dwc3_sleep_quiesce(void);
int qcom_dwc3_sleep_wake(void);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DWC3_SLEEP_H */
