// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan test for QcomDwc3Sleep.h SM8550 RPMh idle-suspend vote state machine
// and two-phase quiesce/timeout/rollback/wake orchestration semantics.
// Build: g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -I.. dwc3_sleep_host.cpp -o dwc3_sleep_host && ./dwc3_sleep_host
#include "QcomDwc3Sleep.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned gChecks = 0u;
#define CHECK(expr)                                                                 \
    do {                                                                            \
        if (!(expr)) {                                                              \
            fprintf(stderr, "dwc3_sleep_host: FAIL at line %d: %s\n", __LINE__, #expr); \
            abort();                                                                \
        }                                                                           \
        ++gChecks;                                                                  \
    } while (0)

static qcom_dwc3_sleep_snapshot makeIdleSnap() {
    qcom_dwc3_sleep_snapshot s = {};
    s.role_applied = 0;
    s.role_wanted = 0;
    s.publish_complete = true;
    s.core_transitioning = false;
    s.host_active = false;
    s.device_powered = false;
    s.dp_active = false;
    s.retimer_active = false;
    s.host_only = false;
    s.active_holds = 0u;
    return s;
}

int main(void) {
    // 1. BCM vote encoding invariants (Linux drivers/interconnect/qcom/bcm-voter.c / include/soc/qcom/tcs.h):
    // Zero-vote MUST have commit=1 (bit 30), valid=0 (bit 29 == 0), bits 31 & 28 == 0, vote == 0 -> 0x40000000u.
    CHECK(QCOM_DWC3_BCM_ZERO_VOTE == 0x40000000u);
    CHECK((QCOM_DWC3_BCM_ZERO_VOTE & (1u << 30)) != 0u);
    CHECK((QCOM_DWC3_BCM_ZERO_VOTE & (1u << 29)) == 0u);
    CHECK((QCOM_DWC3_BCM_ZERO_VOTE & 0xbfffffffu) == 0u);

    // Active vote clamping [1..0x3fff] and bit layout
    const uint32_t v0 = qcom_dwc3_bcm_active_vote(0u);
    CHECK(v0 == ((1u << 30) | (1u << 29) | (1u << 14) | 1u));
    CHECK(qcom_dwc3_bcm_cmd_valid_active(v0));
    const uint32_t v_mid = qcom_dwc3_bcm_active_vote(0x400u);
    CHECK(v_mid == ((1u << 30) | (1u << 29) | (0x400u << 14) | 0x400u));
    CHECK(qcom_dwc3_bcm_cmd_valid_active(v_mid));
    const uint32_t v_max = qcom_dwc3_bcm_active_vote(0xffffu);
    CHECK(v_max == ((1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu));
    CHECK(qcom_dwc3_bcm_cmd_valid_active(v_max));

    // Strict active command validator rejects zero-vote, valid=1 with vote=0 (0x60000000u), and stray bits 31/28
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0u));
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0x40000000u));
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0x60000000u));
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0x60000000u | 0x80000000u | 1u));
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0x60000000u | 0x10000000u | 1u));
    CHECK(!qcom_dwc3_bcm_cmd_valid_active(0x20000001u));

    // 2. NULL pointer safety across all entrypoints
    qcom_dwc3_sleep_state st;
    qcom_dwc3_sleep_init(nullptr);
    qcom_dwc3_sleep_init(&st);
    qcom_dwc3_sleep_reset_awake(nullptr);
    qcom_dwc3_rpmh_pair pairs[2] = {};
    const qcom_dwc3_sleep_snapshot idle = makeIdleSnap();
    CHECK(!qcom_dwc3_sleep_save_rails(nullptr, 0x30010u, 0x30020u, v_mid));
    CHECK(!qcom_dwc3_sleep_can_quiesce(nullptr, &idle));
    CHECK(!qcom_dwc3_sleep_can_quiesce(&st, nullptr));
    CHECK(qcom_dwc3_sleep_plan_quiesce(nullptr, &idle, pairs) == 0u);
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, nullptr, pairs) == 0u);
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, nullptr) == 0u);
    CHECK(qcom_dwc3_sleep_plan_wake(nullptr, pairs) == 0u);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, nullptr) == 0u);
    qcom_dwc3_sleep_commit_quiesce(nullptr);
    qcom_dwc3_sleep_abort_quiesce(nullptr, true);
    qcom_dwc3_sleep_commit_wake(nullptr);
    qcom_dwc3_sleep_mark_restore_failed(nullptr);

    // 3. Uninitialized state refuses invalid rail saves (including xo_addr == sn2_addr) and emits no writes
    CHECK(st.rails_saved == 0u && st.quiesced == 0u);
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 0u);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 0u);
    qcom_dwc3_sleep_commit_quiesce(&st);
    qcom_dwc3_sleep_abort_quiesce(&st, false);
    qcom_dwc3_sleep_commit_wake(&st);
    qcom_dwc3_sleep_mark_restore_failed(&st);
    CHECK(st.quiesced == 0u && st.quiesce_count == 0u && st.wake_count == 0u &&
          st.quiesce_fail_count == 0u && st.restore_fail_count == 0u);
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0u, 0x30020u, v_mid));
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0x30010u, 0u, v_mid));
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0x30010u, 0x30010u, v_mid));
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0x30010u, 0x30020u, QCOM_DWC3_BCM_ZERO_VOTE));
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0x30010u, 0x30020u, 0x60000000u));
    CHECK(!qcom_dwc3_sleep_save_rails(&st, 0x30010u, 0x30020u, 0xe0000001u));

    // 4. Valid rail save
    const uint32_t kXoAddr = 0x30010u;
    const uint32_t kSn2Addr = 0x30020u;
    CHECK(qcom_dwc3_sleep_save_rails(&st, kXoAddr, kSn2Addr, v_mid));
    CHECK(st.rails_saved == 1u && st.quiesced == 0u);

    // 5. Every active/busy/pre-publish/active-hold/invalid-role condition MUST block quiesce & increment skip_busy_count
    {
        qcom_dwc3_sleep_snapshot s;
        s = makeIdleSnap(); s.publish_complete = false;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.active_holds = 1u;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = 1; s.role_wanted = 1;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = 2; s.role_wanted = 2;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = 0; s.role_wanted = 1;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = 1; s.role_wanted = 0;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = 2; s.role_wanted = 0;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.role_applied = -1; s.role_wanted = 0;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.core_transitioning = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.host_active = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.device_powered = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.dp_active = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.retimer_active = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        s = makeIdleSnap(); s.host_only = true;
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &s, pairs) == 0u);
        CHECK(st.skip_busy_count == 14u && st.quiesced == 0u && st.quiesce_count == 0u);
    }

    // 6. Two-phase quiesce: plan does NOT mutate quiesced or quiesce_count until commit
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 2u);
    CHECK(pairs[0].address == kSn2Addr && pairs[0].value == 0x40000000u);
    CHECK(pairs[1].address == kXoAddr  && pairs[1].value == 0u);
    CHECK(st.quiesced == 0u && st.quiesce_count == 0u);

    // 6a. Abort with rails confirmed awake (pre-trigger fail or full rollback confirmed OK):
    qcom_dwc3_sleep_abort_quiesce(&st, true);
    CHECK(st.quiesced == 0u && st.quiesce_count == 0u && st.quiesce_fail_count == 1u);

    // 6b. Abort with indeterminate timeout / failed rollback: MUST force quiesced=1 so next wake restores BOTH!
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 2u);
    qcom_dwc3_sleep_abort_quiesce(&st, false);
    CHECK(st.quiesced == 1u && st.quiesce_count == 0u && st.quiesce_fail_count == 2u);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 2u);
    CHECK(pairs[0].address == kXoAddr  && pairs[0].value == 3u);
    CHECK(pairs[1].address == kSn2Addr && pairs[1].value == v_mid);
    qcom_dwc3_sleep_commit_wake(&st);
    CHECK(st.quiesced == 0u && st.wake_count == 1u);

    // 7. Duplicate commit guards + save_rails rejected while quiesced + reset_awake re-entry path
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 2u);
    qcom_dwc3_sleep_commit_quiesce(&st);
    qcom_dwc3_sleep_commit_quiesce(&st); // duplicate commit MUST NOT double-count!
    CHECK(st.quiesced == 1u && st.quiesce_count == 1u);
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 0u);
    CHECK(st.quiesce_count == 1u && st.skip_busy_count == 14u);
    CHECK(!qcom_dwc3_sleep_save_rails(&st, kXoAddr, kSn2Addr, v_max));

    // Simulate powerRails() re-entry while quiesced: reset_awake then save_rails preserves counters
    qcom_dwc3_sleep_reset_awake(&st);
    CHECK(st.quiesced == 0u);
    CHECK(qcom_dwc3_sleep_save_rails(&st, kXoAddr, kSn2Addr, v_mid));
    CHECK(st.quiesce_count == 1u && st.wake_count == 1u);

    // 8. Wake failure leaves quiesced=1 and does NOT inflate wake_count; retry succeeds cleanly; duplicate wake ignored
    CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 2u);
    qcom_dwc3_sleep_commit_quiesce(&st);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 2u);
    CHECK(st.quiesced == 1u && st.wake_count == 1u);
    qcom_dwc3_sleep_mark_restore_failed(&st);
    CHECK(st.quiesced == 1u && st.wake_count == 1u && st.restore_fail_count == 1u);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 2u);
    qcom_dwc3_sleep_commit_wake(&st);
    qcom_dwc3_sleep_commit_wake(&st); // duplicate commit MUST NOT double-count!
    CHECK(st.quiesced == 0u && st.wake_count == 2u && st.restore_fail_count == 1u);
    CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 0u);
    CHECK(st.wake_count == 2u);

    // 9. 35 repeated lid-sleep/wake cycles stay strictly balanced (1 commit = 1 count)
    for (unsigned cycle = 0; cycle < 35; ++cycle) {
        CHECK(qcom_dwc3_sleep_plan_quiesce(&st, &idle, pairs) == 2u);
        CHECK(pairs[0].address == kSn2Addr && pairs[0].value == 0x40000000u);
        CHECK(pairs[1].address == kXoAddr  && pairs[1].value == 0u);
        qcom_dwc3_sleep_commit_quiesce(&st);
        CHECK(qcom_dwc3_sleep_plan_wake(&st, pairs) == 2u);
        CHECK(pairs[0].address == kXoAddr  && pairs[0].value == 3u);
        CHECK(pairs[1].address == kSn2Addr && pairs[1].value == v_mid);
        qcom_dwc3_sleep_commit_wake(&st);
    }
    CHECK(st.quiesce_count == 37u && st.wake_count == 37u && st.quiesced == 0u);
    CHECK(st.restore_fail_count == 1u && st.quiesce_fail_count == 2u);

    // 10. Re-saving rails while awake succeeds without wiping counters
    CHECK(qcom_dwc3_sleep_save_rails(&st, kXoAddr, kSn2Addr, v_max));
    CHECK(st.quiesce_count == 37u && st.wake_count == 37u && st.sn2_active_cmd == v_max);

    printf("dwc3_sleep_host: PASS (%u checks)\n", gChecks);
    return 0;
}
