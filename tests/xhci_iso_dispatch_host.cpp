// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit test for QcomDwc3 xHCI IR2 isochronous filter/action drain
// (modeled on the macOS 26C5035r AppleUSBXHCI binary contract), single-segment
// event-ring bounds/wraparound validation, and DiagGate concurrency.
// Build: clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -pthread -I.. xhci_iso_dispatch_host.cpp && ./a.out
#include "QcomDwc3XhciHelpers.h"
#include <assert.h>
#include <atomic>
#include <chrono>
#include <mutex>
#include <stdio.h>
#include <stdlib.h>
#include <thread>
#include <vector>

namespace {

constexpr uint64_t kRingBase = 0x100000000ull;
constexpr uint32_t kRingLen = 64u;
constexpr uint64_t kEhbBit = 0x8ull;

template <typename Pred>
bool waitWithTimeoutMs(Pred &&pred, int timeoutMs = 2000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

// Faithful model of macOS 26C5035r AppleUSBXHCI IR2 filter/action contract:
// - Hardware sets ERDP.EHB (bit 3) and IMAN.IP (bit 0) whenever pendingEvents > 0.
// - isochronousFilterInterrupt(source):
//     * Returns true ONLY when controllerUnavailable (isInactive() || _controllerState != 1).
//     * Otherwise clears IMAN.IP, checks ERDP.EHB; if 0 returns false immediately.
//     * Otherwise dequeues up to batchPerFilter events (advancing ERDP, clearing EHB if drained),
//       sets isoFlags bit 0 (scavenge) and optionally bit 1 (deferred if deadlineHit),
//       and ALWAYS returns false (since ml_at_interrupt_context() == 0 on workloop thread).
// - isochronousInterrupt(source, count):
//     * Ignores count.
//     * If isoFlags & 2 (deferred): clears bit 1 and processes deferred events (advancing ERDP).
//     * If isoFlags & 1 (scavenge): clears bit 0 and delivers queuedForScavenge completions.
//     * If isoFlags == 0: fast no-op.
struct FakeIsoRing {
    uint64_t erdp = kRingBase;
    uint32_t pendingEvents = 0u;
    uint32_t batchPerFilter = 64u;
    uint32_t isoFlags = 0u;  // bit 0 = scavenge, bit 1 = deferred
    uint32_t filterCalls = 0u;
    uint32_t actionCalls = 0u;
    uint32_t actionScavenges = 0u;
    uint32_t completedEvents = 0u;
    uint32_t queuedForScavenge = 0u;
    std::vector<int> actionCounts;
    bool regsActive = true;
    bool controllerUnavailable = false;
    bool imanPending = false;
    bool stickImanHigh = false;
    bool stickEhbHigh = false;
    bool injectRaceFullWrapInFilter = false;
    bool simulateDeadlineDeferOnce = false;
    uint32_t uncommittedErdpEvents = 0u;
    uint32_t deferredEventsInAction = 0u;
    uint32_t deactivateBeforePass = 0u;
    uint32_t deactivateAfterFilter = 0u;
    uint32_t deactivateAfterAction = 0u;
    uint32_t mmioReadsAfterInactive = 0u;
    uint32_t regsActiveChecks = 0u;

    void postEvents(uint32_t count) {
        pendingEvents += count;
        if (pendingEvents > 0u) {
            erdp |= kEhbBit;
            imanPending = true;
        }
    }

    void advanceErdp(uint32_t count) {
        const uint64_t curIdx = ((erdp & ~15ull) - kRingBase) / 16ull;
        const uint64_t nextIdx = (curIdx + count) % kRingLen;
        erdp = (kRingBase + nextIdx * 16ull) | (erdp & 15ull);
    }

    bool checkRegsActive() {
        ++regsActiveChecks;
        if (deactivateBeforePass && regsActiveChecks == deactivateBeforePass) {
            regsActive = false;
        }
        return regsActive;
    }

    QcomDwc3IsoFilterStatus filterChecked() {
        if (!regsActive) return QcomDwc3IsoFilterStatus::kSkipped;
        return filter() ? QcomDwc3IsoFilterStatus::kUnavailable : QcomDwc3IsoFilterStatus::kActive;
    }

    bool filter() {
        ++filterCalls;
        if (deactivateAfterFilter && filterCalls == deactivateAfterFilter) {
            regsActive = false;
            return false;
        }
        if (controllerUnavailable) {
            return true;  // 26C5035r returns true ONLY when unavailable
        }
        // Simulate hardware posting an exact full-ring burst in the nanosecond race
        // between pre-filter ERDP snapshot and isochronousFilterInterrupt() entry.
        if (injectRaceFullWrapInFilter) {
            injectRaceFullWrapInFilter = false;
            postEvents(kRingLen);
        }

        // Clear IMAN.IP (clearInterruptPending) upon filter entry
        if (!stickImanHigh) imanPending = false;

        // Check ERDP.EHB (isEventPending)
        if ((erdp & kEhbBit) == 0ull) {
            return false;
        }
        if (pendingEvents == 0u) {
            if (!stickEhbHigh) erdp &= ~kEhbBit;
            return false;
        }
        const uint32_t take = pendingEvents < batchPerFilter ? pendingEvents : batchPerFilter;
        pendingEvents -= take;
        queuedForScavenge += take;
        isoFlags |= 1u;  // bit 0: scavenge
        if (simulateDeadlineDeferOnce && pendingEvents > 0u) {
            // Mirrors AppleUSBXHCIInterrupter::getNextEventInternal() when the 10 ms filter
            // deadline expires before emptying the ring: ERDP is not written yet (EHB stays 1),
            // and _isoFlags bit 1 (deferred) is set for isochronousInterrupt() to re-enter filter().
            simulateDeadlineDeferOnce = false;
            uncommittedErdpEvents += take;
            isoFlags |= 2u;
            erdp |= kEhbBit;
            return false;
        }
        advanceErdp(take + uncommittedErdpEvents);
        uncommittedErdpEvents = 0u;
        if (deferredEventsInAction > 0u) {
            isoFlags |= 2u;  // bit 1: deferred
        }
        if (pendingEvents == 0u && !stickEhbHigh) {
            erdp &= ~kEhbBit;
        } else {
            erdp |= kEhbBit;
            imanPending = true;
        }
        return false;  // 26C5035r ALWAYS returns false on active path
    }

    void action(int count) {
        ++actionCalls;
        actionCounts.push_back(count);
        if (controllerUnavailable) return;
        if (isoFlags & 2u) {
            isoFlags &= ~2u;
            if (deferredEventsInAction > 0u) {
                const uint32_t take = deferredEventsInAction;
                deferredEventsInAction = 0u;
                advanceErdp(take);
                queuedForScavenge += take;
                isoFlags |= 1u;
            } else if (pendingEvents > 0u) {
                // Real 26C5035r deferred path: isochronousInterrupt clears bit 1 and
                // invokes this->isochronousFilterInterrupt(source) recursively.
                (void)filter();
            }
        }
        if (isoFlags & 1u) {
            isoFlags &= ~1u;
            completedEvents += queuedForScavenge;
            queuedForScavenge = 0u;
            ++actionScavenges;
        }
        if (deactivateAfterAction && actionCalls == deactivateAfterAction) {
            regsActive = false;
        }
    }

    uint64_t readErdp() {
        if (!regsActive) ++mmioReadsAfterInactive;
        return erdp;
    }

    bool readImanPending() {
        if (!regsActive) ++mmioReadsAfterInactive;
        return imanPending;
    }
};

void testIsoDrainIdleAndUnavailable() {
    // Idle active controller: 1 filter call (returns false), 1 fast no-op action(0),
    // anyMoved=false, anyWork=false, controllerUnavailable=false -> timer relaxes to 4ms.
    FakeIsoRing idle;
    const auto res = qcom_dwc3_drain_iso_ring(
        idle.erdp,
        [&]() { return idle.filterChecked(); },
        [&](int c) { idle.action(c); return true; },
        [&]() { return idle.readErdp(); },
        [&]() { return idle.readImanPending(); },
        [&]() { return idle.checkRegsActive(); });
    assert(!res.anyMoved);
    assert(!res.anyWork);
    assert(res.regsActive);
    assert(!res.controllerUnavailable);
    assert(res.filterConfirmedActive);
    assert(qcom_dwc3_allow_dma_diag(true, res));
    assert(res.passes == 0u);
    assert(idle.filterCalls == 1u);
    assert(idle.actionCalls == 1u);
    assert(idle.actionCounts[0] == 0);
    assert(idle.actionScavenges == 0u);
    assert(idle.completedEvents == 0u);

    // Controller unavailable (isInactive() || _controllerState != 1):
    // filter() returns kUnavailable -> abort immediately, 0 action calls, anyWork=false, DMA disallowed.
    FakeIsoRing unavail;
    unavail.controllerUnavailable = true;
    unavail.postEvents(4u);
    const auto ru = qcom_dwc3_drain_iso_ring(
        unavail.erdp,
        [&]() { return unavail.filterChecked(); },
        [&](int c) { unavail.action(c); return true; },
        [&]() { return unavail.readErdp(); },
        [&]() { return unavail.readImanPending(); },
        [&]() { return unavail.checkRegsActive(); });
    assert(!ru.anyMoved);
    assert(!ru.anyWork);
    assert(ru.regsActive);
    assert(ru.controllerUnavailable);
    assert(!ru.filterConfirmedActive);
    assert(!qcom_dwc3_allow_dma_diag(true, ru));
    assert(ru.passes == 0u);
    assert(unavail.filterCalls == 1u);
    assert(unavail.actionCalls == 0u);
    assert(unavail.completedEvents == 0u);

    // Transient precondition failure (e.g. powerState 3 -> 2 -> 3 right before filter):
    // filterChecked returns kSkipped -> 0 Apple filter calls, 0 action calls, DMA disallowed!
    FakeIsoRing transientPm;
    transientPm.postEvents(4u);
    int pmSeq = 0;
    const auto rSkip = qcom_dwc3_drain_iso_ring(
        transientPm.erdp,
        [&]() {
            ++pmSeq;
            return QcomDwc3IsoFilterStatus::kSkipped;
        },
        [&](int c) { transientPm.action(c); return true; },
        [&]() { return transientPm.readErdp(); },
        [&]() { return transientPm.readImanPending(); },
        [&]() { return true; });
    assert(pmSeq == 1);
    assert(!rSkip.regsActive);
    assert(!rSkip.filterConfirmedActive);
    assert(!qcom_dwc3_allow_dma_diag(true, rSkip));
    assert(transientPm.filterCalls == 0u);
    assert(transientPm.actionCalls == 0u);
}

void testIsoDrainBatchesCapAndMultiPollContinuity() {
    // Normal single-pass drain (filter drains all 7 events in 1 pass, clears EHB/IMAN, returns false).
    FakeIsoRing burst;
    burst.postEvents(7u);
    burst.batchPerFilter = 64u;
    const auto rb = qcom_dwc3_drain_iso_ring(
        burst.erdp,
        [&]() { return burst.filterChecked(); },
        [&](int c) { burst.action(c); return true; },
        [&]() { return burst.readErdp(); },
        [&]() { return burst.readImanPending(); },
        [&]() { return burst.checkRegsActive(); });
    assert(rb.anyMoved && rb.anyWork && rb.regsActive && !rb.controllerUnavailable);
    assert(rb.passes == 1u);
    assert(burst.filterCalls == 1u);
    assert(burst.actionCalls == 1u);
    assert(burst.actionScavenges == 1u);
    assert(burst.completedEvents == 7u);
    assert((rb.finalErdp & ~15ull) == kRingBase + 16ull * 7u);

    // Rate-limited per-pass batches (1 event/pass) up to maxPasses=16.
    for (uint32_t total : {1u, 7u, 16u}) {
        FakeIsoRing ring;
        ring.postEvents(total);
        ring.batchPerFilter = 1u;
        const auto res = qcom_dwc3_drain_iso_ring(
            ring.erdp,
            [&]() { return ring.filterChecked(); },
            [&](int c) { ring.action(c); return true; },
            [&]() { return ring.readErdp(); },
            [&]() { return ring.readImanPending(); },
            [&]() { return ring.checkRegsActive(); });
        assert(res.anyMoved && res.anyWork && res.regsActive && !res.controllerUnavailable);
        assert(res.passes == total);
        assert(ring.completedEvents == total);
        assert(ring.actionCalls == total);
        assert(ring.filterCalls == total);
        for (int c : ring.actionCounts) assert(c == 0);
        assert((res.finalErdp & ~15ull) == kRingBase + 16ull * (total % kRingLen));
    }

    // 25 pending events at 1/pass: poll 1 drains 16, poll 2 drains remaining 9 (multi-poll continuity).
    FakeIsoRing multi;
    multi.postEvents(25u);
    multi.batchPerFilter = 1u;
    const auto p1 = qcom_dwc3_drain_iso_ring(
        multi.erdp,
        [&]() { return multi.filterChecked(); },
        [&](int c) { multi.action(c); return true; },
        [&]() { return multi.readErdp(); },
        [&]() { return multi.readImanPending(); },
        [&]() { return multi.checkRegsActive(); });
    assert(p1.anyMoved && p1.anyWork && p1.regsActive && p1.passes == 16u);
    assert(multi.completedEvents == 16u && multi.pendingEvents == 9u);

    const auto p2 = qcom_dwc3_drain_iso_ring(
        multi.erdp,
        [&]() { return multi.filterChecked(); },
        [&](int c) { multi.action(c); return true; },
        [&]() { return multi.readErdp(); },
        [&]() { return multi.readImanPending(); },
        [&]() { return multi.checkRegsActive(); });
    assert(p2.anyMoved && p2.anyWork && p2.regsActive && p2.passes == 9u);
    assert(multi.completedEvents == 25u && multi.pendingEvents == 0u);
}

void testLegacyFallbackNegativeControl() {
    // True pre-fix fallback path (#else of QCOM_DWC3_HAS_XHCI_ISO_FILTER):
    // secondaryIsoFilter() returns false without calling AppleUSBXHCI::isochronousFilterInterrupt,
    // then secondaryIsoAction(source, 0) runs once. Because _isoFlags stays 0 and ERDP never moves,
    // 0 completions are delivered (reproducing the 0-frame isochronous stall).
    FakeIsoRing ring;
    ring.postEvents(8u);
    const uint64_t erdpBefore = ring.erdp;
    ring.action(0);
    assert(ring.actionCalls == 1u && ring.actionCounts[0] == 0);
    assert(ring.actionScavenges == 0u);
    assert(ring.erdp == erdpBefore);
    assert(ring.completedEvents == 0u);
    assert(ring.pendingEvents == 8u);
}

void testWraparoundAndStuckStatusGuards() {
    // Case A: Exact full-ring wraparound in a single filter call (64 events, A -> A, EHB 1 -> 0).
    // Filter returns false and ERDP address equals initialErdp, yet action(0) MUST still run,
    // scavenge all 64 events, and report anyWork=true!
    FakeIsoRing exactWrap;
    exactWrap.postEvents(kRingLen);
    exactWrap.batchPerFilter = kRingLen;
    const auto resExact = qcom_dwc3_drain_iso_ring(
        exactWrap.erdp,
        [&]() { return exactWrap.filterChecked(); },
        [&](int c) { exactWrap.action(c); return true; },
        [&]() { return exactWrap.readErdp(); },
        [&]() { return exactWrap.readImanPending(); },
        [&]() { return exactWrap.checkRegsActive(); });
    assert(!resExact.anyMoved);
    assert(resExact.anyWork);
    assert(resExact.regsActive && !resExact.controllerUnavailable);
    assert(exactWrap.completedEvents == kRingLen);
    assert(exactWrap.pendingEvents == 0u);
    assert(exactWrap.filterCalls == 1u);
    assert(exactWrap.actionCalls == 1u);
    assert(exactWrap.actionScavenges == 1u);
    assert((exactWrap.erdp & ~15ull) == kRingBase);

    // Case B: Full-ring wraparound (64 events, A -> A) with 3 more events still pending (67 total).
    // Bounded no-move retry re-enters filter and drains the remaining 3 events in pass 1.
    FakeIsoRing fullPlus;
    fullPlus.postEvents(kRingLen + 3u);
    fullPlus.batchPerFilter = kRingLen;
    const auto resFullPlus = qcom_dwc3_drain_iso_ring(
        fullPlus.erdp,
        [&]() { return fullPlus.filterChecked(); },
        [&](int c) { fullPlus.action(c); return true; },
        [&]() { return fullPlus.readErdp(); },
        [&]() { return fullPlus.readImanPending(); },
        [&]() { return fullPlus.checkRegsActive(); });
    assert(resFullPlus.anyMoved && resFullPlus.anyWork && resFullPlus.regsActive);
    assert(fullPlus.completedEvents == kRingLen + 3u);
    assert(fullPlus.pendingEvents == 0u);
    assert(fullPlus.filterCalls == 2u);
    assert(fullPlus.actionCalls == 2u);

    // Case C: Single-pass A -> B -> A wraparound (filter advances 32 + sets deferred bit 1,
    // action drains remaining 32 back to A + scavenges). Must preserve movedInFilter=true.
    FakeIsoRing wrapAB;
    wrapAB.postEvents(32u);
    wrapAB.batchPerFilter = 32u;
    wrapAB.deferredEventsInAction = 32u;
    const auto resAB = qcom_dwc3_drain_iso_ring(
        wrapAB.erdp,
        [&]() { return wrapAB.filterChecked(); },
        [&](int c) { wrapAB.action(c); return true; },
        [&]() { return wrapAB.readErdp(); },
        [&]() { return wrapAB.readImanPending(); },
        [&]() { return wrapAB.checkRegsActive(); });
    assert(resAB.anyMoved && resAB.anyWork && resAB.regsActive);
    assert(resAB.passes == 1u);
    assert((wrapAB.erdp & ~15ull) == kRingBase);
    assert(wrapAB.completedEvents == 64u);
    assert(wrapAB.actionCalls == 1u && wrapAB.actionScavenges == 1u);

    // Case D: Race-window exact full-ring wraparound (EHB=0/IMAN=0 before pass 0, then 64 events
    // arrive right before filter() runs and wrap A -> A). Pass 0 unconditional action(0) still scavenges all 64!
    FakeIsoRing raceWrap;
    raceWrap.injectRaceFullWrapInFilter = true;
    const auto resRace = qcom_dwc3_drain_iso_ring(
        raceWrap.erdp,
        [&]() { return raceWrap.filterChecked(); },
        [&](int c) { raceWrap.action(c); return true; },
        [&]() { return raceWrap.readErdp(); },
        [&]() { return raceWrap.readImanPending(); },
        [&]() { return raceWrap.checkRegsActive(); });
    assert(resRace.regsActive && !resRace.controllerUnavailable);
    assert(raceWrap.completedEvents == kRingLen);
    assert(raceWrap.actionCalls == 1u && raceWrap.actionScavenges == 1u);

    // Case E: Stuck-high IMAN.IP with zero pending events and zero ERDP movement.
    // Bounded to at most 1 retry (2 passes total) and reports anyWork=false (no fast-poll spin!).
    FakeIsoRing stuckIman;
    stuckIman.imanPending = true;
    stuckIman.stickImanHigh = true;
    const auto resStuckIman = qcom_dwc3_drain_iso_ring(
        stuckIman.erdp,
        [&]() { return stuckIman.filterChecked(); },
        [&](int c) { stuckIman.action(c); return true; },
        [&]() { return stuckIman.readErdp(); },
        [&]() { return stuckIman.readImanPending(); },
        [&]() { return stuckIman.checkRegsActive(); });
    assert(!resStuckIman.anyMoved);
    assert(!resStuckIman.anyWork);
    assert(resStuckIman.regsActive);
    assert(resStuckIman.passes == 0u);
    assert(stuckIman.filterCalls == 2u);
    assert(stuckIman.actionCalls == 2u);
    assert(stuckIman.actionScavenges == 0u);

    // Case F: Stuck-high ERDP.EHB with zero events and zero ERDP movement.
    // Bounded to 2 passes total and reports anyWork=false (no fast-poll spin!).
    FakeIsoRing stuckEhb;
    stuckEhb.erdp |= kEhbBit;
    stuckEhb.stickEhbHigh = true;
    const auto resStuckEhb = qcom_dwc3_drain_iso_ring(
        stuckEhb.erdp,
        [&]() { return stuckEhb.filterChecked(); },
        [&](int c) { stuckEhb.action(c); return true; },
        [&]() { return stuckEhb.readErdp(); },
        [&]() { return stuckEhb.readImanPending(); },
        [&]() { return stuckEhb.checkRegsActive(); });
    assert(!resStuckEhb.anyMoved);
    assert(!resStuckEhb.anyWork);
    assert(resStuckEhb.regsActive);
    assert(stuckEhb.filterCalls == 2u);
    assert(stuckEhb.actionCalls == 2u);
    assert(stuckEhb.actionScavenges == 0u);

    // Case G: Real 26C5035r 10ms filter-deadline deferred path:
    // Pass 0 filter consumes 8 events without updating ERDP yet (EHB stays 1, isoFlags |= 2).
    // action(0) clears bit 1, re-enters filter() which drains remaining 4 events, advances ERDP
    // and clears EHB, then scavenges all 12 events in a single outer pass!
    FakeIsoRing deferPath;
    deferPath.postEvents(12u);
    deferPath.batchPerFilter = 8u;
    deferPath.simulateDeadlineDeferOnce = true;
    const auto resDefer = qcom_dwc3_drain_iso_ring(
        deferPath.erdp,
        [&]() { return deferPath.filterChecked(); },
        [&](int c) { deferPath.action(c); return true; },
        [&]() { return deferPath.readErdp(); },
        [&]() { return deferPath.readImanPending(); },
        [&]() { return deferPath.checkRegsActive(); });
    assert(resDefer.anyMoved && resDefer.anyWork && resDefer.regsActive && !resDefer.controllerUnavailable);
    assert(resDefer.passes == 1u);
    assert(deferPath.completedEvents == 12u);
    assert(deferPath.pendingEvents == 0u);
    assert(deferPath.filterCalls == 2u);
    assert(deferPath.actionCalls == 1u);
    assert(deferPath.actionScavenges == 1u);
    // Case H: Non-pass-0 full-ring wraparound: pass 0 drains 1 event and leaves EHB=1,
    // then pass 1 wraps A -> A (64 events) in filter(). Because action(0) runs on every
    // active pass, all 65 events are scavenged cleanly.
    FakeIsoRing pass1Wrap;
    pass1Wrap.postEvents(1u);
    pass1Wrap.batchPerFilter = 1u;
    uint32_t pass1Count = 0u;
    const auto resPass1Wrap = qcom_dwc3_drain_iso_ring(
        pass1Wrap.erdp,
        [&]() {
            if (pass1Count == 1u) {
                pass1Wrap.batchPerFilter = kRingLen;
                pass1Wrap.postEvents(kRingLen);
            }
            ++pass1Count;
            const auto st = pass1Wrap.filterChecked();
            if (pass1Count == 1u) {
                // Keep IMAN pending so loop enters pass 1.
                pass1Wrap.imanPending = true;
            }
            return st;
        },
        [&](int c) { pass1Wrap.action(c); return true; },
        [&]() { return pass1Wrap.readErdp(); },
        [&]() { return pass1Wrap.readImanPending(); },
        [&]() { return pass1Wrap.checkRegsActive(); });
    assert(resPass1Wrap.anyMoved && resPass1Wrap.anyWork && resPass1Wrap.regsActive);
    assert(pass1Wrap.completedEvents == kRingLen + 1u);
    assert(pass1Wrap.actionScavenges == 2u);
}

void testIsoDrainTeardownAbortsBeforeMmio() {
    // Teardown before pass 0 begins: 0 filter calls, 0 action calls, 0 MMIO reads.
    FakeIsoRing tearStart;
    tearStart.postEvents(5u);
    tearStart.deactivateBeforePass = 1u;
    const auto rs = qcom_dwc3_drain_iso_ring(
        tearStart.erdp,
        [&]() { return tearStart.filterChecked(); },
        [&](int c) { tearStart.action(c); return true; },
        [&]() { return tearStart.readErdp(); },
        [&]() { return tearStart.readImanPending(); },
        [&]() { return tearStart.checkRegsActive(); });
    assert(!rs.regsActive);
    assert(tearStart.filterCalls == 0u);
    assert(tearStart.actionCalls == 0u);
    assert(tearStart.mmioReadsAfterInactive == 0u);

    // Teardown during filter on pass 1: aborts immediately before post-filter MMIO or action.
    FakeIsoRing tearFilter;
    tearFilter.postEvents(5u);
    tearFilter.batchPerFilter = 1u;
    tearFilter.deactivateAfterFilter = 2u;
    const auto rf = qcom_dwc3_drain_iso_ring(
        tearFilter.erdp,
        [&]() { return tearFilter.filterChecked(); },
        [&](int c) { tearFilter.action(c); return true; },
        [&]() { return tearFilter.readErdp(); },
        [&]() { return tearFilter.readImanPending(); },
        [&]() { return tearFilter.checkRegsActive(); });
    assert(rf.anyMoved);
    assert(!rf.regsActive);
    assert(rf.passes == 1u);
    assert(tearFilter.filterCalls == 2u);
    assert(tearFilter.actionCalls == 1u);
    assert(tearFilter.mmioReadsAfterInactive == 0u);

    // Teardown during action on pass 0: preserves movedInFilter & passes, 0 MMIO reads after inactive.
    FakeIsoRing tearAction;
    tearAction.postEvents(5u);
    tearAction.batchPerFilter = 1u;
    tearAction.deactivateAfterAction = 1u;
    const auto ra = qcom_dwc3_drain_iso_ring(
        tearAction.erdp,
        [&]() { return tearAction.filterChecked(); },
        [&](int c) { tearAction.action(c); return true; },
        [&]() { return tearAction.readErdp(); },
        [&]() { return tearAction.readImanPending(); },
        [&]() { return tearAction.checkRegsActive(); });
    assert(ra.anyMoved);
    assert(ra.anyWork);
    assert(!ra.regsActive);
    assert(ra.passes == 1u);
    assert(tearAction.filterCalls == 1u);
    assert(tearAction.actionCalls == 1u);
    assert(tearAction.mmioReadsAfterInactive == 0u);

    // Transient inactivity inside actionFn (returns false even though regsActiveFn later reads true):
    // must abort drain immediately with regsActive=false, filterConfirmedActive=false, DMA disallowed!
    FakeIsoRing skipAction;
    skipAction.postEvents(5u);
    skipAction.batchPerFilter = 1u;
    const auto rsa = qcom_dwc3_drain_iso_ring(
        skipAction.erdp,
        [&]() { return skipAction.filterChecked(); },
        [&](int) { return false; },
        [&]() { return skipAction.readErdp(); },
        [&]() { return skipAction.readImanPending(); },
        [&]() { return true; });
    assert(rsa.anyMoved);
    assert(!rsa.regsActive);
    assert(!rsa.filterConfirmedActive);
    assert(!qcom_dwc3_service_secondary_should_continue(rsa));
    assert(!qcom_dwc3_allow_dma_diag(true, rsa));
    assert(skipAction.filterCalls == 1u);
    assert(skipAction.actionCalls == 0u);

    // Fallback path (!QCOM_DWC3_HAS_XHCI_ISO_FILTER): any transient inactivity before or inside
    // actionFn aborts the poll immediately even if a subsequent regsActiveFn() returns true.
    {
        int seq = 0;
        int actions = 0;
        const bool okBefore = qcom_dwc3_service_iso_compat_fallback(
            [&]() { return (++seq) > 1; },
            [&](int) { ++actions; return true; });
        assert(!okBefore);
        assert(seq == 1);
        assert(actions == 0);

        int actionCalls = 0;
        const bool okInAction = qcom_dwc3_service_iso_compat_fallback(
            [&]() { return true; },
            [&](int) { ++actionCalls; return false; });
        assert(!okInAction);
        assert(actionCalls == 1);

        int okCalls = 0;
        const bool okActive = qcom_dwc3_service_iso_compat_fallback(
            [&]() { return true; },
            [&](int c) { assert(c == 0); ++okCalls; return true; });
        assert(okActive);
        assert(okCalls == 1);
    }
}

void testRingValidationAndIr1ScanWindow() {
    // Reject ERSTSZ != 1, null base, non-64B-aligned base (xHCI 1.2 §6.5), bad len, overflow, out-of-range ERDP.
    assert(!qcom_dwc3_ring_validate_single_seg(0u, kRingBase, 64u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(2u, kRingBase, 64u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, 0ull, 64u, 0ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 8ull, 64u, kRingBase + 8ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 16ull, 64u, kRingBase + 16ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase + 32ull, 64u, kRingBase + 32ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 15u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 4097u, kRingBase));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, ~0ull - 63ull, 16u, ~0ull - 63ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 64u, kRingBase - 16ull));
    assert(!qcom_dwc3_ring_validate_single_seg(1u, kRingBase, 64u, kRingBase + 64ull * 16ull));

    // Exact upper 64-byte aligned boundary without overflow: span = 16 * 16 = 256 -> ~0xffull is 64B aligned.
    const uint64_t highBase = (~0ull) - (16ull * 16ull - 1ull);
    assert((highBase & 63ull) == 0ull);
    assert(qcom_dwc3_ring_validate_single_seg(1u, highBase, 16u, highBase));
    assert(qcom_dwc3_ring_validate_single_seg(1u, highBase, 16u, highBase + 15ull * 16ull));

    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase) == 63u);
    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase + 16ull) == 0u);
    assert(qcom_dwc3_ring_last_event_index(kRingBase, 64u, kRingBase + 63ull * 16ull) == 62u);

    uint32_t start = 0u, steps = 0u;
    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 2ull * 16ull, kRingBase + 5ull * 16ull, start, steps);
    assert(start == 2u && steps == 3u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 62ull * 16ull, kRingBase + 3ull * 16ull, start, steps);
    assert(start == 62u && steps == 5u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase + 4ull * 16ull, kRingBase + 4ull * 16ull, start, steps);
    assert(steps == 16u && start == 52u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, kRingBase, kRingBase + 30ull * 16ull, start, steps);
    assert(steps == 16u && start == 14u);

    qcom_dwc3_ir1_scan_window(kRingBase, 64u, 0ull, kRingBase, start, steps);
    assert(steps == 1u && start == 63u);
}

void testDiagGateLifecycleAndConcurrency() {
    QcomDwc3DiagGate gate;
    {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && !g.hostReadable);
    }
    assert((gate.state & QcomDwc3DiagGate::kAllReadersMask) == 0u);

    gate.clearFlags(QcomDwc3DiagGate::kHostClosed);
    {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
    }

    // Independent host-only close (mirrors QcomDwc3Xhci::stop()): drains host-capable readers
    // while NOT being starved by concurrent core-only readers.
    std::atomic<bool> r1Entered{false};
    std::atomic<bool> r1Exit{false};
    std::atomic<bool> stopCloseDone{false};
    std::thread r1([&]() {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
        r1Entered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return r1Exit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return r1Entered.load(std::memory_order_acquire); }));
    std::thread stopCloser([&]() {
        gate.close(QcomDwc3DiagGate::kHostClosed, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        stopCloseDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() {
        return (__atomic_load_n(&gate.state, __ATOMIC_ACQUIRE) & QcomDwc3DiagGate::kHostClosed) != 0u;
    }));
    assert(!stopCloseDone.load(std::memory_order_acquire));
    // Acquire a core-only reader BEFORE r1 exits and keep it held across stopCloser completion!
    {
        QcomDwc3DiagGate::ReaderGuard persistentCoreOnly(gate);
        assert(persistentCoreOnly.held && persistentCoreOnly.coreReadable && !persistentCoreOnly.hostReadable);
        r1Exit.store(true, std::memory_order_release);
        r1.join();
        stopCloser.join();
        assert(stopCloseDone.load(std::memory_order_acquire));
    }
    assert((gate.state & QcomDwc3DiagGate::kAllReadersMask) == 0u);

    // Full transitioning close (mirrors leaveRole / setCoreRole / enterHost quirks): rejects new readers.
    gate.clearFlags(QcomDwc3DiagGate::kHostClosed);
    std::atomic<bool> readerEntered{false};
    std::atomic<bool> allowReaderExit{false};
    std::atomic<bool> closeDone{false};
    std::thread reader([&]() {
        QcomDwc3DiagGate::ReaderGuard g(gate);
        assert(g.held && g.coreReadable && g.hostReadable);
        readerEntered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return allowReaderExit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return readerEntered.load(std::memory_order_acquire); }));

    std::thread closer([&]() {
        gate.close(QcomDwc3DiagGate::kTransitioning | QcomDwc3DiagGate::kHostClosed, []() {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        });
        closeDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() {
        return (__atomic_load_n(&gate.state, __ATOMIC_ACQUIRE) & QcomDwc3DiagGate::kTransitioning) != 0u;
    }));
    assert(!closeDone.load(std::memory_order_acquire));
    {
        QcomDwc3DiagGate::ReaderGuard blocked(gate);
        assert(!blocked.held && !blocked.coreReadable && !blocked.hostReadable);
    }
    allowReaderExit.store(true, std::memory_order_release);
    reader.join();
    closer.join();
    assert(closeDone.load(std::memory_order_acquire));
    assert((gate.state & QcomDwc3DiagGate::kAllReadersMask) == 0u);

    gate.clearFlags(QcomDwc3DiagGate::kTransitioning);
    {
        QcomDwc3DiagGate::ReaderGuard afterLeave(gate);
        assert(afterLeave.held && afterLeave.coreReadable && !afterLeave.hostReadable);
    }

    // Reader count saturation guard (host and core counters).
    gate.state = QcomDwc3DiagGate::kCoreReaderMask;
    {
        QcomDwc3DiagGate::ReaderGuard saturated(gate);
        assert(!saturated.held && !saturated.coreReadable && !saturated.hostReadable);
    }
    assert(gate.state == QcomDwc3DiagGate::kCoreReaderMask);
    gate.state = QcomDwc3DiagGate::kHostReaderMask;
    {
        QcomDwc3DiagGate::ReaderGuard saturatedHost(gate);
        assert(!saturatedHost.held && !saturatedHost.coreReadable && !saturatedHost.hostReadable);
    }
    assert(gate.state == QcomDwc3DiagGate::kHostReaderMask);
}

void testIrqGateAndServiceContinueContract() {
    // Verify serviceSecondaryInterrupts short-circuit predicate:
    // must abort remaining controller accesses on either !regsActive OR controllerUnavailable.
    QcomDwc3IsoDrainResult okRes = {false, false, true, false, true, 0u, kRingBase};
    QcomDwc3IsoDrainResult unconfirmedRes = {false, false, true, false, false, 0u, kRingBase};
    QcomDwc3IsoDrainResult unavailRes = {false, false, true, true, false, 0u, kRingBase};
    QcomDwc3IsoDrainResult inactiveRes = {false, false, false, false, false, 0u, kRingBase};
    assert(qcom_dwc3_service_secondary_should_continue(okRes));
    assert(!qcom_dwc3_service_secondary_should_continue(unavailRes));
    assert(!qcom_dwc3_service_secondary_should_continue(inactiveRes));

    // Verify DMA diagnostic gating: requires regsActive AND positive filterConfirmedActive proof.
    assert(qcom_dwc3_allow_dma_diag(true, okRes));
    assert(!qcom_dwc3_allow_dma_diag(true, unconfirmedRes));
    assert(!qcom_dwc3_allow_dma_diag(true, unavailRes));
    assert(!qcom_dwc3_allow_dma_diag(false, okRes));

    // Verify QcomDwc3IrqGate starts closed, admits when open, blocks close() until in-flight ISR exits,
    // rejects new IRQs while closed, and saturates safely.
    QcomDwc3IrqGate gate;
    assert(gate.isClosed());
    {
        QcomDwc3IrqGate::EnterGuard closedGuard(gate);
        assert(!closedGuard.entered);
    }
    gate.open();
    assert(!gate.isClosed());
    {
        QcomDwc3IrqGate::EnterGuard okGuard(gate);
        assert(okGuard.entered);
    }
    assert((gate.state & QcomDwc3IrqGate::kInFlightMask) == 0u);

    std::atomic<bool> isrEntered{false};
    std::atomic<bool> allowIsrExit{false};
    std::atomic<bool> closeDone{false};
    std::thread isrThread([&]() {
        QcomDwc3IrqGate::EnterGuard g(gate);
        assert(g.entered);
        isrEntered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return allowIsrExit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return isrEntered.load(std::memory_order_acquire); }));
    std::thread closerThread([&]() {
        gate.close([]() { std::this_thread::yield(); });
        closeDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() { return gate.isClosed(); }));
    assert(!closeDone.load(std::memory_order_acquire));
    {
        QcomDwc3IrqGate::EnterGuard rejected(gate);
        assert(!rejected.entered);
    }
    allowIsrExit.store(true, std::memory_order_release);
    isrThread.join();
    closerThread.join();
    assert(closeDone.load(std::memory_order_acquire));
    assert(gate.isClosed() && (gate.state & QcomDwc3IrqGate::kInFlightMask) == 0u);

    gate.open();
    gate.state = QcomDwc3IrqGate::kInFlightMask;
    {
        QcomDwc3IrqGate::EnterGuard saturated(gate);
        assert(!saturated.entered);
    }
    assert(gate.state == QcomDwc3IrqGate::kInFlightMask);
}

void testNubIrqSlotAndRoleRetryState() {
    using Handler = void (*)(void *, void *);
    std::mutex regMu;
    std::mutex maskMu;
    bool hwMasked = true;
    int activeId = 1;
    QcomDwc3NubIrqSlot<Handler, void *, void *> slot1;
    QcomDwc3NubIrqSlot<Handler, void *, void *> slot2;

    auto syncMask = [&]() {
        const auto *active = (activeId == 1) ? &slot1 : ((activeId == 2) ? &slot2 : nullptr);
        const bool unmask = active != nullptr &&
                            __atomic_load_n(&active->registered, __ATOMIC_ACQUIRE) &&
                            __atomic_load_n(&active->enabled, __ATOMIC_ACQUIRE);
        hwMasked = !unmask;
    };

    std::atomic<uint32_t> badTuples{0u};
    std::atomic<uint32_t> goodCalls{0u};
    auto handlerA = [](void *t, void *r) {
        if (t != reinterpret_cast<void *>(0x1111ull) || r != reinterpret_cast<void *>(0x2222ull)) {
            abort();
        }
    };
    auto handlerB = [](void *t, void *r) {
        if (t != reinterpret_cast<void *>(0x3333ull) || r != reinterpret_cast<void *>(0x4444ull)) {
            abort();
        }
    };

    // 1. Enable on unregistered slot must be rejected and keep SPI masked.
    assert(!slot1.setEnabledLockedMask(
        true,
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        [&]() { return activeId == 1; },
        [&](bool m) { hwMasked = m; }));
    assert(hwMasked);

    // 2. Failed attachLine rolls back cleanly; subsequent registration can succeed.
    assert(!slot1.registerHandler(
        reinterpret_cast<void *>(0x1111ull), handlerA, reinterpret_cast<void *>(0x2222ull),
        [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        syncMask,
        []() { return false; }));
    assert(!slot1.registered && slot1.action == nullptr && slot1.irqGate.isClosed());

    // 3. First attachLine actively unmasks SPI (mirroring ArmCpu ISENABLER write):
    //    post-attach syncMask must re-mask SPI because enabled is still false!
    assert(slot1.registerHandler(
        reinterpret_cast<void *>(0x1111ull), handlerA, reinterpret_cast<void *>(0x2222ull),
        [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        syncMask,
        [&]() {
            hwMasked = false;  // Simulate ArmCpu ISENABLER unmask during first attach
            return true;
        }));
    assert(hwMasked);
    assert(!slot1.dispatchIfEnabled([&](Handler fn, void *t, void *r) {
        fn(t, r);
        goodCalls.fetch_add(1u, std::memory_order_relaxed);
    }));
    assert(goodCalls.load() == 0u);

    // 4. Enable slot1 -> unmasks hardware and allows dispatch.
    assert(slot1.setEnabledLockedMask(
        true,
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        [&]() { return activeId == 1; },
        [&](bool m) { hwMasked = m; }));
    assert(!hwMasked);
    assert(slot1.dispatchIfEnabled([&](Handler fn, void *t, void *r) {
        fn(t, r);
        goodCalls.fetch_add(1u, std::memory_order_relaxed);
    }));
    assert(goodCalls.load() == 1u);

    // 5. Concurrent late enable during unregisterHandler (while waiting for in-flight ISR to drain):
    //    must be rejected because `registered` was cleared under maskLock before waitFn!
    std::atomic<bool> inIsr{false};
    std::atomic<bool> releaseIsr{false};
    std::atomic<bool> unregStartedWait{false};
    std::thread holdIsr([&]() {
        assert(slot1.dispatchIfEnabled([&](Handler, void *, void *) {
            inIsr.store(true, std::memory_order_release);
            assert(waitWithTimeoutMs([&]() { return releaseIsr.load(std::memory_order_acquire); }));
        }));
    });
    assert(waitWithTimeoutMs([&]() { return inIsr.load(std::memory_order_acquire); }));
    std::thread unregThread([&]() {
        slot1.unregisterHandler(
            [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
            [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
            syncMask,
            [&]() {
                unregStartedWait.store(true, std::memory_order_release);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            });
    });
    assert(waitWithTimeoutMs([&]() { return unregStartedWait.load(std::memory_order_acquire); }));
    assert(!slot1.setEnabledLockedMask(
        true,
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        [&]() { return activeId == 1; },
        [&](bool m) { hwMasked = m; }));
    assert(hwMasked);
    releaseIsr.store(true, std::memory_order_release);
    holdIsr.join();
    unregThread.join();
    assert(hwMasked && !slot1.registered && slot1.action == nullptr);

    // Re-register slot1 for routing and stress tests.
    assert(slot1.registerHandler(
        reinterpret_cast<void *>(0x1111ull), handlerA, reinterpret_cast<void *>(0x2222ull),
        [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        syncMask,
        []() { return true; }));
    assert(slot1.setEnabledLockedMask(
        true,
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        [&]() { return activeId == 1; },
        [&](bool m) { hwMasked = m; }));

    // 6. Delayed disable/enable on inactive slot1 cannot clobber active slot2's mask.
    {
        std::lock_guard<std::mutex> lk(maskMu);
        activeId = 2;
        hwMasked = false;
    }
    assert(slot1.setEnabledLockedMask(
        false,
        [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
        [&]() { return activeId == 1; },
        [&](bool m) { hwMasked = m; }));
    assert(!hwMasked);

    // 7. Two concurrent register/unregister writer threads + ISR dispatch stress:
    //    never observes mismatched tuple AND verifies non-zero valid dispatches during stress.
    {
        std::lock_guard<std::mutex> lk(maskMu);
        activeId = 1;
    }
    std::atomic<bool> isrReady{false};
    std::atomic<uint32_t> readyWriters{0u};
    std::atomic<bool> startWriters{false};
    std::atomic<uint32_t> activeWriters{0u};
    std::atomic<uint32_t> concurrentHits{0u};
    std::atomic<bool> stopStress{false};
    std::thread isr([&]() {
        isrReady.store(true, std::memory_order_release);
        while (!stopStress.load(std::memory_order_acquire)) {
            slot1.dispatchIfEnabled([&](Handler fn, void *t, void *r) {
                const bool okA = (fn == handlerA && t == reinterpret_cast<void *>(0x1111ull) &&
                                  r == reinterpret_cast<void *>(0x2222ull));
                const bool okB = (fn == handlerB && t == reinterpret_cast<void *>(0x3333ull) &&
                                  r == reinterpret_cast<void *>(0x4444ull));
                if (!okA && !okB) {
                    badTuples.fetch_add(1u, std::memory_order_relaxed);
                } else if (activeWriters.load(std::memory_order_acquire) == 2u) {
                    concurrentHits.fetch_add(1u, std::memory_order_relaxed);
                }
            });
        }
    });
    auto writerBody = [&](bool useA) {
        readyWriters.fetch_add(1u, std::memory_order_acq_rel);
        while (!startWriters.load(std::memory_order_acquire)) std::this_thread::yield();
        activeWriters.fetch_add(1u, std::memory_order_acq_rel);
        for (int i = 0; i < 80 || (i < 2000 && concurrentHits.load(std::memory_order_acquire) == 0u); ++i) {
            slot1.unregisterHandler(
                [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
                [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
                syncMask,
                []() { std::this_thread::yield(); });
            if (slot1.registerHandler(
                    useA ? reinterpret_cast<void *>(0x1111ull) : reinterpret_cast<void *>(0x3333ull),
                    useA ? handlerA : handlerB,
                    useA ? reinterpret_cast<void *>(0x2222ull) : reinterpret_cast<void *>(0x4444ull),
                    [&]() { regMu.lock(); }, [&]() { regMu.unlock(); },
                    [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
                    syncMask,
                    []() { return true; })) {
                (void)slot1.setEnabledLockedMask(
                    true,
                    [&]() { maskMu.lock(); }, [&]() { maskMu.unlock(); },
                    [&]() { return activeId == 1; },
                    [&](bool m) { hwMasked = m; });
                std::this_thread::yield();
            }
        }
        activeWriters.fetch_sub(1u, std::memory_order_release);
    };
    std::thread w1(writerBody, true);
    std::thread w2(writerBody, false);
    assert(waitWithTimeoutMs([&]() {
        return isrReady.load(std::memory_order_acquire) &&
               readyWriters.load(std::memory_order_acquire) == 2u;
    }));
    startWriters.store(true, std::memory_order_release);
    w1.join();
    w2.join();
    stopStress.store(true, std::memory_order_release);
    isr.join();
    assert(badTuples.load() == 0u);
    assert(concurrentHits.load() > 0u);

    // 8. PM gate vs concurrent stop() drain contract: stop() blocks until in-flight PM step exits,
    //    and subsequent PM steps after stop() cannot enter.
    QcomDwc3IrqGate pmGate;
    pmGate.open();
    std::atomic<bool> pmEntered{false};
    std::atomic<bool> pmExit{false};
    std::atomic<bool> stopDone{false};
    std::thread pmWorker([&]() {
        QcomDwc3IrqGate::EnterGuard g(pmGate);
        assert(g.entered);
        pmEntered.store(true, std::memory_order_release);
        assert(waitWithTimeoutMs([&]() { return pmExit.load(std::memory_order_acquire); }));
    });
    assert(waitWithTimeoutMs([&]() { return pmEntered.load(std::memory_order_acquire); }));
    std::thread stopper([&]() {
        pmGate.close([]() { std::this_thread::sleep_for(std::chrono::milliseconds(1)); });
        stopDone.store(true, std::memory_order_release);
    });
    assert(waitWithTimeoutMs([&]() { return pmGate.isClosed(); }));
    assert(!stopDone.load(std::memory_order_acquire));
    pmExit.store(true, std::memory_order_release);
    pmWorker.join();
    stopper.join();
    assert(stopDone.load(std::memory_order_acquire));
    {
        QcomDwc3IrqGate::EnterGuard afterStop(pmGate);
        assert(!afterStop.entered);
    }

    // 9. Role retry backoff & log throttling (distinguishes start failure vs teardown pending).
    QcomDwc3RoleRetryState retry;
    assert(!retry.hasPendingWork());
    assert(retry.recordFailure(false) == 200u && retry.startRetryPending && !retry.teardownPending && retry.shouldLog());
    assert(retry.recordFailure(false) == 400u && retry.shouldLog());
    assert(retry.recordFailure(false) == 800u && retry.shouldLog());
    assert(retry.recordFailure(false) == 1600u && retry.shouldLog());
    assert(retry.recordFailure(false) == 2000u && !retry.shouldLog());
    retry.reset();
    assert(!retry.hasPendingWork() && retry.failures == 0u);
    assert(retry.recordFailure(true) == 100u && retry.teardownPending && !retry.startRetryPending && retry.shouldLog());
    assert(retry.recordFailure(true) == 200u);
}

}  // namespace

int main() {
    testIsoDrainIdleAndUnavailable();
    testIsoDrainBatchesCapAndMultiPollContinuity();
    testLegacyFallbackNegativeControl();
    testWraparoundAndStuckStatusGuards();
    testIsoDrainTeardownAbortsBeforeMmio();
    testRingValidationAndIr1ScanWindow();
    testDiagGateLifecycleAndConcurrency();
    testIrqGateAndServiceContinueContract();
    testNubIrqSlotAndRoleRetryState();
    printf("PASS: xhci_iso_dispatch_host (all 9 test suites)\n");
    return 0;
}
