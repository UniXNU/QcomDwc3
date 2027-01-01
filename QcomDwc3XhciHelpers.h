// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure, freestanding helpers for QcomDwc3 xHCI secondary interrupter dispatch,
// single-segment event-ring bounds validation, IRQ routing/registration gating,
// host role retry state transitions, and diagnostic reader gating.
#pragma once
#include <stddef.h>
#include <stdint.h>

enum class QcomDwc3RoleEnterStatus : uint8_t {
    kOk = 0,
    kStartFailed = 1,
    kTeardownPending = 2,
};

struct QcomDwc3RoleRetryState {
    bool teardownPending = false;
    bool startRetryPending = false;
    uint32_t failures = 0u;

    uint32_t recordFailure(bool isTeardown) {
        if (isTeardown) {
            teardownPending = true;
            startRetryPending = false;
        } else {
            teardownPending = false;
            startRetryPending = true;
        }
        if (failures < 0xffffffffu) ++failures;
        const uint32_t shift = (failures > 1u) ? ((failures - 1u) > 4u ? 4u : (failures - 1u)) : 0u;
        const uint32_t baseMs = isTeardown ? 100u : 200u;
        const uint32_t delayMs = baseMs << shift;
        return delayMs > 2000u ? 2000u : delayMs;
    }

    bool shouldLog() const {
        if (failures <= 4u) return true;
        if (failures == 8u) return true;
        return (failures % 16u) == 0u;
    }

    void reset() {
        teardownPending = false;
        startRetryPending = false;
        failures = 0u;
    }

    bool hasPendingWork() const {
        return teardownPending || startRetryPending;
    }
};

struct QcomDwc3IrqGate {
    static constexpr uint32_t kClosed = 1u << 31;
    static constexpr uint32_t kInFlightMask = 0x7fffffffu;

    volatile uint32_t state = kClosed;

    struct EnterGuard {
        QcomDwc3IrqGate *gate = nullptr;
        bool entered = false;

        explicit EnterGuard(QcomDwc3IrqGate &g) : gate(&g) {
            uint32_t cur = __atomic_load_n(&gate->state, __ATOMIC_ACQUIRE);
            for (;;) {
                if ((cur & kClosed) || ((cur & kInFlightMask) >= kInFlightMask)) return;
                if (__atomic_compare_exchange_n(&gate->state, &cur, cur + 1u, true,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    entered = true;
                    return;
                }
            }
        }
        EnterGuard(const EnterGuard &) = delete;
        EnterGuard &operator=(const EnterGuard &) = delete;
        ~EnterGuard() {
            if (entered && gate) __atomic_fetch_sub(&gate->state, 1u, __ATOMIC_RELEASE);
        }
    };

    // Must only be called from thread context (never from inside an EnterGuard callback).
    template <typename WaitFn>
    void close(WaitFn &&waitFn) {
        __atomic_fetch_or(&state, kClosed, __ATOMIC_ACQ_REL);
        while ((__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kInFlightMask) != 0u) {
            waitFn();
        }
    }

    void open() {
        __atomic_fetch_and(&state, ~kClosed, __ATOMIC_RELEASE);
    }

    bool isClosed() const {
        return (__atomic_load_n(&state, __ATOMIC_ACQUIRE) & kClosed) != 0u;
    }
};

// Reusable IRQ-safe registration/routing state machine shared by QcomDwc3Nub and host tests.
// Lock discipline:
// - `regLock` (thread mutex) serializes register/unregister/attach rollback on the same nub.
// - `maskLock` (IRQ-safe spinlock) serializes active-nub pointer, `registered`, logical `enabled`,
//   and hardware SPI mask writes; NEVER held across `irqGate.close()`, `attachLine()`, or dispatch.
// - `primary()` is lock-free: takes routeGate -> nubGate -> verifies `enabled` -> invokes handler.
// - Unregistered or disarming slots reject `enable` under `maskLock` so concurrent enable calls
//   can never unmask the SPI after `unregisterHandler()` begins.
// - After `attachLine()` succeeds (which may write ISENABLER on first attach), `syncActiveMask()`
//   re-synchronizes hardware SPI masking under `maskLock`.
template <typename HandlerFn, typename TargetPtr, typename RefconPtr>
struct QcomDwc3NubIrqSlot {
    HandlerFn action = nullptr;
    TargetPtr target = nullptr;
    RefconPtr refcon = nullptr;
    volatile bool registered = false;
    volatile bool enabled = false;
    QcomDwc3IrqGate irqGate;

    template <typename MaskLockFn, typename MaskUnlockFn, typename ActiveFn, typename SetMaskFn>
    bool setEnabledLockedMask(bool en, MaskLockFn &&maskLock, MaskUnlockFn &&maskUnlock,
                              ActiveFn &&isActive, SetMaskFn &&setMask) {
        maskLock();
        if (en && !__atomic_load_n(&registered, __ATOMIC_ACQUIRE)) {
            if (isActive()) setMask(true);
            maskUnlock();
            return false;
        }
        __atomic_store_n(&enabled, en, __ATOMIC_RELEASE);
        if (isActive()) setMask(!en);
        maskUnlock();
        return true;
    }

    template <typename RegLockFn, typename RegUnlockFn,
              typename MaskLockFn, typename MaskUnlockFn,
              typename SyncActiveMaskFn, typename AttachFn>
    bool registerHandler(TargetPtr owner, HandlerFn handler, RefconPtr context,
                         RegLockFn &&regLock, RegUnlockFn &&regUnlock,
                         MaskLockFn &&maskLock, MaskUnlockFn &&maskUnlock,
                         SyncActiveMaskFn &&syncActiveMask, AttachFn &&attachLine) {
        if (!handler) return false;
        regLock();
        if (__atomic_load_n(&action, __ATOMIC_ACQUIRE) != nullptr) {
            regUnlock();
            return false;
        }
        // irqGate is closed on initial construction and after every unregisterHandler().
        maskLock();
        __atomic_store_n(&registered, false, __ATOMIC_RELEASE);
        __atomic_store_n(&enabled, false, __ATOMIC_RELEASE);
        syncActiveMask();
        maskUnlock();

        __atomic_store_n(&target, owner, __ATOMIC_RELEASE);
        __atomic_store_n(&refcon, context, __ATOMIC_RELEASE);
        __atomic_store_n(&action, handler, __ATOMIC_RELEASE);
        if (!attachLine()) {
            __atomic_store_n(&action, static_cast<HandlerFn>(nullptr), __ATOMIC_RELEASE);
            __atomic_store_n(&target, static_cast<TargetPtr>(nullptr), __ATOMIC_RELEASE);
            __atomic_store_n(&refcon, static_cast<RefconPtr>(nullptr), __ATOMIC_RELEASE);
            regUnlock();
            return false;
        }
        // First armcpu_spi_attach may enable the SPI in GIC ISENABLER; open irqGate and
        // re-synchronize hardware masking under maskLock so no concurrent enableInterrupt()
        // can unmask SPI before irqGate accepts interrupts.
        maskLock();
        __atomic_store_n(&registered, true, __ATOMIC_RELEASE);
        __atomic_store_n(&enabled, false, __ATOMIC_RELEASE);
        irqGate.open();
        syncActiveMask();
        maskUnlock();

        regUnlock();
        return true;
    }

    template <typename RegLockFn, typename RegUnlockFn,
              typename MaskLockFn, typename MaskUnlockFn,
              typename SyncActiveMaskFn, typename WaitFn>
    void unregisterHandler(RegLockFn &&regLock, RegUnlockFn &&regUnlock,
                           MaskLockFn &&maskLock, MaskUnlockFn &&maskUnlock,
                           SyncActiveMaskFn &&syncActiveMask, WaitFn &&waitFn) {
        regLock();
        maskLock();
        __atomic_store_n(&registered, false, __ATOMIC_RELEASE);
        __atomic_store_n(&enabled, false, __ATOMIC_RELEASE);
        syncActiveMask();
        maskUnlock();

        irqGate.close(waitFn);
        __atomic_store_n(&action, static_cast<HandlerFn>(nullptr), __ATOMIC_RELEASE);
        __atomic_store_n(&target, static_cast<TargetPtr>(nullptr), __ATOMIC_RELEASE);
        __atomic_store_n(&refcon, static_cast<RefconPtr>(nullptr), __ATOMIC_RELEASE);
        regUnlock();
    }

    template <typename InvokeFn>
    bool dispatchIfEnabled(InvokeFn &&invokeFn) {
        QcomDwc3IrqGate::EnterGuard nubGuard(irqGate);
        if (!nubGuard.entered) return false;
        if (!__atomic_load_n(&registered, __ATOMIC_ACQUIRE) ||
            !__atomic_load_n(&enabled, __ATOMIC_ACQUIRE)) {
            return false;
        }
        HandlerFn fn = __atomic_load_n(&action, __ATOMIC_ACQUIRE);
        if (!fn) return false;
        TargetPtr tgt = __atomic_load_n(&target, __ATOMIC_ACQUIRE);
        RefconPtr rc = __atomic_load_n(&refcon, __ATOMIC_ACQUIRE);
        invokeFn(fn, tgt, rc);
        return true;
    }
};

struct QcomDwc3DiagGate {
    static constexpr uint32_t kTransitioning = 1u << 31;
    static constexpr uint32_t kHostClosed = 1u << 30;
    static constexpr uint32_t kCoreReaderShift = 15u;
    static constexpr uint32_t kCoreReaderUnit = 1u << kCoreReaderShift;
    static constexpr uint32_t kCoreReaderMask = 0x7fffu << kCoreReaderShift;
    static constexpr uint32_t kHostReaderMask = 0x7fffu;
    static constexpr uint32_t kAllReadersMask = kCoreReaderMask | kHostReaderMask;

    volatile uint32_t state = kHostClosed;

    struct ReaderGuard {
        QcomDwc3DiagGate *gate = nullptr;
        bool held = false;
        bool coreReadable = false;
        bool hostReadable = false;

        explicit ReaderGuard(QcomDwc3DiagGate &g) : gate(&g) {
            uint32_t cur = __atomic_load_n(&gate->state, __ATOMIC_ACQUIRE);
            for (;;) {
                if (cur & kTransitioning) return;
                const uint32_t coreCnt = (cur & kCoreReaderMask) >> kCoreReaderShift;
                const uint32_t hostCnt = cur & kHostReaderMask;
                const bool wantHost = (cur & kHostClosed) == 0u;
                if (coreCnt >= 0x7fffu) return;
                if (wantHost && hostCnt >= 0x7fffu) return;
                const uint32_t delta = kCoreReaderUnit + (wantHost ? 1u : 0u);
                if (__atomic_compare_exchange_n(&gate->state, &cur, cur + delta, true,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    held = true;
                    coreReadable = true;
                    hostReadable = wantHost;
                    return;
                }
            }
        }
        ReaderGuard(const ReaderGuard &) = delete;
        ReaderGuard &operator=(const ReaderGuard &) = delete;
        ~ReaderGuard() {
            if (held && gate) {
                const uint32_t delta = kCoreReaderUnit + (hostReadable ? 1u : 0u);
                __atomic_fetch_sub(&gate->state, delta, __ATOMIC_RELEASE);
            }
        }
    };

    // When only kHostClosed is set, waits solely for host-capable readers to drain
    // so continuous core-only readers cannot starve QcomDwc3Xhci::stop().
    template <typename SleepFn>
    void close(uint32_t flags, SleepFn &&sleepFn) {
        __atomic_fetch_or(&state, flags, __ATOMIC_ACQ_REL);
        const uint32_t waitMask = (flags & kTransitioning) ? kAllReadersMask : kHostReaderMask;
        while ((__atomic_load_n(&state, __ATOMIC_ACQUIRE) & waitMask) != 0u) {
            sleepFn();
        }
    }

    void clearFlags(uint32_t flags) {
        __atomic_fetch_and(&state, ~flags, __ATOMIC_RELEASE);
    }
};

// xHCI 1.2 Table 6-40: Event Ring Segment Base Address bits 5:0 are RsvdZ (64-byte aligned).
static inline bool qcom_dwc3_ring_validate_single_seg(uint32_t erstsz, uint64_t base,
                                                      uint32_t len, uint64_t erdp) {
    if (erstsz != 1u || !base || (base & 63ull) != 0ull || len < 16u || len > 4096u) {
        return false;
    }
    const uint64_t span = 16ull * static_cast<uint64_t>(len);
    const uint64_t maxU64 = ~0ull;
    if (base > maxU64 - (span - 1ull)) return false;
    return erdp >= base && (erdp - base) < span;
}

static inline uint32_t qcom_dwc3_ring_last_event_index(uint64_t base, uint32_t len,
                                                       uint64_t erdp) {
    const uint32_t idx = static_cast<uint32_t>((erdp - base) / 16ull);
    return idx ? (idx - 1u) : (len - 1u);
}

static inline void qcom_dwc3_ir1_scan_window(uint64_t base, uint32_t len,
                                             uint64_t prevErdp, uint64_t curErdp,
                                             uint32_t &outStartIdx, uint32_t &outSteps) {
    const uint32_t endIdx = static_cast<uint32_t>((curErdp - base) / 16ull);
    uint32_t steps = 1u;
    uint32_t startIdx = endIdx ? (endIdx - 1u) : (len - 1u);
    const uint64_t span = 16ull * static_cast<uint64_t>(len);
    if (prevErdp >= base && prevErdp - base < span) {
        const uint32_t prevIdx = static_cast<uint32_t>((prevErdp - base) / 16ull);
        const uint32_t delta = (endIdx + len - prevIdx) % len;
        steps = (delta > 0u) ? (delta > 16u ? 16u : delta) : (len < 16u ? len : 16u);
        startIdx = (endIdx + len - steps) % len;
    }
    outStartIdx = startIdx;
    outSteps = steps;
}

enum class QcomDwc3IsoFilterStatus : uint8_t {
    kActive = 0,
    kUnavailable = 1,
    kSkipped = 2,
};

struct QcomDwc3IsoDrainResult {
    bool anyMoved;
    bool anyWork;
    bool regsActive;
    bool controllerUnavailable;
    bool filterConfirmedActive;
    uint32_t passes;
    uint64_t finalErdp;
};

// Callers must stop touching the controller for the remainder of the poll
// whenever either MMIO/role became inactive OR AppleUSBXHCI reported
// controllerUnavailable (_controllerState != 1).
static inline bool qcom_dwc3_service_secondary_should_continue(const QcomDwc3IsoDrainResult &r) {
    return r.regsActive && !r.controllerUnavailable;
}

// DMA ring / DCBAA diagnostic sampling requires an explicit positive availability proof
// that AppleUSBXHCI::isochronousFilterInterrupt() actually executed and returned false
// (_controllerState == 1). Skipped wrapper calls abort the poll via
// qcom_dwc3_service_secondary_should_continue(), while uninitialized IR2 or builds without
// QCOM_DWC3_HAS_XHCI_ISO_FILTER leave filterConfirmedActive == false so DMA reads are skipped
// while normal IR1 interrupt servicing still proceeds.
static inline bool qcom_dwc3_allow_dma_diag(bool regsActive,
                                            const QcomDwc3IsoDrainResult &isoRes) {
    return regsActive && isoRes.filterConfirmedActive && qcom_dwc3_service_secondary_should_continue(isoRes);
}

// Fallback IR2 service helper for builds without QCOM_DWC3_HAS_XHCI_ISO_FILTER:
// aborts the poll immediately on any transient inactivity before or during actionFn.
template <typename RegsActiveFn, typename ActionFn>
static inline bool qcom_dwc3_service_iso_compat_fallback(RegsActiveFn &&regsActiveFn,
                                                         ActionFn &&actionFn) {
    if (!regsActiveFn()) return false;
    return actionFn(0);
}

// Bounded IR2 drain loop grounded in the macOS 26C5035r AppleUSBXHCI binary contract:
// - filterFn() returns QcomDwc3IsoFilterStatus:
//     * kSkipped: wrapper precondition failed before invoking Apple's filter (abort immediately,
//       do not invoke actionFn, do not confirm controller active).
//     * kUnavailable: AppleUSBXHCI::isochronousFilterInterrupt(source) returned true
//       (_controllerState != 1) -> abort immediately, do not invoke actionFn.
//     * kActive: AppleUSBXHCI::isochronousFilterInterrupt(source) returned false on an active
//       controller -> confirm active and invoke actionFn(0) to drain deferred/scavenge work.
// - When polled on the workloop thread, ml_at_interrupt_context() == 0 so the filter does
//   not call source->signalInterrupt() for normal completions; we explicitly invoke
//   AppleUSBXHCI::isochronousInterrupt(source, 0) on every active pass so neither pass 0
//   nor subsequent passes can strand an exact full-ring wraparound (ERDP A -> A) or
//   pre-existing _isoFlags.
// - Hardware pending state is tracked via ERDP.EHB (bit 3, matching
//   AppleUSBXHCIInterrupter::isEventPending) and IMAN.IP (bit 0). Movement in filter and
//   action is tracked separately so single-pass A -> B -> A wraparound cannot mask progress.
// - Allows at most 1 consecutive no-ERDP-move retry when EHB/IMAN remains pending, and
//   never keeps fast-polling pinned if controllerUnavailable or a status bit sticks high
//   without clearing or moving ERDP.
template <typename FilterFn, typename ActionFn, typename ReadErdpFn,
          typename ImanPendingFn, typename RegsActiveFn>
static inline QcomDwc3IsoDrainResult qcom_dwc3_drain_iso_ring(uint64_t initialErdp,
                                                              FilterFn &&filterFn,
                                                              ActionFn &&actionFn,
                                                              ReadErdpFn &&readErdpFn,
                                                              ImanPendingFn &&imanPendingFn,
                                                              RegsActiveFn &&regsActiveFn,
                                                              uint32_t maxPasses = 16u) {
    uint64_t isoPassBefore = initialErdp;
    bool anyMoved = false;
    bool anyWork = false;
    bool confirmedActive = false;
    uint32_t passes = 0u;
    uint32_t consecutiveNoMove = 0u;
    for (uint32_t pass = 0u; pass < maxPasses; ++pass) {
        if (!regsActiveFn()) {
            return {anyMoved, anyWork, false, false, false, passes, isoPassBefore};
        }
        const bool ehbBefore = (isoPassBefore & 0x8ull) != 0ull;
        const bool imanBefore = imanPendingFn();
        const bool hwPendingBefore = ehbBefore || imanBefore;

        const QcomDwc3IsoFilterStatus fstatus = filterFn();
        if (fstatus == QcomDwc3IsoFilterStatus::kSkipped) {
            return {anyMoved, anyWork, false, false, false, passes, isoPassBefore};
        }
        if (fstatus == QcomDwc3IsoFilterStatus::kUnavailable) {
            return {anyMoved, anyWork, regsActiveFn(), true, false, passes, isoPassBefore};
        }
        if (!regsActiveFn()) {
            return {anyMoved, anyWork, false, false, false, passes, isoPassBefore};
        }
        confirmedActive = true;

        const uint64_t isoAfterFilter = readErdpFn();
        const bool movedInFilter = ((isoPassBefore ^ isoAfterFilter) & ~15ull) != 0ull;
        const bool clearedEhbInFilter = ehbBefore && ((isoAfterFilter & 0x8ull) == 0ull);

        const bool actionRan = actionFn(0);
        if (!actionRan || !regsActiveFn()) {
            return {anyMoved || movedInFilter,
                    anyWork || movedInFilter || clearedEhbInFilter,
                    false,
                    false,
                    false,
                    passes + (movedInFilter ? 1u : 0u),
                    isoAfterFilter};
        }
        const uint64_t isoPassAfter = readErdpFn();
        const bool movedInAction = ((isoAfterFilter ^ isoPassAfter) & ~15ull) != 0ull;

        const bool passMoved = movedInFilter || movedInAction;
        if (passMoved) {
            anyMoved = true;
            ++passes;
            consecutiveNoMove = 0u;
        }

        const bool ehbAfter = (isoPassAfter & 0x8ull) != 0ull;
        const bool imanAfter = imanPendingFn();
        const bool hwPendingAfter = ehbAfter || imanAfter;
        const bool clearedPending = clearedEhbInFilter || (hwPendingBefore && !hwPendingAfter);
        if (passMoved || clearedPending) anyWork = true;
        isoPassBefore = isoPassAfter;

        if (!hwPendingAfter) break;
        if (!passMoved) {
            if (consecutiveNoMove >= 1u) break;
            ++consecutiveNoMove;
        }
    }
    return {anyMoved, anyWork, true, false, confirmedActive, passes, isoPassBefore};
}
