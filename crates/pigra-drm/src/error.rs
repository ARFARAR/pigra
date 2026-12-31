// SPDX-License-Identifier: GPL-2.0-only
//! Error types of the V3D mirror. Every failure is returned to the caller,
//! never silently absorbed.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProbeError {
    /// HW-reported tech version disagrees with the device-tree match data.
    VersionMismatch { device_tree: u32, hardware: u32 },
    /// Multicore probing not implemented yet — mirrors the WARN_ON in v3d_drv.c.
    MultiCoreNotSupported { cores: u32 },
    /// MMU VA or PA width field is too small; `va_width - 32` shift would underflow.
    /// Mirrors the WARN_ON guard in bcm2712_iommu_init for the IOMMU counterpart.
    AddressWidthTooSmall {
        va_field: u32,
        pa_field: u32,
        min: u32,
    },
}

/// MMU operation errors. The polling loops use a finite `max_iters` budget
/// instead of the kernel `wait_for` macro; an exhausted budget surfaces here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MmuError {
    /// MMUC `FLUSHING` bit did not clear within the allowed iterations.
    FlushTimeout,
    /// MMU_CTL `TLB_CLEARING` bit did not clear within the allowed iterations.
    TlbClearTimeout,
}

/// SMS reset polling error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmsError {
    /// REE_CS state remained in `ISOLATING_FOR_RESET` / `RESETTING` past `max_iters`.
    ResetStuckInTransient,
}

/// TEE-side SMS polling error.
///
/// Mirrors the error path in upstream `v3d_resume_sms` (v3d_power.c:11-28),
/// which returns `-ETIMEDOUT` on poll failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TeeError {
    /// TEE_CS state did not reach `IDLE` within `max_iters` after writing
    /// `V3D_SMS_CLEAR_POWER_OFF`. Indicates SMS is stuck in a post-power-cycle
    /// transient and `sms::reset` cannot proceed.
    StuckInTransient,
}

/// Cache-maintenance polling errors. Polling loops use a finite `max_iters`
/// budget instead of the kernel `wait_for` macro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheError {
    /// L2TCACTL `TMUWCF` did not clear within `max_iters`.
    TmuWcfTimeout,
    /// L2TCACTL `L2TFLS` did not clear within `max_iters` after a clean.
    L2tCleanTimeout,
    /// Both of the above in one clean: the second wait runs after a failed
    /// first one (7.4 v3d_gem.c:233-245).
    TmuWcfAndL2tCleanTimeout,
}

/// GMP (Global Memory Protection) polling errors — from `pigra_drm::gmp`.
/// Mirrors upstream's DRM_ERROR "Failed to wait for safe GMP shutdown"
/// (7.2 `v3d_gem.c:49` — 7.1 branch — and `:60` for the pre-71 branch).
/// Upstream `v3d_idle_axi` returns `void` and only logs, so callers cannot
/// distinguish success from timeout; we surface the timeout so the caller
/// can decide. Callers that want upstream's
/// log-and-continue shape (e.g. runtime_suspend mirroring 7.2
/// `v3d_power.c:60`, whose `v3d_idle_axi` call is `void`) discard the `Err`
/// themselves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GmpError {
    /// `V3D_GMP_STATUS` never drained (`RD_COUNT | WR_COUNT | CFG_BUSY`
    /// stayed non-zero) within `max_iters` after `STOP_REQ`.
    IdleTimeout,
}

/// Errors from `pigra_drm::submit`'s test-only synchronous poller (`submit_cl_sync`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SubmitError {
    /// Binner CL (CT0) did not complete within `max_iters`.
    BinTimeout,
    /// Render CL (CT1) did not complete within `max_iters`.
    RenderTimeout,
}

/// Errors from `pigra_drm::perfmon` pure-MMIO helpers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PerfmonError {
    /// `counters.len()` was 0 or exceeded 32 (the HW counter file width).
    InvalidCounterCount { got: usize },
    /// `values.len()` was smaller than `ncounters` — capture would OOB.
    ValuesBufferTooSmall { need: usize, got: usize },
}
