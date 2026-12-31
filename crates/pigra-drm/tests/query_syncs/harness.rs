// SPDX-License-Identifier: GPL-2.0-only
//! Compiled and run by `tests/query_syncs_unwind.rs`: the query parser of
//! `kernel/v3d/drm.rs` over stub kernel types.

use std::cell::{Cell, RefCell};
use std::ops::Deref;

include!(env!("QUERY_SYNCS_ITEMS"));

// ---- the kernel's side -----------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Error(i32);
type Result<T = ()> = core::result::Result<T, Error>;
const ENOENT: Error = Error(2);
const ENOMEM: Error = Error(12);
const EFAULT: Error = Error(14);
const EINVAL: Error = Error(22);
struct Flags;
const GFP_KERNEL: Flags = Flags;

mod bindings {
    #[allow(non_camel_case_types)]
    pub struct drm_file;
}

thread_local! {
    /// References the parser holds on each syncobj; handle `h` is entry `h - 1`.
    static REFS: RefCell<Vec<i32>> = const { RefCell::new(Vec::new()) };
    /// Live allocations, and how many more may succeed.
    static LIVE: Cell<i32> = const { Cell::new(0) };
    static ALLOCS_LEFT: Cell<usize> = const { Cell::new(usize::MAX) };
    /// User memory from address `USER_BASE`; a read past its end faults.
    static USER: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}
const USER_BASE: usize = 0x1000;

fn alloc() -> Result {
    let left = ALLOCS_LEFT.get();
    if left == 0 {
        return Err(ENOMEM);
    }
    ALLOCS_LEFT.set(left - 1);
    LIVE.set(LIVE.get() + 1);
    Ok(())
}

struct KVVec<T> {
    v: Vec<T>,
    capacity: usize,
}

impl<T> KVVec<T> {
    const fn new() -> Self {
        KVVec {
            v: Vec::new(),
            capacity: 0,
        }
    }
    fn with_capacity(n: usize, flags: Flags) -> Result<Self> {
        let mut out = Self::new();
        out.reserve(n, flags)?;
        Ok(out)
    }
    fn reserve(&mut self, n: usize, _: Flags) -> Result {
        if self.v.len() + n > self.capacity {
            alloc()?;
            if self.capacity != 0 {
                LIVE.set(LIVE.get() - 1);
            }
            self.capacity = self.v.len() + n;
        }
        Ok(())
    }
    fn push(&mut self, value: T, flags: Flags) -> Result {
        self.reserve(1, flags)?;
        self.v.push(value);
        Ok(())
    }
}

impl<T> Deref for KVVec<T> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.v
    }
}

impl<T> Drop for KVVec<T> {
    fn drop(&mut self) {
        if self.capacity != 0 {
            LIVE.set(LIVE.get() - 1);
        }
    }
}

struct UserPtr(usize);
impl UserPtr {
    fn from_addr(addr: usize) -> Self {
        UserPtr(addr)
    }
}
struct UserSlice(usize, usize);
impl UserSlice {
    fn new(ptr: UserPtr, len: usize) -> Self {
        UserSlice(ptr.0, len)
    }
    fn reader(self) -> Self {
        self
    }
    fn read<T: Copy>(&mut self) -> Result<T> {
        let size = core::mem::size_of::<T>();
        if size > self.1 {
            return Err(EFAULT);
        }
        let at = self.0.checked_sub(USER_BASE).ok_or(EFAULT)?;
        let value = USER.with_borrow(|user| {
            let bytes = user.get(at..at + size).ok_or(EFAULT)?;
            // SAFETY: `bytes` holds `size` bytes; the callers read integers.
            Ok(unsafe { bytes.as_ptr().cast::<T>().read_unaligned() })
        })?;
        self.0 += size;
        self.1 -= size;
        Ok(value)
    }
}

type Syncobj = *mut core::ffi::c_void;

unsafe fn pigra_v3d_syncobj_get(_: *mut bindings::drm_file, handle: u32) -> Syncobj {
    REFS.with_borrow_mut(|refs| match refs.get_mut((handle as usize).wrapping_sub(1)) {
        Some(count) => {
            *count += 1;
            handle as usize as Syncobj
        }
        None => core::ptr::null_mut(),
    })
}
unsafe fn pigra_v3d_syncobj_put_only(p: Syncobj) {
    REFS.with_borrow_mut(|refs| {
        let count = &mut refs[p as usize - 1];
        assert!(*count > 0, "syncobj {p:?} put without a reference");
        *count -= 1;
    });
}
unsafe fn pigra_v3d_syncobj_reset_and_put(p: Syncobj) {
    unsafe { pigra_v3d_syncobj_put_only(p) }
}
unsafe fn pigra_v3d_syncobj_attach_fence_and_put(p: Syncobj, _: *mut core::ffi::c_void) {
    unsafe { pigra_v3d_syncobj_put_only(p) }
}
unsafe fn pigra_v3d_syncobj_is_signaled(_: Syncobj) -> i32 {
    0
}

// ---- the cases -------------------------------------------------------------

/// The parse of a performance query extension (`parse_cpu_submit_extensions`),
/// a superset of the timestamp ones: one array of handles, then the id arrays.
fn parse(syncs: u64, ids: u64, count: usize, nperfmons: usize) -> Result<(OutSyncGuard, usize)> {
    let mut guard = OutSyncGuard::new();
    resolve_syncs_array(core::ptr::null_mut(), syncs, count, &mut guard)?;
    let ids = read_kperfmon_ids(ids, count, nperfmons)?;
    Ok((guard, ids.iter().map(|inner| inner.len()).sum()))
}

/// Lays out the handles, the outer and the inner id arrays, in that order.
/// `keep` bytes of user memory are readable.
fn case(handles: &[u32], nperfmons: usize, keep: usize, allocs: usize) -> Result {
    let count = handles.len();
    let outer = USER_BASE + 4 * count;
    let inner = outer + 8 * count;
    let mut user: Vec<u8> = handles.iter().flat_map(|h| h.to_ne_bytes()).collect();
    for i in 0..count {
        user.extend(((inner + 4 * nperfmons * i) as u64).to_ne_bytes());
    }
    user.resize(user.len() + 4 * nperfmons * count, 0);
    user.truncate(keep);
    USER.set(user);
    REFS.set(vec![0; HANDLES]);
    LIVE.set(0);
    ALLOCS_LEFT.set(allocs);

    let parsed = parse(USER_BASE as u64, outer as u64, count, nperfmons);
    let result = match parsed {
        Ok((guard, ids)) => {
            assert_eq!(ids, count * nperfmons);
            let held: i32 = REFS.with_borrow(|refs| refs.iter().sum());
            assert_eq!(held as usize, count, "a parsed query holds one reference");
            drop(guard);
            Ok(())
        }
        Err(e) => Err(e),
    };
    let context = format!("{handles:?} nperfmons {nperfmons} keep {keep} allocs {allocs}");
    REFS.with_borrow(|refs| assert!(refs.iter().all(|&r| r == 0), "leak {refs:?}: {context}"));
    assert_eq!(LIVE.get(), 0, "allocation leak: {context}");
    result
}

/// Handles `1..=HANDLES` resolve.
const HANDLES: usize = 4;
const BAD_HANDLE: u32 = 99;
const ALL: usize = usize::MAX;

fn main() {
    for count in 0..=HANDLES {
        for nperfmons in [0, 1, 3] {
            let good: Vec<u32> = (1..=count as u32).collect();
            assert_eq!(case(&good, nperfmons, ALL, ALL), Ok(()));
            // The same syncobj in every query: one reference for each.
            assert_eq!(case(&vec![1; count], nperfmons, ALL, ALL), Ok(()));

            // An unknown handle at every index.
            for bad in 0..count {
                let mut handles = good.clone();
                handles[bad] = BAD_HANDLE;
                assert_eq!(case(&handles, nperfmons, ALL, ALL), Err(ENOENT));
            }
            // A fault at every element of the three arrays.
            let bytes = count * (4 + 8 + 4 * nperfmons);
            for keep in (0..bytes).step_by(4) {
                assert_eq!(case(&good, nperfmons, keep, ALL), Err(EFAULT));
            }
            // Every allocation failing.
            let mut allocs = 0;
            while let Err(e) = case(&good, nperfmons, ALL, allocs) {
                assert_eq!(e, ENOMEM);
                allocs += 1;
            }
            assert!(count == 0 || allocs >= 3, "the arrays are allocated");
        }
    }
}
