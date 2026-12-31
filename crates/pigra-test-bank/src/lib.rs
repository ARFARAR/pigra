// SPDX-License-Identifier: GPL-2.0-only
//! Mocks of `pigra_asm::MmioBank` for tests on the host: `ReadOnlyBank` with
//! fixed values, `RecordingBank` for the writes, and `StatefulBank`, which can
//! imitate the hardware. It needs `std`, so it can only be a dev-dependency.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;

use pigra_asm::MmioBank;

/// A wait for the mirror functions that take one: looks at the condition at most
/// `n` times in each wait, with no clock and no pause. `true` = it held.
pub fn looks(n: u32) -> impl FnMut(&mut dyn FnMut() -> bool) -> bool {
    move |cond| (0..n).any(|_| cond())
}

/// Returns a fixed value for each offset, 0 for an unknown one, and ignores
/// writes.
pub struct ReadOnlyBank {
    regs: HashMap<usize, u32>,
}

impl ReadOnlyBank {
    /// `regs` maps offsets to values.
    pub fn new(regs: HashMap<usize, u32>) -> Self {
        Self { regs }
    }
}

impl MmioBank for ReadOnlyBank {
    fn read32(&self, offset: usize) -> u32 {
        *self.regs.get(&offset).unwrap_or(&0)
    }
    /// Does nothing. To test that a function writes nothing, use
    /// `RecordingBank` and check that `writes` is empty.
    fn write32(&self, _: usize, _: u32) {}
}

/// Records every write. Reads return 0.
pub struct RecordingBank {
    /// Offset and value of each write, in order.
    pub writes: RefCell<Vec<(usize, u32)>>,
}

impl RecordingBank {
    /// A bank without writes.
    pub fn new() -> Self {
        Self {
            writes: RefCell::new(Vec::new()),
        }
    }
}

impl Default for RecordingBank {
    fn default() -> Self {
        Self::new()
    }
}

impl MmioBank for RecordingBank {
    fn read32(&self, _: usize) -> u32 {
        0
    }
    fn write32(&self, offset: usize, val: u32) {
        self.writes.borrow_mut().push((offset, val));
    }
}

/// The hook of [`StatefulBank`] for reads. It gets the registers, the offset, the
/// value there and the number of reads before this one, and returns what the
/// read gives.
pub type ReadHook = Box<dyn Fn(&mut HashMap<usize, u32>, usize, u32, u32) -> u32>;

/// Keeps what is written, and lets a hook decide what a read returns, to
/// imitate the hardware: a busy bit that clears after some polls, or a pending
/// interrupt.
pub struct StatefulBank {
    state: RefCell<HashMap<usize, u32>>,
    /// Offset and value of each write, in order.
    pub writes: RefCell<Vec<(usize, u32)>>,
    read_count: Cell<u32>,
    read_hook: ReadHook,
}

impl StatefulBank {
    /// `initial` has the values of the registers at the start; others are 0.
    pub fn new(
        initial: HashMap<usize, u32>,
        read_hook: impl Fn(&mut HashMap<usize, u32>, usize, u32, u32) -> u32 + 'static,
    ) -> Self {
        Self {
            state: RefCell::new(initial),
            writes: RefCell::new(Vec::new()),
            read_count: Cell::new(0),
            read_hook: Box::new(read_hook),
        }
    }

    /// Number of reads so far.
    pub fn read_count(&self) -> u32 {
        self.read_count.get()
    }
}

impl MmioBank for StatefulBank {
    fn read32(&self, offset: usize) -> u32 {
        let idx = self.read_count.get();
        self.read_count.set(idx + 1);
        let mut state = self.state.borrow_mut();
        let cur = *state.get(&offset).unwrap_or(&0);
        (self.read_hook)(&mut state, offset, cur, idx)
    }
    fn write32(&self, offset: usize, val: u32) {
        self.state.borrow_mut().insert(offset, val);
        self.writes.borrow_mut().push((offset, val));
    }
}
