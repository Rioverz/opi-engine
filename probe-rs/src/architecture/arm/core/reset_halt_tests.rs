//! Cortex-M reset and halt against a timed register model

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use test_case::test_case;

use super::armv6m::Armv6m;
use super::armv7m::{Aircr, Armv7m};
use super::armv8m::Armv8m;
use super::cortex_m::{Dcrsr, Dhcsr};
use super::{CortexMState, Dfsr};
use crate::architecture::arm::communication_interface::SwdSequence;
use crate::architecture::arm::memory::ArmMemoryInterface;
use crate::architecture::arm::sequences::DefaultArmSequence;
use crate::architecture::arm::{ArmError, FullyQualifiedApAddress};
use crate::core::{CommonCoreState, CoreDriver};
use crate::probe::{BitSequence, DebugProbeError};
use crate::{CoreInformation, Error, MemoryInterface, MemoryMappedRegister, WatchpointAccess};

// The DHCSR status bits, which are read-only in the register type.
const S_SLEEP: u32 = 1 << 18;
const S_HALT: u32 = 1 << 17;
const S_REGRDY: u32 = 1 << 16;
const C_DEBUGEN: u32 = 1 << 0;

const HALT_AT: Duration = Duration::from_millis(300);
const SHORT_TIMEOUT: Duration = Duration::from_millis(100);
const LONG_TIMEOUT: Duration = Duration::from_millis(500);
const SLEEPING_TIMEOUT: Duration = Duration::from_millis(1000);
const TINY_TIMEOUT: Duration = Duration::from_millis(10);
// 10 ms wait bound (11 polls and the Sleeping check)
const MAX_READS_10MS: usize = 12;

// The DWT registers and two comparators, DDI 0403E.e C1.8
const DWT: std::ops::Range<u64> = 0xE000_1000..0xE000_2000;
const DWT_CTRL: u64 = 0xE000_1000;
const TWO_COMPARATORS: u32 = 2 << 28;
const UNITS: u64 = 2;
// One write watchpoint on an aligned word in each unit
const ADDRESS: u32 = 0x2000_0100;
const WORD: u32 = 4;
const WRITE: u32 = 0b0110;

fn comp(unit: u64) -> u64 {
    0xE000_1020 + 16 * unit
}

fn function(unit: u64) -> u64 {
    comp(unit) + 8
}

fn watched(unit: u64) -> u32 {
    ADDRESS + WORD * unit as u32
}

/// Cortex-M debug registers whose core halts at a set time after a reset
struct TimedCore {
    /// Last word written per address (DEMCR, DCRDR and the rest)
    words: HashMap<u64, u32>,
    /// When the core reads halted, counted from the reset (None for never)
    halt_after: Option<Duration>,
    /// When a C_HALT write takes effect (None for never)
    halt_request_after: Option<Duration>,
    /// DHCSR reads S_SLEEP while not halted
    sleeping: bool,
    reset_pending: bool,
    reset_at: Option<Instant>,
    halt_requested_at: Option<Instant>,
    /// DHCSR reads are counted between the reset and the first DCRSR write
    counting: bool,
    /// DHCSR reads from the reset to the first DCRSR write
    halt_wait_reads: Arc<AtomicUsize>,
    /// DHCSR reads C_DEBUGEN set
    debugen: bool,
    /// The DWT words. A reset clears all but DWT_CTRL
    dwt: Arc<Mutex<HashMap<u64, u32>>>,
    /// A write to this address fails after the reset
    refused: Option<u64>,
    reset_seen: bool,
}

impl TimedCore {
    fn new(halt_after: Option<Duration>) -> Self {
        Self {
            words: HashMap::new(),
            halt_after,
            halt_request_after: None,
            sleeping: false,
            reset_pending: false,
            reset_at: None,
            halt_requested_at: None,
            counting: false,
            halt_wait_reads: Arc::new(AtomicUsize::new(0)),
            debugen: false,
            dwt: Arc::new(Mutex::new(HashMap::new())),
            refused: None,
            reset_seen: false,
        }
    }

    /// Halting debug on, and a DWT with `ctrl` as DWT_CTRL
    fn with_dwt(mut self, ctrl: u32) -> Self {
        self.debugen = true;
        self.dwt.lock().unwrap().insert(DWT_CTRL, ctrl);
        self
    }

    fn refusing_after_reset(mut self, address: u64) -> Self {
        self.refused = Some(address);
        self
    }

    fn sleeping(mut self, halt_request_after: Option<Duration>) -> Self {
        self.sleeping = true;
        self.halt_request_after = halt_request_after;
        self
    }

    fn passed(since: Option<Instant>, after: Option<Duration>) -> bool {
        matches!((since, after), (Some(since), Some(after)) if since.elapsed() >= after)
    }

    fn read_dhcsr(&mut self) -> u32 {
        if self.reset_pending {
            // Reset done at once, read not counted
            self.reset_pending = false;
            self.reset_at = Some(Instant::now());
            self.counting = true;
        } else if self.counting {
            self.halt_wait_reads.fetch_add(1, Ordering::SeqCst);
        }

        let caught = Self::passed(self.reset_at, self.halt_after);
        let requested = Self::passed(self.halt_requested_at, self.halt_request_after);

        let mut value = S_REGRDY;
        if self.debugen {
            value |= C_DEBUGEN;
        }
        if caught || requested {
            value |= S_HALT;
        } else if self.sleeping {
            value |= S_SLEEP;
        }
        value
    }

    fn write(&mut self, address: u64, value: u32) {
        if address == Aircr::get_mmio_address() && Aircr(value).sysresetreq() {
            self.reset_pending = true;
            self.reset_seen = true;
            self.dwt
                .lock()
                .unwrap()
                .retain(|&address, _| address == DWT_CTRL);
        } else if DWT.contains(&address) {
            self.dwt.lock().unwrap().insert(address, value);
        } else if address == Dhcsr::get_mmio_address() {
            if Dhcsr(value).c_halt() {
                self.halt_requested_at = Some(Instant::now());
            }
        } else if address == Dcrsr::get_mmio_address() {
            self.counting = false;
        } else {
            self.words.insert(address, value);
        }
    }

    fn read(&mut self, address: u64) -> u32 {
        if address == Dhcsr::get_mmio_address() {
            self.read_dhcsr()
        } else if address == Dfsr::get_mmio_address() {
            // No halt reason, so no semihosting check reads memory
            0
        } else if DWT.contains(&address) {
            self.dwt.lock().unwrap().get(&address).copied().unwrap_or(0)
        } else {
            self.words.get(&address).copied().unwrap_or(0)
        }
    }
}

impl MemoryInterface<ArmError> for TimedCore {
    fn read_8(&mut self, _address: u64, _data: &mut [u8]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn read_16(&mut self, _address: u64, _data: &mut [u16]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn read_32(&mut self, address: u64, data: &mut [u32]) -> Result<(), ArmError> {
        for word in data {
            *word = self.read(address);
        }
        Ok(())
    }

    fn read_64(&mut self, _address: u64, _data: &mut [u64]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn write_8(&mut self, _address: u64, _data: &[u8]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn write_16(&mut self, _address: u64, _data: &[u16]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn write_32(&mut self, address: u64, data: &[u32]) -> Result<(), ArmError> {
        for word in data {
            if self.reset_seen && self.refused == Some(address) {
                return Err(ArmError::Timeout);
            }
            self.write(address, *word);
        }
        Ok(())
    }

    fn write_64(&mut self, _address: u64, _data: &[u64]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn flush(&mut self) -> Result<(), ArmError> {
        Ok(())
    }

    fn supports_8bit_transfers(&self) -> Result<bool, ArmError> {
        Ok(false)
    }

    fn supports_native_64bit_access(&mut self) -> bool {
        false
    }
}

impl ArmMemoryInterface for TimedCore {
    fn fully_qualified_address(&self) -> FullyQualifiedApAddress {
        unimplemented!()
    }

    fn base_address(&mut self) -> Result<u64, ArmError> {
        unimplemented!()
    }

    fn get_arm_debug_interface(
        &mut self,
    ) -> Result<&mut dyn crate::architecture::arm::ArmDebugInterface, DebugProbeError> {
        unimplemented!()
    }

    fn generic_status(&mut self) -> Result<crate::architecture::arm::ap::CSW, ArmError> {
        unimplemented!()
    }
}

impl SwdSequence for TimedCore {
    fn swj_sequence(&mut self, _bits: &BitSequence) -> Result<(), DebugProbeError> {
        Ok(())
    }

    fn swj_pins(
        &mut self,
        _pin_out: u32,
        _pin_select: u32,
        _pin_wait: u32,
    ) -> Result<u32, DebugProbeError> {
        Ok(0)
    }
}

#[derive(Clone, Copy)]
enum CoreKind {
    V6m,
    V7m,
    V8m,
}

/// Resets and halts one core on the stub, and returns the result with the DHCSR reads of the
/// halt wait.
fn reset_and_halt(
    kind: CoreKind,
    stub: TimedCore,
    timeout: Duration,
) -> (Result<CoreInformation, Error>, usize) {
    let reads = stub.halt_wait_reads.clone();
    let mut state = CortexMState::new();
    let mut common = CommonCoreState::new(0);
    state.initialize();
    let memory = Box::new(stub);
    let sequence = DefaultArmSequence::create();
    let result = match kind {
        CoreKind::V6m => Armv6m::new(memory, &mut state, &mut common, sequence)
            .unwrap()
            .reset_and_halt(timeout),
        CoreKind::V7m => Armv7m::new(memory, &mut state, &mut common, sequence)
            .unwrap()
            .reset_and_halt(timeout),
        CoreKind::V8m => Armv8m::new(memory, &mut state, &mut common, sequence)
            .unwrap()
            .reset_and_halt(timeout),
    };
    (result, reads.load(Ordering::SeqCst))
}

/// Runs `test` on one core with watchpoints on the stub
fn on_core<R>(kind: CoreKind, stub: TimedCore, test: impl FnOnce(&mut dyn CoreDriver) -> R) -> R {
    let mut state = CortexMState::new();
    let mut common = CommonCoreState::new(0);
    state.initialize();
    let memory = Box::new(stub);
    let sequence = DefaultArmSequence::create();
    match kind {
        CoreKind::V6m => test(&mut Armv6m::new(memory, &mut state, &mut common, sequence).unwrap()),
        CoreKind::V7m => test(&mut Armv7m::new(memory, &mut state, &mut common, sequence).unwrap()),
        CoreKind::V8m => test(&mut Armv8m::new(memory, &mut state, &mut common, sequence).unwrap()),
    }
}

/// Sets a watchpoint in each unit, then resets with or without a halt
fn reset_with_watchpoints(kind: CoreKind, stub: TimedCore, halt: bool) -> Result<(), Error> {
    on_core(kind, stub, |core| {
        for unit in 0..UNITS {
            core.set_hw_watchpoint(watched(unit).into(), WORD, WatchpointAccess::Write)
                .unwrap();
        }
        if halt {
            core.reset_and_halt(LONG_TIMEOUT).map(|_| ())
        } else {
            core.reset()
        }
    })
}

fn timed_out(result: &Result<CoreInformation, Error>) -> bool {
    matches!(result, Err(Error::Arm(ArmError::Timeout)))
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_core_halting_300ms_after_reset_halts_within_a_500ms_timeout(kind: CoreKind) {
    let (result, _) = reset_and_halt(kind, TimedCore::new(Some(HALT_AT)), LONG_TIMEOUT);
    assert!(result.is_ok(), "{result:?}");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_core_halting_300ms_after_reset_times_out_at_100ms(kind: CoreKind) {
    let (result, _) = reset_and_halt(kind, TimedCore::new(Some(HALT_AT)), SHORT_TIMEOUT);
    assert!(timed_out(&result), "{result:?}");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_zero_timeout_on_a_running_core_times_out_after_at_most_two_reads(kind: CoreKind) {
    let (result, reads) = reset_and_halt(kind, TimedCore::new(None), Duration::ZERO);
    assert!(timed_out(&result), "{result:?}");
    assert!(reads <= 2, "{reads} DHCSR reads");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_core_that_never_halts_reads_dhcsr_at_most_12_times_for_a_10ms_timeout(kind: CoreKind) {
    let (result, reads) = reset_and_halt(kind, TimedCore::new(None), TINY_TIMEOUT);
    assert!(timed_out(&result), "{result:?}");
    assert!(reads <= MAX_READS_10MS, "{reads} DHCSR reads");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_sleeping_core_halting_300ms_after_its_halt_request_times_out_at_the_fallbacks_100ms(
    kind: CoreKind,
) {
    let stub = TimedCore::new(None).sleeping(Some(HALT_AT));
    let (result, _) = reset_and_halt(kind, stub, SLEEPING_TIMEOUT);
    assert!(timed_out(&result), "{result:?}");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
#[test_case(CoreKind::V8m ; "v8m")]
fn a_sleeping_core_halting_at_once_in_the_fallback_returns_ok(kind: CoreKind) {
    let stub = TimedCore::new(None).sleeping(Some(Duration::ZERO));
    let (result, _) = reset_and_halt(kind, stub, TINY_TIMEOUT);
    assert!(result.is_ok(), "{result:?}");
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
fn reset_and_reset_and_halt_write_every_watchpoint_back(kind: CoreKind) {
    for halt in [false, true] {
        let stub = TimedCore::new(Some(Duration::ZERO)).with_dwt(TWO_COMPARATORS);
        let dwt = stub.dwt.clone();

        reset_with_watchpoints(kind, stub, halt).unwrap();
        let dwt = dwt.lock().unwrap();
        for unit in 0..UNITS {
            assert_eq!(dwt.get(&comp(unit)), Some(&watched(unit)), "halt {halt}");
            assert_eq!(dwt.get(&function(unit)), Some(&WRITE), "halt {halt}");
        }
    }
}

#[test_case(CoreKind::V6m ; "v6m")]
#[test_case(CoreKind::V7m ; "v7m")]
fn a_watchpoint_the_reset_cannot_write_back_does_not_fail_the_reset(kind: CoreKind) {
    for halt in [false, true] {
        let stub = TimedCore::new(Some(Duration::ZERO))
            .with_dwt(TWO_COMPARATORS)
            .refusing_after_reset(comp(0));
        let dwt = stub.dwt.clone();

        let result = reset_with_watchpoints(kind, stub, halt);
        assert!(result.is_ok(), "halt {halt}: {result:?}");
        // Unit 0 stays off, unit 1 is written back
        let dwt = dwt.lock().unwrap();
        assert_eq!(dwt.get(&function(0)), Some(&0), "halt {halt}");
        assert_eq!(dwt.get(&function(1)), Some(&WRITE), "halt {halt}");
    }
}
