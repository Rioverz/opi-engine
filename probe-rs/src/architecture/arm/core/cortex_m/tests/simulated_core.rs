//! Simulated Cortex-M debug registers, read and written in any order

use super::{C_DEBUGEN, C_HALT, C_STEP, DFSR, DHCSR, KEY, S_HALT};
use crate::architecture::arm::core::{
    CortexMState, armv6m::Armv6m, armv7m::Armv7m, armv8m::Armv8m,
};
use crate::architecture::arm::{
    ArmDebugInterface, ArmError, FullyQualifiedApAddress, ap::CSW, memory::ArmMemoryInterface,
    sequences::DefaultArmSequence,
};
use crate::core::{CommonCoreState, CoreDriver};
use crate::semihosting::{ExitErrorDetails, SemihostingCommand};
use crate::{BreakpointCause, CoreStatus, HaltReason, MemoryInterface, probe::DebugProbeError};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard};

const DCRSR: u64 = 0xE000_EDF4;
const DCRDR: u64 = 0xE000_EDF8;
const REGISTER_WRITE: u32 = 1 << 16;
const REGISTER_SELECT: u32 = 0x7F;
const S_REGRDY: u32 = 1 << 16;
const S_RESET_ST: u32 = 1 << 25;
const DFSR_HALTED: u32 = 1 << 0;
const DFSR_BKPT: u32 = 1 << 1;
const DFSR_DWTTRAP: u32 = 1 << 2;
const PC: usize = 15;
const SYS_EXIT: u32 = 0x18;
const SEMIHOSTING_TRAP: [u8; 2] = 0xBEAB_u16.to_le_bytes();
const USER_BREAKPOINT: [u8; 2] = 0xBE00_u16.to_le_bytes();
const NOP: [u8; 2] = 0xBF00_u16.to_le_bytes();
// The DWT registers, DDI 0403E.e C1.8
const DWT: std::ops::Range<u64> = 0xE000_1000..0xE000_2000;
// FP_CTRL and the first FP_COMP, DDI 0403E.e C1.11: NUM_CODE[7:4], KEY and ENABLE, revision 0
const FP_CTRL: u64 = 0xE000_2000;
const FP_COMP0: u64 = 0xE000_2008;
const FP_CTRL_KEY: u32 = 1 << 1;
const FP_CTRL_ENABLE: u32 = 1 << 0;
const FP_CTRL_NUM_CODE_SHIFT: u32 = 4;
const FP_COMP_ENABLE: u32 = 1 << 0;
// REPLACE[31:30] of a revision 1 unit: the lower halfword, the upper one or both
const FP_COMP_REPLACE_SHIFT: u32 = 30;
const FP_COMP_LOWER: u32 = 0b01;
const FP_COMP_UPPER: u32 = 0b10;
const FP_COMP_WORD: u32 = 0x1FFF_FFFC;

/// A core that is not halted: running, sleeping or locked up
pub const NOT_HALTED: [(u32, CoreStatus); 3] = [
    (0, CoreStatus::Running),
    (1 << 18, CoreStatus::Sleeping),
    (1 << 19, CoreStatus::LockedUp),
];

pub struct Registers {
    /// S_HALT, S_SLEEP and S_LOCKUP bits of DHCSR
    pub state: u32,
    /// Sticky S_RESET_ST, cleared by a DHCSR read
    pub reset: bool,
    /// Resets the core at the next release from halt
    pub reset_on_release: bool,
    /// The first DHCSR read after a step finds the core running
    pub slow_step: bool,
    /// Reads of r0, one for each decoded call
    pub decodes: usize,
    /// Steps the core was given
    pub steps: usize,
    /// A step also hits a watchpoint
    pub step_hits_watchpoint: bool,
    /// The DWT words, read back as last written or set by the test
    pub dwt: HashMap<u64, u32>,
    /// Breakpoint units of the FPB, none by default
    pub fpb_units: u32,
    /// A read of this address fails
    pub failing_read: Option<u64>,
    /// Every word written, in order
    pub writes: Vec<(u64, u32)>,
    fpb_enabled: bool,
    fp_comp: HashMap<u64, u32>,
    stepping: bool,
    dfsr: u32,
    core: [u32; 128],
    transfer: u32,
    instruction: [u8; 2],
}

impl Registers {
    fn halt_at(&mut self, pc: u32, instruction: [u8; 2]) {
        self.state = S_HALT;
        self.dfsr = DFSR_BKPT;
        self.core[PC] = pc;
        self.instruction = instruction;
    }

    /// Halts on the trap of an exit call with this reason
    pub fn halt_on_call(&mut self, pc: u32, reason: u32) {
        self.halt_at(pc, SEMIHOSTING_TRAP);
        self.core[0] = SYS_EXIT;
        self.core[1] = reason;
    }

    /// Halts on a breakpoint instruction that is no call
    pub fn halt_on_user_breakpoint(&mut self, pc: u32) {
        self.halt_at(pc, USER_BREAKPOINT);
    }

    /// Halts on a hardware breakpoint, at an instruction that is no `BKPT`
    pub fn halt_on_hardware_breakpoint(&mut self, pc: u32) {
        self.halt_at(pc, NOP);
    }

    /// The program counter
    pub fn pc(&self) -> u32 {
        self.core[PC]
    }

    /// Halts with `dfsr`, at an instruction that is no `BKPT`
    pub fn halt_with(&mut self, pc: u32, dfsr: u32) {
        self.halt_at(pc, NOP);
        self.dfsr = dfsr;
    }

    /// Puts the trap of an exit call with this reason at the PC, not run yet
    pub fn put_call(&mut self, reason: u32) {
        self.instruction = SEMIHOSTING_TRAP;
        self.core[0] = SYS_EXIT;
        self.core[1] = reason;
    }

    /// Puts a breakpoint instruction that is no call at the PC, not run yet
    pub fn put_user_breakpoint(&mut self) {
        self.instruction = USER_BREAKPOINT;
    }

    fn read(&mut self, address: u64) -> u32 {
        match address {
            DHCSR => {
                let reset = if std::mem::take(&mut self.reset) {
                    S_RESET_ST
                } else {
                    0
                };
                let state = if std::mem::take(&mut self.stepping) {
                    0
                } else {
                    self.state
                };
                let halt = if state & S_HALT != 0 { C_HALT } else { 0 };
                state | halt | S_REGRDY | C_DEBUGEN | reset
            }
            DFSR => self.dfsr,
            DCRDR => self.transfer,
            address if DWT.contains(&address) => self.dwt.get(&address).copied().unwrap_or(0),
            FP_CTRL => self.fpb_units << FP_CTRL_NUM_CODE_SHIFT | u32::from(self.fpb_enabled),
            address if self.is_fp_comp(address) => self.fp_comp.get(&address).copied().unwrap_or(0),
            _ => 0,
        }
    }

    fn is_fp_comp(&self, address: u64) -> bool {
        (FP_COMP0..FP_COMP0 + 4 * u64::from(self.fpb_units)).contains(&address)
    }

    /// Whether an enabled breakpoint unit holds the PC
    fn breakpoint_at_pc(&self) -> bool {
        let pc = self.core[PC];
        self.fpb_enabled
            && self.fp_comp.values().any(|comp| {
                let holds_pc = match comp >> FP_COMP_REPLACE_SHIFT {
                    // The whole address, as Armv8-M has it
                    0 => comp & !FP_COMP_ENABLE == pc,
                    replace => {
                        let half = if pc & 0b10 == 0 {
                            FP_COMP_LOWER
                        } else {
                            FP_COMP_UPPER
                        };
                        replace & half != 0 && comp & FP_COMP_WORD == pc & FP_COMP_WORD
                    }
                };
                comp & FP_COMP_ENABLE != 0 && holds_pc
            })
    }

    fn write(&mut self, address: u64, value: u32) {
        self.writes.push((address, value));
        match address {
            DFSR => self.dfsr &= !value,
            DCRDR => self.transfer = value,
            DCRSR => {
                let register = (value & REGISTER_SELECT) as usize;
                if value & REGISTER_WRITE != 0 {
                    self.core[register] = self.transfer;
                } else {
                    self.transfer = self.core[register];
                    self.decodes += usize::from(register == 0);
                }
            }
            DHCSR if value & KEY == KEY => self.control(value),
            address if DWT.contains(&address) => {
                self.dwt.insert(address, value);
            }
            FP_CTRL if value & FP_CTRL_KEY != 0 => self.fpb_enabled = value & FP_CTRL_ENABLE != 0,
            address if self.is_fp_comp(address) => {
                self.fp_comp.insert(address, value);
            }
            _ => {}
        }
    }

    fn control(&mut self, value: u32) {
        if value & C_HALT != 0 {
            if self.state & S_HALT == 0 {
                self.state = S_HALT;
                self.dfsr |= DFSR_HALTED;
            }
            return;
        }
        if value & C_STEP != 0 {
            self.steps += 1;
            self.stepping = self.slow_step;
            // A breakpoint unit or instruction halts again at its own address
            if self.breakpoint_at_pc()
                || matches!(self.instruction, SEMIHOSTING_TRAP | USER_BREAKPOINT)
            {
                self.dfsr |= DFSR_BKPT;
            } else {
                self.core[PC] += 2;
                self.dfsr |= DFSR_HALTED;
                if self.step_hits_watchpoint {
                    self.dfsr |= DFSR_DWTTRAP;
                }
            }
        } else {
            self.state = 0;
        }
        self.reset |= std::mem::take(&mut self.reset_on_release);
    }
}

#[derive(Clone)]
pub struct Simulation(Arc<Mutex<Registers>>);

impl Simulation {
    fn new() -> Self {
        Self(Arc::new(Mutex::new(Registers {
            state: 0,
            reset: false,
            reset_on_release: false,
            slow_step: false,
            stepping: false,
            decodes: 0,
            steps: 0,
            step_hits_watchpoint: false,
            dwt: HashMap::new(),
            fpb_units: 0,
            failing_read: None,
            writes: Vec::new(),
            fpb_enabled: false,
            fp_comp: HashMap::new(),
            dfsr: 0,
            core: [0; 128],
            transfer: 0,
            instruction: [0; 2],
        })))
    }

    pub fn registers(&self) -> MutexGuard<'_, Registers> {
        self.0.lock().unwrap()
    }
}

/// Runs a test on each Cortex-M core, attached while it was running
pub fn on_each_core(test: impl Fn(&str, &mut dyn CoreDriver, &Simulation)) {
    let attached = || {
        let mut state = CortexMState::new();
        state.initialize();
        (Simulation::new(), state)
    };
    on_each_core_from(attached, test);
}

/// Runs a test on each Cortex-M core with DWT watchpoints, attached while it was running
pub fn on_each_core_with_dwt(test: impl Fn(&str, &mut dyn CoreDriver, &Simulation)) {
    let sequence = DefaultArmSequence::create;
    let attached = || {
        let mut state = CortexMState::new();
        state.initialize();
        (Simulation::new(), state)
    };

    let (simulation, mut state) = attached();
    let memory = Box::new(simulation.clone());
    let mut common = CommonCoreState::new(0);
    let mut core = Armv6m::new(memory, &mut state, &mut common, sequence()).unwrap();
    test("ARMv6-M", &mut core, &simulation);

    let (simulation, mut state) = attached();
    let memory = Box::new(simulation.clone());
    let mut common = CommonCoreState::new(0);
    let mut core = Armv7m::new(memory, &mut state, &mut common, sequence()).unwrap();
    test("ARMv7-M", &mut core, &simulation);
}

fn on_each_core_from(
    attached: impl Fn() -> (Simulation, CortexMState),
    test: impl Fn(&str, &mut dyn CoreDriver, &Simulation),
) {
    let sequence = DefaultArmSequence::create;

    let (simulation, mut state) = attached();
    let memory = Box::new(simulation.clone());
    let mut common = CommonCoreState::new(0);
    let mut core = Armv6m::new(memory, &mut state, &mut common, sequence()).unwrap();
    test("ARMv6-M", &mut core, &simulation);

    let (simulation, mut state) = attached();
    let memory = Box::new(simulation.clone());
    let mut common = CommonCoreState::new(0);
    let mut core = Armv7m::new(memory, &mut state, &mut common, sequence()).unwrap();
    test("ARMv7-M", &mut core, &simulation);

    let (simulation, mut state) = attached();
    let memory = Box::new(simulation.clone());
    let mut common = CommonCoreState::new(0);
    let mut core = Armv8m::new(memory, &mut state, &mut common, sequence()).unwrap();
    test("ARMv8-M", &mut core, &simulation);
}

/// Status of a core halted on the call of `halt_on_call`
pub fn halted_on_call(reason: u32) -> CoreStatus {
    halted_on_breakpoint(BreakpointCause::Semihosting(SemihostingCommand::ExitError(
        ExitErrorDetails {
            reason,
            exit_status: None,
            subcode: None,
        },
    )))
}

pub fn halted_on_breakpoint(cause: BreakpointCause) -> CoreStatus {
    CoreStatus::Halted(HaltReason::Breakpoint(cause))
}

impl MemoryInterface<ArmError> for Simulation {
    fn supports_native_64bit_access(&mut self) -> bool {
        false
    }

    fn read_64(&mut self, _address: u64, _data: &mut [u64]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn read_32(&mut self, address: u64, data: &mut [u32]) -> Result<(), ArmError> {
        for (address, value) in (address..).step_by(4).zip(data) {
            let mut registers = self.registers();
            if registers.failing_read == Some(address) {
                return Err(ArmError::Timeout);
            }
            *value = registers.read(address);
        }
        Ok(())
    }

    fn read_16(&mut self, _address: u64, _data: &mut [u16]) -> Result<(), ArmError> {
        unimplemented!()
    }

    // Only the instruction at the PC can be read
    fn read_8(&mut self, address: u64, data: &mut [u8]) -> Result<(), ArmError> {
        let registers = self.registers();
        assert_eq!(address, u64::from(registers.core[PC]));
        data.copy_from_slice(&registers.instruction);
        Ok(())
    }

    fn write_64(&mut self, _address: u64, _data: &[u64]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn write_32(&mut self, address: u64, data: &[u32]) -> Result<(), ArmError> {
        for (address, value) in (address..).step_by(4).zip(data) {
            self.registers().write(address, *value);
        }
        Ok(())
    }

    fn write_16(&mut self, _address: u64, _data: &[u16]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn write_8(&mut self, _address: u64, _data: &[u8]) -> Result<(), ArmError> {
        unimplemented!()
    }

    fn supports_8bit_transfers(&self) -> Result<bool, ArmError> {
        Ok(true)
    }

    fn flush(&mut self) -> Result<(), ArmError> {
        Ok(())
    }
}

impl ArmMemoryInterface for Simulation {
    fn fully_qualified_address(&self) -> FullyQualifiedApAddress {
        FullyQualifiedApAddress::v1_with_default_dp(0)
    }

    fn base_address(&mut self) -> Result<u64, ArmError> {
        unimplemented!()
    }

    fn get_arm_debug_interface(&mut self) -> Result<&mut dyn ArmDebugInterface, DebugProbeError> {
        unimplemented!()
    }

    fn generic_status(&mut self) -> Result<CSW, ArmError> {
        unimplemented!()
    }
}
