//! Register types and the core interface for armv7-M

use super::{
    CortexMState, Dfsr,
    cortex_m::{
        Mvfr0, SLEEPING_HALT_TIMEOUT, clear_dfsr_if_set, clear_step_before_reset, exit_halt,
        read_debug_status,
    },
    dwt_watchpoint,
    registers::cortex_m::{
        CORTEX_M_CORE_REGISTERS, CORTEX_M_WITH_FP_CORE_REGISTERS, FP, PC, RA, SP,
    },
};
use crate::core::{CommonCoreState, CoreDriver};
use crate::{
    BreakpointCause, CoreRegister, CoreType, InstructionSet, MemoryInterface,
    architecture::arm::{
        ArmError, core::registers::cortex_m::XPSR, memory::ArmMemoryInterface,
        sequences::ArmDebugSequence,
    },
    core::{
        Architecture, CoreInformation, CoreInterface, CoreRegisters, CoreStatus, HaltReason,
        MemoryMappedRegister, RegisterId, RegisterValue, VectorCatchCondition, WatchpointAccess,
    },
    error::Error,
    memory::{CoreMemoryInterface, valid_32bit_address},
};
use bitfield::bitfield;
use std::{
    mem::size_of,
    sync::Arc,
    time::{Duration, Instant},
};

bitfield! {
    /// Debug Halting Control and Status Register, DHCSR (see armv7-M Architecture Reference Manual C1.6.2)
    ///
    /// To write this register successfully, you need to set the debug key via [`Dhcsr::enable_write`] first!
    #[derive(Copy, Clone)]
    pub struct Dhcsr(pub u32);
    impl Debug;
    /// Indicates whether the processor has been reset since the last read of DHCSR:
    /// `0`: No reset since last DHCSR read.\
    /// `1`: At least one reset since last DHCSR read.
    ///
    /// This is a sticky bit, that clears to `0` on a read of DHCSR.
    pub s_reset_st, _: 25;
    /// When not in Debug state, indicates whether the processor has completed
    /// the execution of an instruction since the last read of DHCSR:
    ///
    /// `0`: No instruction has completed since last DHCSR read.\
    /// `1`: At least one instructions has completed since last DHCSR read.
    ///
    /// This is a sticky bit, that clears to `0` on a read of DHCSR.
    ///
    /// This bit is UNKNOWN:
    ///
    /// - after a Local reset, but is set to `1` as soon as the processor completes
    /// execution of an instruction.
    /// - when S_LOCKUP is set to 1.
    /// - when S_HALT is set to 1.
    ///
    /// When the processor is not in Debug state, a debugger can check this bit to
    /// determine if the processor is stalled on a load, store or fetch access.
    pub s_retire_st, _: 24;
    ///  Indicates whether the processor is locked up because of an unrecoverable
    /// exception:
    ///
    /// `0`: Not locked up.\
    /// `1`: Locked up.
    ///
    /// See Unrecoverable exception cases on page B1-206 for more information.
    ///
    /// This bit can only read as `1` when accessed by a remote debugger using the
    /// DAP. The value of `1` indicates that the processor is running but locked up.
    ///
    /// The bit clears to `0` when the processor enters Debug state.
    pub s_lockup, _: 19;
    /// Indicates whether the processor is sleeping:
    ///
    /// `0`: Not sleeping.\
    /// `1`: Sleeping.
    ///
    /// The debugger must set the DHCSR.C_HALT bit to `1` to gain control, or
    /// wait for an interrupt or other wakeup event to wakeup the system
    pub s_sleep, _: 18;
    /// Indicates whether the processor is in Debug state:
    ///
    /// `0`: Not in Debug state.\
    /// `1`: In Debug state.
    pub s_halt, _: 17;
    /// A handshake flag for transfers through the DCRDR:
    ///
    /// - Writing to DCRSR clears the bit to 0.
    /// - Completion of the DCRDR transfer then sets the bit to 1.
    ///
    /// For more information about DCRDR transfers see Debug Core Register
    /// Data Register, DCRDR on page C1-292.
    ///
    /// `0`: There has been a write to the DCRDR, but the transfer is not complete.\
    /// `1`: The transfer to or from the DCRDR is complete.
    ///
    /// This bit is only valid when the processor is in Debug state, otherwise the
    /// bit is UNKNOWN.
    pub s_regrdy, _: 16;
    /// Allow imprecise entry to Debug state. The actions on writing to this bit are:
    ///
    /// `0`: No action.\
    /// `1`: Allow imprecise entry to Debug state, for example by forcing any stalled load
    /// or store instruction to complete.
    ///
    /// Setting this bit to `1` allows a debugger to request imprecise entry to Debug state.
    ///
    /// The effect of setting this bit to `1` is UNPREDICTABLE unless the DHCSR write also sets
    /// C_DEBUGEN and C_HALT to 1. This means that if the processor is not already in Debug
    /// state it enters Debug state when the stalled instruction completes.
    ///
    /// Writing `1` to this bit makes the state of the memory system UNPREDICTABLE. Therefore, if a
    /// debugger writes `1` to this bit it must reset the processor before leaving Debug state.
    ///
    /// **Note**
    ///
    /// - A debugger can write to the DHCSR to clear this bit to 0. However, this does not
    /// remove the UNPREDICTABLE state of the memory system caused by setting C_SNAPSTALL to 1.
    /// - The architecture does not guarantee that setting this bit to `1` will force entry to Debug state.
    /// - Arm strongly recommends that a value of `1` is never written to C_SNAPSTALL when
    /// the processor is in Debug state.
    ///
    /// A power-on reset sets this bit to `0`.
    pub c_snapstall, set_c_snapstall: 5;
    /// When debug is enabled, the debugger can write to this bit to mask
    /// PendSV, SysTick and external configurable interrupts:
    ///
    /// `0`: Do not mask.\
    /// `1`: Mask PendSV, SysTick and external configurable interrupts.
    ///
    /// The effect of any attempt to change the value of this bit is UNPREDICTABLE
    /// unless both:
    ///
    /// - before the write to DHCSR, the value of the C_HALT bit is `1`.
    /// - the write to the DHCSR that changes the C_MASKINTS bit also
    /// writes `1` to the C_HALT bit.
    ///
    /// This means that a single write to DHCSR cannot set the C_HALT to `0` and
    /// change the value of the C_MASKINTS bit.
    ///
    /// The bit does not affect NMI. When DHCSR.C_DEBUGEN is set to `0`, the
    /// value of this bit is UNKNOWN.
    ///
    /// For more information about the use of this bit see Table C1-9 on
    /// page C1-282.
    ///
    /// This bit is UNKNOWN after a power-on reset.
    pub c_maskints, set_c_maskints: 3;
    /// Processor step bit. The effects of writes to this bit are:
    ///
    /// `0`: Single-stepping disabled.\
    /// `1`: Single-stepping enabled.
    ///
    /// For more information about the use of this bit see Table C1-9 on
    /// page C1-282.
    ///
    /// This bit is UNKNOWN after a power-on reset.
    pub c_step, set_c_step: 2;
    /// Processor halt bit. The effects of writes to this bit are:
    ///
    /// `0`: Request a halted processor to run.\
    /// `1`: Request a running processor to halt.
    ///
    /// Table C1-9 on page C1-282 shows the effect of writes to this bit when the
    /// processor is in Debug state.
    ///
    /// This bit is `0` after a System reset
    pub c_halt, set_c_halt: 1;
    ///  Halting debug enable bit:
    ///
    /// `0`: Halting debug disabled.\
    /// `1`: Halting debug enabled.
    ///
    /// If a debugger writes to DHCSR to change the value of this bit from `0` to
    /// `1`, it must also write `0` to the C_MASKINTS bit, otherwise behavior is UNPREDICTABLE.
    ///
    /// This bit can only be written from the DAP. Access to the DHCSR from
    /// software running on the processor is IMPLEMENTATION DEFINED.
    ///
    /// However, writes to this bit from software running on the processor are ignored.
    ///
    /// This bit is `0` after a power-on reset.
    pub c_debugen, set_c_debugen: 0;
}

impl Dhcsr {
    /// This function sets the bit to enable writes to this register.
    pub fn enable_write(&mut self) {
        self.0 &= !(0xffff << 16);
        self.0 |= 0xa05f << 16;
    }
}

impl From<u32> for Dhcsr {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl From<Dhcsr> for u32 {
    fn from(value: Dhcsr) -> Self {
        value.0
    }
}

impl MemoryMappedRegister<u32> for Dhcsr {
    const ADDRESS_OFFSET: u64 = 0xE000_EDF0;
    const NAME: &'static str = "DHCSR";
}

/// Debug Core Register Data Register, DCRDR (see armv7-M Architecture Reference Manual C1.6.3)
#[derive(Debug, Copy, Clone)]
pub struct Dcrdr(pub u32);

impl From<u32> for Dcrdr {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl From<Dcrdr> for u32 {
    fn from(value: Dcrdr) -> Self {
        value.0
    }
}

impl MemoryMappedRegister<u32> for Dcrdr {
    const ADDRESS_OFFSET: u64 = 0xE000_EDF8;
    const NAME: &'static str = "DCRDR";
}

bitfield! {
    /// Application Interrupt and Reset Control Register, AIRCR (see armv7-M Architecture Reference Manual B3.2.6)
    ///
    /// [`Aircr::vectkey`] must be called before this register can effectively be written!
    #[derive(Copy, Clone)]
    pub struct Aircr(pub u32);
    impl Debug;
    /// Vector Key. The value 0x05FA must be written to this register, otherwise
    /// the register write is UNPREDICTABLE.
    get_vectkeystat, set_vectkey: 31,16;
    /// Indicates the memory system data endianness:
    ///
    /// `0`: little endian.\
    /// `1`: big endian.
    ///
    /// See Endian support on page A3-44 for more information.
    pub endianness, set_endianness: 15;
    /// Priority grouping, indicates the binary point position.
    ///
    /// For information about the use of this field see Priority grouping on page B1-527.
    ///
    /// This field resets to `0b000`.
    pub prigroup, set_prigroup: 10,8;
    /// System Reset Request:
    ///
    /// `0`: do not request a reset.\
    /// `1`: request reset.
    ///
    /// Writing `1` to this bit asserts a signal to request a reset by the external
    /// system. The system components that are reset by this request are
    /// IMPLEMENTATION DEFINED. A Local reset is required as part of a system
    /// reset request.
    ///
    /// A Local reset clears this bit to `0`.
    ///
    /// See Reset management on page B1-208 for more information
    pub sysresetreq, set_sysresetreq: 2;
    /// Clears all active state information for fixed and configurable exceptions:
    ///
    /// `0`: do not clear state information.\
    /// `1`: clear state information.
    ///
    /// The effect of writing a `1` to this bit if the processor is not halted in Debug
    /// state is UNPREDICTABLE.
    pub vectclractive, set_vectclractive: 1;
    /// Writing `1` to this bit causes a local system reset, see Reset management on page B1-559 for
    /// more information. This bit self-clears.
    ///
    /// The effect of writing a `1` to this bit if the processor is not halted in Debug state is UNPREDICTABLE.
    ///
    /// When the processor is halted in Debug state, if a write to the register writes a `1` to both
    /// VECTRESET and SYSRESETREQ, the behavior is UNPREDICTABLE.
    ///
    /// This bit is write only.
    pub vectreset, set_vectreset: 0;
}

impl From<u32> for Aircr {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl From<Aircr> for u32 {
    fn from(value: Aircr) -> Self {
        value.0
    }
}

impl Aircr {
    /// Must be called before writing the register.
    pub fn vectkey(&mut self) {
        self.set_vectkey(0x05FA);
    }

    /// Verifies that the vector key is correct (see [`Aircr::vectkey`])
    pub fn vectkeystat(&self) -> bool {
        self.get_vectkeystat() == 0xFA05
    }
}

impl MemoryMappedRegister<u32> for Aircr {
    const ADDRESS_OFFSET: u64 = 0xE000_ED0C;
    const NAME: &'static str = "AIRCR";
}

bitfield! {
    /// Debug Exception and Monitor Control Register, DEMCR (see armv7-M Architecture Reference Manual C1.6.5)
    #[derive(Copy, Clone)]
    pub struct Demcr(pub u32);
    impl Debug;
    /// Global enable for DWT and ITM features
    pub trcena, set_trcena: 24;
    /// DebugMonitor semaphore bit
    pub mon_req, set_mon_req: 19;
    /// Step the processor?
    pub mon_step, set_mon_step: 18;
    /// Sets or clears the pending state of the DebugMonitor exception
    pub mon_pend, set_mon_pend: 17;
    /// Enable the DebugMonitor exception
    pub mon_en, set_mon_en: 16;
    /// Enable halting debug trap on a HardFault exception
    pub vc_harderr, set_vc_harderr: 10;
    /// Enable halting debug trap on a fault occurring during exception entry
    /// or exception return
    pub vc_interr, set_vc_interr: 9;
    /// Enable halting debug trap on a BusFault exception
    pub vc_buserr, set_vc_buserr: 8;
    /// Enable halting debug trap on a UsageFault exception caused by a state
    /// information error, for example an Undefined Instruction exception
    pub vc_staterr, set_vc_staterr: 7;
    /// Enable halting debug trap on a UsageFault exception caused by a
    /// checking error, for example an alignment check error
    pub vc_chkerr, set_vc_chkerr: 6;
    /// Enable halting debug trap on a UsageFault caused by an access to a
    /// Coprocessor
    pub vc_nocperr, set_vc_nocperr: 5;
    /// Enable halting debug trap on a MemManage exception.
    pub vc_mmerr, set_vc_mmerr: 4;
    /// Enable Reset Vector Catch
    pub vc_corereset, set_vc_corereset: 0;
}

impl From<u32> for Demcr {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl From<Demcr> for u32 {
    fn from(value: Demcr) -> Self {
        value.0
    }
}

impl MemoryMappedRegister<u32> for Demcr {
    const ADDRESS_OFFSET: u64 = 0xe000_edfc;
    const NAME: &'static str = "DEMCR";
}

bitfield! {
    /// MPU Control Register, MPU_CTRL (see armv7-M Architecture Reference Manual B3.5.3)
    #[derive(Copy, Clone)]
    pub struct MpuCtrl(pub u32);
    impl Debug;
    /// When the ENABLE bit is set to `1`, controls whether privileged software
    /// access to the default memory map is enabled:
    ///
    /// `0`: Disabled. Any privileged access to an address not covered by an
    /// enabled MPU region generates a fault.\
    /// `1`: Enabled. Privileged accesses to addresses not covered by an
    /// enabled MPU region use the default memory map.
    pub privdefena, set_privdefena: 2;
    /// Controls whether handlers executing with priority less than 0 access
    /// memory with the MPU enabled or disabled (HardFault, NMI, and
    /// FAULTMASK escalated handlers):
    ///
    /// `0`: MPU disabled for these handlers.\
    /// `1`: MPU enabled for these handlers.
    pub hfnmiena, set_hfnmiena: 1;
    /// Enables the MPU:
    ///
    /// `0`: MPU disabled.\
    /// `1`: MPU enabled.
    pub enable, set_enable: 0;
}

impl From<u32> for MpuCtrl {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

impl From<MpuCtrl> for u32 {
    fn from(value: MpuCtrl) -> Self {
        value.0
    }
}

impl MemoryMappedRegister<u32> for MpuCtrl {
    const ADDRESS_OFFSET: u64 = 0xE000_ED94;
    const NAME: &'static str = "MPU_CTRL";
}

bitfield! {
    /// Flash Patch Control Register, FP_CTRL (see armv7-M Architecture Reference Manual C1.11.3)
    #[derive(Copy,Clone)]
    pub struct FpCtrl(pub u32);
    impl Debug;
    /// Flash Patch breakpoint architecture revision:
    ///
    /// `0b0000` Flash Patch breakpoint version 1.\
    /// `0b0001` Flash Patch breakpoint version 2. Supports breakpoints on any location in the 4GB address range.
    pub rev, _: 31, 28;
    num_code_1, _: 14, 12;
    /// The number of literal address comparators supported, starting from NUM_CODE upwards.
    /// UNK/SBZP if Flash Patch is not implemented. Flash Patch is not implemented if `FP_REMAP[29]` is `0`.
    ///
    /// If this field is zero, the implementation does not support literal comparators.
    pub num_lit, _: 11, 8;
    num_code_0, _: 7, 4;
    /// On any write to FP_CTRL, this bit must be `1`. A write to the register with this bit set to zero
    /// is ignored. The Flash Patch Breakpoint unit ignores the write unless this bit is `1`.
    pub _, set_key: 1;
    /// Enable bit for the FPB:
    ///
    /// `0`: Flash Patch breakpoint disabled.\
    /// `1`: Flash Patch breakpoint enabled.
    ///
    /// A power-on reset clears this bit to `0`.
    pub enable, set_enable: 0;
}

impl FpCtrl {
    /// The number of instruction address comparators.
    /// If NUM_CODE is zero, the implementation does not support any instruction address comparators.
    pub fn num_code(&self) -> u32 {
        (self.num_code_1() << 4) | self.num_code_0()
    }
}

impl MemoryMappedRegister<u32> for FpCtrl {
    const ADDRESS_OFFSET: u64 = 0xE000_2000;
    const NAME: &'static str = "FP_CTRL";
}

impl From<u32> for FpCtrl {
    fn from(value: u32) -> Self {
        FpCtrl(value)
    }
}

impl From<FpCtrl> for u32 {
    fn from(value: FpCtrl) -> Self {
        value.0
    }
}

bitfield! {
    /// Flash Patch Comparator register, FP_COMPn (see armv7-M Architecture Reference Manual C1.11.5)
    #[derive(Copy,Clone)]
    pub struct FpRev1CompX(pub u32);
    impl Debug;
    /// For an instruction address comparator:
    ///
    /// Defines the behavior when the COMP address is matched:
    ///
    /// `00` Remap to remap address, see Flash Patch Remap register,
    /// FP_REMAP on page C1-758.
    ///
    /// When the comparators are enabled in the FP_CTRL register, if the
    /// implementation does not support remapping, the effect of an
    /// instruction address match with an enabled comparator with
    /// REPLACE programmed to 0b00 is UNPREDICTABLE.
    ///
    /// `01`: Breakpoint on instruction at `'000':COMP:'00'`.\
    /// `10`: Breakpoint on instruction at `'000':COMP:'10'`.\
    /// `11`: Breakpoint on both instructions at `'000':COMP:'00'` and `'000':COMP:'10'`.
    ///
    /// The reset value of this field is UNKNOWN.
    ///
    /// For a literal address comparator:
    ///
    /// Field is UNK/SBZP
    pub replace, set_replace: 31, 30;
    /// Bits `[28:2]` of the address to compare with addresses from the Code memory region,
    /// see The system address map on page B3-592. Bits `[31:29]` of the address for comparison are zero.
    ///
    /// For a literal address or instruction address remap, bits `[1:0]` of the comparison are also zero.
    ///
    /// For an instruction address breakpoint, bits `[1:0]` of the comparison are encoded by the REPLACE field.
    ///
    /// If a match occurs:
    ///
    /// - For an instruction address comparator, the REPLACE field defines the required action.
    /// - For a literal address comparator, the FPB remaps the access, see Flash Patch Remap register, FP_REMAP on page C1-758.
    ///
    /// The reset value of this field is UNKNOWN.
    pub comp, set_comp: 28, 2;
    /// Enable bit for this comparator:
    ///
    /// `0`: Comparator disabled.\
    /// `1`: Comparator enabled.
    ///
    /// A power-on reset clears this bit to `0`.
    pub enable, set_enable: 0;
}

impl MemoryMappedRegister<u32> for FpRev1CompX {
    const ADDRESS_OFFSET: u64 = 0xE000_2008;
    const NAME: &'static str = "FP_CTRL";
}

impl From<u32> for FpRev1CompX {
    fn from(value: u32) -> Self {
        FpRev1CompX(value)
    }
}

impl From<FpRev1CompX> for u32 {
    fn from(value: FpRev1CompX) -> Self {
        value.0
    }
}

impl FpRev1CompX {
    /// Get the correct comparator value stored at the given address
    /// This will adjust the `FpRev1CompX.comp() result based on the `FpRev1CompX.replace()` specification
    /// NOTE: Does not support a `replace value of '11'
    fn get_breakpoint_comparator(register_value: u32) -> Result<u32, Error> {
        let fp1_val = FpRev1CompX::from(register_value);
        if fp1_val.replace() == 0b01 {
            Ok(fp1_val.comp() << 2)
        } else if fp1_val.replace() == 0b10 {
            Ok((fp1_val.comp() << 2) | 0x2)
        } else {
            Err(Error::Arm(ArmError::Other(format!(
                "Unsupported breakpoint comparator value {:#08x} for HW breakpoint. Breakpoint must be on half-word boundaries",
                fp1_val.0
            ))))
        }
    }
    /// Get the correct register configuration which enables
    /// a hardware breakpoint at the given address.
    /// NOTE: Does not support a `replace` value of '11'
    pub(crate) fn breakpoint_configuration(address: u32) -> Result<Self, ArmError> {
        let mut reg = FpRev1CompX::from(0);

        // The highest 3 bits of the address have to be zero, otherwise the breakpoint cannot
        // be set at the address.
        if address >= 0x2000_0000 {
            return Err(ArmError::UnsupportedBreakpointAddress(address));
        }

        let comp_val = (address & 0x1f_ff_ff_fc) >> 2;

        // the replace value decides if the upper or lower half
        // word is matched for the break point
        let replace_val = if (address & 0x3) == 0 {
            0b01 // lower half word
        } else {
            0b10 // upper half word
        };

        reg.set_replace(replace_val);
        reg.set_comp(comp_val);
        reg.set_enable(true);

        Ok(reg)
    }
}

bitfield! {
    /// The FP_COMPn register bit assignments for FPB Version 2 where the Flash Patch is not implemented (see [`FpRev1CompX`]).
    #[derive(Copy,Clone)]
    pub struct FpRev2CompX(pub u32);
    impl Debug;
    /// BPADDR, `bits[31:1]` Breakpoint address. Specifies `bits[31:1]` of the breakpoint instruction address.
    ///
    /// If `BE == 0`, this field is Reserved, UNK/SBZP.
    ///
    /// The reset value of this field is UNKNOWN.
    pub bpaddr, set_bpaddr: 31, 1;
    /// Enable bit for breakpoint:
    ///
    /// `0`: Breakpoint disabled.\
    /// `1`: Breakpoint enabled.
    ///
    /// The reset value of this bit is UNKNOWN.
    pub enable, set_enable: 0;
}

impl MemoryMappedRegister<u32> for FpRev2CompX {
    const ADDRESS_OFFSET: u64 = 0xE000_2008;
    const NAME: &'static str = "FP_CTRL";
}

impl From<u32> for FpRev2CompX {
    fn from(value: u32) -> Self {
        FpRev2CompX(value)
    }
}

impl From<FpRev2CompX> for u32 {
    fn from(value: FpRev2CompX) -> Self {
        value.0
    }
}

impl FpRev2CompX {
    /// Get the correct register configuration which enables
    /// a hardware breakpoint at the given address.
    pub(crate) fn breakpoint_configuration(address: u32) -> Self {
        let mut reg = FpRev2CompX::from(0);

        reg.set_bpaddr(address >> 1);
        reg.set_enable(true);

        reg
    }
}

/// The state of a core that can be used to persist core state across calls to multiple different cores.
pub struct Armv7m<'probe> {
    memory: Box<dyn ArmMemoryInterface + 'probe>,

    state: &'probe mut CortexMState,

    /// The state of the core that is the same for every architecture.
    common: &'probe mut CommonCoreState,

    sequence: Arc<dyn ArmDebugSequence>,

    /// The FPB revision from the first FP_CTRL read of this handle. It is read-only in hardware.
    fpb_revision: Option<u32>,
}

impl<'probe> Armv7m<'probe> {
    pub(crate) fn new(
        mut memory: Box<dyn ArmMemoryInterface + 'probe>,
        state: &'probe mut CortexMState,
        common: &'probe mut CommonCoreState,
        sequence: Arc<dyn ArmDebugSequence>,
    ) -> Result<Self, Error> {
        if !state.initialized() {
            // determine current state
            let dhcsr = Dhcsr(memory.read_word_32(Dhcsr::get_mmio_address())?);

            let core_state = if dhcsr.s_sleep() {
                CoreStatus::Sleeping
            } else if dhcsr.s_halt() {
                let dfsr = Dfsr(memory.read_word_32(Dfsr::get_mmio_address())?);

                let reason = dfsr.halt_reason();

                tracing::debug!("Core was halted when connecting, reason: {:?}", reason);

                CoreStatus::Halted(reason)
            } else {
                CoreStatus::Running
            };

            // Clear DFSR register. The bits in the register are sticky,
            // so we clear them here to ensure that none are set.
            let dfsr_clear = Dfsr::clear_all();

            memory.write_word_32(Dfsr::get_mmio_address(), dfsr_clear.into())?;

            common.status = core_state;
            state.fp_present = Mvfr0(memory.read_word_32(Mvfr0::get_mmio_address())?).fp_present();

            state.initialize();
        }

        Ok(Self {
            memory,
            state,
            common,
            sequence,
            fpb_revision: None,
        })
    }

    fn set_core_status(&mut self, new_status: CoreStatus) {
        // A match belongs to the halt it was read at
        if !new_status.is_halted() {
            self.state.watchpoints.forget_matched();
        }
        super::update_core_status(&mut self.memory, &mut self.common.status, new_status);
    }

    /// Poll the status until `predicate` accepts it, and return that status.
    fn wait_for_status(
        &mut self,
        timeout: Duration,
        predicate: impl Fn(CoreStatus) -> bool,
    ) -> Result<CoreStatus, Error> {
        let start = Instant::now();
        // The wait is for a halt, which the first poll usually finds, so it reads DFSR together
        // with DHCSR. A core still running after that is polled with DHCSR alone.
        let mut expect_halt = true;

        loop {
            let status = self.read_status(expect_halt)?;
            if predicate(status) {
                return Ok(status);
            }
            if start.elapsed() >= timeout {
                return Err(Error::Arm(ArmError::Timeout));
            }
            expect_halt = false;
            // Wait a bit before polling again.
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Read the core status, and update the cached one.
    ///
    /// `expect_halt` reads DHCSR and DFSR in one batch, see [`read_debug_status`].
    fn read_status(&mut self, expect_halt: bool) -> Result<CoreStatus, Error> {
        let (dhcsr, dfsr) = read_debug_status(&mut *self.memory, expect_halt)?;

        self.state.restore_after_debug_reset(
            &mut *self.memory,
            &mut self.common.status,
            dhcsr.c_debugen(),
        )?;

        if dhcsr.s_lockup() {
            tracing::debug!(
                "The core is in locked up status as a result of an unrecoverable exception"
            );

            self.state.clear_pending_step();
            self.set_core_status(CoreStatus::LockedUp);

            return Ok(CoreStatus::LockedUp);
        }

        if dhcsr.s_sleep() {
            // Check if we assumed the core to be halted
            if self.common.status.is_halted() {
                tracing::warn!("Expected core to be halted, but core is running");
            }

            self.set_core_status(CoreStatus::Sleeping);

            return Ok(CoreStatus::Sleeping);
        }

        if let Some(dfsr) = dfsr {
            let mut reason = dfsr.halt_reason();
            if reason != HaltReason::Unknown {
                // Before the DFSR clear and any FUNCTION read
                dwt_watchpoint::note_halt(
                    &mut *self.memory,
                    &mut self.state.watchpoints,
                    dfsr.dwttrap(),
                );
            }
            reason = self.state.resolve_halt_reason(reason);

            // Clear bits from Dfsr register
            clear_dfsr_if_set(&mut *self.memory, dfsr)?;

            // If the core was halted before, we cannot read the halt reason from the chip,
            // because we clear it directly after reading.
            if self.common.status.is_halted() {
                // There shouldn't be any bits set, otherwise it means
                // that the reason for the halt has changed. No bits set
                // means that we have an unknown HaltReason.
                if reason == HaltReason::Unknown {
                    tracing::debug!("Cached halt reason: {:?}", self.common.status);
                    return Ok(self.common.status);
                }

                tracing::debug!(
                    "Reason for halt has changed, old reason was {:?}, new reason is {:?}",
                    &self.common.status,
                    &reason
                );
            }

            // Set the status so any semihosting operations will know we're halted
            self.set_core_status(CoreStatus::Halted(reason));

            if let HaltReason::Breakpoint(_) = reason {
                self.state.semihosting_command = super::cortex_m::check_for_semihosting(
                    self.state.semihosting_command.take(),
                    self,
                )?;
                if let Some((_, command)) = self.state.semihosting_command {
                    reason = HaltReason::Breakpoint(BreakpointCause::Semihosting(command));
                }

                // Set it again if it's changed
                self.set_core_status(CoreStatus::Halted(reason));
            }

            return Ok(CoreStatus::Halted(reason));
        }

        // Core is neither halted nor sleeping, so we assume it is running.
        if self.common.status.is_halted() {
            tracing::warn!("Core is running, but we expected it to be halted");
        }

        self.set_core_status(CoreStatus::Running);

        Ok(CoreStatus::Running)
    }

    /// Reads FP_CTRL and keeps its revision for this handle.
    fn read_fp_ctrl(&mut self) -> Result<FpCtrl, Error> {
        let ctrl = FpCtrl::from(self.memory.read_word_32(FpCtrl::get_mmio_address())?);
        self.fpb_revision = Some(ctrl.rev());
        Ok(ctrl)
    }

    /// Reads the breakpoint units, as `hw_breakpoints` does. With `skip_undecodable`, a unit whose
    /// value cannot be decoded reads as `None`: an FPBv1 unit with REPLACE 0, which remaps flash, or
    /// with REPLACE 3, which matches both halfwords. A failed read still fails.
    fn breakpoint_units(&mut self, skip_undecodable: bool) -> Result<Vec<Option<u64>>, Error> {
        let mut breakpoints = vec![];
        let ctrl_reg = self.read_fp_ctrl()?;

        let num_hw_breakpoints = fpb_units(ctrl_reg)? as usize;
        { 0..num_hw_breakpoints }.try_for_each(|bp_unit_index| -> Result<(), Error> {
            // FpRev1 and FpRev2 needs different decoding of the register value, but the location where we read from is the same ...
            let reg_addr =
                FpRev1CompX::get_mmio_address() + (bp_unit_index * size_of::<u32>()) as u64;
            // The raw breakpoint address as read from memory.
            let register_value = self.memory.read_word_32(reg_addr)?;
            // The breakpoint address after it has been adjusted for FpRev 1 or 2.
            let breakpoint: u32;
            if register_value & 0b1 == 0b1 {
                // We only care about `enabled` breakpoints.
                if ctrl_reg.rev() == 0 {
                    match FpRev1CompX::get_breakpoint_comparator(register_value) {
                        Ok(address) => breakpoint = address,
                        Err(_) if skip_undecodable => {
                            breakpoints.push(None);
                            return Ok(());
                        }
                        Err(error) => return Err(error),
                    }
                } else {
                    // `fpb_units` refused the other revisions.
                    breakpoint = FpRev2CompX::from(register_value).bpaddr() << 1;
                }
                breakpoints.push(Some(breakpoint as u64));
            } else {
                breakpoints.push(None);
            }
            Ok(())
        })?;
        Ok(breakpoints)
    }
}

/// Returns the number of code comparators. Only FPB versions 1 and 2 are supported.
fn fpb_units(reg: FpCtrl) -> Result<u32, Error> {
    if reg.rev() == 0 || reg.rev() == 1 {
        Ok(reg.num_code())
    } else {
        tracing::warn!(
            "This chip uses FPBU revision {}, which is not yet supported. HW breakpoints are not available.",
            reg.rev()
        );
        Err(Error::Arm(ArmError::Other(format!(
            "This chip uses FPBU revision {}, which is not yet supported. HW breakpoints are not available.",
            reg.rev()
        ))))
    }
}

impl CoreInterface for Armv7m<'_> {
    fn read_core_reg(&mut self, address: RegisterId) -> Result<RegisterValue, Error> {
        if self.common.status.is_halted() {
            let val = super::cortex_m::read_core_reg(&mut *self.memory, address)?;
            Ok(val.into())
        } else {
            Err(Error::Arm(ArmError::CoreNotHalted))
        }
    }

    fn write_core_reg(&mut self, address: RegisterId, value: RegisterValue) -> Result<(), Error> {
        if self.common.status.is_halted() {
            super::cortex_m::write_core_reg(&mut *self.memory, address, value.try_into()?)?;
            if address == self.program_counter().id() {
                self.state.pc_written = true;
            }
            Ok(())
        } else {
            Err(Error::Arm(ArmError::CoreNotHalted))
        }
    }

    fn registers(&self) -> &'static CoreRegisters {
        if self.state.fp_present {
            &CORTEX_M_WITH_FP_CORE_REGISTERS
        } else {
            &CORTEX_M_CORE_REGISTERS
        }
    }

    fn program_counter(&self) -> &'static CoreRegister {
        &PC
    }

    fn frame_pointer(&self) -> &'static CoreRegister {
        &FP
    }

    fn stack_pointer(&self) -> &'static CoreRegister {
        &SP
    }

    fn return_address(&self) -> &'static CoreRegister {
        &RA
    }

    fn architecture(&self) -> Architecture {
        Architecture::Arm
    }

    fn core_type(&self) -> CoreType {
        CoreType::Armv7m
    }

    fn instruction_set(&mut self) -> Result<InstructionSet, Error> {
        Ok(InstructionSet::Thumb2)
    }

    fn fpu_support(&mut self) -> Result<bool, Error> {
        Ok(self.state.fp_present)
    }

    fn floating_point_register_count(&mut self) -> Result<usize, Error> {
        Ok(32)
    }
}

impl CoreDriver for Armv7m<'_> {
    fn common_state(&self) -> &CommonCoreState {
        self.common
    }

    fn wait_for_core_halted(&mut self, timeout: Duration) -> Result<(), Error> {
        // Wait until halted state is active again.
        self.wait_for_status(timeout, |s| s.is_halted())?;
        Ok(())
    }

    fn core_halted(&mut self) -> Result<bool, Error> {
        Ok(self.status()?.is_halted())
    }

    fn status(&mut self) -> Result<CoreStatus, Error> {
        let status = self.read_status(self.common.status.is_halted())?;
        if !status.is_halted() {
            // The core can leave the call without the debugger, for example through a reset.
            // `step` must keep the call, because it can halt at the same `BKPT` again.
            self.state.semihosting_command = None;
        }
        Ok(status)
    }

    fn halt(&mut self, timeout: Duration) -> Result<CoreInformation, Error> {
        // TODO: Generic halt support
        self.state
            .check_debug_reset(&mut *self.memory, &mut self.common.status)?;
        self.state.clear_pending_step();
        self.state.pc_written = false;

        let mut value = Dhcsr(0);
        value.set_c_halt(true);
        value.set_c_debugen(true);
        value.enable_write();

        self.memory
            .write_word_32(Dhcsr::get_mmio_address(), value.into())?;

        self.wait_for_core_halted(timeout)?;

        // try to read the program counter
        let pc_value = self.read_core_reg(self.program_counter().into())?;

        // get pc
        Ok(CoreInformation {
            pc: pc_value.try_into()?,
        })
    }

    fn run(&mut self) -> Result<(), Error> {
        // A breakpoint at the PC would halt the core again at once, so step over it first:
        // the breakpoint the core halted on, unless the PC was written since, or an enabled
        // breakpoint unit at the PC, whatever the halt. Any other halt is released with no
        // step, so a watchpoint hit in that instruction is not lost.
        let on_breakpoint = !self.state.pc_written
            && matches!(
                self.common.status,
                CoreStatus::Halted(HaltReason::Breakpoint(_))
            );
        let halted = matches!(self.common.status, CoreStatus::Halted(_));
        if on_breakpoint
            || (halted
                && super::cortex_m::breakpoint_unit_at_pc(self, |core| {
                    core.breakpoint_units(true)
                })?)
        {
            self.step()?;
            self.state.clear_pending_step();
            // A halt the step raised itself, such as a watchpoint, stays for the caller
            if !super::cortex_m::step_lets_run_go_on(self.common.status) {
                return Ok(());
            }
        }
        self.state.pc_written = false;

        exit_halt(&mut *self.memory, false)?;

        // We assume that the core is running now
        self.set_core_status(CoreStatus::Running);

        Ok(())
    }

    fn reset(&mut self) -> Result<(), Error> {
        self.state.semihosting_command = None;
        self.state.clear_pending_step();
        self.state.pc_written = false;

        clear_step_before_reset(&mut *self.memory, false)?;

        self.sequence
            .reset_system(&mut *self.memory, crate::CoreType::Armv7m, None)?;
        // Invalidate cached state: chip reset clears FP_CTRL and core status
        self.set_core_status(CoreStatus::Unknown);
        self.state.hw_breakpoints_enabled = false;
        // The reset can clear DEMCR.
        self.state.try_restore_after_reset(&mut *self.memory);
        Ok(())
    }

    fn reset_and_halt(&mut self, timeout: Duration) -> Result<CoreInformation, Error> {
        // Set the vc_corereset bit in the DEMCR register.
        // This will halt the core after reset.
        self.reset_catch_set()?;
        self.state.clear_pending_step();
        self.state.pc_written = false;

        clear_step_before_reset(&mut *self.memory, true)?;

        self.sequence
            .reset_system(&mut *self.memory, crate::CoreType::Armv7m, None)?;

        // Invalidate cached state: chip reset clears FP_CTRL and core status
        self.set_core_status(CoreStatus::Unknown);
        self.state.hw_breakpoints_enabled = false;

        // Some processors may not enter the halt state immediately after clearing the reset state.
        // Particularly: on PSOC 6, vector catch takes effect after the core's boot ROM finishes
        // executing, when jumping to the reset vector of the user application.
        match self.wait_for_core_halted(timeout) {
            Ok(()) => (),
            Err(Error::Arm(ArmError::Timeout)) if self.status()? == CoreStatus::Sleeping => {
                // On PSOC 6, if no application is loaded in flash, or if this core is waiting for
                // another core to boot it, the boot ROM sleeps and vector catch is not triggered.
                tracing::warn!(
                    "reset_and_halt timed out and core is sleeping; assuming core is quiescent"
                );
                self.halt(SLEEPING_HALT_TIMEOUT)?;
            }
            Err(e) => return Err(e),
        }

        const XPSR_THUMB: u32 = 1 << 24;

        let xpsr_value: u32 = self.read_core_reg(XPSR.id())?.try_into()?;
        if xpsr_value & XPSR_THUMB == 0 {
            self.write_core_reg(XPSR.id(), (xpsr_value | XPSR_THUMB).into())?;
        }

        self.reset_catch_clear()?;
        self.state.restore_after_reset(&mut *self.memory)?;

        // try to read the program counter
        let pc_value = self.read_core_reg(self.program_counter().into())?;

        // get pc
        Ok(CoreInformation {
            pc: pc_value.try_into()?,
        })
    }

    fn step(&mut self) -> Result<CoreInformation, Error> {
        let pass_bkpt =
            super::cortex_m::step_passes_bkpt(self.common.status, self.state.pc_written);
        // A breakpoint at the PC would stop the step at once, so the units go off for this one
        // step: after a breakpoint halt, or when an enabled unit holds the PC, whatever the halt.
        let breakpoint_at_pc = if matches!(
            self.common.status,
            CoreStatus::Halted(HaltReason::Breakpoint(_))
        ) || (matches!(self.common.status, CoreStatus::Halted(_))
            && super::cortex_m::breakpoint_unit_at_pc(self, |core| core.breakpoint_units(true))?)
        {
            let pc_before_step = self.read_core_reg(self.program_counter().into())?;
            self.enable_breakpoints(false)?;
            Some(pc_before_step)
        } else {
            None
        };

        // Only arm the pending step once the write has landed.
        exit_halt(&mut *self.memory, true)?;
        self.state.begin_step();

        // The single-step might put the core in lockup state. Lockup isn't considered "halted"
        // so we can't use `wait_for_core_halted` here.
        // So we wait for halted OR lockup, and if we entered lockup we halt.
        let status = match self.wait_for_status(Duration::from_millis(100), |s| {
            matches!(s, CoreStatus::Halted(_) | CoreStatus::LockedUp)
        }) {
            Ok(status) => status,
            Err(err) => {
                self.state.clear_pending_step();
                return Err(err);
            }
        };
        if status == CoreStatus::LockedUp {
            self.halt(Duration::from_millis(100))?;
        }

        // Try to read the new program counter.
        let mut pc_after_step = self.read_core_reg(self.program_counter().into())?;

        // Re-enable breakpoints before we continue.
        if let Some(pc_before_step) = breakpoint_at_pc {
            // If we were stopped on a software breakpoint, then we need to manually advance the PC, or else we will be stuck here forever.
            // A `b .` (branch to itself) also leaves the PC unchanged, so only skip a real `BKPT`.
            // The breakpoint units are off, so the same PC means the BKPT ran. Any halt but a
            // breakpoint halt at this PC left that BKPT unrun, so its halt stays for the caller
            if pass_bkpt
                && pc_before_step == pc_after_step
                && pc_before_step
                    .try_into()
                    .is_ok_and(|pc: u64| super::cortex_m::is_bkpt_at(self, pc))
            {
                tracing::debug!(
                    "Encountered a breakpoint instruction @ {}. We need to manually advance the program counter to the next instruction.",
                    pc_after_step
                );
                // Advance the program counter by the architecture specific byte size of the BKPT instruction.
                pc_after_step.increment_address(2)?;
                self.write_core_reg(self.program_counter().into(), pc_after_step)?;
                // The BKPT was passed, so the step ended as a step
                self.set_core_status(CoreStatus::Halted(HaltReason::Step));
            }
            self.enable_breakpoints(true)?;
        }

        // Only a call the step's own halt decoded stays
        if !matches!(
            self.common.status,
            CoreStatus::Halted(HaltReason::Breakpoint(BreakpointCause::Semihosting(_)))
        ) {
            self.state.semihosting_command = None;
        }

        // The core halted again, and any PC write above was this function's own doing.
        self.state.pc_written = false;

        Ok(CoreInformation {
            pc: pc_after_step.try_into()?,
        })
    }

    fn available_breakpoint_units(&mut self) -> Result<u32, Error> {
        let ctrl = self.read_fp_ctrl()?;
        fpb_units(ctrl)
    }

    /// See docs on the [`CoreDriver::hw_breakpoints`] trait.
    fn hw_breakpoints(&mut self) -> Result<Vec<Option<u64>>, Error> {
        self.breakpoint_units(false)
    }

    fn enable_breakpoints(&mut self, state: bool) -> Result<(), Error> {
        let mut val = FpCtrl::from(0);
        val.set_key(true);
        val.set_enable(state);

        self.memory
            .write_word_32(FpCtrl::get_mmio_address(), val.into())?;
        self.memory.flush()?;

        self.state.hw_breakpoints_enabled = state;

        Ok(())
    }

    fn set_hw_breakpoint(&mut self, bp_unit_index: usize, addr: u64) -> Result<(), Error> {
        let addr = valid_32bit_address(addr)?;

        // First make sure they are asking for a breakpoint on a half-word boundary.
        if (addr & 0x1) > 0 {
            return Err(Error::Other(format!(
                "The requested breakpoint address 0x{addr:08x} is not on a half-word boundary"
            )));
        }

        let rev = match self.fpb_revision {
            Some(rev) => rev,
            None => self.read_fp_ctrl()?.rev(),
        };

        let val = if rev == 0 {
            FpRev1CompX::breakpoint_configuration(addr)?.into()
        } else if rev == 1 {
            FpRev2CompX::breakpoint_configuration(addr).into()
        } else {
            tracing::warn!(
                "This chip uses FPBU revision {}, which is not yet supported. HW breakpoints are not available.",
                rev
            );
            return Err(Error::Other(format!(
                "This chip uses FPBU revision {}, which is not yet supported. HW breakpoints are not available.",
                rev
            )));
        };

        // This is fine as FpRev1CompX and Rev2CompX are just two different
        // interpretations of the same memory region as Rev2 can handle bigger
        // address spaces than Rev1.
        let reg_addr = FpRev1CompX::get_mmio_address() + (bp_unit_index * size_of::<u32>()) as u64;

        self.memory.write_word_32(reg_addr, val)?;

        Ok(())
    }

    fn clear_hw_breakpoint(&mut self, bp_unit_index: usize) -> Result<(), Error> {
        let mut val = FpRev1CompX::from(0);
        val.set_enable(false);

        let reg_addr = FpRev1CompX::get_mmio_address() + (bp_unit_index * size_of::<u32>()) as u64;

        self.memory.write_word_32(reg_addr, val.into())?;

        Ok(())
    }

    fn available_watchpoint_units(&mut self) -> Result<u32, Error> {
        dwt_watchpoint::units(&mut *self.memory, &mut self.state.watchpoints)
    }

    fn set_hw_watchpoint(
        &mut self,
        addr: u64,
        len: u32,
        access: WatchpointAccess,
    ) -> Result<(), Error> {
        let address = valid_32bit_address(addr)?;
        dwt_watchpoint::set(
            &mut *self.memory,
            &mut self.state.watchpoints,
            address,
            len,
            access,
        )
    }

    fn clear_hw_watchpoint(&mut self, addr: u64) -> Result<(), Error> {
        dwt_watchpoint::clear(&mut *self.memory, &mut self.state.watchpoints, addr)
    }

    fn clear_all_hw_watchpoints(&mut self) -> Result<(), Error> {
        dwt_watchpoint::clear_all(&mut *self.memory, &mut self.state.watchpoints)
    }

    fn wipe_hw_watchpoints(&mut self) -> Result<(), Error> {
        dwt_watchpoint::wipe(&mut *self.memory, &mut self.state.watchpoints)
    }

    fn matched_hw_watchpoints(&self) -> Vec<u64> {
        self.state.watchpoints.matched()
    }

    fn turn_off_hw_watchpoints(&mut self) -> bool {
        dwt_watchpoint::turn_off(&mut *self.memory, &self.state.watchpoints)
    }

    fn write_back_hw_watchpoints(&mut self) {
        dwt_watchpoint::write_back(&mut *self.memory, &mut self.state.watchpoints)
    }

    fn hw_breakpoints_enabled(&self) -> bool {
        self.state.hw_breakpoints_enabled
    }

    #[tracing::instrument(skip(self))]
    fn reset_catch_set(&mut self) -> Result<(), Error> {
        self.sequence
            .reset_catch_set(&mut *self.memory, CoreType::Armv7m, None)?;

        Ok(())
    }

    #[tracing::instrument(skip(self))]
    fn reset_catch_clear(&mut self) -> Result<(), Error> {
        self.sequence
            .reset_catch_clear(&mut *self.memory, CoreType::Armv7m, None)?;

        Ok(())
    }

    #[tracing::instrument(skip(self))]
    fn debug_core_stop(&mut self) -> Result<(), Error> {
        self.sequence
            .debug_core_stop(&mut *self.memory, CoreType::Armv7m)?;
        Ok(())
    }

    #[tracing::instrument(skip(self))]
    fn enable_vector_catch(&mut self, condition: VectorCatchCondition) -> Result<(), Error> {
        self.state
            .enable_vector_catch(&mut *self.memory, &mut self.common.status, condition, false)
    }

    fn disable_vector_catch(&mut self, condition: VectorCatchCondition) -> Result<(), Error> {
        self.state
            .disable_vector_catch(&mut *self.memory, condition, false)
    }
}

impl CoreMemoryInterface for Armv7m<'_> {
    type ErrorType = ArmError;

    fn memory(&self) -> &dyn MemoryInterface<Self::ErrorType> {
        self.memory.as_ref()
    }
    fn memory_mut(&mut self) -> &mut dyn MemoryInterface<Self::ErrorType> {
        self.memory.as_mut()
    }
}

#[test]
fn breakpoint_register_value() {
    // Check that the register configuration for the FPBU is
    // calculated correctly.
    //
    // See ARMv7 Architecture Reference Manual, Section C1.11.5
    let address: u32 = 0x0800_09A4;

    let reg = FpRev1CompX::breakpoint_configuration(address).unwrap();
    let reg_val: u32 = reg.into();

    assert_eq!(0x4800_09A5, reg_val);
}

#[test]
fn unsupported_breakpoint_address() {
    // Revision 1 of the FPBU only supports breakpoints for address < 0x2000_0000.
    let address: u32 = 0x2000_0000;

    FpRev1CompX::breakpoint_configuration(address).unwrap_err();
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "builtin-targets")]
    use crate::Core;
    #[cfg(feature = "builtin-targets")]
    use crate::architecture::arm::core::dwt_watchpoint::test_support::{
        TWO_COMPARATORS, builtin_target,
    };
    use crate::{
        architecture::arm::core::dwt_watchpoint::test_support::{
            ADDRESS, DEMCR, DWT_CTRL, WORD, expect_set, function,
        },
        architecture::arm::core::mock::MockProbe,
        architecture::arm::sequences::DefaultArmSequence,
        error::WatchpointError,
    };

    // DEMCR.TRCENA, ARMv7-M ARM (DDI 0403E.e) C1.6.5
    const TRCENA: u32 = 1 << 24;
    const FOUR_COMPARATORS: u32 = 4 << 28;
    #[cfg(feature = "builtin-targets")]
    const THREE_COMPARATORS: u32 = 3 << 28;
    // FPB registers, ARMv7-M ARM C1.11
    const FP_CTRL: u64 = 0xE000_2000;
    const TRACE_DATA_VALUE: u32 = 0b0011;
    // MATCHED (bit 24) set with FUNCTION[3:0] disabled
    const MATCHED_ONLY: u32 = 1 << 24;
    #[cfg(feature = "builtin-targets")]
    const TARGET: &str = "STM32H743VI";
    // DHCSR C_DEBUGEN and S_HALT, DFSR HALTED and DWTTRAP: DDI 0403E.e C1.6.2 and C1.6.1
    const C_DEBUGEN: u32 = 1 << 0;
    const S_HALT: u32 = 1 << 17;
    const DHCSR_KEY: u32 = 0xA05F << 16;
    const DFSR_HALTED: u32 = 1 << 0;
    const DFSR_DWTTRAP: u32 = 1 << 2;
    const WRITE: u32 = 0b0110;

    fn fp_comp(unit: u64) -> u64 {
        0xE000_2008 + 4 * unit
    }

    fn armv7m<'a>(
        probe: MockProbe,
        state: &'a mut CortexMState,
        common: &'a mut CommonCoreState,
    ) -> Armv7m<'a> {
        state.initialize();
        Armv7m::new(Box::new(probe), state, common, DefaultArmSequence::create()).unwrap()
    }

    // With TRCENA set DEMCR is read and left as it is
    fn expect_trcena_set(probe: &mut MockProbe) {
        probe.expected_read(DEMCR, TRCENA);
    }

    // The first count: DEMCR (TRCENA set, so not written) and NUMCOMP
    fn expect_units(probe: &mut MockProbe, ctrl: u32) {
        expect_trcena_set(probe);
        probe.expected_read(DWT_CTRL, ctrl);
    }

    // One write watchpoint on ADDRESS, in unit 0
    fn expect_one_watchpoint(probe: &mut MockProbe) {
        expect_units(probe, FOUR_COMPARATORS);
        probe.expected_read(function(0), 0);
        expect_set(probe, 0, ADDRESS, WRITE);
    }

    // A halt read on a core not known to be halted: DHCSR, then DFSR
    fn expect_halt_read(probe: &mut MockProbe, dfsr: u32) {
        probe.expected_read(Dhcsr::get_mmio_address(), C_DEBUGEN | S_HALT);
        probe.expected_read(Dfsr::get_mmio_address(), dfsr);
    }

    #[test]
    fn watchpoint_count_is_numcomp_with_trcena_set() {
        let mut probe = MockProbe::new(0);
        expect_trcena_set(&mut probe);
        probe.expected_read(DWT_CTRL, FOUR_COMPARATORS);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        assert_eq!(
            armv7m(probe, &mut state, &mut common)
                .available_watchpoint_units()
                .unwrap(),
            4
        );
    }

    #[test]
    fn watchpoint_count_sets_trcena_first_when_clear() {
        let mut probe = MockProbe::new(0);
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, FOUR_COMPARATORS);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        assert_eq!(
            armv7m(probe, &mut state, &mut common)
                .available_watchpoint_units()
                .unwrap(),
            4
        );
    }

    #[test]
    fn watchpoint_count_is_read_once() {
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, FOUR_COMPARATORS);
        // The second count reads DEMCR for TRCENA only, not DWT_CTRL again
        expect_trcena_set(&mut probe);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);

        assert_eq!(core.available_watchpoint_units().unwrap(), 4);
        assert_eq!(core.available_watchpoint_units().unwrap(), 4);
    }

    #[test]
    fn watchpoint_set_writes_function_0_comp_mask_then_the_access_code() {
        let accesses = [
            (WatchpointAccess::Read, 0b0101),
            (WatchpointAccess::Write, 0b0110),
            (WatchpointAccess::ReadWrite, 0b0111),
        ];
        for (access, code) in accesses {
            // With TRCENA clear DEMCR is written with it first, and it stays on
            let mut probe = MockProbe::new(0);
            probe.expected_read(DEMCR, 0);
            probe.expected_write(DEMCR, TRCENA);
            probe.expected_read(DWT_CTRL, FOUR_COMPARATORS);
            probe.expected_read(function(0), 0);
            expect_set(&mut probe, 0, ADDRESS, code);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);
            armv7m(probe, &mut state, &mut common)
                .set_hw_watchpoint(ADDRESS.into(), WORD, access)
                .unwrap();

            // With TRCENA set DEMCR is only read
            let mut probe = MockProbe::new(0);
            expect_units(&mut probe, FOUR_COMPARATORS);
            probe.expected_read(function(0), 0);
            expect_set(&mut probe, 0, ADDRESS, code);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);
            armv7m(probe, &mut state, &mut common)
                .set_hw_watchpoint(ADDRESS.into(), WORD, access)
                .unwrap();
        }
    }

    #[test]
    fn watchpoint_clear_writes_function_0() {
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, FOUR_COMPARATORS);
        probe.expected_read(function(0), WRITE);
        probe.expected_read(function(1), 0);
        expect_set(&mut probe, 1, ADDRESS, WRITE);
        // TRCENA first, then FUNCTION 0 to its unit only
        expect_trcena_set(&mut probe);
        probe.expected_write(function(1), 0);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();

        core.clear_hw_watchpoint(ADDRESS.into()).unwrap();
        // The row is gone, so a second clear is refused with no access
        let refused = core.clear_hw_watchpoint(ADDRESS.into()).unwrap_err();
        assert!(matches!(
            refused,
            Error::WatchpointOperation(WatchpointError::NotFound(_))
        ));
    }

    #[test]
    fn watchpoint_unit_is_in_use_by_function_bits_3_to_0() {
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, FOUR_COMPARATORS);
        // In use: FUNCTION[3:0] not 0. Free: MATCHED alone
        probe.expected_read(function(0), TRACE_DATA_VALUE);
        probe.expected_read(function(1), MATCHED_ONLY);
        expect_set(&mut probe, 1, ADDRESS, WRITE);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        armv7m(probe, &mut state, &mut common)
            .set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();
    }

    #[test]
    fn watchpoint_unaligned_is_refused_before_any_register_access() {
        let probe = MockProbe::new(0);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        let refused = armv7m(probe, &mut state, &mut common)
            .set_hw_watchpoint(0x2000_0102, WORD, WatchpointAccess::Write)
            .unwrap_err();
        // No wipe ran, so the refusal says the largest length was not read
        assert!(matches!(
            refused,
            Error::WatchpointOperation(WatchpointError::WatchpointLengthUnread { len: WORD })
        ));
    }

    #[test]
    fn watchpoint_all_four_units_in_use_by_others_are_never_taken() {
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, FOUR_COMPARATORS);
        for (unit, code) in [0b0101, 0b0110, 0b0111, TRACE_DATA_VALUE]
            .into_iter()
            .enumerate()
        {
            probe.expected_read(function(unit as u64), code);
        }
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        let refused = armv7m(probe, &mut state, &mut common)
            .set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap_err();
        assert!(matches!(
            refused,
            Error::WatchpointOperation(WatchpointError::WatchpointUnitsHeldByFirmware)
        ));
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn watchpoint_fifth_address_through_core_has_no_free_unit() {
        const UNITS: u64 = 4;
        let address = |unit: u64| ADDRESS + WORD * unit as u32;
        let mut probe = MockProbe::new(0);
        for unit in 0..UNITS {
            // The first set counts the units, a later one reads DEMCR only. The units
            // this session holds are not read again
            if unit == 0 {
                expect_units(&mut probe, FOUR_COMPARATORS);
            } else {
                expect_trcena_set(&mut probe);
            }
            probe.expected_read(function(unit), 0);
            expect_set(&mut probe, unit, address(unit), WRITE);
        }
        // Every unit has a row: nothing is read
        expect_trcena_set(&mut probe);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let target = builtin_target(TARGET);
        let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));
        for unit in 0..UNITS {
            core.set_hw_watchpoint(address(unit).into(), WORD, WatchpointAccess::Write)
                .unwrap();
        }

        let refused = core
            .set_hw_watchpoint(address(UNITS).into(), WORD, WatchpointAccess::Write)
            .unwrap_err();
        assert!(matches!(
            refused,
            Error::WatchpointOperation(WatchpointError::NoFreeUnit)
        ));
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn watchpoint_on_a_watched_address_through_core_makes_no_access() {
        // Half a word, at the same address
        const HALF_WORD: u32 = 2;
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, TWO_COMPARATORS);
        probe.expected_read(function(0), 0);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let target = builtin_target(TARGET);
        let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();

        // The same watchpoint answers Ok
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();
        // Another access or length is refused until it is cleared
        for (len, access) in [
            (WORD, WatchpointAccess::ReadWrite),
            (HALF_WORD, WatchpointAccess::Write),
        ] {
            let refused = core
                .set_hw_watchpoint(ADDRESS.into(), len, access)
                .unwrap_err();
            assert!(
                matches!(
                    refused,
                    Error::WatchpointOperation(WatchpointError::WatchpointConflict { address })
                        if address == u64::from(ADDRESS)
                ),
                "{len} {access:?}: {refused:?}"
            );
        }
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn watchpoint_set_through_core_with_trcena_clear_enables_the_dwt() {
        let mut probe = MockProbe::new(0);
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, TWO_COMPARATORS);
        probe.expected_read(function(0), 0);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let target = builtin_target(TARGET);
        let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));

        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn watchpoint_clear_all_through_core_disables_only_its_own_units_unread() {
        let mut probe = MockProbe::new(0);
        expect_units(&mut probe, THREE_COMPARATORS);
        probe.expected_read(function(0), 0);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        // Unit 1 is someone else's, so unit 2 is taken
        expect_trcena_set(&mut probe);
        probe.expected_read(function(1), WRITE);
        probe.expected_read(function(2), 0);
        expect_set(&mut probe, 2, ADDRESS + WORD, WRITE);
        // TRCENA, then FUNCTION 0 to its own units only, flush not checked by the mock
        expect_trcena_set(&mut probe);
        probe.expected_write(function(0), 0);
        probe.expected_write(function(2), 0);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let target = builtin_target(TARGET);
        let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();
        core.set_hw_watchpoint((ADDRESS + WORD).into(), WORD, WatchpointAccess::Write)
            .unwrap();

        core.clear_all_hw_watchpoints().unwrap();
        // No rows left: nothing is read or written
        core.clear_all_hw_watchpoints().unwrap();
    }

    #[test]
    fn a_step_that_hits_a_watchpoint_halts_for_the_watchpoint_with_its_address() {
        let mut probe = MockProbe::new(0);
        expect_one_watchpoint(&mut probe);
        expect_halt_read(&mut probe, DFSR_HALTED | DFSR_DWTTRAP);
        // FUNCTION is read before DFSR is cleared
        probe.expected_read(function(0), MATCHED_ONLY | WRITE);
        probe.expected_write(Dfsr::get_mmio_address(), Dfsr::clear_all().into());
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();

        assert_eq!(
            core.status().unwrap(),
            CoreStatus::Halted(HaltReason::Watchpoint)
        );
        assert_eq!(core.matched_hw_watchpoints(), vec![u64::from(ADDRESS)]);
    }

    #[test]
    fn a_halt_with_no_dwt_trap_reads_no_watchpoint_unit() {
        let mut probe = MockProbe::new(0);
        expect_one_watchpoint(&mut probe);
        expect_halt_read(&mut probe, DFSR_HALTED);
        probe.expected_write(Dfsr::get_mmio_address(), Dfsr::clear_all().into());
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();

        assert_eq!(
            core.status().unwrap(),
            CoreStatus::Halted(HaltReason::Request)
        );
        assert!(core.matched_hw_watchpoints().is_empty());
    }

    #[test]
    fn the_matched_watchpoints_are_forgotten_when_the_core_runs() {
        let mut probe = MockProbe::new(0);
        expect_one_watchpoint(&mut probe);
        expect_halt_read(&mut probe, DFSR_DWTTRAP);
        probe.expected_read(function(0), MATCHED_ONLY | WRITE);
        probe.expected_write(Dfsr::get_mmio_address(), Dfsr::clear_all().into());
        // Halted, so DHCSR and DFSR are read in one batch; S_HALT is clear
        probe.expected_read(Dhcsr::get_mmio_address(), C_DEBUGEN);
        probe.expected_read(Dfsr::get_mmio_address(), 0);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();
        core.status().unwrap();
        assert_eq!(core.matched_hw_watchpoints(), vec![u64::from(ADDRESS)]);

        assert_eq!(core.status().unwrap(), CoreStatus::Running);
        assert!(core.matched_hw_watchpoints().is_empty());
    }

    #[test]
    fn a_reset_of_the_debug_logic_writes_the_watchpoints_back_with_no_vector_catch() {
        let mut probe = MockProbe::new(0);
        expect_one_watchpoint(&mut probe);
        // C_DEBUGEN clear: the debug logic was reset
        probe.expected_read(Dhcsr::get_mmio_address(), 0);
        // The rows first: the reset cleared TRCENA too
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        // Then C_DEBUGEN, last
        probe.expected_read(Dhcsr::get_mmio_address(), 0);
        probe.expected_write(Dhcsr::get_mmio_address(), DHCSR_KEY | C_DEBUGEN);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = armv7m(probe, &mut state, &mut common);
        core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
            .unwrap();

        assert_eq!(core.status().unwrap(), CoreStatus::Running);
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn breakpoint_clear_all_through_core_lists_once() {
        let mut probe = MockProbe::new(0);
        // Revision 0 (FPB version 1), three code comparators, unit 1 free
        probe.expected_read(FP_CTRL, 0x0000_0030);
        probe.expected_read(fp_comp(0), 0x4800_09A5);
        probe.expected_read(fp_comp(1), 0);
        probe.expected_read(fp_comp(2), 0x4800_1001);
        probe.expected_write(fp_comp(0), 0);
        probe.expected_write(fp_comp(2), 0);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let target = builtin_target(TARGET);
        let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));

        core.clear_all_hw_breakpoints().unwrap();
    }

    #[cfg(feature = "builtin-targets")]
    #[test]
    fn breakpoint_set_through_core_reuses_the_unit_with_one_fp_ctrl_read() {
        // Two code comparators; FP_COMP1 holds 0x0800_09A4 for that revision
        for (fp_ctrl, comp_value) in [(0x1000_0020, 0x0800_09A5), (0x0000_0020, 0x4800_09A5)] {
            let mut probe = MockProbe::new(0);
            // KEY and ENABLE: the handle state says the FPB is off
            probe.expected_write(FP_CTRL, 0b11);
            probe.expected_read(FP_CTRL, fp_ctrl);
            probe.expected_read(fp_comp(0), 0);
            probe.expected_read(fp_comp(1), comp_value);
            probe.expected_write(fp_comp(1), comp_value);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);
            let target = builtin_target(TARGET);
            let mut core = Core::new(&target, armv7m(probe, &mut state, &mut common));

            core.set_hw_breakpoint(0x0800_09A4).unwrap();
        }
    }

    #[test]
    fn breakpoint_set_on_a_fresh_handle_reads_fp_ctrl_for_the_revision() {
        let mut probe = MockProbe::new(0);
        probe.expected_read(FP_CTRL, 0x1000_0020);
        probe.expected_write(fp_comp(0), 0x0800_09A5);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);

        armv7m(probe, &mut state, &mut common)
            .set_hw_breakpoint(0, 0x0800_09A4)
            .unwrap();
    }

    #[test]
    fn breakpoint_units_are_the_code_count_of_one_fp_ctrl_read() {
        // Six code comparators (bits 7:4), FPB revision 0 then 1 (bits 31:28)
        for fp_ctrl in [0x0000_0060, 0x1000_0060] {
            let mut probe = MockProbe::new(0);
            probe.expected_read(FP_CTRL, fp_ctrl);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);
            assert_eq!(
                armv7m(probe, &mut state, &mut common)
                    .available_breakpoint_units()
                    .unwrap(),
                6
            );
        }
        // Revision 2 is refused
        let mut probe = MockProbe::new(0);
        probe.expected_read(FP_CTRL, 0x2000_0060);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        assert!(
            armv7m(probe, &mut state, &mut common)
                .available_breakpoint_units()
                .is_err()
        );
    }
}
