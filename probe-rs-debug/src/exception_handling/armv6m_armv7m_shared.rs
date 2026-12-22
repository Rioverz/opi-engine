use crate::{DebugError, DebugRegisters, StackFrame, get_object_reference};
use bitfield::bitfield;
use probe_rs::{Error, MemoryInterface, RegisterRole, RegisterValue};

use super::{ExceptionInfo, ExceptionInterface};

/// Registers which are stored on the stack when an exception occurs.
///
/// - Section B1.5.6, ARMv6-M Architecture Reference Manual. The Armv7-M Architecture Reference Manual
///   has a similar section, where the register list is the same.
/// - We use the terminology `ReturnAddress` instead of `LinkRegister` or `LR`.
/// - The ProgramCounter value depends on the exception type, and for some exceptions, it will
///   be the address of the instruction that caused the exception, while for other exceptions
///   it will be the address of the next instruction after the instruction that caused the exception.
///   See: <https://developer.arm.com/documentation/ddi0403/d/System-Level-Architecture/System-Level-Programmers--Model/ARMv7-M-exception-model/Exception-entry-behavior?lang=en>
pub(crate) static EXCEPTION_STACK_REGISTERS: &[RegisterRole] = &[
    RegisterRole::Core("R0"),
    RegisterRole::Core("R1"),
    RegisterRole::Core("R2"),
    RegisterRole::Core("R3"),
    RegisterRole::Core("R12"),
    RegisterRole::ReturnAddress,
    RegisterRole::ProgramCounter,
    RegisterRole::ProcessorStatus,
];

bitfield! {
    /// The EXC_RETURN value (The value of the link address register) is used to
    /// determine the stack to return to when returning from an exception.
    pub struct ExcReturn(pub u32);
    impl Debug;
    /// If the value is 0xF, then this is a valid EXC_RETURN value.
    pub is_exception_flag, _: 31, 28;
    /// Defines whether the stack frame for this exception has space allocated for FPU state information.
    /// Bit [4] is 0 if stack space is the extended frame that includes FPU registers.
    /// This impacts the calculation of the new stack pointer.
    pub use_standard_stackframe, _: 4;
    // The final 4 bits are used to identify one of the following 3 behaviours.
    // - 0x1: Return to Handler mode(always uses the Main SP).
    // - 0x9: Return to Thread mode using Main SP.
    // - 0xD: Return to Thread mode using Process SP.
    /// If true, return to Thread mode, else Handler mode.
    pub return_to_thread, _: 3;
    /// If true, the exception frame is on PSP, else on MSP
    pub use_process_stack, _: 2;
    /// When `is_exception_flag` is 0xF, then the last two bits are always 0b01
    pub always_0b01, _: 1,0;
}

bitfield! {
    #[derive(Copy, Clone)]
    /// xPSR - XPSR register is a combined view of APSR, EPSR and IPSR registers.
    /// This is an incomplete/selective mapping of the xPSR register.
    pub struct Xpsr(pub u32);
    impl Debug;
    pub apsr_n_bit, _: 31;
    pub apsr_z_bit, _: 30;
    pub apsr_c_bit, _: 29;
    pub apsr_v_bit, _: 28;
    /// Indicates if the stack was realigned to 8 byte boundary on exception entry.
    pub stack_was_realigned, _:9;
    pub exception_number, _: 8,0;
}

/// Decode the exception information.
pub(crate) fn exception_details(
    exception_interface: &impl ExceptionInterface,
    memory_interface: &mut dyn MemoryInterface,
    stackframe_registers: &DebugRegisters,
) -> Result<Option<ExceptionInfo>, DebugError> {
    let frame_return_address = get_stack_frame_return_address(stackframe_registers)?;
    let frame_return_address = ExcReturn(frame_return_address);

    if frame_return_address.is_exception_flag() != 0xF {
        // This is a normal function return / not an exception.
        return Ok(None);
    }

    let raw_exception = exception_interface.raw_exception(stackframe_registers)?;

    if raw_exception == 1 {
        let mut stackframe_registers = stackframe_registers.clone();

        // We don't know what happened before Reset
        for stackframe_register in &mut stackframe_registers.0 {
            stackframe_register.value = None;
        }

        // This is a reset exception.
        return Ok(Some(ExceptionInfo {
            raw_exception,
            description: "Reset".to_string(),
            handler_frame: StackFrame {
                id: get_object_reference(),
                function_name: "Reset".to_string(),
                source_location: None,
                registers: stackframe_registers.clone(),
                // The PC value is not 0, this should be the address of the reset vector
                pc: RegisterValue::U32(0),
                frame_base: None,
                is_inlined: false,
                local_variables: None,
                canonical_frame_address: None,
            },
        }));
    }

    let mut registers = exception_interface.calling_frame_registers(
        memory_interface,
        stackframe_registers,
        raw_exception,
    )?;
    let description = exception_interface.exception_description(raw_exception, memory_interface)?;

    let exception_frame_pc = registers.get_register_mut_by_role(&RegisterRole::ProgramCounter)?;

    // TODO: If this was not a precise exception, the program counter will be the address of the next instruction.
    //       We have to adjust the program counter to point to the instruction that caused the exception.

    // unwrap: We know that we have a PC value, unwinding an exception will retrieve it from the stack
    let pc_value = exception_frame_pc.value.unwrap();

    let mut handler_frame = StackFrame {
        id: get_object_reference(),
        function_name: description.clone(),
        source_location: None,
        registers,
        pc: pc_value,
        frame_base: None,
        is_inlined: false,
        local_variables: None,
        canonical_frame_address: None,
    };

    // Now we can update the stack pointer also, but
    // first we have to determine the size of the exception data on the stack.
    // See <https://developer.arm.com/documentation/ddi0403/d/System-Level-Architecture/System-Level-Programmers--Model/ARMv7-M-exception-model/Exception-entry-behavior?lang=en>
    let frame_size = if frame_return_address.use_standard_stackframe() {
        // This is a standard exception frame.
        0x20usize
    } else {
        // This is an extended frame that includes FPU registers.
        0x68
    };

    // xPSR bit 9: the core added 4 bytes of padding to align the exception frame to 8 bytes.
    let stacked_xpsr = handler_frame
        .registers
        .get_register_value_by_role(&RegisterRole::ProcessorStatus)? as u32;
    let alignment_padding = if Xpsr(stacked_xpsr).stack_was_realigned() {
        4
    } else {
        0
    };

    // // Now we can update the registers with the new stack pointer.
    let sp = handler_frame
        .registers
        .get_register_mut_by_role(&RegisterRole::StackPointer)?;
    if let Some(sp_value) = sp.value.as_mut() {
        sp_value.increment_address(frame_size + alignment_padding)?;
    }
    //}

    Ok(Some(ExceptionInfo {
        raw_exception,
        description,
        handler_frame,
    }))
}

fn get_stack_frame_return_address(stackframe_registers: &DebugRegisters) -> Result<u32, Error> {
    let frame_return_address: u32 = stackframe_registers
        .get_return_address()
        .ok_or_else(|| {
            Error::Register("No Return Address register. Please report this as a bug.".to_string())
        })?
        .value
        .ok_or_else(|| {
            Error::Register(
                "No value for Return Address register. Please report this as a bug.".to_string(),
            )
        })?
        .try_into()?;
    Ok(frame_return_address)
}

pub(crate) fn raw_exception(stackframe_registers: &DebugRegisters) -> Result<u32, Error> {
    // Load the provided xPSR register as a bitfield.
    let mut exception_number = Xpsr(
        stackframe_registers.get_register_value_by_role(&RegisterRole::ProcessorStatus)? as u32,
    )
    .exception_number();
    if exception_number == 0
        && stackframe_registers.get_register_value_by_role(&RegisterRole::ReturnAddress)?
            == 0xFFFF_FFFF
    {
        // Although the exception number is 0, for the purposes of unwind, this is treated as a reset exception.
        // This is because of the timing when the processor resets the exception number from 1 to 0, versus
        // when the LR register (EXC_RETURN) is set to 0xFFFFFFFF.
        // The processor timing biases towards exception return behavior, while we are
        // only interested in capturing the exception frame information for unwind purposes.
        // For more information, see the section, "The special-purpose program status registers, xPSR"
        // and "Reset Behaviour" in the ARMv7-m Architecture Reference Manual,
        // - "On reset, the processor is in Thread mode and ...
        //   - ... the Exception Number field of the IPSR is cleared to 0. As a result, the value 1, the exception number for reset,
        //    is a transitory value, that software cannot see as a valid IPSR Exception Number."
        //   - The LR register value is set to 0xFFFFFFFF (The reset value)
        exception_number = 1;
    }

    Ok(exception_number)
}

/// The calling frame registers are a predefined set of registers that are stored on the stack when an exception occurs.
/// The registers are stored in that list in the order they are defined in the `EXCEPTION_STACK_REGISTERS` array.
/// This function will read the values of the registers from the stack and update the passed `stackframe_registers` with the new values.
// TODO: probe-rs does not currently do anything with the floating point registers. When support is added, please note that the list of registers to read is different for cores that have the floating point extension.
pub(crate) fn calling_frame_registers(
    memory: &mut dyn MemoryInterface,
    stackframe_registers: &DebugRegisters,
) -> Result<DebugRegisters, Error> {
    // A handler runs on MSP and leaves PSP at the frame of a PSP thread
    let frame_stack =
        if ExcReturn(get_stack_frame_return_address(stackframe_registers)?).use_process_stack() {
            RegisterRole::ProcessStackPointer
        } else {
            RegisterRole::StackPointer
        };
    let exception_context_address: u32 =
        stackframe_registers.get_register_value_by_role(&frame_stack)? as u32;

    // Get the values of the registers pushed onto the stack.
    let mut calling_stack_registers = vec![0u32; EXCEPTION_STACK_REGISTERS.len()];
    memory.read_32(
        (exception_context_address).into(),
        &mut calling_stack_registers,
    )?;

    let mut calling_frame_registers = stackframe_registers.clone();
    for (i, register_role) in EXCEPTION_STACK_REGISTERS.iter().enumerate() {
        calling_frame_registers
            .get_register_mut_by_role(register_role)?
            .value = Some(RegisterValue::U32(calling_stack_registers[i]));
    }
    // exception_details then moves it past the frame to the caller SP
    calling_frame_registers
        .get_register_mut_by_role(&RegisterRole::StackPointer)?
        .value = Some(RegisterValue::U32(exception_context_address));

    Ok(calling_frame_registers)
}

#[cfg(test)]
mod test {
    use probe_rs::{
        Endian, RegisterRole, RegisterValue,
        architecture::arm::core::registers::cortex_m::CORTEX_M_CORE_REGISTERS, test::MockMemory,
    };
    use test_case::test_case;

    use crate::{
        DebugError, DebugInfo, DebugRegister, DebugRegisters,
        exception_handling::{
            ExceptionInfo, ExceptionInterface, armv6m::ArmV6MExceptionHandler,
            armv7m::ArmV7MExceptionHandler,
        },
    };

    // The hardware MSP, below the handler's entry stack pointer
    const LIVE_MSP: u32 = 0x2001_ff80;
    const MAIN_FRAME: u32 = 0x2001_ffa0;
    const PROCESS_FRAME: u32 = 0x2000_4fc0;
    const STACK_REALIGNED: u32 = 1 << 9;
    const THUMB: u32 = 1 << 24;
    const SYSTICK: u32 = 15;

    // R0 to R3, R12, LR, PC and xPSR, as the core stacks them
    const MAIN_WORDS: [u32; 7] = [0xa0, 0xa1, 0xa2, 0xa3, 0xac, 0xa1f, 0xa50];
    const PROCESS_WORDS: [u32; 7] = [0xb0, 0xb1, 0xb2, 0xb3, 0xbc, 0xb1f, 0xb50];

    // SysTick, entered with exc_return, its frame on either stack
    fn unwind_systick(
        handler: &dyn ExceptionInterface,
        exc_return: u32,
        psp: Option<u32>,
        stacked_xpsr: u32,
    ) -> Result<Option<ExceptionInfo>, DebugError> {
        let mut values = [Some(0u32); 19];
        values[13] = Some(MAIN_FRAME);
        values[14] = Some(exc_return);
        values[15] = Some(0x182);
        values[16] = Some(LIVE_MSP);
        values[17] = psp;
        values[18] = Some(THUMB | SYSTICK);
        let registers = values.into_iter().enumerate().map(|(id, value)| {
            let core_register = CORTEX_M_CORE_REGISTERS.core_register(id);
            DebugRegister {
                dwarf_id: core_register.dwarf_id,
                core_register,
                value: value.map(RegisterValue::U32),
            }
        });
        let registers = DebugRegisters(registers.collect());

        let mut memory = MockMemory::new();
        for (frame, words) in [(MAIN_FRAME, MAIN_WORDS), (PROCESS_FRAME, PROCESS_WORDS)] {
            let mut words = words.to_vec();
            words.push(stacked_xpsr);
            memory.add_word_range(frame.into(), &words);
        }

        handler.exception_details(&mut memory, &registers, &DebugInfo::empty(Endian::Little))
    }

    fn interrupted_registers(exception: &ExceptionInfo) -> Vec<u32> {
        let roles = [
            RegisterRole::Core("R0"),
            RegisterRole::Core("R1"),
            RegisterRole::Core("R2"),
            RegisterRole::Core("R3"),
            RegisterRole::Core("R12"),
            RegisterRole::ReturnAddress,
            RegisterRole::ProgramCounter,
            RegisterRole::ProcessorStatus,
            RegisterRole::StackPointer,
        ];
        let registers = &exception.handler_frame.registers;
        roles
            .iter()
            .map(|role| registers.get_register_value_by_role(role).unwrap() as u32)
            .collect()
    }

    // The unwinder steps an interrupt's stacked PC back by one
    fn expected_registers(words: [u32; 7], stacked_xpsr: u32, sp: u32) -> Vec<u32> {
        let mut expected = words.to_vec();
        expected[6] -= 1;
        expected.extend([stacked_xpsr, sp]);
        expected
    }

    #[test_case(&ArmV6MExceptionHandler, 0xffff_fffd, false, 0x20; "v6-M")]
    #[test_case(&ArmV6MExceptionHandler, 0xffff_fffd, true, 0x24; "v6-M, realigned")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_fffd, false, 0x20; "v7-M")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_fffd, true, 0x24; "v7-M, realigned")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_ffed, false, 0x68; "v7-M, extended frame")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_ffed, true, 0x6c; "v7-M, extended frame, realigned")]
    fn an_interrupted_process_stack_thread_is_read_from_its_own_stack(
        handler: &dyn ExceptionInterface,
        exc_return: u32,
        realigned: bool,
        frame_size: u32,
    ) {
        let xpsr = if realigned {
            THUMB | STACK_REALIGNED
        } else {
            THUMB
        };

        let exception = unwind_systick(handler, exc_return, Some(PROCESS_FRAME), xpsr);

        assert_eq!(
            interrupted_registers(&exception.unwrap().unwrap()),
            expected_registers(PROCESS_WORDS, xpsr, PROCESS_FRAME + frame_size)
        );
    }

    // Also without a PSP value, which this return does not need
    #[test_case(&ArmV6MExceptionHandler, 0xffff_fff9, Some(PROCESS_FRAME), 0x20; "v6-M thread")]
    #[test_case(&ArmV6MExceptionHandler, 0xffff_fff1, Some(PROCESS_FRAME), 0x20; "v6-M handler")]
    #[test_case(&ArmV6MExceptionHandler, 0xffff_fff9, None, 0x20; "v6-M thread, no PSP value")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_fff9, Some(PROCESS_FRAME), 0x20; "v7-M thread")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_fff1, Some(PROCESS_FRAME), 0x20; "v7-M handler")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_ffe9, Some(PROCESS_FRAME), 0x68; "v7-M thread, extended frame")]
    #[test_case(&ArmV7MExceptionHandler, 0xffff_fff9, None, 0x20; "v7-M thread, no PSP value")]
    fn code_interrupted_on_the_main_stack_is_read_from_the_main_stack(
        handler: &dyn ExceptionInterface,
        exc_return: u32,
        psp: Option<u32>,
        frame_size: u32,
    ) {
        let exception = unwind_systick(handler, exc_return, psp, THUMB);

        assert_eq!(
            interrupted_registers(&exception.unwrap().unwrap()),
            expected_registers(MAIN_WORDS, THUMB, MAIN_FRAME + frame_size)
        );
    }

    #[test_case(&ArmV6MExceptionHandler; "v6-M")]
    #[test_case(&ArmV7MExceptionHandler; "v7-M")]
    fn a_process_stack_frame_without_a_psp_value_is_an_error(handler: &dyn ExceptionInterface) {
        let result = unwind_systick(handler, 0xffff_fffd, None, THUMB);

        let error = result.err().expect("a missing PSP value").to_string();
        assert!(error.contains("Please report this as a bug"), "{error}");
    }
}
