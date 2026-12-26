//! What `run` does with the halt the core is in

use super::S_HALT;
use super::simulated_core::{Simulation, halted_on_breakpoint, halted_on_call, on_each_core};
use crate::core::CoreDriver;
use crate::{BreakpointCause, CoreStatus, HaltReason, MemoryInterface};

const PC: u32 = 0x0800_0100;
// DFSR HALTED and DWTTRAP, DDI 0403E.e C1.6.1
const DFSR_HALTED: u32 = 1 << 0;
const DFSR_DWTTRAP: u32 = 1 << 2;
// A PC the caller writes before the run, as a flash routine call does
const NEW_PC: u32 = 0x0800_0200;
// The size of the simulated instruction, which a step passes
const STEP: u32 = 2;
// DCRSR selects the register DCRDR transfers; the PC is register 15. DDI 0403E.e C1.6.3
const DCRSR: u64 = 0xE000_EDF4;
const DCRDR: u64 = 0xE000_EDF8;
const PC_REGISTER: u32 = 15;
// FP_CTRL and FP_COMP0, DDI 0403E.e C1.11
const FP_CTRL: u64 = 0xE000_2000;
const FP_COMP0: u64 = 0xE000_2008;
const FP_CTRL_ON: u32 = 0b11;
// An enabled revision 1 unit with REPLACE 0, a flash patch that never halts the core
const FLASH_PATCH: u32 = (NEW_PC + 0x100) | 1;
// The upper halfword of the word at the PC
const UPPER: u32 = PC + 2;

#[test]
fn run_steps_over_a_breakpoint_and_releases_the_core() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_hardware_breakpoint(PC);
        assert!(
            matches!(
                core.status().unwrap(),
                CoreStatus::Halted(HaltReason::Breakpoint(_))
            ),
            "{name}"
        );

        core.run().unwrap();
        let registers = simulation.registers();
        assert_eq!(registers.steps, 1, "{name}");
        assert_eq!(registers.state, 0, "{name}");
    });
}

#[test]
fn run_releases_any_other_halt_with_no_step() {
    let halts = [
        (DFSR_DWTTRAP, HaltReason::Watchpoint),
        (DFSR_HALTED, HaltReason::Request),
    ];
    for (dfsr, reason) in halts {
        on_each_core(|name, core, simulation| {
            simulation.registers().halt_with(PC, dfsr);
            assert_eq!(core.status().unwrap(), CoreStatus::Halted(reason), "{name}");

            core.run().unwrap();
            let registers = simulation.registers();
            assert_eq!(registers.steps, 0, "{name} {reason:?}");
            assert_eq!(registers.state, 0, "{name} {reason:?}");
        });
    }
}

#[test]
fn a_watchpoint_hit_by_the_step_over_a_breakpoint_keeps_the_core_halted() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_hardware_breakpoint(PC);
        simulation.registers().step_hits_watchpoint = true;
        core.status().unwrap();

        core.run().unwrap();
        assert_eq!(simulation.registers().steps, 1, "{name}");
        assert_eq!(simulation.registers().state, S_HALT, "{name}");
        assert_eq!(
            core.status().unwrap(),
            CoreStatus::Halted(HaltReason::Watchpoint),
            "{name}"
        );
    });
}

#[test]
fn run_takes_no_step_after_the_pc_was_written() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_hardware_breakpoint(PC);
        core.status().unwrap();
        let pc = core.program_counter().id();
        core.write_core_reg(pc, NEW_PC.into()).unwrap();

        core.run().unwrap();
        let registers = simulation.registers();
        assert_eq!(registers.steps, 0, "{name}");
        assert_eq!(registers.state, 0, "{name}");
    });
}

// Two breakpoint units, enabled: unit 0 on `first`, unit 1 on `second`
fn breakpoint_units_on(
    core: &mut dyn CoreDriver,
    simulation: &Simulation,
    first: u32,
    second: u32,
) {
    simulation.registers().fpb_units = 2;
    core.set_hw_breakpoint(0, first.into()).unwrap();
    core.set_hw_breakpoint(1, second.into()).unwrap();
    core.enable_breakpoints(true).unwrap();
}

#[test]
fn run_steps_over_a_breakpoint_unit_the_step_landed_on() {
    on_each_core(|name, core, simulation| {
        // Halted by request one instruction before the breakpoint
        simulation.registers().halt_with(PC - STEP, DFSR_HALTED);
        breakpoint_units_on(core, simulation, PC, NEW_PC);
        core.status().unwrap();
        core.step().unwrap();
        assert_eq!(
            core.status().unwrap(),
            CoreStatus::Halted(HaltReason::Step),
            "{name}"
        );
        assert_eq!(simulation.registers().pc(), PC, "{name}");

        core.run().unwrap();
        let registers = simulation.registers();
        // Stepped over the breakpoint, then released
        assert_eq!(registers.steps, 2, "{name}");
        assert_eq!(registers.pc(), PC + STEP, "{name}");
        assert_eq!(registers.state, 0, "{name}");
    });
}

// Only the unit on the halfword of the PC stops the core there
#[test]
fn a_step_and_a_run_pass_a_breakpoint_unit_at_the_pc_whatever_the_halt() {
    let halts = [
        (DFSR_HALTED, HaltReason::Request),
        (DFSR_DWTTRAP, HaltReason::Watchpoint),
    ];
    for (dfsr, reason) in halts {
        for (pc, unit) in [(PC, PC), (UPPER, UPPER), (PC, UPPER), (UPPER, PC)] {
            for run in [false, true] {
                on_each_core(|name, core, simulation| {
                    let row = format!("{name} {reason:?} pc {pc:#x} unit {unit:#x} run {run}");
                    simulation.registers().halt_with(pc, dfsr);
                    breakpoint_units_on(core, simulation, unit, NEW_PC);
                    assert_eq!(core.status().unwrap(), CoreStatus::Halted(reason), "{row}");
                    simulation.registers().writes.clear();

                    if run {
                        core.run().unwrap();
                    } else {
                        core.step().unwrap();
                    }
                    let at_pc = unit == pc;
                    let stepped = at_pc || !run;
                    let registers = simulation.registers();
                    assert_eq!(registers.steps, usize::from(stepped), "{row}");
                    let passed = if stepped { STEP } else { 0 };
                    assert_eq!(registers.pc(), pc + passed, "{row}");
                    assert_eq!(registers.state, if run { 0 } else { S_HALT }, "{row}");
                    // Off for the step only, and on again after it
                    let mut units = registers.writes.iter().filter(|(at, _)| *at == FP_CTRL);
                    let switched = if at_pc { 2 } else { 0 };
                    assert_eq!(units.clone().count(), switched, "{row}");
                    let last = units.next_back().map(|(_, value)| *value);
                    assert_eq!(last, at_pc.then_some(FP_CTRL_ON), "{row}");
                });
            }
        }
    }
}

#[test]
fn run_steps_over_a_breakpoint_unit_at_a_written_pc() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_hardware_breakpoint(PC);
        breakpoint_units_on(core, simulation, PC, NEW_PC);
        core.status().unwrap();
        let pc = core.program_counter().id();
        core.write_core_reg(pc, NEW_PC.into()).unwrap();

        core.run().unwrap();
        let registers = simulation.registers();
        assert_eq!(registers.steps, 1, "{name}");
        assert_eq!(registers.pc(), NEW_PC + STEP, "{name}");
        assert_eq!(registers.state, 0, "{name}");
    });
}

#[test]
fn run_takes_no_step_on_a_watchpoint_halt_with_no_breakpoint_unit_at_the_pc() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_with(PC, DFSR_DWTTRAP);
        // Enabled units, none on the PC
        breakpoint_units_on(core, simulation, PC - STEP, NEW_PC);
        assert_eq!(
            core.status().unwrap(),
            CoreStatus::Halted(HaltReason::Watchpoint),
            "{name}"
        );

        core.run().unwrap();
        let registers = simulation.registers();
        assert_eq!(registers.steps, 0, "{name}");
        assert_eq!(registers.pc(), PC, "{name}");
        assert_eq!(registers.state, 0, "{name}");
    });
}

#[test]
fn run_fails_with_no_write_when_the_pc_or_a_breakpoint_unit_cannot_be_read() {
    for failing_read in [DCRDR, FP_CTRL, FP_COMP0] {
        on_each_core(|name, core, simulation| {
            simulation.registers().halt_with(PC, DFSR_HALTED);
            breakpoint_units_on(core, simulation, PC, NEW_PC);
            core.status().unwrap();
            let mut registers = simulation.registers();
            registers.failing_read = Some(failing_read);
            registers.writes.clear();
            drop(registers);

            assert!(core.run().is_err(), "{name} {failing_read:#x}");
            let registers = simulation.registers();
            // Only the selection of the PC for its read
            assert_eq!(
                registers.writes,
                vec![(DCRSR, PC_REGISTER)],
                "{name} {failing_read:#x}"
            );
            assert_eq!(registers.steps, 0, "{name} {failing_read:#x}");
            assert_eq!(registers.pc(), PC, "{name} {failing_read:#x}");
            assert_eq!(registers.state, S_HALT, "{name} {failing_read:#x}");
        });
    }
}

// Puts a BKPT at the PC that has not run, a semihosting call or a plain one
//   return: the status its halt reports
fn put_bkpt(simulation: &Simulation, call: bool) -> CoreStatus {
    if call {
        simulation.registers().put_call(1);
        halted_on_call(1)
    } else {
        simulation.registers().put_user_breakpoint();
        halted_on_breakpoint(BreakpointCause::Unknown)
    }
}

fn run_or_step(core: &mut dyn CoreDriver, run: bool) {
    if run {
        core.run().unwrap();
    } else {
        core.step().unwrap();
    }
}

#[test]
fn a_bkpt_that_did_not_run_yet_halts_the_run_and_the_step_over_its_breakpoint_unit() {
    for before in [
        HaltReason::Step,
        HaltReason::Request,
        HaltReason::Watchpoint,
    ] {
        for (call, run) in [(true, true), (true, false), (false, true), (false, false)] {
            on_each_core(|name, core, simulation| {
                let row = format!("{name} {before:?} call {call} run {run}");
                let (from, dfsr) = match before {
                    HaltReason::Step => (PC - STEP, DFSR_HALTED),
                    HaltReason::Request => (PC, DFSR_HALTED),
                    _ => (PC, DFSR_DWTTRAP),
                };
                simulation.registers().halt_with(from, dfsr);
                breakpoint_units_on(core, simulation, PC, NEW_PC);
                core.status().unwrap();
                if before == HaltReason::Step {
                    core.step().unwrap();
                }
                assert_eq!(core.status().unwrap(), CoreStatus::Halted(before), "{row}");
                let on_bkpt = put_bkpt(simulation, call);

                run_or_step(core, run);
                assert_eq!(core.status().unwrap(), on_bkpt, "{row}");
                let registers = simulation.registers();
                assert_eq!(registers.pc(), PC, "{row}");
                assert_eq!(registers.state, S_HALT, "{row}");
                assert_eq!(registers.decodes, usize::from(call), "{row}");
            });
        }
    }
}

// The unit and the BKPT give the same halt, reported before the step
#[test]
fn a_breakpoint_halt_on_a_bkpt_under_a_breakpoint_unit_is_passed_and_reported_once() {
    for (call, run) in [(true, true), (true, false), (false, true), (false, false)] {
        on_each_core(|name, core, simulation| {
            let row = format!("{name} call {call} run {run}");
            simulation.registers().halt_on_hardware_breakpoint(PC);
            let on_bkpt = put_bkpt(simulation, call);
            breakpoint_units_on(core, simulation, PC, NEW_PC);
            assert_eq!(core.status().unwrap(), on_bkpt, "{row}");

            run_or_step(core, run);
            if !run {
                let stepped = CoreStatus::Halted(HaltReason::Step);
                assert_eq!(core.status().unwrap(), stepped, "{row}");
            }
            let registers = simulation.registers();
            assert_eq!(registers.pc(), PC + STEP, "{row}");
            assert_eq!(registers.state, if run { 0 } else { S_HALT }, "{row}");
            assert_eq!(registers.decodes, usize::from(call), "{row}");
        });
    }
}

// The breakpoint halt was at the old PC, so the BKPT at the new one has not run
#[test]
fn a_bkpt_at_a_written_pc_halts_the_step_and_the_run_over_its_breakpoint_unit() {
    for (call, run) in [(true, true), (true, false), (false, true), (false, false)] {
        on_each_core(|name, core, simulation| {
            let row = format!("{name} call {call} run {run}");
            simulation.registers().halt_on_hardware_breakpoint(PC);
            if run {
                breakpoint_units_on(core, simulation, PC, NEW_PC);
            }
            core.status().unwrap();
            let pc = core.program_counter().id();
            core.write_core_reg(pc, NEW_PC.into()).unwrap();
            let on_bkpt = put_bkpt(simulation, call);

            run_or_step(core, run);
            assert_eq!(core.status().unwrap(), on_bkpt, "{row}");
            let registers = simulation.registers();
            assert_eq!(registers.pc(), NEW_PC, "{row}");
            assert_eq!(registers.state, S_HALT, "{row}");
            assert_eq!(registers.decodes, usize::from(call), "{row}");
        });
    }
}

#[test]
fn a_flash_patch_unit_fails_no_run_and_hides_no_breakpoint_unit_at_the_pc() {
    for (unit, steps) in [(NEW_PC, 0), (PC, 1)] {
        on_each_core(|name, core, simulation| {
            simulation.registers().halt_with(PC, DFSR_HALTED);
            breakpoint_units_on(core, simulation, NEW_PC, unit);
            simulation
                .clone()
                .write_word_32(FP_COMP0, FLASH_PATCH)
                .unwrap();
            core.status().unwrap();

            core.run().unwrap();
            let registers = simulation.registers();
            assert_eq!(registers.steps, steps, "{name} unit {unit:#x}");
            assert_eq!(registers.state, 0, "{name} unit {unit:#x}");
        });
    }
}
