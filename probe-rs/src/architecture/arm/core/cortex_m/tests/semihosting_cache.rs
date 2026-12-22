//! When a decoded call is kept and when it is decoded again

use super::simulated_core::{NOT_HALTED, halted_on_breakpoint, halted_on_call, on_each_core};
use crate::BreakpointCause;

const TRAP: u32 = 0x0800_0100;
const OTHER_TRAP: u32 = 0x0800_0200;

#[test]
fn a_call_is_forgotten_once_the_core_is_seen_not_halted() {
    for (state, status) in NOT_HALTED {
        on_each_core(|name, core, simulation| {
            simulation.registers().halt_on_call(TRAP, 1);
            assert_eq!(core.status().unwrap(), halted_on_call(1), "{name}");

            simulation.registers().state = state;
            assert_eq!(core.status().unwrap(), status, "{name}");

            simulation.registers().halt_on_call(TRAP, 2);
            assert_eq!(
                core.status().unwrap(),
                halted_on_call(2),
                "{name} after {status:?}"
            );
        });
    }
}

#[test]
fn a_breakpoint_at_another_address_is_not_the_kept_call() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_call(TRAP, 1);
        assert_eq!(core.status().unwrap(), halted_on_call(1), "{name}");

        simulation.registers().halt_on_call(OTHER_TRAP, 2);
        assert_eq!(core.status().unwrap(), halted_on_call(2), "{name}");

        simulation.registers().halt_on_user_breakpoint(TRAP);
        assert_eq!(
            core.status().unwrap(),
            halted_on_breakpoint(BreakpointCause::Unknown),
            "{name}"
        );
    });
}

// Answering a call changes r0, so a second decode would misread it
#[test]
fn a_call_still_halted_on_is_decoded_once() {
    on_each_core(|name, core, simulation| {
        simulation.registers().halt_on_call(TRAP, 1);
        assert_eq!(core.status().unwrap(), halted_on_call(1), "{name}");
        assert_eq!(simulation.registers().decodes, 1, "{name}");

        simulation.registers().halt_on_call(TRAP, 2);
        assert_eq!(core.status().unwrap(), halted_on_call(1), "{name}");
        assert_eq!(simulation.registers().decodes, 1, "{name}");
    });
}

#[test]
fn a_step_past_a_call_does_not_decode_it_again() {
    for slow_step in [false, true] {
        on_each_core(|name, core, simulation| {
            simulation.registers().halt_on_call(TRAP, 1);
            assert_eq!(core.status().unwrap(), halted_on_call(1), "{name}");

            simulation.registers().slow_step = slow_step;
            let after = core.step().unwrap().pc;
            assert_eq!(after, u64::from(TRAP) + 2, "{name}, slow: {slow_step}");
            assert_eq!(
                simulation.registers().decodes,
                1,
                "{name}, slow: {slow_step}"
            );

            simulation.registers().halt_on_call(TRAP, 2);
            assert_eq!(core.status().unwrap(), halted_on_call(2), "{name}");
        });
    }
}
