//! What a halt reports about the watchpoints the session set

use super::simulated_core::{halted_on_breakpoint, on_each_core_with_dwt};
use crate::{BreakpointCause, WatchpointAccess};

const PC: u32 = 0x0800_0100;
const ADDRESS: u64 = 0x2000_0100;
// One aligned word
const WORD: u32 = 4;
// DWT_CTRL with NUMCOMP 1, and FUNCTION of unit 0 with MATCHED: DDI 0403E.e C1.8.7 and C1.8.17
const DWT_CTRL: u64 = 0xE000_1000;
const ONE_COMPARATOR: u32 = 1 << 28;
const FUNCTION_0: u64 = 0xE000_1028;
const MATCHED: u32 = 1 << 24;
// DFSR BKPT and DWTTRAP, DDI 0403E.e C1.6.1
const DFSR_BKPT: u32 = 1 << 1;
const DFSR_DWTTRAP: u32 = 1 << 2;

#[test]
fn a_breakpoint_halt_that_also_matched_a_watchpoint_stays_a_breakpoint_and_keeps_the_match() {
    on_each_core_with_dwt(|name, core, simulation| {
        simulation.registers().dwt.insert(DWT_CTRL, ONE_COMPARATOR);
        core.set_hw_watchpoint(ADDRESS, WORD, WatchpointAccess::Write)
            .unwrap();
        *simulation.registers().dwt.get_mut(&FUNCTION_0).unwrap() |= MATCHED;
        simulation
            .registers()
            .halt_with(PC, DFSR_BKPT | DFSR_DWTTRAP);

        assert_eq!(
            core.status().unwrap(),
            halted_on_breakpoint(BreakpointCause::Unknown),
            "{name}"
        );
        assert_eq!(core.matched_hw_watchpoints(), vec![ADDRESS], "{name}");
    });
}
