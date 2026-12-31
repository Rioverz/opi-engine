//! DWT data watchpoints shared by the Armv6-M and Armv7-M cores.

use super::armv7m::Demcr;
use crate::{
    architecture::arm::{
        component::dwt::{Comp, Ctrl, Function, Mask},
        memory::ArmMemoryInterface,
    },
    core::{MemoryMappedRegister, WatchpointAccess},
    error::{Error, WatchpointError},
};

// The DWT data address watchpoints: ARMv6-M Architecture Reference Manual C1.8 and ARMv7-M
// Architecture Reference Manual (DDI 0403E.e) C1.8. The address-match values are the same on both.

/// The base address of the DWT. The register offsets of `Ctrl`, `Comp`, `Mask` and `Function`
/// are relative to it.
const DWT_BASE: u64 = 0xE000_1000;
/// The distance between the registers of two neighbouring comparators.
const COMPARATOR_STRIDE: u64 = 0x10;
/// MASK with every bit of its field set, to read how many bits the comparator keeps.
const MASK_ALL: u32 = 0b1_1111;
/// The largest length a watchpoint may have, whatever the comparator keeps.
const MAX_LEN: u32 = 32768;
/// The largest length when no wipe has read the comparator's: one word.
const UNREAD_MAX_LEN: u32 = 4;
/// FUNCTION values: disabled, and a watchpoint on a read, a write or either.
const FUNCTION_DISABLED: u32 = 0b0000;
const FUNCTION_READ: u32 = 0b0101;
const FUNCTION_WRITE: u32 = 0b0110;
const FUNCTION_READ_WRITE: u32 = 0b0111;

/// The COMP, MASK and FUNCTION values of a watchpoint on the `len` bytes at
/// `address`. `len` is a power of two and `address` a multiple of it, as
/// [`check_length`] makes sure.
pub(super) fn watchpoint_registers(
    address: u32,
    len: u32,
    access: WatchpointAccess,
) -> (u32, u32, u32) {
    let function = match access {
        WatchpointAccess::Read => FUNCTION_READ,
        WatchpointAccess::Write => FUNCTION_WRITE,
        WatchpointAccess::ReadWrite => FUNCTION_READ_WRITE,
    };
    // MASK is the number of low address bits the comparison ignores
    (address, len.trailing_zeros(), function)
}

/// Refuses a length that is not a power of two from 1 to the largest the
/// comparators take, or an address that is not a multiple of it. An
/// aligned address then also ends below 2^32. With the largest not read,
/// the refusal says so.
fn check_length(table: &Table, address: u32, len: u32) -> Result<(), Error> {
    let max = table.max_len.unwrap_or(UNREAD_MAX_LEN);
    if len.is_power_of_two() && len <= max && address.is_multiple_of(len) {
        return Ok(());
    }
    Err(match table.max_len {
        Some(max) => WatchpointError::WatchpointLength { len, max },
        None => WatchpointError::WatchpointLengthUnread { len },
    }
    .into())
}

/// The address of register `R` of comparator `unit`.
fn comparator_register<R: MemoryMappedRegister<u32>>(unit: usize) -> u64 {
    DWT_BASE + R::ADDRESS_OFFSET + COMPARATOR_STRIDE * unit as u64
}

/// One watchpoint this session set.
#[derive(Debug, Clone, Copy)]
struct Row {
    unit: usize,
    address: u32,
    len: u32,
    access: WatchpointAccess,
    /// Whether the last write of it reached the comparator.
    taken: bool,
}

/// The watchpoints this session set. Hardware is written from it: a
/// comparator with no row is never written after attach, except by the
/// attach wipe.
#[derive(Debug, Default)]
pub(crate) struct Table {
    /// NUMCOMP, read once.
    units: Option<u32>,
    /// The largest length the comparators take, read by the attach wipe.
    max_len: Option<u32>,
    rows: Vec<Row>,
    /// The addresses whose comparator matched at the last halt read.
    matched: Vec<u64>,
}

impl Table {
    /// The row that watches `address`.
    fn find(&self, address: u32) -> Option<usize> {
        self.rows.iter().position(|row| row.address == address)
    }

    fn holds(&self, unit: usize) -> bool {
        self.rows.iter().any(|row| row.unit == unit)
    }

    /// Whether the session set no watchpoint.
    pub(super) fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    /// The addresses of the rows whose comparator matched at the last halt.
    pub(super) fn matched(&self) -> Vec<u64> {
        self.matched.clone()
    }

    /// Forgets the matches of the last halt, as the core no longer halts there.
    pub(super) fn forget_matched(&mut self) {
        self.matched.clear();
    }

    /// Puts back the matches of a halt, after code ran on the core
    pub(super) fn restore_matched(&mut self, matched: Vec<u64>) {
        self.matched = matched;
    }
}

/// Takes the matches of a new halt. With `dwttrap`, reads FUNCTION of each
/// row once and keeps the addresses with MATCHED set. A failed read is
/// logged and leaves no match, so the halt is still reported.
///
/// Call it before any other FUNCTION read, which clears MATCHED on Armv7-M
/// (DDI 0403E.e C1.8.17).
pub(super) fn note_halt(memory: &mut dyn ArmMemoryInterface, table: &mut Table, dwttrap: bool) {
    table.matched.clear();
    if !dwttrap {
        return;
    }
    for row in &table.rows {
        match memory.read_word_32(comparator_register::<Function>(row.unit)) {
            Ok(function) if Function(function).matched() => {
                table.matched.push(row.address.into());
            }
            Ok(_) => {}
            Err(error) => {
                tracing::warn!("could not read which watchpoint matched: {error}");
                table.matched.clear();
                return;
            }
        }
    }
}

/// Sets DEMCR.TRCENA when it is clear. Armv6-M calls the bit DWTENA. The comparators are idle
/// without it.
///
/// It stays set after detach, since a trace user may need it (ARMv7-M ARM C1.6.5). Detach turns
/// the comparators off, so they stay idle.
pub(super) fn enable_dwt(memory: &mut dyn ArmMemoryInterface) -> Result<(), Error> {
    let mut demcr = Demcr(memory.read_word_32(Demcr::get_mmio_address())?);
    if !demcr.trcena() {
        demcr.set_trcena(true);
        memory.write_word_32(Demcr::get_mmio_address(), demcr.into())?;
    }
    Ok(())
}

/// Returns NUMCOMP, the number of comparators, read once. Sets TRCENA first.
pub(super) fn units(memory: &mut dyn ArmMemoryInterface, table: &mut Table) -> Result<u32, Error> {
    enable_dwt(memory)?;
    if let Some(units) = table.units {
        return Ok(units);
    }
    let ctrl = Ctrl(memory.read_word_32(DWT_BASE + Ctrl::ADDRESS_OFFSET)?);
    let units = ctrl.numcomp().into();
    table.units = Some(units);
    Ok(units)
}

/// Programs comparator `unit` with FUNCTION written last, then flushes.
fn write(
    memory: &mut dyn ArmMemoryInterface,
    unit: usize,
    (comp, mask, function): (u32, u32, u32),
) -> Result<(), Error> {
    // Disable it first, so a half-set comparator never matches.
    memory.write_word_32(comparator_register::<Function>(unit), FUNCTION_DISABLED)?;
    memory.write_word_32(comparator_register::<Comp>(unit), comp)?;
    memory.write_word_32(comparator_register::<Mask>(unit), mask)?;
    memory.write_word_32(comparator_register::<Function>(unit), function)?;
    memory.flush()?;
    Ok(())
}

/// Sets a watchpoint on the `len` bytes at `address` for `access`.
///
/// A length or address the comparators cannot watch is refused before any
/// access. A row at `address` with another length or access refuses the
/// set, with no access. A row equal to the set answers Ok with no access
/// once its comparator took it, and is written again if not. Else the first
/// comparator with no row whose FUNCTION reads 0 is taken. A failed write
/// turns the comparator off and forgets the row. When that fails too, the
/// row stays, not taken, so `clear` and drop still turn the comparator off.
pub(super) fn set(
    memory: &mut dyn ArmMemoryInterface,
    table: &mut Table,
    address: u32,
    len: u32,
    access: WatchpointAccess,
) -> Result<(), Error> {
    check_length(table, address, len)?;
    if let Some(index) = table.find(address) {
        let row = table.rows[index];
        if row.len != len || row.access != access {
            return Err(WatchpointError::WatchpointConflict {
                address: address.into(),
            }
            .into());
        }
        if row.taken {
            return Ok(());
        }
        enable_dwt(memory)?;
        return take(memory, table, index);
    }
    let unit = free_unit(memory, table)?;
    table.rows.push(Row {
        unit,
        address,
        len,
        access,
        taken: false,
    });
    take(memory, table, table.rows.len() - 1)
}

/// Writes row `index` to its comparator, as [`set`] says.
fn take(memory: &mut dyn ArmMemoryInterface, table: &mut Table, index: usize) -> Result<(), Error> {
    let row = table.rows[index];
    let written = write(
        memory,
        row.unit,
        watchpoint_registers(row.address, row.len, row.access),
    );
    match written {
        Ok(()) => table.rows[index].taken = true,
        Err(_) if disable(memory, [row.unit]).is_ok() => {
            table.rows.remove(index);
        }
        Err(_) => table.rows[index].taken = false,
    }
    written
}

/// Returns the first comparator with no row whose FUNCTION reads 0. With
/// none, a comparator with no row whose FUNCTION is not 0 makes it the
/// firmware's refusal.
fn free_unit(memory: &mut dyn ArmMemoryInterface, table: &mut Table) -> Result<usize, Error> {
    let units = units(memory, table)?;
    let mut held = false;
    for unit in (0..units as usize).filter(|&unit| !table.holds(unit)) {
        let function = Function(memory.read_word_32(comparator_register::<Function>(unit))?);
        // A comparator someone else set is theirs
        if function.function() == FUNCTION_DISABLED {
            return Ok(unit);
        }
        held = true;
    }
    if held {
        return Err(WatchpointError::WatchpointUnitsHeldByFirmware.into());
    }
    Err(WatchpointError::NoFreeUnit.into())
}

/// Disables each of the `units` comparators without reading them, then flushes once.
fn disable(
    memory: &mut dyn ArmMemoryInterface,
    units: impl IntoIterator<Item = usize>,
) -> Result<(), Error> {
    for unit in units {
        memory.write_word_32(comparator_register::<Function>(unit), FUNCTION_DISABLED)?;
    }
    memory.flush()?;
    Ok(())
}

/// Clears the watchpoint on `address` and forgets its row. TRCENA is set
/// first, as a write with it clear may not reach the comparator.
pub(super) fn clear(
    memory: &mut dyn ArmMemoryInterface,
    table: &mut Table,
    address: u64,
) -> Result<(), Error> {
    let index = u32::try_from(address)
        .ok()
        .and_then(|address| table.find(address))
        .ok_or(WatchpointError::NotFound(address))?;
    enable_dwt(memory)?;
    disable(memory, [table.rows[index].unit])?;
    table.rows.remove(index);
    Ok(())
}

/// Clears the comparator of every row and forgets the rows, with TRCENA
/// set first. Reads and writes nothing when there is no row.
pub(super) fn clear_all(
    memory: &mut dyn ArmMemoryInterface,
    table: &mut Table,
) -> Result<(), Error> {
    if table.rows.is_empty() {
        return Ok(());
    }
    enable_dwt(memory)?;
    disable(memory, table.rows.iter().map(|row| row.unit))?;
    table.rows.clear();
    Ok(())
}

/// Disables every comparator with no row, unread, as an earlier debugger
/// may have left them. For attach. TRCENA is set first. Then reads the
/// largest length on the first comparator it disabled. A failed read keeps
/// a length read before, and with none the length stays unread.
pub(super) fn wipe(memory: &mut dyn ArmMemoryInterface, table: &mut Table) -> Result<(), Error> {
    let units = units(memory, table)?;
    let free: Vec<usize> = (0..units as usize)
        .filter(|&unit| !table.holds(unit))
        .collect();
    disable(memory, free.iter().copied())?;
    if let Some(&unit) = free.first() {
        match largest_length(memory, unit) {
            Some(len) => table.max_len = Some(len),
            None if table.max_len.is_some() => {
                tracing::warn!(
                    "could not read the largest watchpoint length; the length read before stays"
                );
            }
            None => {
                tracing::warn!(
                    "could not read the largest watchpoint length; lengths above 4 are refused"
                );
            }
        }
    }
    Ok(())
}

/// Reads the largest length comparator `unit` takes: MASK written with
/// every bit set reads back the largest mask r it takes, for a length of
/// 2^r, at most [`MAX_LEN`]. MASK is 0 again after. A failed access gives
/// `None`.
fn largest_length(memory: &mut dyn ArmMemoryInterface, unit: usize) -> Option<u32> {
    let mask = comparator_register::<Mask>(unit);
    let kept = memory
        .write_word_32(mask, MASK_ALL)
        .and_then(|()| memory.read_word_32(mask));
    let reset = memory.write_word_32(mask, 0).and_then(|()| memory.flush());
    if let Err(error) = reset {
        tracing::warn!("Watchpoint MASK not written back to 0: {error}");
    }
    match kept {
        Ok(bits) => Some((1u32 << (bits & MASK_ALL)).min(MAX_LEN)),
        Err(error) => {
            tracing::debug!("The MASK access failed: {error}");
            None
        }
    }
}

/// Writes every row to its comparator again, after a reset that may have
/// cleared the DWT. Reads and writes nothing when there is no row, so
/// TRCENA stays as it is. It never fails: a row it cannot write is logged
/// and marked not taken, so the next equal [`set`] writes it again.
pub(super) fn write_back(memory: &mut dyn ArmMemoryInterface, table: &mut Table) {
    if table.rows.is_empty() {
        return;
    }
    if let Err(error) = enable_dwt(memory) {
        tracing::warn!("Watchpoints not written back: {error}");
        for row in &mut table.rows {
            row.taken = false;
        }
        return;
    }
    for row in &mut table.rows {
        let registers = watchpoint_registers(row.address, row.len, row.access);
        match write(memory, row.unit, registers) {
            Ok(()) => row.taken = true,
            Err(error) => {
                tracing::warn!("Watchpoint {:#010x} not written back: {error}", row.address);
                row.taken = false;
            }
        }
    }
}

/// Disables the comparator of every row, so code the user did not ask to
/// watch runs without it. The rows stay, for [`write_back`]. Returns
/// whether there was a row. It never fails: a failed write is logged.
pub(super) fn turn_off(memory: &mut dyn ArmMemoryInterface, table: &Table) -> bool {
    if table.rows.is_empty() {
        return false;
    }
    for row in &table.rows {
        let function = comparator_register::<Function>(row.unit);
        if let Err(error) = memory.write_word_32(function, FUNCTION_DISABLED) {
            tracing::warn!("Watchpoint {:#010x} not turned off: {error}", row.address);
        }
    }
    if let Err(error) = memory.flush() {
        tracing::warn!("Watchpoints not turned off: {error}");
    }
    true
}

/// Armv6-M and Armv7-M test fixtures, with the addresses as literals.
#[cfg(test)]
pub(crate) mod test_support {
    use crate::architecture::arm::core::mock::MockProbe;

    // ARMv6-M ARM (DDI 0419E) and ARMv7-M ARM (DDI 0403E.e) C1.6.5 and C1.8
    pub(crate) const DEMCR: u64 = 0xE000_EDFC;
    pub(crate) const DWT_CTRL: u64 = 0xE000_1000;
    #[cfg(feature = "builtin-targets")]
    pub(crate) const TWO_COMPARATORS: u32 = 2 << 28;
    pub(crate) const ADDRESS: u32 = 0x2000_0100;
    // One aligned word, and the MASK that watches it
    pub(crate) const WORD: u32 = 4;
    const MASK_WORD: u32 = 2;

    pub(crate) fn comp(unit: u64) -> u64 {
        0xE000_1020 + 16 * unit
    }

    pub(crate) fn mask(unit: u64) -> u64 {
        comp(unit) + 4
    }

    pub(crate) fn function(unit: u64) -> u64 {
        comp(unit) + 8
    }

    // FUNCTION 0, COMP, MASK, then the access code
    pub(crate) fn expect_set(probe: &mut MockProbe, unit: u64, address: u32, function_value: u32) {
        probe.expected_write(function(unit), 0);
        probe.expected_write(comp(unit), address);
        probe.expected_write(mask(unit), MASK_WORD);
        probe.expected_write(function(unit), function_value);
    }

    #[cfg(feature = "builtin-targets")]
    pub(crate) fn builtin_target(name: &str) -> crate::Target {
        crate::config::Registry::from_builtin_families()
            .get_target_by_name(name)
            .unwrap()
    }

    // An Armv7-M core whose attach already ran, so it makes no access
    #[cfg(feature = "builtin-targets")]
    pub(crate) fn attached_armv7m<'a>(
        probe: MockProbe,
        state: &'a mut crate::architecture::arm::core::CortexMState,
        common: &'a mut crate::core::CommonCoreState,
    ) -> crate::architecture::arm::core::armv7m::Armv7m<'a> {
        state.initialize();
        crate::architecture::arm::core::armv7m::Armv7m::new(
            Box::new(probe),
            state,
            common,
            crate::architecture::arm::sequences::DefaultArmSequence::create(),
        )
        .unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::{ADDRESS, DEMCR, DWT_CTRL, WORD, comp, expect_set, function, mask};
    use super::*;
    use crate::architecture::arm::{ArmError, core::mock::MockProbe};

    // DEMCR.TRCENA (DWTENA on Armv6-M), DDI 0403E.e C1.6.5
    const TRCENA: u32 = 1 << 24;
    // DWT_CTRL.NUMCOMP 1 and 3
    const ONE_COMPARATOR: u32 = 1 << 28;
    const THREE_COMPARATORS: u32 = 3 << 28;
    // FUNCTION.MATCHED, DDI 0403E.e C1.8.17
    const MATCHED: u32 = 1 << 24;
    const WRITE: u32 = 0b0110;
    const SECOND: u32 = ADDRESS + WORD;
    // MASK read back as 4 after the write of every bit: 2^4 bytes
    const MASK_BITS_KEPT: u32 = 4;
    const LARGEST_KEPT: u32 = 16;

    // The first set: NUMCOMP read with TRCENA set, then unit 0 read free and taken
    fn expect_first_set(probe: &mut MockProbe) {
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, THREE_COMPARATORS);
        probe.expected_read(function(0), 0);
        expect_set(probe, 0, ADDRESS, WRITE);
    }

    // The second set: unit 0 is held and not read, unit 1 read free and taken
    fn expect_second_set(probe: &mut MockProbe) {
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(function(1), 0);
        expect_set(probe, 1, SECOND, WRITE);
    }

    // The largest length read on `unit`: every MASK bit written, MASK read, MASK 0
    fn expect_largest_length(probe: &mut MockProbe, unit: u64, kept: u32) {
        probe.expected_write(mask(unit), MASK_ALL);
        probe.expected_read(mask(unit), kept);
        probe.expected_write(mask(unit), 0);
    }

    fn set_write(probe: &mut MockProbe, table: &mut Table, address: u32) {
        set(probe, table, address, WORD, WatchpointAccess::Write).unwrap();
    }

    // The `max` of a refused set, which makes no access
    fn refused_max(probe: &mut MockProbe, table: &mut Table, len: u32) -> u32 {
        match set(
            probe,
            table,
            ADDRESS & !(len - 1),
            len,
            WatchpointAccess::Write,
        ) {
            Err(Error::WatchpointOperation(WatchpointError::WatchpointLength { max, .. })) => max,
            other => panic!("length {len} not refused: {other:?}"),
        }
    }

    #[test]
    fn the_mask_is_the_number_of_low_address_bits_the_length_covers() {
        for (len, mask_bits) in [(1, 0), (2, 1), (WORD, 2), (MAX_LEN, 15)] {
            assert_eq!(
                watchpoint_registers(ADDRESS, len, WatchpointAccess::Write),
                (ADDRESS, mask_bits, WRITE),
                "length {len}"
            );
        }
    }

    #[test]
    fn with_no_wipe_a_word_is_the_largest_length() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        let mut table = Table::default();

        // Refused before any access, as the largest length was not read
        assert!(matches!(
            set(&mut probe, &mut table, ADDRESS, 2 * WORD, WatchpointAccess::Write),
            Err(Error::WatchpointOperation(
                WatchpointError::WatchpointLengthUnread { len }
            )) if len == 2 * WORD
        ));
        set_write(&mut probe, &mut table, ADDRESS);
    }

    #[test]
    fn a_wipe_disables_only_the_units_without_a_row_unread_and_reads_the_largest_length() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        // NUMCOMP is known: no count. TRCENA found clear is set and left on
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        probe.expected_write(function(1), 0);
        probe.expected_write(function(2), 0);
        // On the first unit it disabled
        expect_largest_length(&mut probe, 1, MASK_BITS_KEPT);
        // The row survives the wipe
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_write(function(0), 0);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);

        wipe(&mut probe, &mut table).unwrap();
        assert_eq!(
            refused_max(&mut probe, &mut table, 2 * LARGEST_KEPT),
            LARGEST_KEPT
        );
        clear_all(&mut probe, &mut table).unwrap();
    }

    #[test]
    fn the_largest_length_is_2_to_the_mask_read_back_and_at_most_32768() {
        for (kept, largest) in [(0, 1), (MASK_BITS_KEPT, LARGEST_KEPT), (MASK_ALL, MAX_LEN)] {
            let mut probe = MockProbe::new(0);
            probe.expected_read(DEMCR, TRCENA);
            probe.expected_read(DWT_CTRL, ONE_COMPARATOR);
            probe.expected_write(function(0), 0);
            expect_largest_length(&mut probe, 0, kept);
            let mut table = Table::default();

            wipe(&mut probe, &mut table).unwrap();
            assert_eq!(refused_max(&mut probe, &mut table, 2 * largest), largest);
        }
    }

    // MASK written with every bit set, its read fails, MASK is still written back to 0
    fn expect_failed_length(probe: &mut MockProbe) {
        probe.expected_write(mask(0), MASK_ALL);
        probe.expected_error(mask(0), true, ArmError::Timeout);
        probe.expected_write(mask(0), 0);
    }

    #[test]
    fn a_failed_first_mask_read_refuses_more_than_a_word() {
        let mut probe = MockProbe::new(0);
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, ONE_COMPARATOR);
        probe.expected_write(function(0), 0);
        expect_failed_length(&mut probe);
        // The word set after the refusal, which makes no access
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(function(0), 0);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut table = Table::default();

        wipe(&mut probe, &mut table).unwrap();
        let refused = set(
            &mut probe,
            &mut table,
            ADDRESS,
            2 * WORD,
            WatchpointAccess::Write,
        );
        assert!(matches!(
            refused,
            Err(Error::WatchpointOperation(
                WatchpointError::WatchpointLengthUnread { len }
            )) if len == 2 * WORD
        ));
        set_write(&mut probe, &mut table, ADDRESS);
    }

    #[test]
    fn a_failed_mask_read_keeps_the_length_read_before() {
        let mut probe = MockProbe::new(0);
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, ONE_COMPARATOR);
        probe.expected_write(function(0), 0);
        expect_largest_length(&mut probe, 0, MASK_BITS_KEPT);
        // The second wipe
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_write(function(0), 0);
        expect_failed_length(&mut probe);
        let mut table = Table::default();

        wipe(&mut probe, &mut table).unwrap();
        wipe(&mut probe, &mut table).unwrap();
        assert_eq!(
            refused_max(&mut probe, &mut table, 2 * LARGEST_KEPT),
            LARGEST_KEPT
        );
    }

    #[test]
    fn a_failed_set_whose_unit_is_turned_off_forgets_its_row_so_the_same_set_takes_a_unit_again() {
        let mut probe = MockProbe::new(0);
        // Unit 0 is taken and its COMP write fails, then it is turned off
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, THREE_COMPARATORS);
        probe.expected_read(function(0), 0);
        probe.expected_write(function(0), 0);
        probe.expected_error(comp(0), false, ArmError::Timeout);
        probe.expected_write(function(0), 0);
        // The same set, with no clear: unit 0 read free and written whole
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(function(0), 0);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut table = Table::default();

        assert!(
            set(
                &mut probe,
                &mut table,
                ADDRESS,
                WORD,
                WatchpointAccess::Write
            )
            .is_err()
        );
        assert!(table.rows.is_empty());
        set_write(&mut probe, &mut table, ADDRESS);
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, true)
        );
    }

    #[test]
    fn a_failed_set_whose_turn_off_fails_keeps_its_row_not_taken_and_the_same_set_writes_it_whole()
    {
        let mut probe = MockProbe::new(0);
        // Unit 0 is taken, its COMP write fails and so does the turn-off
        probe.expected_read(DEMCR, TRCENA);
        probe.expected_read(DWT_CTRL, THREE_COMPARATORS);
        probe.expected_read(function(0), 0);
        probe.expected_write(function(0), 0);
        probe.expected_error(comp(0), false, ArmError::Timeout);
        probe.expected_error(function(0), false, ArmError::Timeout);
        // The same set: TRCENA read clear and set again, then unit 0 written whole
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut table = Table::default();

        assert!(
            set(
                &mut probe,
                &mut table,
                ADDRESS,
                WORD,
                WatchpointAccess::Write
            )
            .is_err()
        );
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, false)
        );
        set_write(&mut probe, &mut table, ADDRESS);
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, true)
        );
        // Taken: the next same set makes no access
        set_write(&mut probe, &mut table, ADDRESS);
    }

    #[test]
    fn a_halt_keeps_the_rows_whose_function_reads_matched() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        // A watchpoint halt: FUNCTION of each row read once
        probe.expected_read(function(0), MATCHED | WRITE);
        probe.expected_read(function(1), WRITE);
        // The next watchpoint halt replaces the matches
        probe.expected_read(function(0), WRITE);
        probe.expected_read(function(1), MATCHED | WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        note_halt(&mut probe, &mut table, true);
        assert_eq!(table.matched(), vec![u64::from(ADDRESS)]);
        note_halt(&mut probe, &mut table, true);
        assert_eq!(table.matched(), vec![u64::from(SECOND)]);
        // A halt with no DWT trap reads nothing and forgets them
        note_halt(&mut probe, &mut table, false);
        assert!(table.matched().is_empty());
    }

    #[test]
    fn a_halt_forgets_its_matches_when_the_core_runs() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        probe.expected_read(function(0), MATCHED | WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        note_halt(&mut probe, &mut table, true);

        table.forget_matched();
        assert!(table.matched().is_empty());
    }

    #[test]
    fn a_turned_off_row_is_kept_and_written_back_whole_at_each_write_back() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        // Turn off: FUNCTION 0 to each row, the rows stay
        probe.expected_write(function(0), 0);
        probe.expected_write(function(1), 0);
        // Each write-back: TRCENA, then each row whole, FUNCTION last
        for _ in 0..2 {
            probe.expected_read(DEMCR, TRCENA);
            expect_set(&mut probe, 0, ADDRESS, WRITE);
            expect_set(&mut probe, 1, SECOND, WRITE);
        }
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        assert!(turn_off(&mut probe, &table));
        assert!(!table.is_empty());
        write_back(&mut probe, &mut table);
        write_back(&mut probe, &mut table);
    }

    #[test]
    fn with_no_row_turn_off_and_write_back_make_no_access() {
        let mut probe = MockProbe::new(0);
        let mut table = Table::default();

        assert!(!turn_off(&mut probe, &table));
        write_back(&mut probe, &mut table);
    }

    #[test]
    fn the_same_watchpoint_on_a_turned_off_row_answers_ok_with_no_access() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        probe.expected_write(function(0), 0);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        turn_off(&mut probe, &table);

        // Only a write-back or a clear and set writes it again
        set_write(&mut probe, &mut table, ADDRESS);
    }

    #[test]
    fn a_failed_turn_off_write_does_not_stop_the_next_row() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        probe.expected_error(function(0), false, ArmError::Timeout);
        probe.expected_write(function(1), 0);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        assert!(turn_off(&mut probe, &table));
    }

    #[test]
    fn a_write_back_sets_trcena_again_and_writes_every_row() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        // A reset cleared TRCENA
        probe.expected_read(DEMCR, 0);
        probe.expected_write(DEMCR, TRCENA);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);

        write_back(&mut probe, &mut table);
    }

    #[test]
    fn a_row_the_write_back_cannot_write_does_not_stop_the_next() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        probe.expected_read(DEMCR, TRCENA);
        // Row 0 stops at its COMP write and stays off
        probe.expected_write(function(0), 0);
        probe.expected_error(comp(0), false, ArmError::Timeout);
        expect_set(&mut probe, 1, SECOND, WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        write_back(&mut probe, &mut table);
    }

    #[test]
    fn a_failed_demcr_read_writes_no_row_back() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        probe.expected_error(DEMCR, true, ArmError::Timeout);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);

        write_back(&mut probe, &mut table);
    }
    // Row `index` as (unit, address, len, access, taken)
    fn row(table: &Table, index: usize) -> (usize, u32, u32, WatchpointAccess, bool) {
        let row = table.rows[index];
        (row.unit, row.address, row.len, row.access, row.taken)
    }

    #[test]
    fn a_row_the_write_back_cannot_write_is_not_taken_and_the_same_set_writes_it() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        probe.expected_read(DEMCR, TRCENA);
        // Row 0 stops at its COMP write, row 1 is written
        probe.expected_write(function(0), 0);
        probe.expected_error(comp(0), false, ArmError::Timeout);
        expect_set(&mut probe, 1, SECOND, WRITE);
        // The same set of row 0 writes its comparator whole, TRCENA first
        probe.expected_read(DEMCR, TRCENA);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        write_back(&mut probe, &mut table);
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, false)
        );
        assert_eq!(
            row(&table, 1),
            (1, SECOND, WORD, WatchpointAccess::Write, true)
        );
        set_write(&mut probe, &mut table, ADDRESS);
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, true)
        );
        // Taken again: the next same set makes no access
        set_write(&mut probe, &mut table, ADDRESS);
    }

    #[test]
    fn a_failed_trcena_read_in_the_write_back_leaves_every_row_not_taken() {
        let mut probe = MockProbe::new(0);
        expect_first_set(&mut probe);
        expect_second_set(&mut probe);
        probe.expected_error(DEMCR, true, ArmError::Timeout);
        // Each same set then writes its comparator whole, TRCENA first
        probe.expected_read(DEMCR, TRCENA);
        expect_set(&mut probe, 0, ADDRESS, WRITE);
        probe.expected_read(DEMCR, TRCENA);
        expect_set(&mut probe, 1, SECOND, WRITE);
        let mut table = Table::default();
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);

        write_back(&mut probe, &mut table);
        assert_eq!(
            row(&table, 0),
            (0, ADDRESS, WORD, WatchpointAccess::Write, false)
        );
        assert_eq!(
            row(&table, 1),
            (1, SECOND, WORD, WatchpointAccess::Write, false)
        );
        set_write(&mut probe, &mut table, ADDRESS);
        set_write(&mut probe, &mut table, SECOND);
        assert!(table.rows.iter().all(|row| row.taken));
    }
}
