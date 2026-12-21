//! GDB descriptions of every probe-rs register set and an empty map

use probe_rs::architecture::arm::core::registers::cortex_m::{
    CORTEX_M_CORE_REGISTERS, CORTEX_M_WITH_FP_CORE_REGISTERS,
};
use probe_rs::architecture::arm::core::registers::{aarch32, aarch64, armv8m};
use probe_rs::architecture::riscv::registers::{
    RISCV_CORE_REGISTERS, RISCV_RV32E_CORE_REGISTERS, RISCV_WITH_FP_CORE_REGISTERS,
};
use probe_rs::architecture::riscv::registers64::{
    RISCV64_CORE_REGISTERS, RISCV64_WITH_FP_CORE_REGISTERS,
};
use probe_rs::architecture::xtensa::registers::{
    XTENSA_CORE_REGISTERS, XTENSA_WITH_FP_CORE_REGISTERS,
};
use probe_rs::config::{MemoryRegion, RamRegion, Registry, Target};
use probe_rs::{
    CoreRegister, CoreRegisters, CoreType, InstructionSet, RegisterDataType, RegisterId,
    RegisterRole, UnwindRule, Xlen,
};
use probe_rs_gdb::{build_target_description, gdb_memory_map};

const RV32: InstructionSet = InstructionSet::Riscv {
    xlen: Xlen::X32,
    c: true,
    f: false,
    e: false,
};

const RV32F: InstructionSet = InstructionSet::Riscv {
    xlen: Xlen::X32,
    c: true,
    f: true,
    e: false,
};

const RV64: InstructionSet = InstructionSet::Riscv {
    xlen: Xlen::X64,
    c: true,
    f: false,
    e: false,
};

const RV64F: InstructionSet = InstructionSet::Riscv {
    xlen: Xlen::X64,
    c: true,
    f: true,
    e: false,
};

const WIDE_BITS: usize = 96;

// A register of a size GDB has no type for
static WIDE: CoreRegister = CoreRegister {
    id: RegisterId(0x7F00),
    dwarf_id: None,
    roles: &[RegisterRole::Core("wide")],
    data_type: RegisterDataType::UnsignedInteger(WIDE_BITS),
    unwind_rule: UnwindRule::Clear,
};

// Each static register set with its core types and ISAs
fn register_cases() -> Vec<(&'static CoreRegisters, CoreType, InstructionSet)> {
    let cortex_m = [CoreType::Armv6m, CoreType::Armv7m, CoreType::Armv7em];
    let aarch32_cores = [
        (CoreType::Armv7a, InstructionSet::A32),
        (CoreType::Armv7r, InstructionSet::A32),
        (CoreType::Armv8a, InstructionSet::A32),
        (CoreType::Armv8a, InstructionSet::Thumb2),
    ];
    let mut cases = Vec::new();
    for set in [&*CORTEX_M_CORE_REGISTERS, &*CORTEX_M_WITH_FP_CORE_REGISTERS] {
        cases.extend(cortex_m.map(|core| (set, core, InstructionSet::Thumb2)));
    }
    for set in [
        &*armv8m::V8M_BASE_SEC_REGISTERS,
        &*armv8m::V8M_BASE_SEC_FP_REGISTERS,
        &*armv8m::V8M_MAIN_REGISTERS,
        &*armv8m::V8M_MAIN_FP_REGISTERS,
        &*armv8m::V8M_MAIN_SEC_REGISTERS,
        &*armv8m::V8M_MAIN_SEC_FP_REGISTERS,
    ] {
        cases.push((set, CoreType::Armv8m, InstructionSet::Thumb2));
    }
    for set in [
        &*aarch32::AARCH32_CORE_REGISTERS,
        &*aarch32::AARCH32_WITH_FP_16_CORE_REGISTERS,
        &*aarch32::AARCH32_WITH_FP_32_CORE_REGISTERS,
    ] {
        cases.extend(aarch32_cores.map(|(core, isa)| (set, core, isa)));
    }
    let aarch64 = &*aarch64::AARCH64_CORE_REGISTERS;
    cases.push((aarch64, CoreType::Armv8a, InstructionSet::A64));
    cases.push((aarch64, CoreType::Armv8a, InstructionSet::Thumb2));
    cases.extend([
        (&*RISCV_RV32E_CORE_REGISTERS, CoreType::Riscv, RV32),
        (&*RISCV_CORE_REGISTERS, CoreType::Riscv, RV32),
        (&*RISCV_WITH_FP_CORE_REGISTERS, CoreType::Riscv, RV32F),
        (&*RISCV64_CORE_REGISTERS, CoreType::Riscv64, RV64),
        (&*RISCV64_WITH_FP_CORE_REGISTERS, CoreType::Riscv64, RV64F),
        (
            &*XTENSA_CORE_REGISTERS,
            CoreType::Xtensa,
            InstructionSet::Xtensa,
        ),
        (
            &*XTENSA_WITH_FP_CORE_REGISTERS,
            CoreType::Xtensa,
            InstructionSet::Xtensa,
        ),
    ]);
    cases
}

fn reg_elements(target_xml: &str) -> usize {
    target_xml.matches("<reg ").count()
}

#[test]
fn every_register_set_lists_each_described_register_once() {
    for (set, core_type, isa) in register_cases() {
        let description = build_target_description(set, core_type, isa);
        let target_xml = description.target_xml();
        assert!(!description.registers().is_empty(), "{core_type:?} {isa:?}");
        assert_eq!(
            description.registers().len(),
            reg_elements(&target_xml),
            "{core_type:?} {isa:?}"
        );
    }
}

#[test]
fn a_register_with_no_gdb_type_is_left_out() {
    for (set, core_type, isa) in register_cases() {
        let mut registers: Vec<&'static CoreRegister> = set.all_registers().collect();
        registers.push(&WIDE);
        let wide = CoreRegisters::new(registers);
        let plain = build_target_description(set, core_type, isa);
        let description = build_target_description(&wide, core_type, isa);
        let target_xml = description.target_xml();
        assert!(!target_xml.contains("wide"), "{core_type:?} {isa:?}");
        assert_eq!(target_xml, plain.target_xml(), "{core_type:?} {isa:?}");
        assert_eq!(description.registers().len(), reg_elements(&target_xml));
        assert!(
            description
                .registers()
                .iter()
                .all(|reg| reg.size() != WIDE_BITS)
        );
    }
}

#[test]
fn an_armv8a_core_with_thumb2_is_described_as_a32() {
    for set in [
        &*aarch32::AARCH32_CORE_REGISTERS,
        &*aarch64::AARCH64_CORE_REGISTERS,
    ] {
        let thumb = build_target_description(set, CoreType::Armv8a, InstructionSet::Thumb2);
        let a32 = build_target_description(set, CoreType::Armv8a, InstructionSet::A32);
        let target_xml = thumb.target_xml();
        assert!(target_xml.contains("<architecture>armv8-a</architecture>"));
        assert_eq!(target_xml, a32.target_xml());
        let sources: Vec<_> = thumb.registers().iter().map(|reg| reg.source()).collect();
        let a32_sources: Vec<_> = a32.registers().iter().map(|reg| reg.source()).collect();
        assert_eq!(sources, a32_sources);
    }
}

#[test]
fn a_target_with_no_regions_is_all_ram_at_its_width() {
    let mut target = Registry::from_builtin_families()
        .get_target_by_name("Cortex-M3")
        .unwrap();
    target.memory_map.clear();
    target.flash_algorithms.clear();
    let ram = |length: &str| format!(r#"<memory type="ram" start="0x0" length="{length}"/>"#);
    let narrow = gdb_memory_map(&target, CoreType::Armv7m, InstructionSet::Thumb2);
    assert!(narrow.contains(&ram("0xffffffff")), "{narrow}");
    let wide = gdb_memory_map(&target, CoreType::Riscv64, RV64);
    assert!(wide.contains(&ram("0xffffffffffffffff")), "{wide}");
    assert_eq!(narrow.matches("<memory ").count(), 1);
    assert_eq!(wide.matches("<memory ").count(), 1);
    // Byte-identical to the map before the gap fill (opi-engine 71b04b3c)
    assert_eq!(narrow, whole_space(END_32));
    assert_eq!(wide, whole_space(END_64));
}

const MAP_HEAD: &str = r#"<?xml version="1.0"?>
<!DOCTYPE memory-map PUBLIC "+//IDN gnu.org//DTD GDB Memory Map V1.0//EN" "http://sourceware.org/gdb/gdb-memory-map.dtd">
<memory-map>
"#;
const MAP_TAIL: &str = "</memory-map>";

// The end (exclusive) of the address space every gap fill reaches
const END_32: u64 = 0xffff_ffff;
const END_64: u64 = u64::MAX;

// The STM32H743VITx Armv7em map before the gap fill (opi-engine 71b04b3c output), entries in that order
const H743_LISTED: &str = concat!(
    r#"<memory type="ram" start="0x0" length="0x10000"/>\n"#,
    r#"<memory type="ram" start="0x20000000" length="0x20000"/>\n"#,
    r#"<memory type="ram" start="0x24000000" length="0x80000"/>\n"#,
    r#"<memory type="ram" start="0x30000000" length="0x20000"/>\n"#,
    r#"<memory type="ram" start="0x30020000" length="0x20000"/>\n"#,
    r#"<memory type="ram" start="0x30040000" length="0x8000"/>\n"#,
    r#"<memory type="ram" start="0x38000000" length="0x10000"/>\n"#,
    r#"<memory type="flash" start="0x8000000" length="0x100000"><property name="blocksize">0x20000</property></memory>\n"#,
    r#"<memory type="flash" start="0x8100000" length="0x100000"><property name="blocksize">0x20000</property></memory>\n"#,
    r#"<memory type="flash" start="0x60000000" length="0x4000000"><property name="blocksize">0x20000</property></memory>\n"#,
    r#"<memory type="flash" start="0x90000000" length="0x4000000"><property name="blocksize">0x10000</property></memory>\n"#,
    r#"<memory type="flash" start="0xa0000000" length="0x20000000"><property name="blocksize">0x200</property></memory>\n"#,
);

// The H743 addresses no listed entry covers, worked out by hand from H743_LISTED
const H743_GAPS: [(u64, u64); 9] = [
    (0x0001_0000, 0x0800_0000),
    (0x0820_0000, 0x2000_0000),
    (0x2002_0000, 0x2400_0000),
    (0x2408_0000, 0x3000_0000),
    (0x3004_8000, 0x3800_0000),
    (0x3801_0000, 0x6000_0000),
    (0x6400_0000, 0x9000_0000),
    (0x9400_0000, 0xa000_0000),
    (0xc000_0000, END_32),
];

// FPCCR (Cortex-M system area), the start of the peripherals, DBGMCU_IDCODE (H743)
const H743_UNLISTED_ADDRESSES: [u64; 3] = [0xe000_ef34, 0x4000_0000, 0x5c00_1000];

#[derive(Debug, PartialEq)]
struct Entry {
    kind: String,
    start: u64,
    end: u64,
}

fn attribute(entry: &str, name: &str) -> String {
    let key = format!(r#"{name}=""#);
    let from = entry
        .find(&key)
        .unwrap_or_else(|| panic!("{name} in {entry}"))
        + key.len();
    let len = entry[from..].find('"').unwrap();
    entry[from..from + len].to_owned()
}

fn hex(text: &str) -> u64 {
    u64::from_str_radix(text.strip_prefix("0x").unwrap(), 16).unwrap()
}

// The entries of a map in document order; entries are joined by the two characters backslash and n
fn entries(map: &str) -> Vec<Entry> {
    let body = map
        .strip_prefix(MAP_HEAD)
        .and_then(|rest| rest.strip_suffix(MAP_TAIL))
        .unwrap_or_else(|| panic!("map frame: {map}"));
    body.split(r"\n")
        .filter(|entry| !entry.trim().is_empty())
        .map(|entry| {
            let start = hex(&attribute(entry, "start"));
            let length = hex(&attribute(entry, "length"));
            Entry {
                kind: attribute(entry, "type"),
                start,
                end: start.checked_add(length).expect("entry passes u64::MAX"),
            }
        })
        .collect()
}

// Sorted by start, the entries tile 0..end exactly: no gap, no overlap, nothing empty, nothing past the end
fn assert_tiles(map: &str, end: u64) {
    let mut all = entries(map);
    all.sort_by_key(|entry| entry.start);
    let mut covered_to = 0;
    for entry in &all {
        assert!(entry.end > entry.start, "empty entry {entry:?}");
        assert_eq!(entry.start, covered_to, "gap or overlap at {entry:?}");
        covered_to = entry.end;
    }
    assert_eq!(covered_to, end, "the map ends at {covered_to:#x}");
}

fn gap_text(gaps: &[(u64, u64)]) -> String {
    gaps.iter()
        .map(|&(start, end)| {
            let length = end - start;
            format!(r#"<memory type="ram" start="{start:#x}" length="{length:#x}"/>\n"#)
        })
        .collect()
}

fn whole_space(length: u64) -> String {
    format!(
        r#"{MAP_HEAD}<memory type="ram" start="0x0" length="{length:#x}"/>
{MAP_TAIL}"#
    )
}

// probe-rs's built-in target data, read from its YAML (this crate builds probe-rs without builtin-targets)
const TARGET_FAMILIES: [&str; 2] = [
    include_str!("../../probe-rs/targets/STM32H7_Series.yaml"),
    include_str!("../../probe-rs/targets/Nuclei_EvalSoC.yaml"),
];

fn builtin(name: &str) -> Target {
    let mut registry = Registry::from_builtin_families();
    for family in TARGET_FAMILIES {
        registry.add_target_family_from_yaml(family).unwrap();
    }
    registry.get_target_by_name(name).unwrap()
}

fn h743() -> Target {
    builtin("STM32H743VITx")
}

// A target with only the given RAM regions, in the given order
fn ram_target(ranges: &[(u64, u64)]) -> Target {
    let mut target = builtin("Cortex-M3");
    target.flash_algorithms.clear();
    target.memory_map = ranges
        .iter()
        .map(|&(start, end)| {
            MemoryRegion::Ram(RamRegion {
                name: None,
                range: start..end,
                cores: vec!["main".to_owned()],
                memory_ports: Vec::new(),
                is_alias: false,
                access: None,
            })
        })
        .collect();
    target
}

#[test]
fn a_target_with_regions_and_flash_keeps_its_entries_and_fills_the_rest_with_ram() {
    let map = gdb_memory_map(&h743(), CoreType::Armv7em, InstructionSet::Thumb2);
    let expected = format!("{MAP_HEAD}{H743_LISTED}{}{MAP_TAIL}", gap_text(&H743_GAPS));
    assert_eq!(map, expected);
}

#[test]
fn a_target_with_regions_and_flash_leaves_no_address_out_and_nothing_overlaps() {
    let map = gdb_memory_map(&h743(), CoreType::Armv7em, InstructionSet::Thumb2);
    assert!(
        map.starts_with(&format!("{MAP_HEAD}{H743_LISTED}")),
        "{map}"
    );
    assert_tiles(&map, END_32);
    let all = entries(&map);
    let listed = H743_LISTED.matches(r"\n").count();
    assert!(
        all[listed..].iter().all(|entry| entry.kind == "ram"),
        "{map}"
    );
    assert!(
        all[listed..]
            .windows(2)
            .all(|pair| pair[0].end < pair[1].start),
        "gaps not ascending and apart: {map}"
    );
    for address in H743_UNLISTED_ADDRESSES {
        let entry = all
            .iter()
            .find(|entry| (entry.start..entry.end).contains(&address))
            .unwrap_or_else(|| panic!("{address:#x} left out: {map}"));
        assert_eq!(entry.kind, "ram", "{address:#x}");
    }
}

#[test]
fn every_32_bit_core_on_a_target_with_regions_gets_the_same_filled_map() {
    let expected = gdb_memory_map(&h743(), CoreType::Armv7em, InstructionSet::Thumb2);
    for (core_type, isa) in [
        (CoreType::Armv6m, InstructionSet::Thumb2),
        (CoreType::Armv7m, InstructionSet::Thumb2),
        (CoreType::Armv8m, InstructionSet::Thumb2),
        (CoreType::Armv7r, InstructionSet::A32),
        (CoreType::Riscv, RV32),
        (CoreType::Xtensa, InstructionSet::Xtensa),
    ] {
        assert_eq!(
            gdb_memory_map(&h743(), core_type, isa),
            expected,
            "{core_type:?}"
        );
    }
}

#[test]
fn a_64_bit_core_on_a_target_with_regions_is_filled_to_the_top_of_its_space() {
    let map = gdb_memory_map(&builtin("Nuclei_EvalSoC_UX600"), CoreType::Riscv64, RV64);
    let listed = concat!(
        r#"<memory type="rom" start="0x20000000" length="0x1000000"/>\n"#,
        r#"<memory type="ram" start="0x80000000" length="0x10000"/>\n"#,
        r#"<memory type="ram" start="0x90000000" length="0x10000"/>\n"#,
    );
    let gaps = [
        (0, 0x2000_0000),
        (0x2100_0000, 0x8000_0000),
        (0x8001_0000, 0x9000_0000),
        (0x9001_0000, END_64),
    ];
    assert_eq!(
        map,
        format!("{MAP_HEAD}{listed}{}{MAP_TAIL}", gap_text(&gaps))
    );
    assert_tiles(&map, END_64);
}

#[test]
fn a_cortex_a_core_is_still_one_ram_entry_over_its_whole_space() {
    let target = h743();
    for (core_type, isa, length) in [
        (CoreType::Armv7a, InstructionSet::A32, END_32),
        (CoreType::Armv7a, InstructionSet::Thumb2, END_32),
        (CoreType::Armv8a, InstructionSet::A32, END_32),
        (CoreType::Armv8a, InstructionSet::Thumb2, END_32),
        (CoreType::Armv8a, InstructionSet::A64, END_64),
    ] {
        let map = gdb_memory_map(&target, core_type, isa);
        assert_eq!(map, whole_space(length), "{core_type:?} {isa:?}");
    }
}

#[test]
fn listed_regions_in_any_order_that_touch_or_overlap_give_only_true_gaps() {
    // Out of order; 0x1000..0x3000 and 0x2000..0x2800 overlap (one inside the other); 0x3000.. touches it
    let target = ram_target(&[
        (0x3000, 0x4000),
        (0x2000, 0x2800),
        (0x1000, 0x3000),
        (0x8000, 0x9000),
    ]);
    let map = gdb_memory_map(&target, CoreType::Armv7m, InstructionSet::Thumb2);
    let all = entries(&map);
    let gaps: Vec<_> = all[4..]
        .iter()
        .map(|entry| (entry.kind.as_str(), entry.start, entry.end))
        .collect();
    assert_eq!(
        gaps,
        [
            ("ram", 0, 0x1000),
            ("ram", 0x4000, 0x8000),
            ("ram", 0x9000, END_32),
        ]
    );
}

#[test]
fn a_region_that_reaches_the_end_of_the_space_leaves_no_last_gap() {
    for top in [END_32, END_32 + 1] {
        let target = ram_target(&[(0x1000, 0x2000), (0xf000_0000, top)]);
        let map = gdb_memory_map(&target, CoreType::Armv7m, InstructionSet::Thumb2);
        let all = entries(&map);
        assert_eq!(
            all[2..],
            [
                Entry {
                    kind: "ram".into(),
                    start: 0,
                    end: 0x1000
                },
                Entry {
                    kind: "ram".into(),
                    start: 0x2000,
                    end: 0xf000_0000
                },
            ],
            "top {top:#x}"
        );
    }
}
