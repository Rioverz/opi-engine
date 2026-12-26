#![cfg(feature = "builtin-targets")]
//! An ELF segment is loaded at its full physical address, also above 4 GiB.
use probe_rs::{
    Permissions,
    config::{MemoryRegion, RamRegion, Registry, TargetDescriptionSource},
    flashing::{ElfLoader, ElfOptions, FileDownloadError, FlashError, FlashLoader, ImageContext},
    integration::FakeProbe,
    probe::Probe,
};
use std::io::Cursor;

const ELF_HEADER_SIZE: usize = 64;
const PROGRAM_HEADER_SIZE: usize = 56;
const SECTION_HEADER_SIZE: usize = 64;
const PT_LOAD: u32 = 1;
const SHT_PROGBITS: u32 = 1;
const SHT_STRTAB: u32 = 3;
const SHF_ALLOC: u64 = 2;
const EM_ARM: u16 = 40;

/// A little-endian 64-bit ELF with one loaded segment and one section per (address, data)
fn elf64(segments: &[(u64, &[u8])]) -> Vec<u8> {
    let names: Vec<String> = (0..segments.len()).map(|n| format!(".s{n}")).collect();
    let mut strings = vec![0u8];
    let mut name_at = Vec::new();
    for name in names.iter().map(String::as_str).chain([".shstrtab"]) {
        name_at.push(strings.len() as u32);
        strings.extend_from_slice(name.as_bytes());
        strings.push(0);
    }
    let mut data_at = Vec::new();
    let mut offset = ELF_HEADER_SIZE + PROGRAM_HEADER_SIZE * segments.len();
    for (_, data) in segments {
        data_at.push(offset as u64);
        offset += data.len();
    }
    let strings_at = offset as u64;
    let section_headers_at = (offset + strings.len()).next_multiple_of(8);
    let section_count = segments.len() + 2;

    let mut elf = Vec::new();
    elf.extend_from_slice(&[0x7f, b'E', b'L', b'F', 2, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    elf.extend_from_slice(&2u16.to_le_bytes()); // Executable
    elf.extend_from_slice(&EM_ARM.to_le_bytes());
    elf.extend_from_slice(&1u32.to_le_bytes());
    elf.extend_from_slice(&0u64.to_le_bytes()); // Entry
    elf.extend_from_slice(&(ELF_HEADER_SIZE as u64).to_le_bytes());
    elf.extend_from_slice(&(section_headers_at as u64).to_le_bytes());
    elf.extend_from_slice(&0u32.to_le_bytes());
    for size in [
        ELF_HEADER_SIZE,
        PROGRAM_HEADER_SIZE,
        segments.len(),
        SECTION_HEADER_SIZE,
        section_count,
    ] {
        elf.extend_from_slice(&(size as u16).to_le_bytes());
    }
    elf.extend_from_slice(&((section_count - 1) as u16).to_le_bytes());

    for ((address, data), at) in segments.iter().zip(&data_at) {
        elf.extend_from_slice(&PT_LOAD.to_le_bytes());
        elf.extend_from_slice(&5u32.to_le_bytes()); // Read and execute
        for field in [
            *at,
            *address,
            *address,
            data.len() as u64,
            data.len() as u64,
            4,
        ] {
            elf.extend_from_slice(&field.to_le_bytes());
        }
    }
    for (_, data) in segments {
        elf.extend_from_slice(data);
    }
    elf.extend_from_slice(&strings);
    elf.resize(section_headers_at, 0);

    elf.extend_from_slice(&[0; SECTION_HEADER_SIZE]);
    let sections = segments
        .iter()
        .zip(&data_at)
        .map(|((address, data), at)| (SHT_PROGBITS, SHF_ALLOC, *address, *at, data.len() as u64))
        .chain([(SHT_STRTAB, 0, 0, strings_at, strings.len() as u64)]);
    for ((kind, flags, address, at, size), name) in sections.zip(&name_at) {
        elf.extend_from_slice(&name.to_le_bytes());
        elf.extend_from_slice(&kind.to_le_bytes());
        for field in [flags, address, at, size] {
            elf.extend_from_slice(&field.to_le_bytes());
        }
        elf.extend_from_slice(&[0; 8]); // Link and info
        elf.extend_from_slice(&1u64.to_le_bytes());
        elf.extend_from_slice(&0u64.to_le_bytes());
    }
    elf
}

fn load(loader: &mut FlashLoader, elf: Vec<u8>) -> Result<(), FileDownloadError> {
    let probe = Probe::from_specific_probe(Box::new(FakeProbe::with_mocked_core()));
    let mut session = probe
        .attach("stm32wb55ccux", Permissions::default())
        .expect("Failed to attach with 'fake' probe.");
    let registry = Registry::from_builtin_families();
    let mut context = ImageContext::new(&mut session, &registry);
    loader.load_image(
        &mut context,
        &mut Cursor::new(elf),
        ElfLoader(ElfOptions::default()),
        None,
    )
}

#[test]
fn a_segment_above_4_gib_is_refused_at_its_true_address() {
    let probe = Probe::from_specific_probe(Box::new(FakeProbe::with_mocked_core()));
    let session = probe
        .attach("stm32wb55ccux", Permissions::default())
        .expect("Failed to attach with 'fake' probe.");
    let mut loader = session.target().flash_loader();
    drop(session);

    let refused = load(
        &mut loader,
        elf64(&[(0x0800_0000, &[1, 2, 3, 4]), (0x1_0800_0000, &[5, 6, 7, 8])]),
    )
    .expect_err("a segment in no memory region was taken");

    let FileDownloadError::Flash(flash @ FlashError::NoSuitableNvm { range, .. }) = &refused else {
        panic!("not refused for its memory range: {refused:?}");
    };
    assert_eq!(*range, 0x1_0800_0000..0x1_0800_0004);
    assert!(flash.to_string().contains("0x108000000"), "{flash}");
}

#[test]
fn a_segment_that_ends_at_4_gib_is_staged_at_its_address() {
    let ram = RamRegion {
        name: Some("top".to_owned()),
        range: 0xFFFF_0000..0x1_0000_0000,
        cores: vec!["main".to_owned()],
        memory_ports: Vec::new(),
        is_alias: false,
        access: None,
    };
    let mut loader = FlashLoader::new(
        vec![MemoryRegion::Ram(ram)],
        TargetDescriptionSource::BuiltIn,
    );
    let data: Vec<u8> = (0..16).collect();

    load(&mut loader, elf64(&[(0xFFFF_FFF0, &data)]))
        .expect("a segment inside a memory region was refused");

    let staged: Vec<(u64, Vec<u8>)> = loader
        .data()
        .map(|(address, bytes)| (address, bytes.to_vec()))
        .collect();
    assert_eq!(staged, [(0xFFFF_FFF0, data)]);
}

#[test]
fn a_segment_above_4_gib_is_staged_at_its_address() {
    let ram = RamRegion {
        name: Some("high".to_owned()),
        range: 0x1_0000_0000..0x1_0001_0000,
        cores: vec!["main".to_owned()],
        memory_ports: Vec::new(),
        is_alias: false,
        access: None,
    };
    let mut loader = FlashLoader::new(
        vec![MemoryRegion::Ram(ram)],
        TargetDescriptionSource::BuiltIn,
    );
    let data: Vec<u8> = (0..16).collect();

    load(&mut loader, elf64(&[(0x1_0000_0010, &data)]))
        .expect("a segment inside a memory region above 4 GiB was refused");

    let staged: Vec<(u64, Vec<u8>)> = loader
        .data()
        .map(|(address, bytes)| (address, bytes.to_vec()))
        .collect();
    assert_eq!(staged, [(0x1_0000_0010, data)]);
}

#[test]
fn a_segment_that_wraps_past_the_end_of_the_address_space_is_refused() {
    let ram = RamRegion {
        name: Some("end".to_owned()),
        range: 0xFFFF_FFFF_FFFF_0000..u64::MAX,
        cores: vec!["main".to_owned()],
        memory_ports: Vec::new(),
        is_alias: false,
        access: None,
    };
    let mut loader = FlashLoader::new(
        vec![MemoryRegion::Ram(ram)],
        TargetDescriptionSource::BuiltIn,
    );
    let start = u64::MAX - 7;

    let refused = load(&mut loader, elf64(&[(start, &[0; 16])]))
        .expect_err("a segment past the end of the address space was taken");

    let FileDownloadError::Flash(FlashError::NoSuitableNvm { range, .. }) = &refused else {
        panic!("not refused for its memory range: {refused:?}");
    };
    assert_eq!(*range, start..u64::MAX);
    assert_eq!(loader.data().count(), 0, "something was staged");
}
