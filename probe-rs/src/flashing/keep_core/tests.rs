use super::*;
use crate::{BreakpointCause, HaltReason, VectorCatchCondition};

fn clear_facts() -> KeepCoreFacts {
    KeepCoreFacts {
        m_profile: true,
        ram_bytes: 4096,
        ..Default::default()
    }
}

#[test]
fn refuses_nothing_when_clear() {
    assert_eq!(keep_core_refusal(&clear_facts()), None);
}

#[test]
fn refuses_each_reason() {
    type Row = (&'static str, &'static str, fn(&mut KeepCoreFacts));
    let rows: [Row; 6] = [
        ("m_profile", "Cortex-M", |f| f.m_profile = false),
        ("locked_up", "locked up", |f| f.locked_up = true),
        ("mpu_on", "MPU", |f| f.mpu_on = true),
        ("cache_on", "cache", |f| f.cache_on = true),
        ("nonsecure", "Non-secure", |f| f.nonsecure = true),
        ("ram_bytes", "bytes of RAM", |f| {
            f.ram_bytes = MAX_KEPT_RAM_BYTES + 1
        }),
    ];
    for (name, word, set) in rows {
        let mut facts = clear_facts();
        set(&mut facts);
        let reason = keep_core_refusal(&facts);
        assert!(
            reason
                .as_deref()
                .is_some_and(|reason| reason.contains(word)),
            "{name} refused with {reason:?}"
        );
    }
}

#[test]
fn ram_at_the_limit_is_kept() {
    let mut facts = clear_facts();
    facts.ram_bytes = MAX_KEPT_RAM_BYTES;
    assert_eq!(keep_core_refusal(&facts), None);
}

#[test]
fn options_refuse_restore_and_sequence_erase() {
    assert_eq!(options_refusal(false, false), None);
    assert!(options_refusal(true, false).is_some_and(|reason| reason.contains("bordering bytes")));
    assert!(options_refusal(false, true).is_some_and(|reason| reason.contains("debug sequence")));
}

#[test]
fn ram_ranges_cover_blob_and_stack() {
    let algo = FlashAlgorithm {
        load_address: 0x2000_0000,
        instructions: vec![0; 0x100],
        stack_top: 0x2000_1800,
        stack_size: 0x800,
        page_buffers: vec![0x2000_2000, 0x2000_3000],
        ..Default::default()
    };

    assert_eq!(
        routine_ram_ranges(&algo),
        vec![0x2000_0000..0x2000_0400, 0x2000_1000..0x2000_1800]
    );
}

#[test]
fn ram_ranges_merge_overlaps() {
    let algo = FlashAlgorithm {
        load_address: 0x2000_0000,
        instructions: vec![0; 0x100],
        stack_top: 0x2000_0600,
        stack_size: 0x400,
        ..Default::default()
    };
    assert_eq!(routine_ram_ranges(&algo), vec![0x2000_0000..0x2000_0600]);

    assert_eq!(
        merge_ranges(vec![0x30..0x40, 0x0..0x10, 0x10..0x20, 0x38..0x50]),
        vec![0x0..0x20, 0x30..0x50]
    );
}

#[test]
fn restore_error_typed() {
    let result: Result<(), FlashError> =
        keep_core_result(Ok(()), Err(FlashError::FlashAlgorithmNotLoaded));
    assert!(matches!(
        result,
        Err(FlashError::KeepCoreRestoreFailed {
            ref source,
            run_error: None,
        }) if matches!(**source, FlashError::FlashAlgorithmNotLoaded)
    ));

    let result: Result<(), FlashError> = keep_core_result(
        Err(FlashError::PreparedTargetNotHalted),
        Err(FlashError::FlashAlgorithmNotLoaded),
    );
    assert!(matches!(
        result,
        Err(FlashError::KeepCoreRestoreFailed {
            ref source,
            run_error: Some(ref run_error),
        }) if matches!(**source, FlashError::FlashAlgorithmNotLoaded)
            && matches!(**run_error, FlashError::PreparedTargetNotHalted)
    ));
}

#[test]
fn erase_error_kept_when_restore_ok() {
    let result: Result<(), FlashError> =
        keep_core_result(Err(FlashError::PreparedTargetNotHalted), Ok(()));
    assert!(matches!(result, Err(FlashError::PreparedTargetNotHalted)));

    assert_eq!(keep_core_result(Ok(7), Ok(())).unwrap(), 7);
}

#[test]
fn reset_found_inside_routine_errors() {
    let wrapped = [
        FlashError::KeepCoreResetDuringErase,
        FlashError::Init(Box::new(FlashError::KeepCoreResetDuringErase)),
        FlashError::Uninit(Box::new(FlashError::KeepCoreResetDuringErase)),
        FlashError::ChipEraseFailed {
            source: Box::new(FlashError::KeepCoreResetDuringErase),
        },
    ];
    for error in &wrapped {
        assert!(reset_during_erase(error), "{error:?} not seen as reset");
    }

    let other = FlashError::Init(Box::new(FlashError::Core(crate::Error::Timeout)));
    assert!(!reset_during_erase(&other));
}

#[test]
fn uninit_reset_wins_over_erase_error() {
    let erase_error = || FlashError::PreparedTargetNotHalted;
    let reset = FlashError::Uninit(Box::new(FlashError::KeepCoreResetDuringErase));
    let error = failed_erase_error(erase_error(), Err(reset));
    assert!(reset_during_erase(&error), "{error:?} hides the reset");

    let error = failed_erase_error(erase_error(), Err(FlashError::FlashAlgorithmNotLoaded));
    assert!(matches!(error, FlashError::PreparedTargetNotHalted));

    let error = failed_erase_error(erase_error(), Ok(()));
    assert!(matches!(error, FlashError::PreparedTargetNotHalted));
}

#[test]
fn kept_core_halt_checked_by_pc() {
    const LOAD: u64 = 0x2000_0000;
    const RESET_HANDLER: u64 = 0x0800_026c;
    const USER_BREAKPOINT: u64 = 0x0800_1000;
    let reasons = [
        HaltReason::Exception,
        HaltReason::Breakpoint(BreakpointCause::Unknown),
        HaltReason::Multiple,
    ];
    for reason in reasons {
        let returned = check_kept_core_halt(LOAD, LOAD, reason, || panic!("vector read on return"));
        assert!(returned.is_ok(), "{reason:?}: {returned:?}");

        let reset = check_kept_core_halt(RESET_HANDLER, LOAD, reason, || Ok(RESET_HANDLER));
        assert!(
            matches!(reset, Err(FlashError::KeepCoreResetDuringErase)),
            "{reason:?}: {reset:?}"
        );

        let user = check_kept_core_halt(USER_BREAKPOINT, LOAD, reason, || Ok(RESET_HANDLER));
        assert!(
            matches!(
                user,
                Err(FlashError::UnexpectedCoreStatus { status: CoreStatus::Halted(r) }) if r == reason
            ),
            "{reason:?}: {user:?}"
        );
    }
}

// Snapshot on mocked Cortex-M core (registers read 0)
#[cfg(feature = "builtin-targets")]
mod mocked {
    use std::collections::HashSet;
    use std::time::Duration;

    use super::super::snapshot_core;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{CoreRegister, Permissions, RegisterId};

    const CHIP: &str = "nrf51822_xxAC";

    #[test]
    fn snapshot_holds_every_register_and_each_range() {
        let mut session = FakeProbe::with_mocked_core()
            .into_probe()
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe");
        let mut core = session.core(0).unwrap();
        core.halt(Duration::from_millis(100)).unwrap();

        let ranges = vec![0x2000_0000..0x2000_0010, 0x2000_0100..0x2000_0140];
        let snapshot = snapshot_core(&mut core, ranges.clone()).unwrap();

        let saved: Vec<_> = snapshot
            .data
            .iter()
            .map(|(range, data)| (range.clone(), data.len()))
            .collect();
        assert_eq!(
            saved,
            vec![(ranges[0].clone(), 16), (ranges[1].clone(), 64)]
        );

        let all: HashSet<RegisterId> = core
            .registers()
            .all_registers()
            .map(CoreRegister::id)
            .collect();
        let keys: HashSet<RegisterId> = snapshot.registers.keys().copied().collect();
        assert_eq!(keys, all);
    }
}

const RESET_CATCH: u32 = 1;
const HARD_FAULT_CATCH: u32 = 1 << 10;

// Each catch a client can have on before the erase, with its DEMCR bit
const CLIENT_CATCHES: [(Option<VectorCatchCondition>, u32); 3] = [
    (None, 0),
    (Some(VectorCatchCondition::CoreReset), RESET_CATCH),
    (Some(VectorCatchCondition::HardFault), HARD_FAULT_CATCH),
];

// A halted fake core with the catch of the client on
fn session_with_catch(
    probe: crate::probe::fake_probe::FakeProbe,
    chip: &str,
    catch: Option<VectorCatchCondition>,
) -> Session {
    let mut session = probe
        .into_probe()
        .attach(chip, crate::Permissions::default())
        .unwrap();
    let mut core = session.core(0).unwrap();
    core.halt(HALT_TIMEOUT).unwrap();
    if let Some(catch) = catch {
        core.enable_vector_catch(catch).unwrap();
    }
    drop(core);
    session
}

fn catches_on(session: &mut Session) -> u32 {
    let mut core = session.core(0).unwrap();
    let demcr = core.read_word_32(Demcr::get_mmio_address()).unwrap();
    demcr & (RESET_CATCH | HARD_FAULT_CATCH)
}

// Erases one sector with the core kept
fn erase_kept(session: &mut Session) -> Result<(), FlashError> {
    use crate::flashing::{EraseOptions, FlashProgress, erase_with_options};

    const FLASH: u64 = 0x0800_0000;
    // VTOR of the fake core reads 0, so its reset vector is at 4
    const RESET_VECTOR: u64 = 4;
    const RESET_HANDLER: u32 = 0x0800_0100;

    let mut core = session.core(0).unwrap();
    core.write_word_32(RESET_VECTOR, RESET_HANDLER | 1).unwrap();
    drop(core);
    let options = EraseOptions {
        keep_core: true,
        ..Default::default()
    };
    let mut progress = FlashProgress::empty();
    erase_with_options(session, &mut progress, FLASH, FLASH + 1, options)
}

// The erase turns the reset catch on, no later reset may do it again
#[test]
fn a_reset_after_an_erase_sets_only_the_catches_of_the_client() {
    use crate::probe::fake_probe::FakeProbe;

    // Armv6-M, Armv7-M and Armv8-M
    for chip in ["STM32F072RB", "STM32F407VG", "STM32U575ZI"] {
        // A good erase names the PC of its routines: init, then the sector erase
        let (probe, _, runs) = FakeProbe::with_mocked_core_running_routines();
        let mut session = session_with_catch(probe, chip, None);
        // The attach started the core too
        runs.lock().unwrap().clear();
        erase_kept(&mut session).unwrap();
        let erase_pc = runs.lock().unwrap()[1].pc;

        for (catch, bits) in CLIENT_CATCHES {
            for ending in ["erased", "routine failed", "reset in the routine"] {
                let row = format!("{chip}, client catches {bits:#x}, {ending}");
                let (probe, handles, _) = match ending {
                    "erased" => FakeProbe::with_mocked_core_running_routines(),
                    "routine failed" => FakeProbe::with_mocked_core_failing_routine_at(erase_pc),
                    _ => FakeProbe::with_mocked_core_resetting_in_routine_at(erase_pc),
                };
                let mut session = session_with_catch(probe, chip, catch);
                let result = erase_kept(&mut session);
                let as_planned = match &result {
                    Ok(()) => ending == "erased",
                    Err(FlashError::KeepCoreResetDuringErase) => ending == "reset in the routine",
                    Err(FlashError::RoutineCallFailed { .. }) => ending == "routine failed",
                    Err(_) => false,
                };
                assert!(as_planned, "{row}: {result:?}");
                assert_eq!(catches_on(&mut session), bits, "{row}, after the erase");

                handles.writes.lock().unwrap().clear();
                session.core(0).unwrap().reset().unwrap();
                assert_eq!(catches_on(&mut session), bits, "{row}, after a reset");
                let writes = std::mem::take(&mut *handles.writes.lock().unwrap());
                assert!(
                    writes
                        .iter()
                        .filter(|(address, _)| *address == Demcr::get_mmio_address())
                        .all(|(_, demcr)| demcr & RESET_CATCH & !bits == 0),
                    "{row}: the reset set the reset catch"
                );

                // A reset that clears DEMCR: the catches of the client come back
                let mut core = session.core(0).unwrap();
                core.write_word_32(Demcr::get_mmio_address(), 0).unwrap();
                core.reset().unwrap();
                drop(core);
                assert_eq!(catches_on(&mut session), bits, "{row}, after a full reset");
            }
        }
    }
}

#[test]
fn a_failed_write_back_leaves_only_the_catches_of_the_client() {
    use crate::probe::fake_probe::FakeProbe;

    const RAM: Range<u64> = 0x2000_0000..0x2000_0010;

    for (catch, bits) in CLIENT_CATCHES {
        let (probe, handles, _) = FakeProbe::with_mocked_core_running_routines();
        let mut session = session_with_catch(probe, "STM32F407VG", catch);
        let result = with_cores_kept(&mut session, vec![(0, vec![RAM])], |session| {
            assert_ne!(catches_on(session) & RESET_CATCH, 0, "the run needs it on");
            handles.failing_writes.lock().unwrap().insert(RAM.start);
            Ok(())
        });
        assert!(
            matches!(result, Err(FlashError::KeepCoreRestoreFailed { .. })),
            "{result:?}"
        );
        assert_eq!(
            catches_on(&mut session),
            bits,
            "after the failed write-back"
        );
        session.core(0).unwrap().reset().unwrap();
        assert_eq!(catches_on(&mut session), bits, "after a reset");
    }
}

#[test]
fn an_erase_keeps_the_watchpoint_that_halted_the_core() {
    use crate::WatchpointAccess;
    use crate::architecture::arm::armv8m::Dhcsr;
    use crate::architecture::arm::core::Dfsr;
    use crate::probe::fake_probe::FakeProbe;

    const WATCHED: u64 = 0x2000_0100;
    const DWT_CTRL: u64 = 0xE000_1000;
    const ONE_COMPARATOR: u32 = 1 << 28;
    const FUNCTION_0: u64 = 0xE000_1028;
    const MATCHED: u32 = 1 << 24;
    const DFSR_DWTTRAP: u8 = 1 << 2;

    let (probe, handles, _) = FakeProbe::with_mocked_core_running_routines();
    // The attach reads the number of comparators
    handles
        .words
        .lock()
        .unwrap()
        .insert(DWT_CTRL, ONE_COMPARATOR);
    let mut session = probe
        .into_probe()
        .attach("STM32F407VG", crate::Permissions::default())
        .unwrap();

    // The core runs into the watchpoint
    let mut core = session.core(0).unwrap();
    core.set_hw_watchpoint(WATCHED, 4, WatchpointAccess::Write)
        .unwrap();
    let function = core.read_word_32(FUNCTION_0).unwrap();
    core.write_word_32(FUNCTION_0, function | MATCHED).unwrap();
    // As bytes, since a word written to DFSR clears its bits
    core.write_8(Dfsr::get_mmio_address(), &[DFSR_DWTTRAP, 0, 0, 0])
        .unwrap();
    let mut dhcsr = Dhcsr(0);
    dhcsr.set_c_halt(true);
    dhcsr.set_c_debugen(true);
    dhcsr.enable_write();
    core.write_word_32(Dhcsr::get_mmio_address(), dhcsr.into())
        .unwrap();
    let on_watchpoint = CoreStatus::Halted(HaltReason::Watchpoint);
    assert_eq!(core.status().unwrap(), on_watchpoint);
    assert_eq!(core.matched_hw_watchpoints(), [WATCHED]);
    drop(core);

    erase_kept(&mut session).unwrap();

    let mut core = session.core(0).unwrap();
    assert_eq!(core.status().unwrap(), on_watchpoint);
    assert_eq!(core.matched_hw_watchpoints(), [WATCHED]);
}
