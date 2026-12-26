use probe_rs_target::{RawFlashAlgorithm, TransferEncoding};
use tracing::Level;
use zerocopy::IntoBytes;

use super::TargetEffects;
use super::keep_core::{check_kept_core_halt, failed_erase_error, reset_during_erase};
use super::{FlashAlgorithm, FlashBuilder, FlashError, FlashPage, FlashProgress};
use crate::architecture::arm::core::cortex_m::Vtor;
use crate::config::NvmRegion;
use crate::error::Error;
use crate::flashing::encoder::FlashEncoder;
use crate::flashing::{FlashLayout, FlashSector};
use crate::memory::MemoryInterface;
use crate::rtt::{Rtt, RttTarget, ScanRegion};
use crate::{Core, InstructionSet, RegisterValue, core::CoreRegisters, session::Session};
use crate::{CoreStatus, MemoryMappedRegister, Target};
use std::borrow::Cow;
use std::cell::Cell;
use std::marker::PhantomData;
use std::{
    fmt::Debug,
    time::{Duration, Instant},
};

/// The timeout for init/uninit routines.
const INIT_TIMEOUT: Duration = Duration::from_secs(2);

/// The timeout of the flash algorithm read routine.
pub const READ_FLASH_TIMEOUT: Duration = Duration::from_secs(30);

/// The timeout of the flash algorithm verify routine.
pub const VERIFY_TIMEOUT: Duration = Duration::from_secs(30);

/// The timeout of the flash algorithm blank check routine.
pub const BLANK_CHECK_TIMEOUT: Duration = Duration::from_secs(10);

// TODO: needs to be sealed
/// Represents the operation for which the flash loader is initialized.
pub trait Operation {
    /// The operation code.
    const OPERATION: u32;

    /// The name of the operation.
    const NAME: &'static str;
}

/// Type state for [`ActiveFlasher`] when the flash loader is initialized for erasing flash.
pub struct Erase;

impl Operation for Erase {
    const OPERATION: u32 = 1;
    const NAME: &'static str = "Erase";
}

/// Type state for [`ActiveFlasher`] when the flash loader is initialized for programming.
pub struct Program;

impl Operation for Program {
    const OPERATION: u32 = 2;
    const NAME: &'static str = "Program";
}

/// Type state for [`ActiveFlasher`] when the flash loader is initialized for verification.
pub struct Verify;

impl Operation for Verify {
    const OPERATION: u32 = 3;
    const NAME: &'static str = "Verify";
}

/// Flash data
// TODO this is hard to document because this seems like a bad API.
pub enum FlashData {
    /// Raw flash data.
    Raw(FlashLayout),

    /// Encoded flash data.
    Loaded {
        /// The flash encoder.
        encoder: FlashEncoder,

        /// Whether the encoder should ignore fill bytes during processing.
        ignore_fills: bool,
    },
}

impl FlashData {
    /// Returns a reference to the flash layout.
    pub fn layout(&self) -> &FlashLayout {
        match self {
            FlashData::Raw(layout) => layout,
            FlashData::Loaded { encoder, .. } => encoder.flash_layout(),
        }
    }

    /// Returns a reference to the flash layout.
    pub fn layout_mut(&mut self) -> &mut FlashLayout {
        // We're mutating the data, let's invalidate the encoder
        if let FlashData::Loaded { encoder, .. } = self {
            *self = FlashData::Raw(encoder.flash_layout().clone());
        }

        match self {
            FlashData::Raw(layout) => layout,
            FlashData::Loaded { .. } => unreachable!(),
        }
    }

    /// Returns the number of bytes that will be transferred during programming.
    ///
    /// For RAM-based data this delegates to the encoder so compression (e.g. `Miniz`)
    /// is accounted for.  For raw host-side data (`Raw` variant with `Raw` encoding)
    /// this sums the page sizes directly, which is both correct and avoids constructing
    /// a redundant encoder.
    pub fn program_size_estimate(&mut self, encoding: TransferEncoding, ignore_fills: bool) -> u64 {
        self.encoder(encoding, ignore_fills).program_size()
    }

    /// Returns the fill size for progress bar setup.
    ///
    /// For data that has not yet been encoded (`Raw`) the fills are reported from
    /// the layout.  This is used by the RAM-based flasher to set up the Fill
    /// progress bar.  Host-side callers pass `TransferEncoding::Raw` / `false`
    /// and obtain the same layout-based value; the host-side flasher then ignores
    /// it (fill operations are implicit in page programming, not separate steps).
    pub fn fill_size(&self) -> u64 {
        self.layout().fills().iter().map(|f| f.size()).sum::<u64>()
    }

    /// Returns the encoded data.
    pub fn encoder(&mut self, encoding: TransferEncoding, ignore_fills: bool) -> &FlashEncoder {
        if let FlashData::Loaded {
            encoder,
            ignore_fills: was_ignore_fills,
        } = self
            && *was_ignore_fills != ignore_fills
        {
            // Fill handling changed, invalidate the encoder
            *self = FlashData::Raw(encoder.flash_layout().clone());
        }
        if let FlashData::Raw(layout) = self {
            let layout = std::mem::take(layout);
            let encoder = FlashEncoder::new(encoding, layout, ignore_fills);
            *self = FlashData::Loaded {
                encoder,
                ignore_fills,
            };
        }

        match self {
            FlashData::Loaded { encoder, .. } => encoder,
            FlashData::Raw(_) => unreachable!(),
        }
    }
}

/// Represents a piece of data to be flashed.
pub struct LoadedRegion {
    /// The region to flash data to.
    pub region: NvmRegion,

    /// The flash data of the loaded region.
    pub data: FlashData,
}

impl LoadedRegion {
    /// Returns the flash layout of the loaded region.
    pub fn flash_layout(&self) -> &FlashLayout {
        self.data.layout()
    }
}

/// A structure to control the flash of an attached microchip.
///
/// Once constructed it can be used to program data to the flash.
pub struct Flasher {
    pub(super) core_index: usize,
    pub(super) flash_algorithm: FlashAlgorithm,
    pub(super) loaded: bool,
    /// The algorithm code in target RAM is the code of this flasher.
    pub(super) code_valid: bool,
    pub(super) regions: Vec<LoadedRegion>,
    pub(super) read_flasher_rtt: bool,
    pub(super) preserve_prepared_target_clock: bool,
    /// The erase keeps the core, so the algorithm load does not reset it.
    pub(super) keep_core: bool,
    /// What this flasher did to the target since the last `take_effects`.
    effects: TargetEffects,
    /// An algorithm routine ran since the last reset or `take_effects`.
    routine_ran: bool,
    /// A step that may change flash started since the last `take_effects`.
    flash_change_possible: bool,
}

/// The byte used to fill the stack when checking for stack overflows.
const STACK_FILL_BYTE: u8 = 0x56;

/// The offset of the reset handler in the Cortex-M vector table.
const RESET_VECTOR_OFFSET: u64 = 4;

impl Flasher {
    /// Creates a new Flasher object.
    pub fn new(
        target: &Target,
        core_index: usize,
        raw_flash_algorithm: &RawFlashAlgorithm,
    ) -> Result<Self, FlashError> {
        let flash_algorithm = FlashAlgorithm::assemble_from_raw_with_core(
            raw_flash_algorithm,
            &target.cores[core_index].name,
            target,
        )?;

        Ok(Self {
            core_index,
            flash_algorithm,
            loaded: false,
            code_valid: false,
            regions: Vec::new(),
            read_flasher_rtt: false,
            preserve_prepared_target_clock: false,
            keep_core: false,
            effects: TargetEffects::default(),
            routine_ran: false,
            flash_change_possible: false,
        })
    }

    /// Returns what this flasher did to the target since the last call.
    pub(super) fn take_effects(&mut self) -> TargetEffects {
        let mut effects = std::mem::take(&mut self.effects);
        if std::mem::take(&mut self.routine_ran) {
            effects.core_mut(self.core_index).ran_after_reset = true;
        }
        if std::mem::take(&mut self.flash_change_possible) {
            effects.core_mut(self.core_index).flash_change_possible = true;
        }
        effects
    }

    /// Builder method to enable RTT.
    pub fn with_rtt(mut self) -> Self {
        self.read_rtt_output(true);
        self
    }

    /// Returns a copy of the region and the layout of each region.
    pub(super) fn layouts(&self) -> Vec<(NvmRegion, FlashLayout)> {
        self.regions
            .iter()
            .map(|region| (region.region.clone(), region.data.layout().clone()))
            .collect()
    }

    fn ensure_loaded(&mut self, session: &mut Session) -> Result<(), FlashError> {
        if !self.loaded {
            self.load(session)?;
            self.loaded = true;
            self.code_valid = true;
        } else if !self.code_valid {
            // No reset: it can clear state such as an FPGA configuration.
            let mut core = session.core(self.core_index).map_err(FlashError::Core)?;
            core.halt(Duration::from_millis(500))
                .map_err(FlashError::Core)?;
            self.effects.core_mut(self.core_index).algorithm_loaded = true;
            Self::write_code(&self.flash_algorithm, &mut core)?;
            self.code_valid = true;
        }

        Ok(())
    }

    pub(super) fn flash_algorithm(&self) -> &FlashAlgorithm {
        &self.flash_algorithm
    }

    pub(super) fn double_buffering_supported(&self) -> bool {
        self.flash_algorithm.page_buffers.len() > 1
    }

    fn load(&mut self, session: &mut Session) -> Result<(), FlashError> {
        tracing::debug!("Initializing the flash algorithm.");
        let algo = &self.flash_algorithm;

        // Attach to memory and core.
        let mut core = session.core(self.core_index).map_err(FlashError::Core)?;

        // TODO: we probably want a full system reset here to make sure peripherals don't interfere.
        if !self.preserve_prepared_target_clock && !self.keep_core {
            tracing::debug!("Reset and halt core {}", self.core_index);
            let result = core.reset_and_halt(Duration::from_millis(500));
            let effects = self.effects.core_mut(self.core_index);
            if result.is_ok() {
                effects.reset = true;
                effects.unrecorded_reset_possible = false;
                self.routine_ran = false;
            } else {
                // The reset may have run before the halt failed
                effects.unrecorded_reset_possible = true;
            }
            result.map_err(FlashError::ResetAndHalt)?;
        } else if !core.core_halted().map_err(FlashError::Core)? {
            return Err(FlashError::PreparedTargetNotHalted);
        }

        // TODO: Possible special preparation of the target such as enabling faster clocks for the flash e.g.

        self.effects.core_mut(self.core_index).algorithm_loaded = true;
        Self::write_code(algo, &mut core)
    }

    /// Writes the algorithm code into target RAM, and checks it.
    fn write_code(algo: &FlashAlgorithm, core: &mut Core<'_>) -> Result<(), FlashError> {
        // Load flash algorithm code into target RAM.
        tracing::debug!("Downloading algorithm code to {:#010x}", algo.load_address);

        core.write(algo.load_address, algo.instructions.as_bytes())
            .map_err(FlashError::Core)?;

        let mut data = vec![0; algo.instructions.len()];
        core.read(algo.load_address, data.as_mut_bytes())
            .map_err(FlashError::Core)?;

        for (offset, (original, read_back)) in algo.instructions.iter().zip(data.iter()).enumerate()
        {
            if original == read_back {
                continue;
            }

            tracing::error!(
                "Failed to verify flash algorithm. Data mismatch at address {:#010x}",
                algo.load_address + (4 * offset) as u64
            );
            tracing::error!("Original instruction: {:#010x}", original);
            tracing::error!("Readback instruction: {:#010x}", read_back);

            tracing::error!("Original: {:x?}", &algo.instructions);
            tracing::error!("Readback: {:x?}", &data);

            return Err(FlashError::FlashAlgorithmNotLoaded);
        }

        if algo.stack_overflow_check {
            // Fill the stack with known data.
            let stack_bottom = algo.stack_top - algo.stack_size;
            if algo.stack_size & 3 == 0 {
                let fill = vec![
                    u32::from_ne_bytes([
                        STACK_FILL_BYTE,
                        STACK_FILL_BYTE,
                        STACK_FILL_BYTE,
                        STACK_FILL_BYTE
                    ]);
                    algo.stack_size as usize / 4
                ];
                core.write_32(stack_bottom, &fill)
                    .map_err(FlashError::Core)?;
            } else {
                let fill = vec![STACK_FILL_BYTE; algo.stack_size as usize];
                core.write_8(stack_bottom, &fill)
                    .map_err(FlashError::Core)?;
            }
        }

        tracing::debug!("RAM contents match flashing algo blob.");

        Ok(())
    }

    /// Prepares the flashing algorithm.
    ///
    /// This function ensures that the flashing algorithm has been loaded into memory, and
    /// initialized for the given [`Operation`].
    ///
    /// The `clk` argument specifies the clock frequency for programming the device.
    pub fn init<'s, 'p, O: Operation>(
        &'s mut self,
        session: &'s mut Session,
        progress: &'s mut FlashProgress<'p>,
        clock: Option<u32>,
    ) -> Result<(ActiveFlasher<'s, 'p, O>, &'s mut [LoadedRegion]), FlashError> {
        self.ensure_loaded(session)?;

        let core = session.core(self.core_index).map_err(FlashError::Core)?;
        let mut flasher = ActiveFlasher::new(
            core,
            &self.flash_algorithm,
            &mut self.routine_ran,
            &mut self.flash_change_possible,
            progress,
            self.read_flasher_rtt,
            self.keep_core,
        )?;

        flasher.init(clock)?;

        Ok((flasher, &mut self.regions))
    }

    /// Loads the flashing algorithm, and provides an interface to it without calling `Init`.
    pub(super) fn activate<'s, 'p, O: Operation>(
        &'s mut self,
        session: &'s mut Session,
        progress: &'s mut FlashProgress<'p>,
    ) -> Result<ActiveFlasher<'s, 'p, O>, FlashError> {
        self.ensure_loaded(session)?;

        let core = session.core(self.core_index).map_err(FlashError::Core)?;
        ActiveFlasher::new(
            core,
            &self.flash_algorithm,
            &mut self.routine_ran,
            &mut self.flash_change_possible,
            progress,
            self.read_flasher_rtt,
            self.keep_core,
        )
    }

    /// Erases all flash memory using a debug sequence.
    pub fn run_erase_all(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        progress.started_erasing();
        let result = if session.has_sequence_erase_all() {
            self.effects.chip_erase(&self.flash_algorithm.name);
            self.effects.erase_sequence_ran = true;
            self.flash_change_possible = true;
            // The debug sequence may reset the chip without telling us
            self.effects
                .core_mut(self.core_index)
                .unrecorded_reset_possible = true;
            session
                .sequence_erase_all()
                .map_err(|e| FlashError::ChipEraseFailed {
                    source: Box::new(e),
                })?;
            // The erase may have invalidated the loaded algorithm: load it again at the next use.
            self.loaded = false;
            Ok(())
        } else {
            // Set once the algorithm is loaded and its init has run
            let erase_started = Cell::new(false);
            let result = self.run_erase(session, progress, |active, _| {
                erase_started.set(true);
                active.erase_all()
            });
            if erase_started.get() {
                self.effects.chip_erase(&self.flash_algorithm.name);
            }
            result
        };

        match result.is_ok() {
            true => progress.finished_erasing(),
            false => progress.failed_erasing(),
        }

        result
    }

    /// Initializes the flashing algorithm for the [`Erase`] operation and provides an interface to it via the callback.
    pub fn run_erase<'p, T, F>(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'p>,
        f: F,
    ) -> Result<T, FlashError>
    where
        F: FnOnce(&mut ActiveFlasher<'_, 'p, Erase>, &mut [LoadedRegion]) -> Result<T, FlashError>,
    {
        let result = self.erase_with(session, progress, f);
        // A reset in the init, the erase or the uninit marks the core alike
        if matches!(&result, Err(error) if reset_during_erase(error)) {
            self.effects
                .core_mut(self.core_index)
                .unrecorded_reset_possible = true;
        }
        result
    }

    /// Runs the erase of `run_erase`, which notes a reset it reports.
    fn erase_with<'p, T, F>(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'p>,
        f: F,
    ) -> Result<T, FlashError>
    where
        F: FnOnce(&mut ActiveFlasher<'_, 'p, Erase>, &mut [LoadedRegion]) -> Result<T, FlashError>,
    {
        let keep_core = self.keep_core;
        let (mut active, data) = self.init(session, progress, None)?;
        let r = match f(&mut active, data) {
            Ok(r) => r,
            // After a reset the algorithm state is gone, so there is no uninit.
            Err(error) if keep_core && !reset_during_erase(&error) => {
                // Lock the flash again after a failed erase.
                let uninit = active.uninit();
                return Err(failed_erase_error(error, uninit));
            }
            Err(error) => return Err(error),
        };
        active.uninit()?;
        Ok(r)
    }

    /// Initializes the flashing algorithm for the [`Program`] operation and provides an interface to it via the callback.
    pub fn run_program<'p, T, F>(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'p>,
        f: F,
    ) -> Result<T, FlashError>
    where
        F: FnOnce(
            &mut ActiveFlasher<'_, 'p, Program>,
            &mut [LoadedRegion],
        ) -> Result<T, FlashError>,
    {
        let (mut active, data) = self.init(session, progress, None)?;
        let r = f(&mut active, data)?;
        active.uninit()?;
        Ok(r)
    }

    /// Initializes the flashing algorithm for the [`Verify`] operation and provides an interface to it via the callback.
    pub fn run_verify<'p, T, F>(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'p>,
        f: F,
    ) -> Result<T, FlashError>
    where
        F: FnOnce(&mut ActiveFlasher<'_, 'p, Verify>, &mut [LoadedRegion]) -> Result<T, FlashError>,
    {
        let (mut active, data) = self.init(session, progress, None)?;
        let r = f(&mut active, data)?;
        active.uninit()?;
        Ok(r)
    }

    pub(super) fn is_chip_erase_supported(&self, session: &Session) -> bool {
        session.has_sequence_erase_all() || self.flash_algorithm().pc_erase_all.is_some()
    }

    /// Program the contents of given `FlashBuilder` to the flash.
    ///
    /// If `restore_unwritten_bytes` is `true`, all bytes of a sector,
    /// that are not to be written during flashing will be read from the flash first
    /// and written again once the sector is erased.
    pub(super) fn program(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        restore_unwritten_bytes: bool,
        enable_double_buffering: bool,
        skip_erasing: bool,
    ) -> Result<(), FlashError> {
        tracing::debug!("Starting program procedure.");

        tracing::debug!("Double Buffering enabled: {:?}", enable_double_buffering);
        tracing::debug!(
            "Restoring unwritten bytes enabled: {:?}",
            restore_unwritten_bytes
        );

        if restore_unwritten_bytes {
            self.fill_unwritten(session, progress)?;
        }

        // Skip erase if necessary (i.e. chip erase was done before)
        if !skip_erasing {
            // Erase all necessary sectors
            self.sector_erase(session, progress)?;
        }

        // Flash all necessary pages.
        self.do_program(session, progress, enable_double_buffering)
    }

    /// Fills all the unwritten bytes in `layout`.
    ///
    /// If `restore_unwritten_bytes` is `true`, all bytes of the layout's page,
    /// that are not to be written during flashing will be read from the flash first
    /// and written again once the page is programmed.
    pub(super) fn fill_unwritten(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        progress.started_filling();

        fn fill_pages(
            regions: &mut [LoadedRegion],
            progress: &mut FlashProgress<'_>,
            mut read: impl FnMut(u64, &mut [u8]) -> Result<(), FlashError>,
        ) -> Result<(), FlashError> {
            for region in regions.iter_mut() {
                let layout = region.data.layout_mut();
                for fill in layout.fills.iter() {
                    let t = Instant::now();
                    let page = &mut layout.pages[fill.page_index()];

                    let page_offset = (fill.address() - page.address()) as usize;
                    let page_slice = &mut page.data_mut()[page_offset..][..fill.size() as usize];

                    read(fill.address(), page_slice)?;

                    progress.page_filled(fill.size(), t.elapsed());
                }
            }

            Ok(())
        }

        let result = if self
            .regions
            .iter()
            .all(|r| r.flash_layout().fills().is_empty())
        {
            Ok(())
        } else if self.flash_algorithm.pc_read.is_some() {
            self.run_verify(session, &mut FlashProgress::empty(), |active, data| {
                fill_pages(data, progress, |address, data| {
                    active.read_flash(address, data)
                })
            })
        } else {
            // Not using a flash algorithm function, so there's no need to go
            // through ActiveFlasher.
            let mut core = session.core(0).map_err(FlashError::Core)?;
            fill_pages(&mut self.regions, progress, |address, data| {
                core.read(address, data).map_err(FlashError::Core)
            })
        };

        match result.is_ok() {
            true => progress.finished_filling(),
            false => progress.failed_filling(),
        }

        result
    }

    /// Perform an erase of all sectors given in `flash_layout`.
    fn sector_erase(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        progress.started_erasing();

        let encoding = self.flash_algorithm.transfer_encoding;

        // A prune can leave no sector to erase. `Init` would then run for nothing.
        if self
            .regions
            .iter()
            .all(|r| r.flash_layout().sectors().is_empty())
        {
            progress.finished_erasing();
            return Ok(());
        }

        let result = self.run_erase(session, progress, |active, data| {
            for region in data.iter_mut() {
                for sector in region.data.encoder(encoding, false).sectors() {
                    active
                        .erase_sector(sector)
                        .map_err(|e| FlashError::EraseFailed {
                            sector_address: sector.address(),
                            source: Box::new(e),
                        })?;
                }
            }
            Ok(())
        });

        match result.is_ok() {
            true => progress.finished_erasing(),
            false => progress.failed_erasing(),
        }

        result
    }

    fn do_program(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        enable_double_buffering: bool,
    ) -> Result<(), FlashError> {
        progress.started_programming();
        let program_result = if self.double_buffering_supported() && enable_double_buffering {
            self.program_double_buffer(session, progress)
        } else {
            self.program_simple(session, progress)
        };

        match program_result.is_ok() {
            true => progress.finished_programming(),
            false => progress.failed_programming(),
        }

        program_result
    }

    /// Programs the pages given in `flash_layout` into the flash.
    fn program_simple(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        let encoding = self.flash_algorithm.transfer_encoding;
        self.run_program(session, progress, |active, data| {
            for region in data.iter_mut() {
                tracing::debug!(
                    "    programming region: {:#010X?} ({} bytes)",
                    region.region.range,
                    region.region.range.end - region.region.range.start
                );
                let flash_encoder = region.data.encoder(encoding, false);
                for page in flash_encoder.pages() {
                    active
                        .program_page(page)
                        .map_err(|error| FlashError::PageWrite {
                            page_address: page.address(),
                            source: Box::new(error),
                        })?;
                }
            }
            Ok(())
        })
    }

    /// Flash a program using double buffering.
    ///
    /// This uses two buffers to increase the flash speed.
    /// While the data from one buffer is programmed, the
    /// data for the next page is already downloaded
    /// into the next buffer.
    ///
    /// This is only possible if the RAM is large enough to
    /// fit at least two page buffers. See [Flasher::double_buffering_supported].
    fn program_double_buffer(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        let encoding = self.flash_algorithm.transfer_encoding;
        self.run_program(session, progress, |active, data| {
            for region in data.iter_mut() {
                tracing::debug!(
                    "    programming region: {:#010X?} ({} bytes)",
                    region.region.range,
                    region.region.range.end - region.region.range.start
                );
                let flash_encoder = region.data.encoder(encoding, false);

                let mut current_buf = 0;
                let mut t = Instant::now();
                let mut last_page_address = 0;
                for page in flash_encoder.pages() {
                    // At the start of each loop cycle load the next page buffer into RAM.
                    let buffer_address = active.load_page_buffer(page.data(), current_buf)?;

                    // Then wait for the active RAM -> Flash copy process to finish.
                    // Also check if it finished properly. If it didn't, return an error.
                    active.wait_for_write_end(last_page_address)?;

                    last_page_address = page.address();
                    active
                        .progress
                        .page_programmed(page.size() as u64, t.elapsed());

                    t = Instant::now();

                    // Start the next copy process.
                    active.start_program_page_with_buffer(
                        buffer_address,
                        page.address(),
                        page.size() as u64,
                    )?;

                    // Swap the buffers
                    if current_buf == 1 {
                        current_buf = 0;
                    } else {
                        current_buf = 1;
                    }
                }

                active.wait_for_write_end(last_page_address)?;
            }
            Ok(())
        })
    }

    pub(crate) fn add_region(
        &mut self,
        region: NvmRegion,
        builder: &FlashBuilder,
        restore_unwritten_bytes: bool,
    ) -> Result<(), FlashError> {
        let layout = builder.build_sectors_and_pages(
            &region,
            &self.flash_algorithm,
            restore_unwritten_bytes,
        )?;
        self.regions.push(LoadedRegion {
            region,
            data: FlashData::Raw(layout),
        });
        Ok(())
    }

    pub(crate) fn read_rtt_output(&mut self, read: bool) {
        self.read_flasher_rtt = read;
    }
}

struct Registers {
    pc: u64,
    r0: Option<u64>,
    r1: Option<u64>,
    r2: Option<u64>,
    r3: Option<u64>,
}

impl Debug for Registers {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{:#010x} ({:?}, {:?}, {:?}, {:?})",
            self.pc, self.r0, self.r1, self.r2, self.r3
        )
    }
}

impl<O: Operation> Drop for ActiveFlasher<'_, '_, O> {
    fn drop(&mut self) {
        if !self.watchpoints_off {
            return;
        }
        // A routine that failed may still run and a match would halt it, so
        // the rows go then and a later set of the same watchpoint writes it
        let halted = self.core.core_halted();
        if let Ok(true) = halted {
            self.core.write_back_hw_watchpoints();
            return;
        }
        tracing::warn!("Core not halted after the flash routine ({halted:?}), watchpoints cleared");
        if let Err(error) = self.core.clear_all_hw_watchpoints() {
            tracing::warn!("Watchpoints not cleared after the flash routine: {error}");
        }
    }
}

/// An initialized flash algorithm function interface.
pub struct ActiveFlasher<'op, 'p, O: Operation> {
    pub(super) core: Core<'op>,
    instruction_set: InstructionSet,
    rtt: Option<Rtt>,
    progress: &'op mut FlashProgress<'p>,
    flash_algorithm: &'op FlashAlgorithm,
    /// Set when an algorithm routine runs.
    routine_ran: &'op mut bool,
    /// Set when an erase or program routine starts.
    flash_change_possible: &'op mut bool,
    read_flasher_rtt: bool,
    keep_core: bool,
    /// Whether this flasher turned off watchpoints it must write back.
    watchpoints_off: bool,
    _operation: PhantomData<O>,
}

impl<'op, 'p, O: Operation> ActiveFlasher<'op, 'p, O> {
    fn new(
        mut core: Core<'op>,
        flash_algorithm: &'op FlashAlgorithm,
        routine_ran: &'op mut bool,
        flash_change_possible: &'op mut bool,
        progress: &'op mut FlashProgress<'p>,
        read_flasher_rtt: bool,
        keep_core: bool,
    ) -> Result<Self, FlashError> {
        let instruction_set = core.instruction_set().map_err(FlashError::Core)?;
        // The routine runs with no watchpoint, so none halts it. This
        // comes after the load and its reset, which write them back
        let watchpoints_off = core.turn_off_hw_watchpoints();

        tracing::debug!("Preparing Flasher for operation {}", O::NAME);
        Ok(Self {
            core,
            instruction_set,
            rtt: None,
            progress,
            flash_algorithm,
            routine_ran,
            flash_change_possible,
            read_flasher_rtt,
            keep_core,
            watchpoints_off,
            _operation: PhantomData,
        })
    }

    #[tracing::instrument(name = "Call to flash algorithm init", skip(self, clock))]
    pub(super) fn init(&mut self, clock: Option<u32>) -> Result<(), FlashError> {
        let algo = &self.flash_algorithm;

        // Skip init routine if not present.
        let Some(pc_init) = algo.pc_init else {
            return Ok(());
        };

        let address = self.flash_algorithm.flash_properties.address_range.start;
        let error_code = self
            .call_function_and_wait(
                &Registers {
                    pc: pc_init,
                    r0: Some(address),
                    r1: clock.map(u64::from).or(Some(0)),
                    r2: Some(O::OPERATION as u64),
                    r3: None,
                },
                true,
                INIT_TIMEOUT,
            )
            .map_err(|error| FlashError::Init(Box::new(error)))?;

        if error_code != 0 {
            return Err(FlashError::RoutineCallFailed {
                name: "init".to_string(),
                error_code,
            });
        }

        Ok(())
    }

    pub(super) fn uninit(&mut self) -> Result<(), FlashError> {
        tracing::debug!("Running uninit routine.");
        let algo = &self.flash_algorithm;

        // Skip uninit routine if not present.
        let Some(pc_uninit) = algo.pc_uninit else {
            return Ok(());
        };

        let error_code = self
            .call_function_and_wait(
                &Registers {
                    pc: pc_uninit,
                    r0: Some(O::OPERATION as u64),
                    r1: None,
                    r2: None,
                    r3: None,
                },
                false,
                INIT_TIMEOUT,
            )
            .map_err(|error| FlashError::Uninit(Box::new(error)))?;

        if error_code != 0 {
            return Err(FlashError::RoutineCallFailed {
                name: "uninit".to_string(),
                error_code,
            });
        }

        Ok(())
    }

    /// Returns the flash algorithm that this flasher runs.
    pub(super) fn flash_algorithm(&self) -> &FlashAlgorithm {
        self.flash_algorithm
    }

    /// Returns the address and size of a RAM buffer that a function of the algorithm can use.
    pub(super) fn scratch_buffer(&self) -> (u64, usize) {
        let algo = self.flash_algorithm;
        (
            algo.page_buffers[0],
            algo.flash_properties.page_size as usize,
        )
    }

    /// Checks if the flash algorithm defines a vendor-specific entry point with the given name.
    pub fn has_vendor_function(&self, function: &str) -> bool {
        self.flash_algorithm.vendor_functions.contains_key(function)
    }

    /// Calls an optional, vendor-specific entry point defined in the flash algorithm's
    /// `vendor_functions` map.
    ///
    /// `function` is the name of the entry point (the key in the YAML `vendor_functions` map).
    /// `inputs` maps to registers r0–r3; pass `None` for unused arguments.
    pub fn call_vendor_function(
        &mut self,
        function: &str,
        inputs: [Option<u64>; 4],
    ) -> Result<u32, FlashError> {
        self.call_vendor_function_with_timeout(function, inputs, INIT_TIMEOUT)
    }

    /// Calls a vendor-specific entry point, and waits at most `timeout` for it to return.
    pub(super) fn call_vendor_function_with_timeout(
        &mut self,
        function: &str,
        inputs: [Option<u64>; 4],
        timeout: Duration,
    ) -> Result<u32, FlashError> {
        let algo = &self.flash_algorithm;

        let Some(&pc) = algo.vendor_functions.get(function) else {
            return Err(FlashError::VendorFunctionMissing {
                name: function.to_string(),
            });
        };

        let retval = self
            .call_function_and_wait(
                &Registers {
                    pc,
                    r0: inputs[0],
                    r1: inputs[1],
                    r2: inputs[2],
                    r3: inputs[3],
                },
                false,
                timeout,
            )
            .map_err(|error| FlashError::VendorFunctionFailed {
                name: function.to_string(),
                source: Box::new(error),
            })?;

        if (retval as i32) < 0 {
            return Err(FlashError::RoutineCallFailed {
                name: function.to_string(),
                error_code: retval,
            });
        }

        Ok(retval)
    }

    fn call_function_and_wait(
        &mut self,
        registers: &Registers,
        init: bool,
        duration: Duration,
    ) -> Result<u32, FlashError> {
        self.call_function(registers, init)?;
        let r = self.wait_for_completion(duration);

        if r.is_err() {
            tracing::debug!("Routine call failed: {:?}", r);
        }

        r
    }

    fn call_function(&mut self, registers: &Registers, init: bool) -> Result<(), FlashError> {
        tracing::debug!("Calling routine {:?}, init={})", registers, init);
        *self.routine_ran = true;

        let algo = &self.flash_algorithm;
        let regs: &'static CoreRegisters = self.core.registers();

        let registers = [
            (self.core.program_counter(), Some(registers.pc)),
            (regs.argument_register(0), registers.r0),
            (regs.argument_register(1), registers.r1),
            (regs.argument_register(2), registers.r2),
            (regs.argument_register(3), registers.r3),
            (
                regs.core_register(9),
                if init { Some(algo.static_base) } else { None },
            ),
            (
                self.core.stack_pointer(),
                if init { Some(algo.stack_top) } else { None },
            ),
            (
                self.core.return_address(),
                // For ARM Cortex-M cores, we have to add 1 to the return address,
                // to ensure that we stay in Thumb mode.
                // For RISC-V cores, add 4 to the return address so that we point to the
                // 2nd EBREAK instruction in RISCV_FLASH_BLOB_HEADER, otherwise the riscv
                // check_for_semihosting fn will walk off the beginning of the algo
                Some(match self.instruction_set {
                    InstructionSet::Thumb2 => algo.load_address + 1,
                    InstructionSet::Riscv { .. } => algo.load_address + 4,
                    _ => algo.load_address,
                }),
            ),
        ];

        for (description, value) in registers {
            if let Some(v) = value {
                self.core.write_core_reg(description, v).map_err(|error| {
                    FlashError::Core(Error::WriteRegister {
                        register: description.to_string(),
                        source: Box::new(error),
                    })
                })?;

                if tracing::enabled!(Level::DEBUG) {
                    let readback: RegisterValue =
                        self.core.read_core_reg(description).map_err(|error| {
                            FlashError::Core(Error::ReadRegister {
                                register: description.to_string(),
                                source: Box::new(error),
                            })
                        })?;
                    let readback_val: u64 = readback.try_into().unwrap_or(0);

                    tracing::debug!(
                        "content of {} {:#x}: {:#018x} should be: {:#018x}",
                        description.name(),
                        description.id.0,
                        readback_val,
                        v
                    );
                }
            }
        }

        // Resume target operation.
        self.core.run().map_err(FlashError::Run)?;

        if let Some(rtt_address) = self.flash_algorithm.rtt_control_block
            && self.rtt.is_none()
            && self.read_flasher_rtt
        {
            let target = RttTarget::from(&self.core);
            match crate::rtt::try_attach_to_rtt(
                &mut self.core,
                &target,
                Duration::from_secs(1),
                &ScanRegion::Exact(rtt_address),
            ) {
                Ok(rtt) => self.rtt = Some(rtt),
                Err(crate::rtt::Error::NoControlBlockLocation) => {}
                Err(error) => tracing::error!("RTT could not be initialized: {error}"),
            }
        }

        Ok(())
    }

    #[tracing::instrument(skip(self))]
    pub(super) fn wait_for_completion(&mut self, timeout: Duration) -> Result<u32, FlashError> {
        tracing::debug!("Waiting for routine call completion.");
        let regs = self.core.registers();

        // Wait until halted state is active again.
        let start = Instant::now();
        let mut last_read = Instant::now();

        let poll_interval = Duration::from_millis(self.flash_algorithm.rtt_poll_interval);

        loop {
            match self
                .core
                .status()
                .map_err(FlashError::UnableToReadCoreStatus)?
            {
                CoreStatus::Halted(reason) => {
                    if self.keep_core {
                        let pc = self.pc()?;
                        let load_address = self.flash_algorithm.load_address;
                        check_kept_core_halt(pc, load_address, reason, || self.reset_handler())?;
                    }
                    // Once the core is halted we know for sure all RTT data is written
                    // so we can read all of it.
                    self.read_rtt()?;
                    break;
                }
                CoreStatus::LockedUp => {
                    return Err(FlashError::UnexpectedCoreStatus {
                        status: CoreStatus::LockedUp,
                    });
                }
                _ => {} // All other statuses are okay: we'll just keep polling.
            }

            let now = Instant::now();

            if now - last_read >= poll_interval {
                self.read_rtt()?;
                last_read = now;
            }
            if now - start >= timeout {
                self.read_rtt()?;
                return Err(FlashError::Core(Error::Timeout));
            }
        }

        self.check_for_stack_overflow()?;

        let result_reg: RegisterValue =
            self.core
                .read_core_reg(regs.result_register(0))
                .map_err(|error| {
                    FlashError::Core(Error::ReadRegister {
                        register: regs.result_register(0).to_string(),
                        source: Box::new(error),
                    })
                })?;
        let r: u32 = match result_reg {
            RegisterValue::U32(v) => v,
            RegisterValue::U64(v) => v as u32,
            RegisterValue::U128(v) => v as u32,
        };

        tracing::debug!("Routine returned {:x}.", r);

        Ok(r)
    }

    fn read_rtt(&mut self) -> Result<(), FlashError> {
        let Some(rtt) = &mut self.rtt else {
            return Ok(());
        };

        for channel in rtt.up_channels().iter_mut() {
            let mut buffer = vec![0; channel.buffer_size()];
            match channel.read(&mut self.core, &mut buffer) {
                Ok(read) if read > 0 => {
                    let message = String::from_utf8_lossy(&buffer[..read]).to_string();
                    let channel = channel.name().unwrap_or("unnamed");
                    tracing::debug!("RTT({channel}): {message}");
                    self.progress.message(message);
                }
                Ok(_) => (),
                Err(error) => tracing::debug!("Reading RTT failed: {error}"),
            }
        }

        Ok(())
    }

    /// The address of the reset handler, where the vector catch stops.
    fn reset_handler(&mut self) -> Result<u64, FlashError> {
        let vtor = self
            .core
            .read_word_32(Vtor::get_mmio_address())
            .map_err(FlashError::Core)?;
        let reset_handler = self
            .core
            .read_word_32(u64::from(vtor) + RESET_VECTOR_OFFSET)
            .map_err(FlashError::Core)?;
        Ok(u64::from(reset_handler & !1))
    }

    fn pc(&mut self) -> Result<u64, FlashError> {
        self.core
            .read_core_reg(self.core.program_counter())
            .map_err(FlashError::Core)
    }

    fn check_for_stack_overflow(&mut self) -> Result<(), FlashError> {
        let algo = &self.flash_algorithm;

        if !algo.stack_overflow_check {
            return Ok(());
        }

        let stack_bottom = algo.stack_top - algo.stack_size;
        let read_back = self
            .core
            .read_word_8(stack_bottom)
            .map_err(FlashError::Core)?;

        if read_back != STACK_FILL_BYTE {
            return Err(FlashError::StackOverflowDetected { operation: O::NAME });
        }

        Ok(())
    }

    /// Do not use, only exposed with `pub` visibility for target-gen.
    pub fn read_flash(&mut self, address: u64, data: &mut [u8]) -> Result<(), FlashError> {
        if let Some(read_flash) = self.flash_algorithm.pc_read {
            let page_size = self.flash_algorithm.flash_properties.page_size;
            let buffer_address = self.flash_algorithm.page_buffers[0];

            let mut read_address = address;
            for slice in data.chunks_mut(page_size as usize) {
                // Call ReadFlash to load from flash to RAM. The function has a similar signature
                // to the program_page function.
                let result = self
                    .call_function_and_wait(
                        &Registers {
                            pc: read_flash,
                            r0: Some(read_address),
                            r1: Some(slice.len() as u64),
                            r2: Some(buffer_address),
                            r3: None,
                        },
                        false,
                        READ_FLASH_TIMEOUT,
                    )
                    .map_err(|error| FlashError::FlashReadFailed {
                        source: Box::new(error),
                    })?;

                if result != 0 {
                    return Err(FlashError::FlashReadFailed {
                        source: Box::new(FlashError::RoutineCallFailed {
                            name: "read_flash".to_string(),
                            error_code: result,
                        }),
                    });
                };

                // Now read the data from RAM.
                self.core
                    .read(buffer_address, slice)
                    .map_err(FlashError::Core)?;
                read_address += slice.len() as u64;
            }

            Ok(())
        } else {
            self.core.read(address, data).map_err(FlashError::Core)
        }
    }

    /// Returns the address of the buffer that was used.
    pub(super) fn load_page_buffer(
        &mut self,
        bytes: &[u8],
        buffer_number: usize,
    ) -> Result<u64, FlashError> {
        // Ensure the buffer number is valid, otherwise there is a bug somewhere
        // in the flashing code.
        assert!(
            buffer_number < self.flash_algorithm.page_buffers.len(),
            "Trying to use non-existing buffer ({}/{}) for flashing. This is a bug. Please report it.",
            buffer_number,
            self.flash_algorithm.page_buffers.len()
        );

        let buffer_address = self.flash_algorithm.page_buffers[buffer_number];
        self.load_data(buffer_address, bytes)?;

        Ok(buffer_address)
    }

    /// Transfers the buffer bytes to RAM.
    fn load_data(&mut self, address: u64, bytes: &[u8]) -> Result<(), FlashError> {
        tracing::debug!(
            "Loading {} bytes of data into RAM at address {:#010x}\n",
            bytes.len(),
            address
        );
        // TODO: Prevent security settings from locking the device.

        let t1 = if tracing::enabled!(Level::INFO) {
            Some(Instant::now())
        } else {
            None
        };

        let word_size = if self.core.is_64_bit() { 8 } else { 4 };
        let bytes = if bytes.len().is_multiple_of(word_size) {
            Cow::Borrowed(bytes)
        } else {
            let mut bytes = bytes.to_vec();
            // Pad the bytes to the next word size.
            bytes.resize(
                bytes.len().div_ceil(word_size) * word_size,
                self.flash_algorithm.flash_properties.erased_byte_value,
            );
            Cow::Owned(bytes)
        };

        self.core.write(address, &bytes).map_err(FlashError::Core)?;

        if let Some(t1) = t1 {
            tracing::info!(
                "Took {:?} to download {} byte page into ram",
                t1.elapsed(),
                bytes.len()
            );
        };

        Ok(())
    }

    /// Runs the [`BlankCheck`] function.
    ///
    /// [`BlankCheck`]: https://open-cmsis-pack.github.io/Open-CMSIS-Pack-Spec/main/html/algorithmFunc.html#BlankCheck
    pub(super) fn blank_check(&mut self, sector: &FlashSector) -> Result<(), FlashError> {
        let address = sector.address();
        let size = sector.size();
        tracing::info!(
            "Checking for blanked flash between address {:#010x} and {:#010x}",
            address,
            address + size
        );
        let t1 = Instant::now();

        if let Some(blank_check) = self.flash_algorithm.pc_blank_check {
            let error_code = self.call_function_and_wait(
                &Registers {
                    pc: blank_check,
                    r0: Some(address),
                    r1: Some(size),
                    r2: Some(
                        self.flash_algorithm
                            .flash_properties
                            .erased_byte_value
                            .into(),
                    ),
                    r3: None,
                },
                false,
                // `flash_properties.erase_sector_timeout` is not used for the blank check.
                BLANK_CHECK_TIMEOUT,
            )?;
            tracing::info!(
                "Done checking blank. Result is {}. This took {:?}",
                error_code,
                t1.elapsed()
            );

            if error_code != 0 {
                Err(FlashError::RoutineCallFailed {
                    name: "blank_check".to_string(),
                    error_code,
                })
            } else {
                self.progress.sector_erased(sector.size(), t1.elapsed());
                Ok(())
            }
        } else {
            Err(FlashError::AlgorithmNotFound {
                name: self.core.target().name.clone(),
                algo_name: self.flash_algorithm.name.clone(),
            })
        }
    }
}

impl ActiveFlasher<'_, '_, Verify> {
    /// Returns `true` if `BlankCheck` finds `size` bytes at `address` erased.
    pub(super) fn is_blank(&mut self, address: u64, size: u64) -> Result<bool, FlashError> {
        let algo = self.flash_algorithm;
        let blank_check = algo
            .pc_blank_check
            .expect("the compare calls BlankCheck only if the algorithm has it");

        let result = self.call_function_and_wait(
            &Registers {
                pc: blank_check,
                r0: Some(address),
                r1: Some(size),
                r2: Some(algo.flash_properties.erased_byte_value.into()),
                r3: None,
            },
            false,
            BLANK_CHECK_TIMEOUT,
        )?;

        Ok(result == 0)
    }

    /// Returns `true` if CMSIS `Verify` finds `data` at `address`.
    pub(super) fn cmsis_verify(&mut self, address: u64, data: &[u8]) -> Result<bool, FlashError> {
        let algo = self.flash_algorithm;
        let pages = FlashEncoder::encode_image(
            algo.transfer_encoding,
            data,
            address,
            algo.flash_properties.page_size as usize,
        );

        for page in pages {
            if !self.cmsis_verify_page(page.address(), page.data())? {
                return Ok(false);
            }
        }

        Ok(true)
    }

    /// Returns `true` if CMSIS `Verify` finds the encoded page `bytes` at `address`.
    fn cmsis_verify_page(&mut self, address: u64, bytes: &[u8]) -> Result<bool, FlashError> {
        let verify = self
            .flash_algorithm
            .pc_verify
            .expect("CMSIS Verify is called only if the algorithm has it");

        // Transfer the bytes to RAM.
        let buffer_address = self.load_page_buffer(bytes, 0)?;

        let result = self.call_function_and_wait(
            &Registers {
                pc: verify,
                r0: Some(address),
                r1: Some(bytes.len() as u64),
                r2: Some(buffer_address),
                r3: None,
            },
            false,
            VERIFY_TIMEOUT,
        )?;

        // Returns
        // status information:
        // the sum of (adr+sz) - on success.
        // any other number - on failure, and represents the failing address.
        if result as u64 != address + bytes.len() as u64 {
            tracing::debug!("Verification failed for page at address {:#010x}", result);
            return Ok(false);
        }

        Ok(true)
    }
}

impl ActiveFlasher<'_, '_, Erase> {
    /// Runs the [`EraseChip`] function.
    ///
    /// [`EraseChip`]: https://open-cmsis-pack.github.io/Open-CMSIS-Pack-Spec/main/html/algorithmFunc.html#EraseChip
    pub fn erase_all(&mut self) -> Result<(), FlashError> {
        tracing::debug!("Erasing entire chip.");
        let algo = &self.flash_algorithm;

        let Some(pc_erase_all) = algo.pc_erase_all else {
            return Err(FlashError::ChipEraseNotSupported);
        };

        let props = &algo.flash_properties;
        let sector_count = algo.iter_sectors().count() as u64;
        let timeout = Duration::from_millis(props.erase_sector_timeout as u64 * sector_count)
            .max(Duration::from_secs(300));

        *self.flash_change_possible = true;
        let result = self
            .call_function_and_wait(
                &Registers {
                    pc: pc_erase_all,
                    r0: None,
                    r1: None,
                    r2: None,
                    r3: None,
                },
                false,
                timeout,
            )
            .map_err(|error| FlashError::ChipEraseFailed {
                source: Box::new(error),
            })?;

        if result != 0 {
            Err(FlashError::ChipEraseFailed {
                source: Box::new(FlashError::RoutineCallFailed {
                    name: "chip_erase".to_string(),
                    error_code: result,
                }),
            })
        } else {
            Ok(())
        }
    }

    /// Runs the [`EraseSector`] function.
    ///
    /// [`EraseSector`]: https://open-cmsis-pack.github.io/Open-CMSIS-Pack-Spec/main/html/algorithmFunc.html#EraseSector
    pub fn erase_sector(&mut self, sector: &FlashSector) -> Result<(), FlashError> {
        let address = sector.address();
        tracing::info!("Erasing sector at address {:#010x}", address);
        let t1 = Instant::now();

        *self.flash_change_possible = true;
        let error_code = self.call_function_and_wait(
            &Registers {
                pc: self.flash_algorithm.pc_erase_sector,
                r0: Some(address),
                r1: None,
                r2: None,
                r3: None,
            },
            false,
            Duration::from_millis(
                self.flash_algorithm.flash_properties.erase_sector_timeout as u64,
            ),
        )?;
        tracing::info!(
            "Done erasing sector. Result is {}. This took {:?}",
            error_code,
            t1.elapsed()
        );

        if error_code != 0 {
            Err(FlashError::RoutineCallFailed {
                name: "erase_sector".to_string(),
                error_code,
            })
        } else {
            self.progress.sector_erased(sector.size(), t1.elapsed());
            Ok(())
        }
    }
}

impl ActiveFlasher<'_, '_, Program> {
    /// Runs the [`ProgramPage`] function.
    ///
    /// [`ProgramPage`]: https://open-cmsis-pack.github.io/Open-CMSIS-Pack-Spec/main/html/algorithmFunc.html#ProgramPage
    pub fn program_page(&mut self, page: &FlashPage) -> Result<(), FlashError> {
        let t1 = Instant::now();

        let address = page.address();
        let bytes = page.data();

        tracing::info!(
            "Flashing page at address {:#08x} with size: {}",
            address,
            bytes.len()
        );

        // Transfer the bytes to RAM.
        let begin_data = self.load_page_buffer(bytes, 0)?;

        self.start_program_page_with_buffer(begin_data, address, bytes.len() as u64)?;
        self.wait_for_write_end(address)?;

        tracing::info!("Flashing took: {:?}", t1.elapsed());

        self.progress
            .page_programmed(page.size() as u64, t1.elapsed());
        Ok(())
    }

    /// Starts executing the [`ProgramPage`] function.
    ///
    /// This function can be used along with [`wait_for_write_end`][Self::wait_for_write_end] to implement double buffered programming.
    ///
    /// [`ProgramPage`]: https://open-cmsis-pack.github.io/Open-CMSIS-Pack-Spec/main/html/algorithmFunc.html#ProgramPage
    pub fn start_program_page_with_buffer(
        &mut self,
        buffer_address: u64,
        page_address: u64,
        data_size: u64,
    ) -> Result<(), FlashError> {
        *self.flash_change_possible = true;
        self.call_function(
            &Registers {
                pc: self.flash_algorithm.pc_program_page,
                r0: Some(page_address),
                r1: Some(data_size),
                r2: Some(buffer_address),
                r3: None,
            },
            false,
        )
        .map_err(|error| FlashError::PageWrite {
            page_address,
            source: Box::new(error),
        })?;

        Ok(())
    }

    /// Waits for the write operation to complete.
    ///
    /// This function can be used along with [`start_program_page_with_buffer`][Self::start_program_page_with_buffer] to implement double buffered programming.
    ///
    /// [`start_program_page_with_buffer`]: Self::start_program_page_with_buffer
    pub fn wait_for_write_end(&mut self, last_page_address: u64) -> Result<(), FlashError> {
        let timeout = Duration::from_millis(
            self.flash_algorithm.flash_properties.program_page_timeout as u64,
        );
        self.wait_for_completion(timeout)
            .and_then(|result| {
                if result == 0 {
                    Ok(())
                } else {
                    Err(FlashError::RoutineCallFailed {
                        name: "program_page".to_string(),
                        error_code: result,
                    })
                }
            })
            .map_err(|error| FlashError::PageWrite {
                page_address: last_page_address,
                source: Box::new(error),
            })
    }
}

#[cfg(all(test, feature = "builtin-targets"))]
mod tests {
    use super::Flasher;
    use crate::flashing::FlashError;
    use crate::probe::Probe;
    use crate::probe::fake_probe::{FakeProbe, MockCoreHandles};
    use crate::{Permissions, Session};
    use std::sync::atomic::Ordering;
    use std::time::Duration;

    const CHIP: &str = "nrf51822_xxAC";

    fn attach(probe: FakeProbe) -> Session {
        Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe")
    }

    fn mock_flasher(session: &Session) -> Flasher {
        let target = session.target().clone();
        let algo = target.flash_algorithms[0].clone();
        Flasher::new(&target, 0, &algo).expect("build flasher")
    }

    // Number of resets the core received during `load`, counted from zero so the
    // resets of the attach do not count.
    fn resets_during_load(
        flasher: &mut Flasher,
        session: &mut Session,
        handles: &MockCoreHandles,
    ) -> usize {
        handles.reset_requests.store(0, Ordering::Relaxed);
        let _ = flasher.load(session);
        handles.reset_requests.load(Ordering::Relaxed)
    }

    #[test]
    fn preserve_off_calls_reset_and_halt() {
        let (probe, handles) = FakeProbe::with_mocked_core_observable();
        let mut session = attach(probe);
        let _ = session.core(0).unwrap().run();
        let mut flasher = mock_flasher(&session);
        assert!(!flasher.preserve_prepared_target_clock);
        let resets = resets_during_load(&mut flasher, &mut session, &handles);
        assert!(resets >= 1, "load requested no reset with the flag off");
    }

    #[test]
    fn preserve_on_halted_core_skips_reset() {
        let (probe, handles) = FakeProbe::with_mocked_core_observable();
        let mut session = attach(probe);
        session
            .core(0)
            .unwrap()
            .halt(Duration::from_millis(100))
            .expect("halt mocked core");
        assert!(session.core(0).unwrap().core_halted().unwrap());
        let mut flasher = mock_flasher(&session);
        flasher.preserve_prepared_target_clock = true;

        handles.reset_requests.store(0, Ordering::Relaxed);
        handles.status_reads.store(0, Ordering::Relaxed);
        let _ = flasher.load(&mut session);
        let resets = handles.reset_requests.load(Ordering::Relaxed);
        let status_reads = handles.status_reads.load(Ordering::Relaxed);

        // The halt check reads the core status, so a load that returns before the
        // check reads none.
        assert!(status_reads >= 1, "load did not read the core status");
        assert_eq!(resets, 0, "load reset a halted core with the flag on");
    }

    #[test]
    fn failed_core_status_read_maps_to_flash_error_core() {
        let (probe, handles) = FakeProbe::with_mocked_core_observable();
        let mut session = attach(probe);
        let mut flasher = mock_flasher(&session);
        flasher.preserve_prepared_target_clock = true;
        // Set only now, so the status reads of the attach succeed.
        handles.fail_status_read.store(true, Ordering::Relaxed);
        let err = flasher
            .load(&mut session)
            .expect_err("a failed core status read must fail the load");
        assert!(matches!(err, FlashError::Core(_)), "got {err:?}");
    }

    // The session's watchpoints around a flash routine
    mod watchpoints {
        use super::super::{ActiveFlasher, Erase};
        use crate::architecture::arm::ArmError;
        use crate::architecture::arm::core::CortexMState;
        use crate::architecture::arm::core::dwt_watchpoint::test_support::{
            ADDRESS, DEMCR, DWT_CTRL, WORD, attached_armv7m, builtin_target, expect_set, function,
        };
        use crate::architecture::arm::core::mock::MockProbe;
        use crate::core::CommonCoreState;
        use crate::flashing::{FlashAlgorithm, FlashProgress};
        use crate::{Core, CoreStatus, HaltReason, WatchpointAccess};

        const TARGET: &str = "STM32H743VI";
        // DEMCR.TRCENA, DWT_CTRL.NUMCOMP 1 and FUNCTION.MATCHED: DDI 0403E.e C1.6.5 and C1.8
        const TRCENA: u32 = 1 << 24;
        const ONE_COMPARATOR: u32 = 1 << 28;
        const MATCHED: u32 = 1 << 24;
        const WRITE: u32 = 0b0110;
        // DHCSR and DFSR, DDI 0403E.e C1.6.1 and C1.6.2
        const DHCSR: u64 = 0xE000_EDF0;
        const DFSR: u64 = 0xE000_ED30;
        const C_DEBUGEN: u32 = 1 << 0;
        const S_HALT: u32 = 1 << 17;
        const DFSR_HALTED: u32 = 1 << 0;
        const DFSR_DWTTRAP: u32 = 1 << 2;
        const DFSR_CLEAR_ALL: u32 = 0b1_1111;

        // The first set: a write watchpoint on ADDRESS in unit 0
        fn expect_first_set(probe: &mut MockProbe) {
            probe.expected_read(DEMCR, TRCENA);
            probe.expected_read(DWT_CTRL, ONE_COMPARATOR);
            probe.expected_read(function(0), 0);
            expect_set(probe, 0, ADDRESS, WRITE);
        }

        // Sets the watchpoint, then makes a flasher on the core and drops it
        fn flash_with_watchpoint(
            probe: MockProbe,
            state: &mut CortexMState,
            common: &mut CommonCoreState,
        ) {
            let target = builtin_target(TARGET);
            let algorithm = FlashAlgorithm::default();
            let mut progress = FlashProgress::empty();
            let mut core = Core::new(&target, attached_armv7m(probe, state, common));
            core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
                .unwrap();

            let (mut routine_ran, mut change_possible) = (false, false);
            let flasher = ActiveFlasher::<Erase>::new(
                core,
                &algorithm,
                &mut routine_ran,
                &mut change_possible,
                &mut progress,
                false,
                false,
            )
            .unwrap();
            drop(flasher);
        }

        #[test]
        fn a_flash_turns_the_watchpoints_off_and_writes_them_back_on_a_halted_core() {
            let mut probe = MockProbe::new(0);
            expect_first_set(&mut probe);
            // Off before any routine runs
            probe.expected_write(function(0), 0);
            // Done: the core reads halted, so the row is written back whole
            probe.expected_read(DHCSR, C_DEBUGEN | S_HALT);
            probe.expected_read(DFSR, DFSR_HALTED);
            probe.expected_write(DFSR, DFSR_CLEAR_ALL);
            probe.expected_read(DEMCR, TRCENA);
            expect_set(&mut probe, 0, ADDRESS, WRITE);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);

            flash_with_watchpoint(probe, &mut state, &mut common);
        }

        #[test]
        fn after_a_flash_that_ends_on_a_running_core_the_same_set_writes_again_and_matches() {
            // The core reads running, or its status read fails
            for status_read_fails in [false, true] {
                let mut probe = MockProbe::new(0);
                expect_first_set(&mut probe);
                probe.expected_write(function(0), 0);
                if status_read_fails {
                    probe.expected_error(DHCSR, true, ArmError::Timeout);
                } else {
                    probe.expected_read(DHCSR, C_DEBUGEN);
                }
                // No write-back: the rows are cleared, TRCENA first
                probe.expected_read(DEMCR, TRCENA);
                probe.expected_write(function(0), 0);
                let mut state = CortexMState::new();
                let mut common = CommonCoreState::new(0);
                flash_with_watchpoint(probe, &mut state, &mut common);

                // The same set takes unit 0 again and writes it whole
                let mut probe = MockProbe::new(0);
                probe.expected_read(DEMCR, TRCENA);
                probe.expected_read(function(0), 0);
                expect_set(&mut probe, 0, ADDRESS, WRITE);
                // Then a write to the watched word halts the core
                probe.expected_read(DHCSR, C_DEBUGEN | S_HALT);
                probe.expected_read(DFSR, DFSR_DWTTRAP);
                probe.expected_read(function(0), MATCHED | WRITE);
                probe.expected_write(DFSR, DFSR_CLEAR_ALL);
                let target = builtin_target(TARGET);
                let mut core = Core::new(&target, attached_armv7m(probe, &mut state, &mut common));
                core.set_hw_watchpoint(ADDRESS.into(), WORD, WatchpointAccess::Write)
                    .unwrap();

                assert_eq!(
                    core.status().unwrap(),
                    CoreStatus::Halted(HaltReason::Watchpoint),
                    "status read fails: {status_read_fails}"
                );
                assert_eq!(core.matched_hw_watchpoints(), vec![u64::from(ADDRESS)]);
            }
        }

        #[test]
        fn a_flash_with_no_watchpoint_makes_no_access_for_them() {
            let probe = MockProbe::new(0);
            let mut state = CortexMState::new();
            let mut common = CommonCoreState::new(0);
            let target = builtin_target(TARGET);
            let algorithm = FlashAlgorithm::default();
            let mut progress = FlashProgress::empty();
            let core = Core::new(&target, attached_armv7m(probe, &mut state, &mut common));

            // Nor a status read when it is dropped
            let (mut routine_ran, mut change_possible) = (false, false);
            let flasher = ActiveFlasher::<Erase>::new(
                core,
                &algorithm,
                &mut routine_ran,
                &mut change_possible,
                &mut progress,
                false,
                false,
            )
            .unwrap();
            drop(flasher);
        }
    }
}

// What a flasher reports it did to the target, on the fake session
#[cfg(all(test, feature = "builtin-targets"))]
mod effects_tests {
    use super::{Flasher, STACK_FILL_BYTE};
    use crate::architecture::arm::core::cortex_m::Vtor;
    use crate::core::memory_mapped_registers::MemoryMappedRegister;
    use crate::flashing::{CoreEffects, FlashError, FlashProgress, TargetEffects};
    use crate::memory::MemoryInterface;
    use crate::probe::Probe;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{Permissions, Session};
    use std::sync::atomic::Ordering;
    use std::time::Duration;

    const CHIP: &str = "nrf51822_xxAC";
    const CORE: usize = 0;

    fn fake_session() -> (Session, crate::probe::fake_probe::MockCoreHandles) {
        let (probe, handles) = FakeProbe::with_mocked_core_observable();
        let session = Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe");
        (session, handles)
    }

    fn new_flasher(session: &Session) -> Flasher {
        let target = session.target().clone();
        Flasher::new(&target, CORE, &target.flash_algorithms[0]).expect("build flasher")
    }

    fn entry(effects: &TargetEffects) -> CoreEffects {
        assert!(
            effects.cores.iter().all(|e| e.core == CORE),
            "an entry for a core the flasher did not use: {effects:?}"
        );
        effects
            .cores
            .iter()
            .find(|e| e.core == CORE)
            .cloned()
            .unwrap_or_default()
    }

    fn halt(session: &mut Session) {
        session
            .core(CORE)
            .unwrap()
            .halt(Duration::from_millis(100))
            .expect("halt mocked core");
    }

    fn run(session: &mut Session) {
        session.core(CORE).unwrap().run().expect("run mocked core");
    }

    #[test]
    fn a_first_load_whose_reset_fails_reports_a_possible_reset_and_no_reset() {
        // The fake core never ends a reset and halt, so it times out
        let (mut session, _) = fake_session();
        run(&mut session);
        let mut flasher = new_flasher(&session);
        let error = flasher
            .load(&mut session)
            .expect_err("the fake reset times out");
        assert!(matches!(error, FlashError::ResetAndHalt(_)), "{error:?}");
        let core = entry(&flasher.take_effects());
        assert!(!core.reset, "a reset is reported only once it returned Ok");
        assert!(
            core.unrecorded_reset_possible,
            "the failed reset may have run"
        );
        assert!(!core.algorithm_loaded, "nothing was written");
        assert!(!core.ran_after_reset, "a load alone runs no routine");
    }

    #[test]
    fn a_load_that_keeps_the_halted_core_reports_no_reset() {
        let (mut session, handles) = fake_session();
        halt(&mut session);
        let mut flasher = new_flasher(&session);
        flasher.preserve_prepared_target_clock = true;
        handles.reset_requests.store(0, Ordering::Relaxed);
        let _ = flasher.load(&mut session);
        let core = entry(&flasher.take_effects());
        assert_eq!(handles.reset_requests.load(Ordering::Relaxed), 0);
        assert!(!core.reset);
        assert!(core.algorithm_loaded);
    }

    #[test]
    fn a_load_whose_reset_fails_keeps_an_unrecorded_reset() {
        // The fake reset and halt times out: only an Ok reset clears the mark
        let (mut session, _) = fake_session();
        let mut flasher = new_flasher(&session);
        flasher.effects.core_mut(CORE).unrecorded_reset_possible = true;
        let _ = flasher.load(&mut session);
        let core = entry(&flasher.take_effects());
        assert!(!core.reset);
        assert!(core.unrecorded_reset_possible);
    }

    #[test]
    fn a_load_refused_before_the_write_reports_no_algorithm() {
        // Core running with the clock kept: refused before any write
        let (mut session, _) = fake_session();
        run(&mut session);
        let mut flasher = new_flasher(&session);
        flasher.preserve_prepared_target_clock = true;
        let error = flasher
            .load(&mut session)
            .expect_err("a running core is refused");
        assert!(
            matches!(error, FlashError::PreparedTargetNotHalted),
            "{error:?}"
        );
        let core = entry(&flasher.take_effects());
        assert!(!core.algorithm_loaded);
        assert!(!core.reset);
        assert!(!core.ran_after_reset);

        // Core status read fails: refused before any write
        let (mut session, handles) = fake_session();
        let mut flasher = new_flasher(&session);
        flasher.preserve_prepared_target_clock = true;
        handles.fail_status_read.store(true, Ordering::Relaxed);
        let error = flasher
            .load(&mut session)
            .expect_err("a failed read fails the load");
        assert!(matches!(error, FlashError::Core(_)), "{error:?}");
        assert!(!entry(&flasher.take_effects()).algorithm_loaded);
    }

    #[test]
    fn a_routine_after_the_reset_is_reported_even_when_it_fails() {
        // The fake core never finishes a routine, so init times out
        // The fake cannot load, so the algorithm counts as loaded after a reset
        let (mut session, _) = fake_session();
        let mut flasher = new_flasher(&session);
        flasher.loaded = true;
        flasher.code_valid = true;
        flasher.effects.core_mut(CORE).reset = true;
        halt(&mut session);
        let mut progress = FlashProgress::empty();
        let result = flasher.run_erase(&mut session, &mut progress, |_, _| Ok(()));
        assert!(result.is_err(), "the fake core cannot finish init");
        let core = entry(&flasher.take_effects());
        assert!(core.reset);
        assert!(core.ran_after_reset);

        // A new load whose reset fails reports no reset, only a possible one
        let _ = flasher.load(&mut session);
        let core = entry(&flasher.take_effects());
        assert!(!core.reset);
        assert!(core.unrecorded_reset_possible);
        assert!(!core.ran_after_reset);
    }

    #[test]
    fn a_chip_erase_whose_load_or_init_fails_reports_no_chip_erase() {
        let (mut session, _) = fake_session();
        assert!(
            !session.has_sequence_erase_all(),
            "this row needs the algorithm path"
        );
        // Init fails, the algorithm counted as loaded since the fake cannot load
        let mut flasher = new_flasher(&session);
        flasher.loaded = true;
        flasher.code_valid = true;
        halt(&mut session);
        let mut progress = FlashProgress::empty();
        let result = flasher.run_erase_all(&mut session, &mut progress);
        assert!(matches!(result, Err(FlashError::Init(_))), "{result:?}");
        let effects = flasher.take_effects();
        assert!(effects.chip_erased_algorithms.is_empty());

        // Load refused
        run(&mut session);
        let mut flasher = new_flasher(&session);
        flasher.preserve_prepared_target_clock = true;
        let result = flasher.run_erase_all(&mut session, &mut progress);
        assert!(
            matches!(result, Err(FlashError::PreparedTargetNotHalted)),
            "{result:?}"
        );
        let effects = flasher.take_effects();
        assert!(effects.chip_erased_algorithms.is_empty());
    }

    #[test]
    fn a_reset_seen_during_an_erase_is_reported_as_possible_on_its_core() {
        let shapes = [
            || FlashError::KeepCoreResetDuringErase,
            || FlashError::Init(Box::new(FlashError::KeepCoreResetDuringErase)),
            || FlashError::Uninit(Box::new(FlashError::KeepCoreResetDuringErase)),
            || FlashError::ChipEraseFailed {
                source: Box::new(FlashError::KeepCoreResetDuringErase),
            },
        ];
        for shape in shapes {
            let (mut session, _) = fake_session();
            let mut flasher = new_flasher(&session);
            // Counted as loaded and no init routine, so the erase step itself is reached
            flasher.loaded = true;
            flasher.code_valid = true;
            flasher.flash_algorithm.pc_init = None;
            flasher.flash_algorithm.pc_uninit = None;
            flasher.keep_core = true;
            halt(&mut session);
            // State before: a routine ran, no unrecorded reset yet
            flasher.routine_ran = true;
            let mut progress = FlashProgress::empty();
            let wanted = shape().to_string();
            let error = flasher
                .run_erase(&mut session, &mut progress, |_, _| Err::<(), _>(shape()))
                .expect_err("the erase error is returned");
            assert_eq!(error.to_string(), wanted);
            let core = entry(&flasher.take_effects());
            assert!(core.unrecorded_reset_possible, "{wanted}");
            assert!(!core.reset, "{wanted}: probe-rs did not start it");
            assert!(core.ran_after_reset, "{wanted}");
        }

        // Another erase error is no possible reset
        let (mut session, _) = fake_session();
        let mut flasher = new_flasher(&session);
        flasher.loaded = true;
        flasher.code_valid = true;
        flasher.flash_algorithm.pc_init = None;
        flasher.flash_algorithm.pc_uninit = None;
        halt(&mut session);
        let mut progress = FlashProgress::empty();
        let _ = flasher.run_erase(&mut session, &mut progress, |_, _| {
            Err::<(), _>(FlashError::ChipEraseNotSupported)
        });
        assert!(!entry(&flasher.take_effects()).unrecorded_reset_possible);
    }

    // Vector table and reset handler the resetting fake core halts at
    const VECTOR_TABLE: u64 = 0x2000_1000;
    const RESET_HANDLER: u32 = 0x0000_00c0;
    const RESET_VECTOR_OFFSET: u64 = 4;

    // Keep-core flasher on a fake core whose routine at `routine` ends at the reset handler
    fn resetting_in(routine: impl Fn(&Flasher) -> Option<u64>) -> (Session, Flasher) {
        let (session, _) = fake_session();
        let mut flasher = new_flasher(&session);
        drop(session);
        // The fake core matches the PC with the Thumb bit cleared
        let pc = routine(&flasher).expect("the algorithm has this routine") & !1;
        let (probe, _, _) = FakeProbe::with_mocked_core_resetting_in_routine_at(pc);
        let mut session = Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe");
        // Counted as loaded, so the routines run without a load
        flasher.loaded = true;
        flasher.code_valid = true;
        flasher.keep_core = true;
        halt(&mut session);
        let mut core = session.core(CORE).unwrap();
        core.write_word_32(Vtor::get_mmio_address(), VECTOR_TABLE as u32)
            .unwrap();
        core.write_word_32(VECTOR_TABLE + RESET_VECTOR_OFFSET, RESET_HANDLER | 1)
            .unwrap();
        // The stack fill that a load writes, as the stack check reads it after each routine
        let algorithm = &flasher.flash_algorithm;
        core.write_word_8(algorithm.stack_top - algorithm.stack_size, STACK_FILL_BYTE)
            .unwrap();
        drop(core);
        (session, flasher)
    }

    fn reset_cause(error: &FlashError) -> bool {
        matches!(
            error,
            FlashError::Init(cause) | FlashError::Uninit(cause)
                if matches!(
                    cause.downcast_ref::<FlashError>(),
                    Some(FlashError::KeepCoreResetDuringErase)
                )
        )
    }

    #[test]
    fn a_reset_seen_by_the_init_routine_is_reported_as_possible_on_its_core() {
        let (mut session, mut flasher) = resetting_in(|f| f.flash_algorithm.pc_init);
        let mut progress = FlashProgress::empty();
        let mut erased = false;
        let error = flasher
            .run_erase(&mut session, &mut progress, |_, _| {
                erased = true;
                Ok(())
            })
            .expect_err("the reset fails the init");
        assert!(
            matches!(&error, FlashError::Init(_)) && reset_cause(&error),
            "{error:?}"
        );
        assert!(!erased, "no erase after a failed init");
        let core = entry(&flasher.take_effects());
        assert!(core.unrecorded_reset_possible);
        assert!(!core.reset, "probe-rs did not start it");
    }

    #[test]
    fn a_reset_seen_by_the_uninit_after_an_erase_is_reported_as_possible_on_its_core() {
        let (mut session, mut flasher) = resetting_in(|f| f.flash_algorithm.pc_uninit);
        let mut progress = FlashProgress::empty();
        let error = flasher
            .run_erase(&mut session, &mut progress, |_, _| Ok(()))
            .expect_err("the reset fails the uninit");
        assert!(
            matches!(&error, FlashError::Uninit(_)) && reset_cause(&error),
            "{error:?}"
        );
        let core = entry(&flasher.take_effects());
        assert!(core.unrecorded_reset_possible);
        assert!(!core.reset, "probe-rs did not start it");
    }

    #[test]
    fn a_reset_seen_by_the_uninit_after_a_failed_erase_is_reported_as_possible_on_its_core() {
        let (mut session, mut flasher) = resetting_in(|f| f.flash_algorithm.pc_uninit);
        let mut progress = FlashProgress::empty();
        let error = flasher
            .run_erase(&mut session, &mut progress, |_, _| {
                Err::<(), _>(FlashError::ChipEraseNotSupported)
            })
            .expect_err("the erase fails");
        // The reset the uninit saw wins over the erase error
        assert!(
            matches!(&error, FlashError::Uninit(_)) && reset_cause(&error),
            "{error:?}"
        );
        let core = entry(&flasher.take_effects());
        assert!(core.unrecorded_reset_possible);
        assert!(!core.reset, "probe-rs did not start it");
    }
}
