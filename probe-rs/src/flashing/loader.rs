use itertools::Itertools as _;
use parking_lot::RwLock;
use probe_rs_target::{
    InstructionSet, MemoryRange, MemoryRegion, NvmRegion, RawFlashAlgorithm,
    TargetDescriptionSource,
};
#[cfg(feature = "object")]
use std::cell::OnceCell;
use std::io::{Read, Seek};
use std::ops::Range;
use std::sync::{Arc, LazyLock};
use std::time::{Duration, Instant};
use yaml_serde::Value;

use super::builder::FlashBuilder;
use super::compare::{self, CompareChain, CompareOutcome, Purpose};
use super::host_flasher::HostSideFlasher;
use super::{DownloadOptions, FileDownloadError, FlashError, Flasher, TargetEffects};
use crate::Target;
use crate::config::Registry;
use crate::flashing::progress::ProgressOperation;
use crate::flashing::{FlashLayout, FlashProgress};
use crate::memory::MemoryInterface;
#[cfg(feature = "object")]
use crate::meta::{ElfMetadata, ImageChip};
use crate::session::Session;

/// Common interface implemented by both the RAM-based [`Flasher`] and the
/// host-side [`HostSideFlasher`].  Storing flashers behind `Box<dyn FlasherOps>`
/// removes the need for the enum and all its match arms.
trait FlasherOps {
    fn algorithm_name(&self) -> &str;
    fn core_index(&self) -> usize;
    fn double_buffering_supported(&self) -> bool;
    fn is_chip_erase_supported(&self, session: &Session) -> bool;
    fn add_region(
        &mut self,
        region: NvmRegion,
        builder: &FlashBuilder,
        restore_unwritten_bytes: bool,
    ) -> Result<(), FlashError>;
    fn run_erase_all(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError>;
    fn program(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        restore_unwritten_bytes: bool,
        enable_double_buffering: bool,
        skip_erasing: bool,
        verify: bool,
    ) -> Result<(), FlashError>;
    /// Returns [`FlashError::Verify`] if the flash does not hold the image.
    fn verify(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError>;
    /// Returns `(phase_layout, fill_size, erase_size, program_size)`.
    fn compute_init_sizes(&mut self, keep_unwritten_bytes: bool) -> (FlashLayout, u64, u64, u64);
    fn compute_verify_size(&mut self) -> u64;
    /// Returns `true` if a download can skip single sectors of this flasher.
    fn can_skip_sectors(&self) -> bool;
    /// Compares each sector of each region with its expected content.
    ///
    /// Returns one result for each sector, for each region.
    fn run_compare(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        purpose: Purpose,
    ) -> Result<Vec<Vec<CompareOutcome>>, FlashError>;
    /// Returns the flash layout of each region.
    fn layouts_mut(&mut self) -> Vec<&mut FlashLayout>;
    /// Returns `true` if the flasher has nothing to erase or program.
    fn is_empty(&self) -> bool;
    /// Returns what the flasher did to the target since the last call.
    fn take_effects(&mut self) -> TargetEffects;
}

impl FlasherOps for Flasher {
    fn algorithm_name(&self) -> &str {
        &self.flash_algorithm.name
    }
    fn core_index(&self) -> usize {
        self.core_index
    }
    fn double_buffering_supported(&self) -> bool {
        Flasher::double_buffering_supported(self)
    }
    fn is_chip_erase_supported(&self, session: &Session) -> bool {
        Flasher::is_chip_erase_supported(self, session)
    }
    fn add_region(
        &mut self,
        region: NvmRegion,
        builder: &FlashBuilder,
        restore_unwritten_bytes: bool,
    ) -> Result<(), FlashError> {
        Flasher::add_region(self, region, builder, restore_unwritten_bytes)
    }
    fn run_erase_all(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        Flasher::run_erase_all(self, session, progress)
    }
    fn program(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        restore_unwritten_bytes: bool,
        enable_double_buffering: bool,
        skip_erasing: bool,
        verify: bool,
    ) -> Result<(), FlashError> {
        Flasher::program(
            self,
            session,
            progress,
            restore_unwritten_bytes,
            enable_double_buffering,
            skip_erasing,
        )?;

        // The fills now hold the restored data or the erased value, so the full page must match.
        if verify {
            let purpose = Purpose::Verify {
                ignore_fills: false,
            };
            compare::verify(
                CompareChain::for_algorithm(session, self, purpose),
                progress,
            )?;
        }

        Ok(())
    }
    fn verify(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        let purpose = Purpose::Verify { ignore_fills: true };
        compare::verify(
            CompareChain::for_algorithm(session, self, purpose),
            progress,
        )
    }
    fn compute_init_sizes(&mut self, keep_unwritten_bytes: bool) -> (FlashLayout, u64, u64, u64) {
        let encoding = self.flash_algorithm.transfer_encoding;
        let mut phase_layout = FlashLayout::default();
        let mut fill_size = 0;
        let mut erase_size = 0;
        let mut program_size = 0;
        for region in self.regions.iter_mut() {
            let layout = region.flash_layout();
            phase_layout.merge_from(layout.clone());
            erase_size += layout.sectors().iter().map(|s| s.size()).sum::<u64>();
            fill_size += region.data.fill_size();
            program_size += region
                .data
                .program_size_estimate(encoding, !keep_unwritten_bytes);
        }
        (phase_layout, fill_size, erase_size, program_size)
    }
    fn compute_verify_size(&mut self) -> u64 {
        self.regions
            .iter()
            .flat_map(|r| r.flash_layout().pages())
            .map(|p| p.size() as u64)
            .sum()
    }
    fn can_skip_sectors(&self) -> bool {
        true
    }
    fn run_compare(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        purpose: Purpose,
    ) -> Result<Vec<Vec<CompareOutcome>>, FlashError> {
        CompareChain::for_algorithm(session, self, purpose).run(progress)
    }
    fn layouts_mut(&mut self) -> Vec<&mut FlashLayout> {
        self.regions
            .iter_mut()
            .map(|region| region.data.layout_mut())
            .collect()
    }
    fn is_empty(&self) -> bool {
        self.regions
            .iter()
            .all(|region| region.flash_layout().is_empty())
    }
    fn take_effects(&mut self) -> TargetEffects {
        Flasher::take_effects(self)
    }
}

impl FlasherOps for HostSideFlasher {
    fn algorithm_name(&self) -> &str {
        HostSideFlasher::algorithm_name(self)
    }
    fn core_index(&self) -> usize {
        self.core_index
    }
    fn double_buffering_supported(&self) -> bool {
        HostSideFlasher::double_buffering_supported(self)
    }
    fn is_chip_erase_supported(&self, session: &Session) -> bool {
        HostSideFlasher::is_chip_erase_supported(self, session)
    }
    fn add_region(
        &mut self,
        region: NvmRegion,
        builder: &FlashBuilder,
        restore_unwritten_bytes: bool,
    ) -> Result<(), FlashError> {
        HostSideFlasher::add_region(self, region, builder, restore_unwritten_bytes)
    }
    fn run_erase_all(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        HostSideFlasher::run_erase_all(self, session, progress)
    }
    fn program(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        restore_unwritten_bytes: bool,
        enable_double_buffering: bool,
        skip_erasing: bool,
        verify: bool,
    ) -> Result<(), FlashError> {
        // A vendor sequence can leave its programming mode in `finish_flash`, so the verify runs
        // before it.
        self.run_with_flash(session, |this, session| {
            HostSideFlasher::program(
                this,
                session,
                progress,
                restore_unwritten_bytes,
                enable_double_buffering,
                skip_erasing,
            )?;

            // The fills now hold the restored data or the erased value, so the full page must
            // match.
            if verify {
                let purpose = Purpose::Verify {
                    ignore_fills: false,
                };
                compare::verify(CompareChain::for_host(session, this, purpose), progress)?;
            }

            Ok(())
        })
    }
    fn verify(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        self.run_with_flash(session, |this, session| {
            // A vendor hook can need whole pages, such as SACI on CC23xx.
            let purpose = Purpose::Verify {
                ignore_fills: false,
            };
            compare::verify(CompareChain::for_host(session, this, purpose), progress)
        })
    }
    fn compute_init_sizes(&mut self, keep_unwritten_bytes: bool) -> (FlashLayout, u64, u64, u64) {
        // Host-side always sends raw pages and reads fill regions directly when requested.
        let mut phase_layout = FlashLayout::default();
        let mut fill_size = 0;
        let mut erase_size = 0;
        let mut program_size = 0;
        for region in &self.regions {
            let layout = region.flash_layout();
            phase_layout.merge_from(layout.clone());
            if keep_unwritten_bytes {
                fill_size += layout.fills().iter().map(|fill| fill.size()).sum::<u64>();
            }
            erase_size += layout.sectors().iter().map(|s| s.size()).sum::<u64>();
            program_size += layout.pages().iter().map(|p| p.size() as u64).sum::<u64>();
        }
        (phase_layout, fill_size, erase_size, program_size)
    }
    fn compute_verify_size(&mut self) -> u64 {
        self.regions
            .iter()
            .flat_map(|r| r.flash_layout().pages())
            .map(|p| p.size() as u64)
            .sum()
    }
    fn can_skip_sectors(&self) -> bool {
        HostSideFlasher::can_skip_sectors(self)
    }
    fn run_compare(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        purpose: Purpose,
    ) -> Result<Vec<Vec<CompareOutcome>>, FlashError> {
        self.run_with_flash(session, |this, session| {
            CompareChain::for_host(session, this, purpose).run(progress)
        })
    }
    fn layouts_mut(&mut self) -> Vec<&mut FlashLayout> {
        self.regions
            .iter_mut()
            .map(|region| region.data.layout_mut())
            .collect()
    }
    fn is_empty(&self) -> bool {
        self.regions
            .iter()
            .all(|region| region.flash_layout().is_empty())
    }
    fn take_effects(&mut self) -> TargetEffects {
        HostSideFlasher::take_effects(self)
    }
}

/// One way to download data to the target.
///
/// A method runs all its steps in one [`download`](Self::download) call, and decides its own
/// resets.
trait DownloadMethod {
    /// Returns `true` if this method writes flash that a chip erase cannot erase.
    fn blocks_chip_erase(&self, session: &Session) -> bool;

    /// Returns `true` if this method can only erase the whole chip.
    fn erases_chip_only(&self) -> bool;

    /// Returns `true` if this method skips the parts of the target that hold the data already.
    fn skips_unchanged(&self, options: &DownloadOptions) -> bool;

    /// Adds the progress bars of a download, and returns the flash layout, if any.
    fn add_progress_bars(&mut self, options: &mut DownloadOptions) -> Option<FlashLayout>;

    /// Adds the progress bar of a verify.
    fn add_verify_progress_bar(&mut self, progress: &mut FlashProgress<'_>);

    /// Ends the progress bar of a verify that does not run.
    fn skip_verify(&mut self, progress: &mut FlashProgress<'_>);

    /// Sets whether a chip erase covers the flash of this method, so it erases no sectors.
    fn set_chip_erased(&mut self, chip_erased: bool);

    /// Runs all steps of the download.
    ///
    /// If `chip_erase_pending` is `true`, a flash method runs the chip erase before its own steps.
    fn download(
        &mut self,
        session: &mut Session,
        options: &mut DownloadOptions,
        chip_erase_pending: &mut bool,
    ) -> Result<(), FlashError>;

    /// Returns [`FlashError::Verify`] if the target does not hold the data of this method.
    fn verify(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError>;

    /// Returns what the method did to the target since the last call.
    fn take_effects(&mut self) -> TargetEffects;
}

/// Downloads to flash through a [`FlasherOps`] implementation.
struct FlashDownload {
    flasher: Box<dyn FlasherOps>,
    /// The progress bars of the download, with their sizes before the compare.
    bars: Vec<(ProgressOperation, u64)>,
    /// A chip erase covers the flash of this method, so it erases no sectors.
    chip_erased: bool,
}

impl FlashDownload {
    fn new(flasher: Box<dyn FlasherOps>) -> Self {
        Self {
            flasher,
            bars: Vec::new(),
            chip_erased: false,
        }
    }

    /// Returns `true` if the download compares the flash with the image before the erase.
    fn compares(&self, options: &DownloadOptions) -> bool {
        options.preverify
            && !options.do_chip_erase
            && !options.skip_erase
            && self.flasher.can_skip_sectors()
    }

    /// Returns the progress bars of the download, with their sizes.
    fn bar_sizes(&mut self, options: &DownloadOptions) -> Vec<(ProgressOperation, u64)> {
        let (_, fill_size, erase_size, program_size) = self
            .flasher
            .compute_init_sizes(options.keep_unwritten_bytes);

        let mut bars = Vec::new();
        if options.keep_unwritten_bytes && fill_size > 0 {
            bars.push((ProgressOperation::Fill, fill_size));
        }
        if !self.chip_erased && !options.skip_erase {
            bars.push((ProgressOperation::Erase, erase_size));
        }
        bars.push((ProgressOperation::Program, program_size));
        if options.verify {
            bars.push((
                ProgressOperation::Verify,
                self.flasher.compute_verify_size(),
            ));
        }
        bars
    }

    /// Compares the flash with the image, and removes the sectors that need no change.
    fn compare_and_prune(
        &mut self,
        session: &mut Session,
        options: &mut DownloadOptions,
    ) -> Result<(), FlashError> {
        let purpose = Purpose::Prune {
            keep_unwritten_bytes: options.keep_unwritten_bytes,
        };
        let progress = &mut options.progress;

        progress.started(purpose.progress());
        let result = self.flasher.run_compare(session, progress, purpose);
        match result.is_ok() {
            true => progress.finished(purpose.progress()),
            false => progress.failed(purpose.progress()),
        }

        for (layout, outcomes) in self.flasher.layouts_mut().into_iter().zip(result?) {
            layout.prune(&outcomes);
        }

        Ok(())
    }

    /// Reports the pruned work as done, so that each bar ends full.
    ///
    /// A flasher with no work left finishes its bars, so that the next flasher uses the next bars.
    fn report_pruned(&mut self, options: &mut DownloadOptions) {
        let after = self.bar_sizes(options);
        let empty = self.flasher.is_empty();
        for &(operation, before) in &self.bars {
            let remaining = after
                .iter()
                .find(|(op, _)| *op == operation)
                .map_or(0, |(_, size)| *size);
            let pruned = before.saturating_sub(remaining);
            if pruned > 0 {
                options
                    .progress
                    .progressed(operation, pruned, Duration::ZERO);
            }
            if empty {
                options.progress.finished(operation);
            }
        }
    }
}

impl DownloadMethod for FlashDownload {
    fn blocks_chip_erase(&self, session: &Session) -> bool {
        !self.flasher.is_chip_erase_supported(session)
    }

    fn erases_chip_only(&self) -> bool {
        !self.flasher.can_skip_sectors()
    }

    fn skips_unchanged(&self, options: &DownloadOptions) -> bool {
        self.compares(options)
    }

    fn add_progress_bars(&mut self, options: &mut DownloadOptions) -> Option<FlashLayout> {
        if self.compares(options) {
            let size = self.flasher.compute_verify_size();
            options
                .progress
                .add_progress_bar(ProgressOperation::Compare, Some(size));
        }

        self.bars = self.bar_sizes(options);
        for &(operation, size) in &self.bars {
            options.progress.add_progress_bar(operation, Some(size));
        }

        let (phase_layout, ..) = self
            .flasher
            .compute_init_sizes(options.keep_unwritten_bytes);
        Some(phase_layout)
    }

    fn add_verify_progress_bar(&mut self, progress: &mut FlashProgress<'_>) {
        let program_size = self.flasher.compute_verify_size();
        progress.add_progress_bar(ProgressOperation::Verify, Some(program_size));
    }

    fn skip_verify(&mut self, progress: &mut FlashProgress<'_>) {
        progress.failed(ProgressOperation::Verify);
    }

    fn set_chip_erased(&mut self, chip_erased: bool) {
        self.chip_erased = chip_erased;
    }

    fn download(
        &mut self,
        session: &mut Session,
        options: &mut DownloadOptions,
        chip_erase_pending: &mut bool,
    ) -> Result<(), FlashError> {
        tracing::debug!(
            "Flashing ranges for algo: {}",
            self.flasher.algorithm_name()
        );

        if self.compares(options) {
            self.compare_and_prune(session, options)?;
            self.report_pruned(options);
            if self.flasher.is_empty() {
                return Ok(());
            }
        } else if options.preverify && !self.flasher.can_skip_sectors() {
            tracing::info!(
                "{}: no sector erase, flashing all sectors",
                self.flasher.algorithm_name()
            );
        }

        let flasher = &mut self.flasher;

        if *chip_erase_pending {
            tracing::debug!("    Doing chip erase...");
            flasher.run_erase_all(session, &mut options.progress)?;
            *chip_erase_pending = false;
        }
        if options.do_chip_erase && !self.chip_erased && !options.skip_erase {
            tracing::info!(
                "{}: the chip erase ran in an earlier algorithm, erasing the sectors this one writes",
                flasher.algorithm_name()
            );
        }

        let mut do_use_double_buffering = flasher.double_buffering_supported();
        if do_use_double_buffering && options.disable_double_buffering {
            tracing::info!(
                "Disabled double-buffering support for loader via passed option, though target supports it."
            );
            do_use_double_buffering = false;
        }

        // The fill sends its events only if it has a bar. Without a bar the flasher has no fills.
        let fill = self
            .bars
            .iter()
            .any(|(operation, _)| *operation == ProgressOperation::Fill);

        // Program the data.
        flasher.program(
            session,
            &mut options.progress,
            fill,
            do_use_double_buffering,
            options.skip_erase || self.chip_erased,
            options.verify,
        )
    }

    fn verify(
        &mut self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        tracing::debug!(
            "Verifying ranges for algo: {}",
            self.flasher.algorithm_name()
        );
        self.flasher.verify(session, progress)
    }

    fn take_effects(&mut self) -> TargetEffects {
        self.flasher.take_effects()
    }
}

/// Downloads the RAM data of a flash loader.
struct RamDownload<'a> {
    loader: &'a FlashLoader,
    /// What the RAM download did to the target since the last `take_effects`.
    effects: TargetEffects,
}

impl DownloadMethod for RamDownload<'_> {
    fn blocks_chip_erase(&self, _session: &Session) -> bool {
        false
    }

    fn erases_chip_only(&self) -> bool {
        false
    }

    fn skips_unchanged(&self, _options: &DownloadOptions) -> bool {
        true
    }

    fn add_progress_bars(&mut self, options: &mut DownloadOptions) -> Option<FlashLayout> {
        let ram_size: u64 = self
            .loader
            .memory_map
            .iter()
            .filter_map(MemoryRegion::as_ram_region)
            .flat_map(|region| self.loader.builder.data_in_range(&region.range))
            .map(|(_, data)| data.len() as u64)
            .sum();
        if ram_size > 0 {
            options
                .progress
                .add_progress_bar(ProgressOperation::Ram, Some(ram_size));
        }

        None
    }

    fn add_verify_progress_bar(&mut self, _progress: &mut FlashProgress<'_>) {}

    fn skip_verify(&mut self, _progress: &mut FlashProgress<'_>) {}

    fn set_chip_erased(&mut self, _chip_erased: bool) {}

    fn download(
        &mut self,
        session: &mut Session,
        options: &mut DownloadOptions,
        _chip_erase_pending: &mut bool,
    ) -> Result<(), FlashError> {
        self.loader
            .download_ram(session, options, &mut self.effects)
    }

    fn verify(
        &mut self,
        session: &mut Session,
        _progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        self.loader.verify_ram(session)
    }

    fn take_effects(&mut self) -> TargetEffects {
        std::mem::take(&mut self.effects)
    }
}

/// A trait representing a firmware image format.
///
/// This trait can create a new [ImageLoader], which can be used to load firmware images for flashing.
pub trait ImageFormat: Sync {
    /// The list of format names supported by this loader factory.
    fn formats(&self) -> &[&str];

    /// Create a new image loader.
    fn create_loader(&self, options: Option<Value>) -> Box<dyn ImageLoader>;
}

/// Helper trait for object safety.
pub trait ImageReader: Read + Seek {}

/// What an [`ImageLoader`] gets besides the image.
pub struct ImageContext<'a> {
    /// The session to the target that runs the image.
    pub session: &'a mut Session,
    /// The registry that the target comes from.
    pub registry: &'a Registry,
    /// The metadata of the image, parsed on first use.
    #[cfg(feature = "object")]
    metadata: OnceCell<Option<ElfMetadata>>,
}

impl<'a> ImageContext<'a> {
    /// Creates the context of one image.
    pub fn new(session: &'a mut Session, registry: &'a Registry) -> Self {
        Self {
            session,
            registry,
            #[cfg(feature = "object")]
            metadata: OnceCell::new(),
        }
    }

    /// Returns the metadata of the ELF image `elf`, or `None` if `elf` is not an ELF file.
    ///
    /// The context belongs to one image: the first call parses `elf`, and later calls return
    /// the same metadata.
    #[cfg(feature = "object")]
    pub fn metadata(&self, elf: &[u8]) -> Option<&ElfMetadata> {
        self.metadata
            .get_or_init(|| ElfMetadata::from_elf(elf).ok())
            .as_ref()
    }

    /// Fails if the ELF image `elf` is built for a different chip than the target.
    #[cfg(feature = "object")]
    pub fn check_image_chip(&self, elf: &[u8]) -> Result<(), FileDownloadError> {
        if let Some(chip) = self
            .metadata(elf)
            .and_then(|metadata| ImageChip::from_metadata(metadata, self.registry))
        {
            chip.check_target(self.session.target(), self.registry)?;
        }
        Ok(())
    }
}

/// Load and parse a firmware in a particular format, and add it to the flash loader.
///
/// Based on the image loader, probe-rs may apply certain transformations to the firmware.
pub trait ImageLoader {
    /// Loads the given image.
    fn load(
        &self,
        flash_loader: &mut FlashLoader,
        context: &mut ImageContext<'_>,
        file: &mut dyn ImageReader,
    ) -> Result<(), FileDownloadError>;
}

/// Helper function to turn format-specific errors into a [`FileDownloadError`].
pub fn into_format_error<E>(format: &str, error: E) -> FileDownloadError
where
    E: std::error::Error + Send + Sync + 'static,
{
    FileDownloadError::ImageFormatSpecific {
        format: format.to_string(),
        source: Box::new(error),
    }
}

impl<T> ImageReader for T where T: Read + Seek {}

/// A list of all known image formats.
static LOADERS: LazyLock<RwLock<Vec<&'static dyn ImageFormat>>> = LazyLock::new(|| {
    #[allow(unused_mut)]
    let mut image_formats: Vec<&'static dyn ImageFormat> = vec![];

    #[cfg(feature = "builtin-formats")]
    {
        image_formats.extend_from_slice(&[
            &ElfLoaderFactory,
            &BinLoaderFactory,
            &HexLoaderFactory,
            &Uf2LoaderFactory,
        ]);
    }

    RwLock::new(image_formats)
});

/// Returns an [image format][ImageFormat] by name.
///
/// # Arguments
///
/// * `format` - The name of the image format. An image format is recognised
///   by the names it returns from the [formats][ImageFormat::formats] method.
pub fn image_format(format: &str) -> Option<&'static dyn ImageFormat> {
    LOADERS
        .read()
        .iter()
        .find(|factory| factory.formats().contains(&format))
        .copied()
}

/// Registers an [image format][ImageFormat].
///
/// # Arguments
///
/// * `factory` - The image format factory.
pub(crate) fn register_image_format(factory: &'static dyn ImageFormat) {
    LOADERS.write().push(factory);
}

#[cfg(feature = "builtin-formats")]
mod builtin {
    use ihex::Record;
    use probe_rs_target::MemoryRange;
    use std::io::SeekFrom;
    use yaml_serde::Value;

    use object::{
        Endianness, Object, ObjectSection, elf::FileHeader32, elf::FileHeader64, elf::PT_LOAD,
        read::elf::ElfFile, read::elf::FileHeader, read::elf::ProgramHeader,
    };

    use crate::flashing::loader::{
        FlashLoader, ImageContext, ImageFormat, ImageLoader, ImageReader,
    };
    use crate::flashing::{BinOptions, ElfOptions, FileDownloadError};

    pub(super) struct ElfLoaderFactory;
    pub(super) struct BinLoaderFactory;
    pub(super) struct HexLoaderFactory;
    pub(super) struct Uf2LoaderFactory;

    impl ImageFormat for ElfLoaderFactory {
        fn formats(&self) -> &[&str] {
            &["elf"]
        }

        fn create_loader(&self, options: Option<Value>) -> Box<dyn ImageLoader> {
            let options = options
                .and_then(|value| yaml_serde::from_value(value).ok())
                .unwrap_or_default();
            Box::new(ElfLoader(options))
        }
    }
    impl ImageFormat for BinLoaderFactory {
        fn formats(&self) -> &[&str] {
            &["bin", "binary"]
        }

        fn create_loader(&self, options: Option<Value>) -> Box<dyn ImageLoader> {
            let options = options
                .and_then(|value| yaml_serde::from_value(value).ok())
                .unwrap_or_default();
            Box::new(BinLoader(options))
        }
    }
    impl ImageFormat for HexLoaderFactory {
        fn formats(&self) -> &[&str] {
            &["hex", "ihex", "intelhex"]
        }

        fn create_loader(&self, _options: Option<Value>) -> Box<dyn ImageLoader> {
            Box::new(HexLoader)
        }
    }
    impl ImageFormat for Uf2LoaderFactory {
        fn formats(&self) -> &[&str] {
            &["uf2"]
        }

        fn create_loader(&self, _options: Option<Value>) -> Box<dyn ImageLoader> {
            Box::new(Uf2Loader)
        }
    }

    impl ImageLoader for Box<dyn ImageLoader> {
        fn load(
            &self,
            flash_loader: &mut FlashLoader,
            context: &mut ImageContext<'_>,
            file: &mut dyn ImageReader,
        ) -> Result<(), FileDownloadError> {
            self.as_ref().load(flash_loader, context, file)
        }
    }

    /// Reads the data from the binary file and adds it to the loader without splitting it into flash instructions yet.
    pub struct BinLoader(pub BinOptions);

    impl ImageLoader for BinLoader {
        fn load(
            &self,
            flash_loader: &mut FlashLoader,
            _context: &mut ImageContext<'_>,
            file: &mut dyn ImageReader,
        ) -> Result<(), FileDownloadError> {
            // Skip the specified bytes.
            file.seek(SeekFrom::Start(u64::from(self.0.skip)))?;

            let mut buf = Vec::new();
            file.read_to_end(&mut buf)?;

            flash_loader.add_data(
                // If no base address is specified use the start of the boot memory.
                // TODO: Implement this as soon as we know targets.
                self.0.base_address.unwrap_or_default(),
                &buf,
            )?;

            Ok(())
        }
    }

    /// Prepares the data sections that have to be loaded into flash from an ELF file.
    /// This will validate the ELF file and transform all its data into sections but no flash loader commands yet.
    pub struct ElfLoader(pub ElfOptions);

    impl ImageLoader for ElfLoader {
        fn load(
            &self,
            flash_loader: &mut FlashLoader,
            context: &mut ImageContext<'_>,
            file: &mut dyn ImageReader,
        ) -> Result<(), FileDownloadError> {
            let mut elf_buffer = Vec::new();
            file.read_to_end(&mut elf_buffer)?;

            context.check_image_chip(&elf_buffer)?;

            let extracted_data = extract_from_elf(&elf_buffer, &self.0)?;

            flash_loader.written_skipped_sections = extracted_data
                .iter()
                .flat_map(|data| data.written_skipped.iter().cloned())
                .collect();

            if extracted_data.is_empty() {
                tracing::warn!("No loadable segments were found in the ELF file.");
                return Err(FileDownloadError::NoLoadableSegments);
            }

            tracing::info!("Found {} loadable sections:", extracted_data.len());

            for section in &extracted_data {
                tracing::info!(
                    "    {:?} at {:#010X} ({} byte{})",
                    &section.section_names,
                    section.address,
                    section.data.len(),
                    if section.data.len() == 1 { "" } else { "s" }
                );
            }

            for data in extracted_data {
                flash_loader.add_data(data.address, data.data)?;
            }

            // get the vector_table_addr, it will be used to prepare boot.
            // RAM boot is only implemented for ARM.
            if context.session.target().architecture() == probe_rs_target::Architecture::Arm
                && let Some(address) = crate::flashing::vector_table::find_in_elf(
                    &elf_buffer,
                    flash_loader.flash_builder(),
                )
            {
                flash_loader.set_vector_table_addr(address);
            }

            Ok(())
        }
    }

    pub(super) fn extract_from_elf<'a>(
        elf_data: &'a [u8],
        options: &ElfOptions,
    ) -> Result<Vec<ExtractedFlashData<'a>>, FileDownloadError> {
        let file_kind = object::FileKind::parse(elf_data)?;

        match file_kind {
            object::FileKind::Elf32 => {
                let elf_header = FileHeader32::<Endianness>::parse(elf_data)?;
                let binary =
                    object::read::elf::ElfFile::<FileHeader32<Endianness>>::parse(elf_data)?;
                extract_from_elf_inner(elf_header, binary, elf_data, options)
            }
            object::FileKind::Elf64 => {
                let elf_header = FileHeader64::<Endianness>::parse(elf_data)?;
                let binary =
                    object::read::elf::ElfFile::<FileHeader64<Endianness>>::parse(elf_data)?;
                extract_from_elf_inner(elf_header, binary, elf_data, options)
            }
            _ => Err(FileDownloadError::Object("Unsupported file type")),
        }
    }

    fn extract_from_elf_inner<'data, T: FileHeader>(
        elf_header: &T,
        binary: ElfFile<'_, T>,
        elf_data: &'data [u8],
        options: &ElfOptions,
    ) -> Result<Vec<ExtractedFlashData<'data>>, FileDownloadError> {
        let endian = elf_header.endian()?;

        let mut extracted_data = Vec::new();
        for segment in elf_header.program_headers(elf_header.endian()?, elf_data)? {
            // Get the physical address of the segment. The data will be programmed to that location.
            let p_paddr: u64 = segment.p_paddr(endian).into();

            let p_vaddr: u64 = segment.p_vaddr(endian).into();

            let flags = segment.p_flags(endian);

            let segment_data = segment.data(endian, elf_data).map_err(|_| {
                FileDownloadError::Object("Failed to access data for an ELF segment.")
            })?;

            let mut elf_section = Vec::new();
            let mut skipped = Vec::new();

            if !segment_data.is_empty() && segment.p_type(endian) == PT_LOAD {
                tracing::info!(
                    "Found loadable segment, physical address: {:#010x}, virtual address: {:#010x}, flags: {:#x}",
                    p_paddr,
                    p_vaddr,
                    flags
                );

                let (segment_offset, segment_filesize) = segment.file_range(endian);

                let sector = segment_offset..segment_offset + segment_filesize;

                for section in binary.sections() {
                    let (section_offset, section_filesize) = match section.file_range() {
                        Some(range) => range,
                        None => continue,
                    };

                    if sector.contains_range(&(section_offset..section_offset + section_filesize)) {
                        let name = section.name()?;
                        if options.skip_sections.iter().any(|skip| skip == name) {
                            tracing::info!("Skipping section: {:?}", name);
                            skipped.push(name.to_owned());
                            continue;
                        }
                        tracing::info!("Matching section: {:?}", name);

                        #[cfg(feature = "hexdump")]
                        for line in hexdump::hexdump_iter(section.data()?) {
                            tracing::trace!("{}", line);
                        }

                        for (offset, relocation) in section.relocations() {
                            tracing::info!(
                                "Relocation: offset={}, relocation={:?}",
                                offset,
                                relocation
                            );
                        }

                        elf_section.push(name.to_owned());
                    }
                }

                if elf_section.is_empty() {
                    tracing::info!("Not adding segment, no matching sections found.");
                } else {
                    if !skipped.is_empty() {
                        tracing::warn!(
                            "Skipped sections {:?} share a segment with {:?}, so they are written too",
                            skipped,
                            elf_section
                        );
                    }
                    let section_data =
                        &elf_data[segment_offset as usize..][..segment_filesize as usize];

                    extracted_data.push(ExtractedFlashData {
                        section_names: elf_section,
                        written_skipped: skipped,
                        address: p_paddr,
                        data: section_data,
                    });
                }
            }
        }

        Ok(extracted_data)
    }

    /// Flash data which was extracted from an ELF file.
    pub(super) struct ExtractedFlashData<'data> {
        pub(super) section_names: Vec<String>,
        /// The sections `skip_sections` named that are written with this segment.
        pub(super) written_skipped: Vec<String>,
        pub(super) address: u64,
        pub(super) data: &'data [u8],
    }

    impl std::fmt::Debug for ExtractedFlashData<'_> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            let mut helper = f.debug_struct("ExtractedFlashData");

            helper
                .field("name", &self.section_names)
                .field("address", &self.address);

            if self.data.len() > 10 {
                helper
                    .field("data", &format!("[..] ({} bytes)", self.data.len()))
                    .finish()
            } else {
                helper.field("data", &self.data).finish()
            }
        }
    }

    /// Reads the HEX data segments and adds them as loadable data blocks to the loader.
    /// This does not create any flash loader instructions yet.
    pub struct HexLoader;

    impl ImageLoader for HexLoader {
        fn load(
            &self,
            flash_loader: &mut FlashLoader,
            _context: &mut ImageContext<'_>,
            file: &mut dyn ImageReader,
        ) -> Result<(), FileDownloadError> {
            let mut base_address = 0;

            let mut data = String::new();
            file.read_to_string(&mut data)?;

            for record in ihex::Reader::new(&data) {
                match record? {
                    Record::Data { offset, value } => {
                        let offset = base_address + offset as u64;
                        flash_loader.add_data(offset, &value)?;
                    }
                    Record::ExtendedSegmentAddress(address) => {
                        base_address = (address as u64) * 16;
                    }
                    Record::ExtendedLinearAddress(address) => {
                        base_address = (address as u64) << 16;
                    }

                    Record::EndOfFile
                    | Record::StartSegmentAddress { .. }
                    | Record::StartLinearAddress(_) => {}
                }
            }
            Ok(())
        }
    }

    /// Prepares the data sections that have to be loaded into flash from an UF2 file.
    /// This will validate the UF2 file and transform all its data into sections but no flash loader commands yet.
    pub struct Uf2Loader;

    impl ImageLoader for Uf2Loader {
        fn load(
            &self,
            flash_loader: &mut FlashLoader,
            _context: &mut ImageContext<'_>,
            file: &mut dyn ImageReader,
        ) -> Result<(), FileDownloadError> {
            let mut uf2_buffer = Vec::new();
            file.read_to_end(&mut uf2_buffer)?;

            let (converted, family_to_target) = uf2_decode::convert_from_uf2(&uf2_buffer).unwrap();
            let target_addresses = family_to_target.values();
            let num_sections = family_to_target.len();

            if let Some(target_address) = target_addresses.min() {
                tracing::info!("Found {} loadable sections:", num_sections);
                if num_sections > 1 {
                    tracing::warn!("More than 1 section found in UF2 file.  Using first section.");
                }
                flash_loader.add_data(*target_address, &converted)?;

                Ok(())
            } else {
                tracing::warn!("No loadable segments were found in the UF2 file.");
                Err(FileDownloadError::NoLoadableSegments)
            }
        }
    }
}

#[cfg(feature = "builtin-formats")]
pub use builtin::*;

/// Current boot information
#[derive(Clone, Debug, Default)]
pub enum BootInfo {
    /// Loaded executable has a vector table in RAM
    FromRam {
        /// Address of the vector table in memory
        vector_table_addr: u64,
        /// All cores that should be reset and halted before any RAM access
        cores_to_reset: Vec<String>,
    },
    /// Executable is either not loaded yet or will be booted conventionally (from flash etc.)
    #[default]
    Other,
}

/// `FlashLoader` is a struct which manages the flashing of any chunks of data onto any sections of flash.
///
/// Use [add_data()](FlashLoader::add_data) to add a chunk of data.
/// Once you are done adding all your data, use `commit()` to flash the data.
/// The flash loader will make sure to select the appropriate flash region for the right data chunks.
/// Region crossing data chunks are allowed as long as the regions are contiguous.
pub struct FlashLoader {
    memory_map: Vec<MemoryRegion>,
    builder: FlashBuilder,

    /// Source of the flash description,
    /// used for diagnostics.
    source: TargetDescriptionSource,
    /// Relevant for manually configured RAM booted executables, available only if given loader supports it
    vector_table_addr: Option<u64>,

    read_flasher_rtt: bool,

    /// The skipped ELF sections the last image load still added.
    written_skipped_sections: Vec<String>,
}

impl FlashLoader {
    /// Create a new flash loader.
    pub fn new(memory_map: Vec<MemoryRegion>, source: TargetDescriptionSource) -> Self {
        Self {
            memory_map,
            builder: FlashBuilder::new(),
            source,
            vector_table_addr: None,
            read_flasher_rtt: false,
            written_skipped_sections: Vec::new(),
        }
    }

    /// The ELF sections that `skip_sections` named but that the last image load still
    /// added, because each shares a load segment with a section it did not name. A load
    /// segment is written whole. Filled for an image loaded through `ElfLoader`, and empty
    /// for other formats.
    pub fn written_skipped_sections(&self) -> &[String] {
        &self.written_skipped_sections
    }

    /// Retrieve the internal flash builder instance which also contains the raw memory regions to
    /// flash.
    pub fn flash_builder(&self) -> &FlashBuilder {
        &self.builder
    }

    /// Enable reading RTT output from the flasher.
    pub fn read_rtt_output(&mut self, read: bool) {
        self.read_flasher_rtt = read;
    }

    /// Vector table address, if available for this flash operation.
    pub fn vector_table_addr(&self) -> Option<u64> {
        self.vector_table_addr
    }

    /// Set the vector table address.
    pub fn set_vector_table_addr(&mut self, vector_table_addr: u64) {
        self.vector_table_addr = Some(vector_table_addr);
    }

    /// Retrieve available boot information
    pub fn boot_info(&self) -> BootInfo {
        let Some(vector_table_addr) = self.vector_table_addr else {
            return BootInfo::Other;
        };

        match Self::get_region_for_address(&self.memory_map, vector_table_addr) {
            Some(MemoryRegion::Ram(region)) => BootInfo::FromRam {
                vector_table_addr,
                cores_to_reset: region.cores.clone(),
            },
            _ => BootInfo::Other,
        }
    }

    /// Check the given address range is completely covered by the memory map,
    /// possibly by multiple memory regions.
    fn check_data_in_memory_map(&mut self, range: Range<u64>) -> Result<(), FlashError> {
        let mut address = range.start;
        while address < range.end {
            match Self::get_region_for_address(&self.memory_map, address) {
                Some(MemoryRegion::Nvm(region)) => address = region.range.end,
                Some(MemoryRegion::Ram(region)) => address = region.range.end,
                _ => {
                    return Err(FlashError::NoSuitableNvm {
                        range,
                        description_source: self.source.clone(),
                    });
                }
            }
        }
        Ok(())
    }

    /// Stages a chunk of data to be programmed.
    ///
    /// The chunk can cross flash boundaries as long as one flash region connects to another flash region.
    pub fn add_data(&mut self, address: u64, data: &[u8]) -> Result<(), FlashError> {
        tracing::trace!(
            "Adding data at address {:#010x} with size {} bytes",
            address,
            data.len()
        );

        // A chunk that runs past the end of the address space lies in no region.
        let end =
            address
                .checked_add(data.len() as u64)
                .ok_or_else(|| FlashError::NoSuitableNvm {
                    range: address..u64::MAX,
                    description_source: self.source.clone(),
                })?;
        self.check_data_in_memory_map(address..end)?;
        self.builder.add_data(address, data)
    }

    pub(super) fn get_region_for_address(
        memory_map: &[MemoryRegion],
        address: u64,
    ) -> Option<&MemoryRegion> {
        memory_map.iter().find(|region| region.contains(address))
    }

    /// Returns whether an address will be flashed with data
    pub fn has_data_for_address(&self, address: u64) -> bool {
        self.builder.has_data_in_range(&(address..address + 1))
    }

    /// Reads the image according to the file format and adds it to the loader.
    pub fn load_image<T: Read + Seek>(
        &mut self,
        context: &mut ImageContext<'_>,
        file: &mut T,
        format: impl ImageLoader,
        image_instruction_set: Option<InstructionSet>,
    ) -> Result<(), FileDownloadError> {
        self.written_skipped_sections.clear();
        let session = &mut *context.session;
        if let Some(instr_set) = image_instruction_set {
            let mut target_archs = Vec::with_capacity(session.list_cores().len());

            // Get a unique list of core architectures
            for (core, _) in session.list_cores() {
                match session.core(core) {
                    Ok(mut core) => {
                        if let Ok(set) = core.instruction_set()
                            && !target_archs.contains(&set)
                        {
                            target_archs.push(set);
                        }
                    }
                    Err(crate::Error::CoreDisabled(_)) => continue,
                    Err(error) => return Err(FileDownloadError::Other(error)),
                }
            }

            // Is the image compatible with any of the cores?
            if !target_archs
                .iter()
                .any(|target| target.is_compatible(instr_set))
            {
                return Err(FileDownloadError::IncompatibleImage {
                    target: target_archs,
                    image: instr_set,
                });
            }
        }

        format.load(self, context, file)
    }

    /// Verifies data on the device.
    pub fn verify(
        &self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> Result<(), FlashError> {
        self.verify_with(session, progress, false, &mut TargetEffects::default())
    }

    /// Verifies data on the device, and returns what the verify did to the target.
    pub fn verify_reporting(
        &self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
    ) -> (Result<(), FlashError>, TargetEffects) {
        let mut effects = TargetEffects::default();
        let result = self.verify_with(session, progress, false, &mut effects);
        (result, effects)
    }

    /// Verifies data on the device, with `preserve_prepared_target_clock` as in
    /// [`DownloadOptions`].
    fn verify_with(
        &self,
        session: &mut Session,
        progress: &mut FlashProgress<'_>,
        preserve_prepared_target_clock: bool,
        effects: &mut TargetEffects,
    ) -> Result<(), FlashError> {
        let (mut plan, _) =
            self.prepare_plan(session, false, &[], false, preserve_prepared_target_clock)?;

        for method in plan.iter_mut() {
            method.add_verify_progress_bar(progress);
        }

        let mut plan = plan.into_iter();
        while let Some(mut method) = plan.next() {
            let result = method.verify(session, progress);
            effects.join(method.take_effects());
            if let Err(error) = result {
                // Each Verify bar needs an end, or a later Verify bar takes its events.
                for mut method in plan {
                    method.skip_verify(progress);
                }
                return Err(error);
            }
        }

        Ok(())
    }

    /// Writes all the stored data chunks to flash.
    ///
    /// Requires a session with an attached target that has a known flash algorithm.
    pub fn commit(
        &self,
        session: &mut Session,
        options: DownloadOptions,
    ) -> Result<(), FlashError> {
        self.commit_with(session, options, &mut TargetEffects::default())
    }

    /// Writes all the stored data chunks to flash, and returns what the download did to the
    /// target.
    pub fn commit_reporting(
        &self,
        session: &mut Session,
        options: DownloadOptions,
    ) -> (Result<(), FlashError>, TargetEffects) {
        let mut effects = TargetEffects::default();
        let result = self.commit_with(session, options, &mut effects);
        (result, effects)
    }

    fn commit_with(
        &self,
        session: &mut Session,
        mut options: DownloadOptions,
        effects: &mut TargetEffects,
    ) -> Result<(), FlashError> {
        tracing::debug!("Committing FlashLoader!");
        let (mut plan, host_plan) = self.prepare_plan(
            session,
            options.keep_unwritten_bytes,
            &options.preferred_algos,
            options.do_chip_erase,
            options.preserve_prepared_target_clock,
        )?;

        if options.dry_run {
            tracing::info!("Skipping programming, dry run!");

            options.progress.failed_filling();
            options.progress.failed_erasing();
            options.progress.failed_programming();

            return Ok(());
        }

        // A method that cannot skip single sectors writes all its data. Skip the download if the
        // target holds the full image already.
        if options.preverify && !plan.iter().all(|method| method.skips_unchanged(&options)) {
            match self.verify_with(
                session,
                &mut options.progress,
                options.preserve_prepared_target_clock,
                effects,
            ) {
                Ok(()) => {
                    tracing::info!("The target holds the image already, skipping the download");
                    return Ok(());
                }
                Err(FlashError::Verify) => {}
                Err(error) => return Err(error),
            }
        }

        let one_erase = host_plan || session.has_sequence_erase_all();
        Self::initialize(&mut plan, session, &mut options, one_erase);

        if !options.preverify {
            tracing::debug!("No preverify: no compare, flashing all sectors");
        } else if options.do_chip_erase {
            tracing::info!("Chip erase: no compare, flashing all sectors");
        } else if options.skip_erase {
            tracing::info!("Erase skipped: no compare, programming all pages");
        }

        let mut chip_erase_pending = options.do_chip_erase;
        for mut method in plan {
            let result = method.download(session, &mut options, &mut chip_erase_pending);
            effects.join(method.take_effects());
            result?;
        }

        Ok(())
    }

    /// Writes the RAM data, and verifies it if `options.verify` is set.
    fn download_ram(
        &self,
        session: &mut Session,
        options: &mut DownloadOptions,
        effects: &mut TargetEffects,
    ) -> Result<(), FlashError> {
        tracing::debug!("Committing RAM!");

        if let BootInfo::FromRam { cores_to_reset, .. } = self.boot_info() {
            // If we are booting from RAM, it might be important to reset and halt before the RAM
            // image is written below, to guarantee a clear state. Normally, flash algorithm
            // loader performs reset and halt - does not happen here. Some targets are expected to
            // already be reset by other tooling before RAM flashing runs, in which case the
            // target description disables this reset and the core is only halted.
            let skip_reset_on_ram_boot = session.target().skip_reset_on_ram_boot;
            for (core_to_reset_index, _) in session
                .target()
                .cores
                .clone()
                .iter()
                .enumerate()
                .filter(|(_, c)| cores_to_reset.contains(&c.name))
            {
                let mut core = session
                    .core(core_to_reset_index)
                    .map_err(FlashError::Core)?;
                if skip_reset_on_ram_boot {
                    tracing::debug!(" -- action: vector table in RAM, assuming RAM boot, halting");
                    core.halt(Duration::from_millis(500))
                        .map_err(FlashError::Core)?;
                } else {
                    tracing::debug!(
                        " -- action: vector table in RAM, assuming RAM boot, resetting and halting"
                    );
                    let result = core.reset_and_halt(Duration::from_millis(500));
                    let core_effects = effects.core_mut(core_to_reset_index);
                    match result {
                        Ok(_) => core_effects.reset = true,
                        // The reset may have run before the halt failed
                        Err(_) => core_effects.unrecorded_reset_possible = true,
                    }
                    result.map_err(FlashError::Core)?;
                }
            }

            session.prepare_loading_to_ram().map_err(FlashError::Core)?;
        }

        let mut ram_write_result = Ok(());
        let mut ram_progress_start: Option<Instant> = None;

        'ram_regions: for region in self
            .memory_map
            .iter()
            .filter_map(MemoryRegion::as_ram_region)
        {
            let ranges_in_region: Vec<_> = self.builder.data_in_range(&region.range).collect();

            if ranges_in_region.is_empty() {
                continue;
            }

            let ram_progress_start = *ram_progress_start.get_or_insert_with(|| {
                options.progress.started(ProgressOperation::Ram);
                Instant::now()
            });

            tracing::debug!(
                "    region: {:#010X?} ({} bytes)",
                region.range,
                region.range.end - region.range.start
            );

            let region_core_index = session
                .target()
                .core_index_by_name(
                    region
                        .cores
                        .first()
                        .ok_or_else(|| FlashError::NoRamCoreAccess(region.clone()))?,
                )
                .unwrap();

            // Attach to memory and core.
            let mut core = session.core(region_core_index).map_err(FlashError::Core)?;

            // If this is a RAM only flash, the core might still be running. This can be
            // problematic if the instruction RAM is flashed while an application is running, so
            // the core is halted here in any case.
            if !core.core_halted().map_err(FlashError::Core)? {
                tracing::debug!(
                    "     -- action: core is not halted and RAM is being written, halting"
                );
                core.halt(Duration::from_millis(500))
                    .map_err(FlashError::Core)?;
            }

            for (address, data) in ranges_in_region {
                tracing::debug!(
                    "     -- writing: {:#010X}..{:#010X} ({} bytes)",
                    address,
                    address + data.len() as u64,
                    data.len()
                );

                match options.ram_chunk_size {
                    None => {
                        // No progress to report, so skip the chunking overhead and write in one go.
                        if let Err(error) = core.write(address, data) {
                            ram_write_result = Err(FlashError::Core(error));
                            break 'ram_regions;
                        }
                        options.progress.progressed(
                            ProgressOperation::Ram,
                            data.len() as u64,
                            ram_progress_start.elapsed(),
                        );
                        continue;
                    }
                    Some(chunk_size) => {
                        for (chunk_index, chunk) in data.chunks(chunk_size as usize).enumerate() {
                            let chunk_address = address + (chunk_index as u64 * chunk_size);

                            // Write data to memory.
                            if let Err(error) = core.write(chunk_address, chunk) {
                                ram_write_result = Err(FlashError::Core(error));
                                break 'ram_regions;
                            }
                            options.progress.progressed(
                                ProgressOperation::Ram,
                                chunk.len() as u64,
                                ram_progress_start.elapsed(),
                            );
                        }
                    }
                }
            }
        }

        if ram_progress_start.is_some() {
            match ram_write_result {
                Ok(()) => options.progress.finished(ProgressOperation::Ram),
                Err(_) => options.progress.failed(ProgressOperation::Ram),
            }
        }

        ram_write_result?;

        if options.verify {
            self.verify_ram(session)?;
        }

        Ok(())
    }

    /// Returns the methods of the download, and `true` for a host-sequence
    /// plan, whose flashers share one sequence and so one chip erase.
    fn prepare_plan(
        &self,
        session: &mut Session,
        restore_unwritten_bytes: bool,
        opt_preferred_algos: &[String],
        chip_erase: bool,
        preserve_prepared_target_clock: bool,
    ) -> Result<(Vec<Box<dyn DownloadMethod + '_>>, bool), FlashError> {
        tracing::debug!("Contents of builder:");
        for (&address, data) in &self.builder.data {
            tracing::debug!(
                "    data: {:#010X}..{:#010X} ({} bytes)",
                address,
                address + data.len() as u64,
                data.len()
            );
        }

        tracing::debug!("Flash algorithms:");
        for algorithm in &session.target().flash_algorithms {
            let Range { start, end } = algorithm.flash_properties.address_range;

            tracing::debug!(
                "    algo {}: {:#010X}..{:#010X} ({} bytes)",
                algorithm.name,
                start,
                end,
                end - start,
            );
        }

        // Iterate over all memory regions, and program their data.

        if self.memory_map != session.target().memory_map {
            tracing::warn!("Memory map of flash loader does not match memory map of target!");
        }

        let flash_sequence = match session.target().debug_sequence.debug_flash_sequence() {
            Some(sequence)
                if sequence
                    .flashes_download(session, self, chip_erase)
                    .map_err(FlashError::Core)? =>
            {
                Some(sequence)
            }
            _ => None,
        };

        let mut algos: Vec<Box<dyn FlasherOps>> = Vec::new();

        // Commit NVM first

        // Iterate all NvmRegions and group them by flash algorithm.
        // This avoids loading the same algorithm twice if it's used for two regions.
        //
        // This also ensures correct operation when chip erase is used. Only the first algorithm runs
        // a chip erase, which we assume erases all regions controlled by it. Each later algorithm
        // erases only the sectors it writes.
        tracing::debug!("Regions:");
        for region in self
            .memory_map
            .iter()
            .filter_map(MemoryRegion::as_nvm_region)
        {
            tracing::debug!(
                "    region: {:#010X?} ({} bytes)",
                region.range,
                region.range.end - region.range.start
            );

            // If we have no data in this region, ignore it.
            // This avoids uselessly initializing and deinitializing its flash algorithm.
            // We do not check for alias regions here, as we'll work with them if data explicitly
            // targets them.
            if !self.builder.has_data_in_range(&region.range) {
                tracing::debug!("     -- empty, ignoring!");
                continue;
            }

            let region = region.clone();

            let Some(core_name) = region.cores.first() else {
                return Err(FlashError::NoNvmCoreAccess(region));
            };

            let target = session.target();
            let core = target.core_index_by_name(core_name).unwrap();
            let algo = Self::get_flash_algorithm_for_region(
                &region,
                target,
                core_name,
                opt_preferred_algos,
            )?;

            // We don't usually have more than a handful of regions, linear search should be fine.
            tracing::debug!("     -- using algorithm: {}", algo.name);

            // Add region to existing flasher for this algorithm+core, or create a new one.
            if let Some(entry) = algos
                .iter_mut()
                .find(|f| f.algorithm_name() == algo.name && f.core_index() == core)
            {
                entry.add_region(region, &self.builder, restore_unwritten_bytes)?;
            } else {
                let mut flasher: Box<dyn FlasherOps> = if let Some(flash_sequence) = &flash_sequence
                {
                    Box::new(HostSideFlasher::new(
                        Arc::clone(flash_sequence),
                        core,
                        algo.clone(),
                    ))
                } else {
                    let mut f = Flasher::new(target, core, algo)?;
                    f.read_rtt_output(self.read_flasher_rtt);
                    f.preserve_prepared_target_clock = preserve_prepared_target_clock;
                    Box::new(f)
                };
                flasher.add_region(region, &self.builder, restore_unwritten_bytes)?;
                algos.push(flasher);
            }
        }

        let mut plan = algos
            .into_iter()
            .map(|flasher| Box::new(FlashDownload::new(flasher)) as Box<dyn DownloadMethod>)
            .collect::<Vec<_>>();

        // Commit RAM last, because NVM flashing overwrites RAM.
        plan.push(Box::new(RamDownload {
            loader: self,
            effects: TargetEffects::default(),
        }));

        Ok((plan, flash_sequence.is_some()))
    }

    /// Decides the chip erase and adds the progress bars.
    ///
    /// With a chip erase, the first flash method runs it. A later method
    /// erases the sectors it writes, unless `one_erase` says that one erase
    /// covers the whole chip.
    fn initialize(
        plan: &mut [Box<dyn DownloadMethod + '_>],
        session: &Session,
        options: &mut DownloadOptions,
        one_erase: bool,
    ) {
        // A method that can only erase the whole chip erases it once, for the whole download.
        if !options.do_chip_erase
            && !options.skip_erase
            && plan.iter().any(|method| method.erases_chip_only())
        {
            tracing::info!("No sector erase: the download starts with a chip erase");
            options.do_chip_erase = true;
        }

        for method in plan.iter() {
            // If a flash algo doesn't support erase all, disable chip erase.
            // TODO: we could sort by support but it's unlikely to make a difference.
            if options.do_chip_erase && method.blocks_chip_erase(session) {
                options.do_chip_erase = false;
                tracing::warn!(
                    "Chip erase was the selected method to erase the sectors but this chip does not support chip erases (yet)."
                );
                tracing::warn!("A manual sector erase will be performed.");
            }
        }

        if options.do_chip_erase {
            options
                .progress
                .add_progress_bar(ProgressOperation::Erase, None);
        }

        // The first method runs the chip erase, as flash comes before RAM
        for (index, method) in plan.iter_mut().enumerate() {
            method.set_chip_erased(options.do_chip_erase && (index == 0 || one_erase));
        }

        let phases = plan
            .iter_mut()
            .filter_map(|method| method.add_progress_bars(options))
            .collect();

        options.progress.initialized(phases);
    }

    fn verify_ram(&self, session: &mut Session) -> Result<(), FlashError> {
        tracing::debug!("Verifying RAM!");
        for (&address, data) in &self.builder.data {
            tracing::debug!(
                "    data: {:#010X}..{:#010X} ({} bytes)",
                address,
                address + data.len() as u64,
                data.len()
            );

            let associated_region = session.target().memory_region_by_address(address).unwrap();

            // The flash download verified the NVM regions before.
            if !associated_region.is_ram() {
                continue;
            }

            let core_name = associated_region.cores().first().unwrap();
            let core_index = session.target().core_index_by_name(core_name).unwrap();
            let mut core = session.core(core_index).map_err(FlashError::Core)?;

            let mut written_data = vec![0; data.len()];
            core.read(address, &mut written_data)
                .map_err(FlashError::Core)?;

            if data != &written_data {
                return Err(FlashError::Verify);
            }
        }

        Ok(())
    }

    /// Try to find a flash algorithm for the given NvmRegion.
    /// Errors when:
    /// - there's no algo for the region.
    /// - there's multiple default algos for the region.
    /// - there's multiple fitting algos but no default.
    pub fn get_flash_algorithm_for_region<'a>(
        region: &NvmRegion,
        target: &'a Target,
        core_name: &String,
        preferred_algos: &[String],
    ) -> Result<&'a RawFlashAlgorithm, FlashError> {
        let available = &target.flash_algorithms;
        tracing::debug!("Available algorithms:");
        for algorithm in available {
            tracing::debug!(
                "Algorithm: {} for {:?} @ 0x{:08x} - 0x{:08x}  default? {}",
                algorithm.name,
                algorithm.cores,
                algorithm.flash_properties.address_range.start,
                algorithm.flash_properties.address_range.end,
                algorithm.default
            );
        }
        let algorithms = target
            .flash_algorithms
            .iter()
            // filter for algorithms that contain address range
            .filter(|&fa| {
                fa.flash_properties
                    .address_range
                    .contains_range(&region.range)
                    && (fa.cores.is_empty() || fa.cores.contains(core_name))
            })
            .collect::<Vec<_>>();

        match algorithms.len() {
            0 => Err(FlashError::NoFlashLoaderAlgorithmAttached {
                range: region.range.clone(),
                name: target.name.clone(),
            }),
            1 => Ok(algorithms[0]),
            _ => {
                // filter for defaults
                let defaults = algorithms
                    .iter()
                    .filter(|&fa| fa.default)
                    .collect::<Vec<_>>();

                if !preferred_algos.is_empty() {
                    tracing::debug!("selecting preferred algorithm from: {:?}", preferred_algos);
                    let mut preferred_and_valid_algos = Vec::new();
                    // Check whether there are any preferred algorithms which are valid and which
                    // override the default algo(s).
                    for algo in algorithms.iter() {
                        if preferred_algos.iter().contains(&algo.name) {
                            preferred_and_valid_algos.push(algo);
                        }
                    }
                    if preferred_and_valid_algos.len() > 1 {
                        return Err(FlashError::MultiplePreferredAlgos {
                            region: region.clone(),
                        });
                    }
                    // Preferred algo overrides default.
                    if preferred_and_valid_algos.len() == 1 {
                        return Ok(preferred_and_valid_algos[0]);
                    }
                }

                match defaults.len() {
                    0 => Err(FlashError::MultipleFlashLoaderAlgorithmsNoDefault {
                        region: region.clone(),
                    }),
                    1 => Ok(defaults[0]),
                    _ => Err(FlashError::MultipleDefaultFlashLoaderAlgorithms {
                        region: region.clone(),
                    }),
                }
            }
        }
    }

    /// Return data chunks stored in the `FlashLoader` as pairs of address and bytes.
    pub fn data(&self) -> impl Iterator<Item = (u64, &[u8])> {
        self.builder
            .data
            .iter()
            .map(|(address, data)| (*address, data.as_slice()))
    }
}

// The ELF segments and sections a load reports, on small ELF files built here
#[cfg(all(test, feature = "builtin-targets", feature = "builtin-formats"))]
mod image_segment_tests {
    use super::{BinLoader, ElfLoader, FlashLoader, HexLoader, ImageContext};
    use crate::config::Registry;
    use crate::flashing::{BinOptions, ElfOptions};
    use crate::probe::Probe;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{Permissions, Session};
    use std::io::Cursor;

    const CHIP: &str = "nrf51822_xxAC";
    const EHDR: usize = 52;
    const PHDR: usize = 32;
    const SHDR: usize = 40;
    const PT_LOAD: u32 = 1;
    const SHT_PROGBITS: u32 = 1;
    const SHT_STRTAB: u32 = 3;
    const SHF_ALLOC_EXEC: u32 = 6;
    // Load segment n is placed at SEGMENT_BASE * (n + 1)
    const SEGMENT_BASE: u32 = 0x100;

    // A section: name, bytes, and the load segment that holds it (None: no segment)
    type Section<'a> = (&'a str, &'a [u8], Option<usize>);

    fn put(out: &mut Vec<u8>, words: &[u32]) {
        for word in words {
            out.extend_from_slice(&word.to_le_bytes());
        }
    }

    // Little-endian ELF32 for Arm; the sections of one segment must be listed together
    fn elf(sections: &[Section<'_>]) -> Vec<u8> {
        let segments = sections
            .iter()
            .filter_map(|s| s.2)
            .max()
            .map_or(0, |n| n + 1);
        let mut data = Vec::new();
        let mut offsets = Vec::new();
        let start = EHDR + PHDR * segments;
        for (_, bytes, _) in sections {
            offsets.push((start + data.len()) as u32);
            data.extend_from_slice(bytes);
        }
        let mut names = vec![0u8];
        let mut name_at = Vec::new();
        for (name, _, _) in sections.iter().chain([(".shstrtab", &[][..], None)].iter()) {
            name_at.push(names.len() as u32);
            names.extend_from_slice(name.as_bytes());
            names.push(0);
        }
        let names_offset = (start + data.len()) as u32;
        let mut shoff = start + data.len() + names.len();
        shoff += (4 - shoff % 4) % 4;
        let shnum = sections.len() + 2;

        let mut out = vec![0x7f, b'E', b'L', b'F', 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        out.extend_from_slice(&2u16.to_le_bytes()); // ET_EXEC
        out.extend_from_slice(&40u16.to_le_bytes()); // EM_ARM
        put(&mut out, &[1, 0, EHDR as u32, shoff as u32, 0x0500_0000]);
        for half in [EHDR, PHDR, segments, SHDR, shnum, shnum - 1] {
            out.extend_from_slice(&(half as u16).to_le_bytes());
        }
        for segment in 0..segments {
            let held: Vec<usize> = (0..sections.len())
                .filter(|&i| sections[i].2 == Some(segment))
                .collect();
            let first = offsets[held[0]];
            let last = held[held.len() - 1];
            let size = offsets[last] + sections[last].1.len() as u32 - first;
            let address = SEGMENT_BASE * (segment as u32 + 1);
            put(
                &mut out,
                &[PT_LOAD, first, address, address, size, size, 5, 4],
            );
        }
        out.extend_from_slice(&data);
        out.extend_from_slice(&names);
        out.resize(shoff, 0);
        out.extend_from_slice(&[0; SHDR]);
        for (i, (_, bytes, segment)) in sections.iter().enumerate() {
            let address = segment.map_or(0, |n| SEGMENT_BASE * (n as u32 + 1));
            let len = bytes.len() as u32;
            put(
                &mut out,
                &[
                    name_at[i],
                    SHT_PROGBITS,
                    SHF_ALLOC_EXEC,
                    address,
                    offsets[i],
                    len,
                    0,
                    0,
                    1,
                    0,
                ],
            );
        }
        let names_len = names.len() as u32;
        put(
            &mut out,
            &[
                name_at[sections.len()],
                SHT_STRTAB,
                0,
                0,
                names_offset,
                names_len,
                0,
                0,
                1,
                0,
            ],
        );
        out
    }

    fn session() -> Session {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe")
    }

    fn load_elf(loader: &mut FlashLoader, session: &mut Session, file: &[u8], skip: &[&str]) {
        let registry = Registry::from_builtin_families();
        let mut context = ImageContext::new(session, &registry);
        let options = ElfOptions {
            skip_sections: skip.iter().map(|s| s.to_string()).collect(),
        };
        loader
            .load_image(
                &mut context,
                &mut Cursor::new(file),
                ElfLoader(options),
                None,
            )
            .expect("load the ELF");
    }

    // The bytes the loader holds at address..address + len, or None if it holds none there
    fn held(loader: &FlashLoader, address: u32, len: usize) -> Option<Vec<u8>> {
        let range = u64::from(address)..u64::from(address) + len as u64;
        if !loader.flash_builder().has_data_in_range(&range) {
            return None;
        }
        loader.flash_builder().data.get(&range.start).cloned()
    }

    const A: &[u8] = &[0xA1, 0xA2, 0xA3, 0xA4];
    const B: &[u8] = &[0xB1, 0xB2, 0xB3, 0xB4];
    const C: &[u8] = &[0xC1, 0xC2, 0xC3, 0xC4];

    #[test]
    fn a_skipped_section_sharing_a_segment_is_listed_and_the_segment_still_written() {
        let file = elf(&[(".a", A, Some(0)), (".b", B, Some(0))]);
        let mut session = session();
        let mut skipped = session.target().flash_loader();
        load_elf(&mut skipped, &mut session, &file, &[".b"]);
        assert_eq!(skipped.written_skipped_sections(), [".b"]);
        let mut plain = session.target().flash_loader();
        load_elf(&mut plain, &mut session, &file, &[]);
        assert!(plain.written_skipped_sections().is_empty());
        let written = held(&skipped, SEGMENT_BASE, 8);
        assert_eq!(
            written,
            Some([A, B].concat()),
            "the whole segment is written"
        );
        assert_eq!(
            written,
            held(&plain, SEGMENT_BASE, 8),
            "the same bytes as with no skip"
        );
    }

    #[test]
    fn a_segment_whose_sections_were_all_skipped_adds_no_data_and_is_not_listed() {
        let file = elf(&[(".a", A, Some(0)), (".b", B, Some(1))]);
        let mut session = session();
        let mut loader = session.target().flash_loader();
        load_elf(&mut loader, &mut session, &file, &[".b"]);
        assert!(loader.written_skipped_sections().is_empty());
        assert_eq!(held(&loader, SEGMENT_BASE * 2, 4), None);
        assert!(held(&loader, SEGMENT_BASE, 4).is_some());
    }

    #[test]
    fn a_section_in_no_load_segment_is_in_no_list() {
        let file = elf(&[(".a", A, Some(0)), (".c", C, None)]);
        let mut session = session();
        let mut loader = session.target().flash_loader();
        load_elf(&mut loader, &mut session, &file, &[".c"]);
        assert!(loader.written_skipped_sections().is_empty());
    }

    #[test]
    fn a_later_bin_or_hex_load_lists_no_written_skipped_section() {
        let file = elf(&[(".a", A, Some(0)), (".b", B, Some(0))]);
        let hex = ":0400000001020304F2\n:00000001FF\n";
        let mut session = session();
        let registry = Registry::from_builtin_families();
        for later in ["bin", "hex"] {
            let mut loader = session.target().flash_loader();
            load_elf(&mut loader, &mut session, &file, &[".b"]);
            assert_eq!(loader.written_skipped_sections(), [".b"]);
            let mut context = ImageContext::new(&mut session, &registry);
            match later {
                "bin" => loader.load_image(
                    &mut context,
                    &mut Cursor::new(&[1u8, 2, 3, 4][..]),
                    BinLoader(BinOptions {
                        base_address: Some(0x1000),
                        skip: 0,
                    }),
                    None,
                ),
                _ => loader.load_image(
                    &mut context,
                    &mut Cursor::new(hex.as_bytes()),
                    HexLoader,
                    None,
                ),
            }
            .expect("load the later image");
            assert!(
                loader.written_skipped_sections().is_empty(),
                "after a {later} load"
            );
        }
    }

    #[test]
    fn a_bin_or_hex_load_alone_lists_no_written_skipped_section() {
        let mut session = session();
        let registry = Registry::from_builtin_families();
        let mut loader = session.target().flash_loader();
        let mut context = ImageContext::new(&mut session, &registry);
        loader
            .load_image(
                &mut context,
                &mut Cursor::new(":0400000001020304F2\n:00000001FF\n".as_bytes()),
                HexLoader,
                None,
            )
            .expect("load hex");
        assert!(loader.written_skipped_sections().is_empty());
    }
}

// Reset before a RAM-boot image is written, on the fake session
#[cfg(all(test, feature = "builtin-targets"))]
mod ram_boot_tests {
    use crate::config::MemoryRegion;
    use crate::flashing::{DownloadOptions, FlashError, TargetEffects};
    use crate::probe::Probe;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{Permissions, Session, Target};

    const CHIP: &str = "nrf51822_xxAC";
    const IMAGE: [u8; 8] = [0x11; 8];

    fn attach(target: impl Into<crate::config::TargetSelector>) -> Session {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        attach_probe(probe, target)
    }

    fn attach_probe(probe: FakeProbe, target: impl Into<crate::config::TargetSelector>) -> Session {
        Probe::from_specific_probe(Box::new(probe))
            .attach(target, Permissions::default())
            .expect("attach fake probe")
    }

    fn target(skip_reset_on_ram_boot: bool) -> Target {
        let mut target = attach(CHIP).target().clone();
        target.skip_reset_on_ram_boot = skip_reset_on_ram_boot;
        target
    }

    // A RAM-boot image at the start of the first RAM region its cores can boot from
    fn ram_boot_commit(
        skip_reset_on_ram_boot: bool,
    ) -> (Result<(), FlashError>, TargetEffects, Vec<String>) {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        ram_boot_commit_on(probe, skip_reset_on_ram_boot)
    }

    fn ram_boot_commit_on(
        probe: FakeProbe,
        skip_reset_on_ram_boot: bool,
    ) -> (Result<(), FlashError>, TargetEffects, Vec<String>) {
        let mut session = attach_probe(probe, target(skip_reset_on_ram_boot));
        let ram = session
            .target()
            .memory_map
            .iter()
            .find_map(|region| match region {
                MemoryRegion::Ram(ram) if !ram.cores.is_empty() => Some(ram.clone()),
                _ => None,
            })
            .expect("a RAM region with cores");
        let mut loader = session.target().flash_loader();
        loader.add_data(ram.range.start, &IMAGE).unwrap();
        loader.set_vector_table_addr(ram.range.start);
        let (result, effects) = loader.commit_reporting(&mut session, DownloadOptions::default());
        (result, effects, ram.cores)
    }

    fn reset_cores(effects: &TargetEffects) -> Vec<usize> {
        effects
            .cores
            .iter()
            .filter(|e| e.reset)
            .map(|e| e.core)
            .collect()
    }

    // The fake core does not finish a reset and halt, so no reset returned Ok
    #[test]
    fn a_ram_boot_image_whose_reset_fails_reports_a_possible_reset_of_each_core_of_its_region() {
        let (_, effects, cores) = ram_boot_commit(false);
        let session = attach(CHIP);
        let wanted: Vec<usize> = session
            .target()
            .cores
            .iter()
            .enumerate()
            .filter(|(_, core)| cores.contains(&core.name))
            .map(|(index, _)| index)
            .collect();
        assert!(!wanted.is_empty());
        assert!(reset_cores(&effects).is_empty(), "{effects:?}");
        let possible: Vec<usize> = effects
            .cores
            .iter()
            .filter(|e| e.unrecorded_reset_possible)
            .map(|e| e.core)
            .collect();
        assert_eq!(possible, wanted);
        assert!(
            effects.cores.iter().all(|e| wanted.contains(&e.core)),
            "an entry for a core outside the region: {effects:?}"
        );
    }

    // This fake core halts on a reset when vector catch is set
    #[test]
    fn a_ram_boot_image_whose_reset_works_reports_the_reset_of_each_core_of_its_region() {
        let (probe, _, _) = FakeProbe::with_mocked_core_running_routines();
        let (result, effects, cores) = ram_boot_commit_on(probe, false);
        let session = attach(CHIP);
        let wanted: Vec<usize> = session
            .target()
            .cores
            .iter()
            .enumerate()
            .filter(|(_, core)| cores.contains(&core.name))
            .map(|(index, _)| index)
            .collect();
        assert!(!wanted.is_empty());
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(reset_cores(&effects), wanted, "{effects:?}");
        assert!(
            effects.cores.iter().all(|e| !e.unrecorded_reset_possible),
            "{effects:?}"
        );
    }

    #[test]
    fn a_ram_boot_image_that_skips_the_reset_reports_none() {
        let (result, effects, _) = ram_boot_commit(true);
        // The halt works on the fake core, so the write after it is reached
        assert!(result.is_ok(), "{result:?}");
        assert!(reset_cores(&effects).is_empty(), "{effects:?}");
    }
}

#[cfg(all(test, feature = "builtin-targets"))]
mod forget_load_tests {
    use super::{FlashError, FlashProgress, Flasher};
    use crate::probe::Probe;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{Permissions, Session};
    use std::time::Duration;

    const CHIP: &str = "nrf51822_xxAC";
    const CORE: usize = 0;

    // A flasher whose algorithm counts as loaded, on a halted fake core
    fn loaded_flasher() -> (Session, Flasher) {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        let mut session = Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe");
        let target = session.target().clone();
        let mut flasher =
            Flasher::new(&target, CORE, &target.flash_algorithms[0]).expect("build flasher");
        flasher.loaded = true;
        flasher.code_valid = true;
        session
            .core(CORE)
            .unwrap()
            .halt(Duration::from_millis(100))
            .expect("halt mocked core");
        (session, flasher)
    }

    #[test]
    fn a_loaded_flasher_runs_its_routine_without_a_new_load() {
        // The fake core never finishes a routine, so init times out
        let (mut session, mut flasher) = loaded_flasher();
        let result = flasher.run_erase_all(&mut session, &mut FlashProgress::empty());
        assert!(matches!(result, Err(FlashError::Init(_))), "{result:?}");
    }
}

#[cfg(all(test, feature = "builtin-targets"))]
mod flash_change_tests {
    use super::{FlashProgress, Flasher};
    use crate::flashing::{CoreEffects, Erase, FlashSector, TargetEffects};
    use crate::probe::Probe;
    use crate::probe::fake_probe::FakeProbe;
    use crate::{Permissions, Session};
    use std::time::Duration;

    const CHIP: &str = "nrf51822_xxAC";
    const CORE: usize = 0;
    const SECOND_CORE: usize = 1;
    // The first nRF51 sector
    const SECTOR: FlashSector = FlashSector {
        address: 0,
        size: 0x400,
    };

    // A flasher whose algorithm counts as loaded, on a halted fake core that
    // never ends a routine
    fn loaded_flasher() -> (Session, Flasher) {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        let mut session = Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe");
        let target = session.target().clone();
        let mut flasher =
            Flasher::new(&target, CORE, &target.flash_algorithms[0]).expect("build flasher");
        flasher.loaded = true;
        flasher.code_valid = true;
        session
            .core(CORE)
            .unwrap()
            .halt(Duration::from_millis(100))
            .expect("halt mocked core");
        (session, flasher)
    }

    #[test]
    fn a_failed_init_routine_reports_no_possible_flash_change() {
        let (mut session, mut flasher) = loaded_flasher();
        let result = flasher.run_erase_all(&mut session, &mut FlashProgress::empty());
        assert!(
            result.is_err(),
            "the init routine never ends on the fake core"
        );
        let effects = flasher.take_effects();
        assert!(!effects.flash_change_possible(), "{effects:?}");
        // The init routine did run, so only an erase or program routine counts
        assert!(
            effects
                .cores
                .iter()
                .any(|core| core.core == CORE && core.ran_after_reset),
            "{effects:?}"
        );
    }

    #[test]
    fn a_first_erase_that_fails_still_reports_a_possible_flash_change() {
        let (mut session, mut flasher) = loaded_flasher();
        let mut progress = FlashProgress::empty();
        let result = flasher
            .activate::<Erase>(&mut session, &mut progress)
            .expect("activate the loaded algorithm")
            .erase_sector(&SECTOR);
        assert!(
            result.is_err(),
            "the erase routine never ends on the fake core"
        );
        let effects = flasher.take_effects();
        assert!(effects.flash_change_possible(), "{effects:?}");
        assert!(
            effects
                .cores
                .iter()
                .any(|core| core.core == CORE && core.flash_change_possible),
            "{effects:?}"
        );
    }

    #[test]
    fn a_flash_change_on_a_second_core_marks_that_core_only_and_outlives_its_reset() {
        let mut first = TargetEffects::default();
        first.core_mut(CORE).ran_after_reset = true;
        let mut second = TargetEffects::default();
        second.core_mut(SECOND_CORE).flash_change_possible = true;
        first.join(second);
        let mut later_reset = TargetEffects::default();
        later_reset.core_mut(SECOND_CORE).reset = true;
        first.join(later_reset);

        assert!(first.flash_change_possible(), "{first:?}");
        let flags: Vec<(usize, bool)> = first
            .cores
            .iter()
            .map(|core: &CoreEffects| (core.core, core.flash_change_possible))
            .collect();
        assert_eq!(flags, [(CORE, false), (SECOND_CORE, true)]);
    }
}

#[cfg(all(test, feature = "builtin-targets"))]
mod shared_ram_tests {
    use std::collections::HashSet;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use crate::architecture::arm::sequences::{ArmDebugSequence, DebugEraseSequence};
    use crate::architecture::arm::{ArmDebugInterface, ArmError};
    use crate::config::{DebugSequence, MemoryRegion};
    use crate::flashing::{
        DebugFlashSequence, DownloadOptions, FlashError, FlashProgress, Flasher, ProgressEvent,
        ProgressOperation, TargetEffects,
    };
    use crate::probe::Probe;
    use crate::probe::fake_probe::{FakeProbe, RoutineRun, RoutineRuns};
    use crate::{Error, Permissions, Session, Target};

    const CHIP: &str = "nrf51822_xxAC";
    const ALGORITHM: &str = "nrf51xxx";
    // Each algorithm's code is filled with its own byte, so a run tells whose code it ran in
    const CODE_A: u8 = 0xa1;
    const CODE_B: u8 = 0xb2;
    // B's entry points sit past A's, so a run tells whose routine it was
    const ENTRY_SHIFT_B: u64 = 4;
    const REGION_B: std::ops::Range<u64> = 0x0010_0000..0x0010_1000;
    const PAGE: usize = 0x400;

    // nRF51822 with a second flash region on its own algorithm. Both algorithms
    // load at the same RAM address, on the same core, and both chip erase.
    fn two_algorithm_target() -> Target {
        let (probe, _) = FakeProbe::with_mocked_core_observable();
        let mut target = Probe::from_specific_probe(Box::new(probe))
            .attach(CHIP, Permissions::default())
            .expect("attach fake probe")
            .target()
            .clone();
        let mut a = target
            .flash_algorithms
            .iter()
            .find(|algorithm| algorithm.name == ALGORITHM)
            .expect("the nRF51 algorithm")
            .clone();
        let region_a = target
            .memory_map
            .iter()
            .find_map(MemoryRegion::as_nvm_region)
            .expect("the nRF51 flash")
            .clone();
        a.default = true;
        a.instructions.fill(CODE_A);
        // Each algorithm covers only its own region
        a.flash_properties.address_range = region_a.range.clone();
        let mut b = a.clone();
        b.name = "region_b".to_string();
        b.instructions.fill(CODE_B);
        b.flash_properties.address_range = REGION_B;
        b.pc_init = b.pc_init.map(|pc| pc + ENTRY_SHIFT_B);
        b.pc_uninit = b.pc_uninit.map(|pc| pc + ENTRY_SHIFT_B);
        b.pc_program_page = b.pc_program_page.map(|pc| pc + ENTRY_SHIFT_B);
        b.pc_erase_sector = b.pc_erase_sector.map(|pc| pc + ENTRY_SHIFT_B);
        b.pc_erase_all = b.pc_erase_all.map(|pc| pc + ENTRY_SHIFT_B);
        let mut region_b = region_a;
        region_b.name = Some("region_b".to_string());
        region_b.range = REGION_B;
        target.flash_algorithms = vec![a, b];
        target.memory_map.push(MemoryRegion::Nvm(region_b));
        target
    }

    // The entry points of an algorithm as it is placed in RAM
    fn entries(target: &Target, index: usize) -> HashSet<u64> {
        let flasher = Flasher::new(target, 0, &target.flash_algorithms[index]).expect("flasher");
        let algorithm = &flasher.flash_algorithm;
        [
            algorithm.pc_init,
            algorithm.pc_uninit,
            Some(algorithm.pc_program_page),
            Some(algorithm.pc_erase_sector),
            algorithm.pc_erase_all,
        ]
        .into_iter()
        .flatten()
        .map(|pc| pc & !1)
        .collect()
    }

    fn chip_erase_both(
        target: &Target,
    ) -> (Result<(), FlashError>, TargetEffects, Vec<RoutineRun>) {
        let (probe, _, runs) = FakeProbe::with_mocked_core_running_routines();
        let mut session = Probe::from_specific_probe(Box::new(probe))
            .attach(target.clone(), Permissions::default())
            .expect("attach fake probe");
        let mut loader = session.target().flash_loader();
        loader.add_data(0, &[0x55; PAGE]).unwrap();
        loader.add_data(REGION_B.start, &[0x66; PAGE]).unwrap();
        let options = DownloadOptions {
            do_chip_erase: true,
            ..DownloadOptions::default()
        };
        let (result, effects) = loader.commit_reporting(&mut session, options);
        let runs = runs.lock().unwrap().clone();
        (result, effects, runs)
    }

    #[test]
    fn a_chip_erase_with_two_algorithms_at_one_address_runs_each_routine_in_its_own_code() {
        let target = two_algorithm_target();
        let (a, b) = (entries(&target, 0), entries(&target, 1));
        assert!(
            a.is_disjoint(&b),
            "the test needs entry points that tell A from B"
        );
        let (result, _, runs) = chip_erase_both(&target);
        assert!(result.is_ok(), "{result:?}");

        let routines: Vec<(char, &RoutineRun)> = runs
            .iter()
            .filter_map(|run| {
                if a.contains(&run.pc) {
                    Some(('A', run))
                } else if b.contains(&run.pc) {
                    Some(('B', run))
                } else {
                    None
                }
            })
            .collect();
        for owner in ['A', 'B'] {
            assert!(
                routines.iter().any(|(ran, _)| *ran == owner),
                "no routine of {owner}: {routines:x?}"
            );
        }
        for (owner, run) in &routines {
            let code = if *owner == 'A' { CODE_A } else { CODE_B };
            assert_eq!(
                run.byte, code,
                "a routine of {owner} ran in other code: {routines:x?}"
            );
        }
    }

    // The chip erase rows: a download on the fake core, with the routines,
    // sequence calls and progress events it made
    struct Download {
        result: Result<(), FlashError>,
        effects: TargetEffects,
        runs: Vec<RoutineRun>,
        events: Vec<ProgressEvent>,
    }

    fn download(target: &Target, do_chip_erase: bool) -> Download {
        download_failing_at(target, do_chip_erase, None)
    }

    // A download on a fake core where a run that starts at `failing` returns 1
    fn download_failing_at(target: &Target, do_chip_erase: bool, failing: Option<u64>) -> Download {
        let (probe, _, runs) = match failing {
            Some(pc) => FakeProbe::with_mocked_core_failing_routine_at(pc),
            None => FakeProbe::with_mocked_core_running_routines(),
        };
        let mut session = Probe::from_specific_probe(Box::new(probe))
            .attach(target.clone(), Permissions::default())
            .expect("attach fake probe");
        let mut loader = session.target().flash_loader();
        loader.add_data(0, &[0x55; PAGE]).unwrap();
        loader.add_data(REGION_B.start, &[0x66; PAGE]).unwrap();
        let mut events = Vec::new();
        let options = DownloadOptions {
            do_chip_erase,
            progress: FlashProgress::new(|event| events.push(event)),
            ..DownloadOptions::default()
        };
        let (result, effects) = loader.commit_reporting(&mut session, options);
        let runs = runs.lock().unwrap().clone();
        Download {
            result,
            effects,
            runs,
            events,
        }
    }

    // The routine entry points of an algorithm as it is placed in RAM
    struct Routines {
        erase_all: Option<u64>,
        erase_sector: u64,
        program_page: u64,
    }

    fn routines(target: &Target, index: usize) -> Routines {
        let flasher = Flasher::new(target, 0, &target.flash_algorithms[index]).expect("flasher");
        let algorithm = &flasher.flash_algorithm;
        Routines {
            erase_all: algorithm.pc_erase_all.map(|pc| pc & !1),
            erase_sector: algorithm.pc_erase_sector & !1,
            program_page: algorithm.pc_program_page & !1,
        }
    }

    fn runs_at(runs: &[RoutineRun], pc: Option<u64>) -> usize {
        pc.map_or(0, |pc| runs.iter().filter(|run| run.pc == pc).count())
    }

    // Erase bars added, and Erase operations started
    fn erase_bars(events: &[ProgressEvent]) -> (usize, usize) {
        let added = events
            .iter()
            .filter(|event| {
                matches!(
                    event,
                    ProgressEvent::AddProgressBar {
                        operation: ProgressOperation::Erase,
                        ..
                    }
                )
            })
            .count();
        let started = events
            .iter()
            .filter(|event| matches!(event, ProgressEvent::Started(ProgressOperation::Erase)))
            .count();
        (added, started)
    }

    // Counts the calls of a debug erase sequence
    #[derive(Debug, Default)]
    struct EraseSequence {
        calls: AtomicUsize,
        fails: bool,
    }

    impl DebugEraseSequence for EraseSequence {
        fn erase_all(&self, _interface: &mut dyn ArmDebugInterface) -> Result<(), ArmError> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            match self.fails {
                true => Err(ArmError::NotImplemented("erase_all")),
                false => Ok(()),
            }
        }
    }

    // Counts the calls of a host-side flash sequence
    #[derive(Debug, Default)]
    struct FlashSequence {
        erase_all_calls: AtomicUsize,
        sector_erases: AtomicUsize,
        programs: AtomicUsize,
        chip_only: bool,
        no_chip_erase: bool,
    }

    impl DebugFlashSequence for FlashSequence {
        fn erase_all(&self, _session: &mut Session) -> Result<(), Error> {
            self.erase_all_calls.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn erase_sector(&self, _session: &mut Session, _address: u64) -> Result<(), Error> {
            self.sector_erases.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn program(
            &self,
            _session: &mut Session,
            _address: u64,
            _data: &[u8],
        ) -> Result<(), Error> {
            self.programs.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn supports_sector_erase(&self) -> bool {
            !self.chip_only
        }

        fn supports_chip_erase(&self) -> bool {
            !self.no_chip_erase
        }
    }

    // The target's default ARM sequence, plus the sequences a row gives it
    #[derive(Debug, Default)]
    struct Sequences {
        erase: Option<Arc<EraseSequence>>,
        flash: Option<Arc<FlashSequence>>,
    }

    impl ArmDebugSequence for Sequences {
        fn debug_erase_sequence(&self) -> Option<Arc<dyn DebugEraseSequence>> {
            self.erase
                .clone()
                .map(|sequence| sequence as Arc<dyn DebugEraseSequence>)
        }

        fn debug_flash_sequence(&self) -> Option<Arc<dyn DebugFlashSequence>> {
            self.flash
                .clone()
                .map(|sequence| sequence as Arc<dyn DebugFlashSequence>)
        }
    }

    fn with_sequences(sequences: Sequences) -> Target {
        let mut target = two_algorithm_target();
        target.debug_sequence = DebugSequence::Arm(Arc::new(sequences));
        target
    }

    // The first index in `runs` of a run at one of `pcs`
    fn first_run(runs: &[RoutineRun], pcs: &[Option<u64>]) -> Option<usize> {
        runs.iter().position(|run| pcs.contains(&Some(run.pc)))
    }

    #[test]
    fn a_chip_erase_with_two_algorithms_erases_the_chip_with_the_first_and_the_sectors_of_the_later()
     {
        let target = two_algorithm_target();
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let run = download(&target, true);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(run.effects.chip_erased_algorithms, [ALGORITHM]);
        assert_eq!(runs_at(&run.runs, a.erase_all), 1, "{:x?}", run.runs);
        assert_eq!(runs_at(&run.runs, b.erase_all), 0, "{:x?}", run.runs);
        assert_eq!(
            runs_at(&run.runs, Some(a.erase_sector)),
            0,
            "{:x?}",
            run.runs
        );
        // Chip erase, program, sector erase, program
        let order = [
            first_run(&run.runs, &[a.erase_all]),
            first_run(&run.runs, &[Some(a.program_page)]),
            first_run(&run.runs, &[Some(b.erase_sector)]),
            first_run(&run.runs, &[Some(b.program_page)]),
        ];
        assert!(
            order.iter().all(Option::is_some) && order.is_sorted(),
            "{order:?} in {:x?}",
            run.runs
        );
        assert_eq!(erase_bars(&run.events), (2, 2), "{:?}", run.events);
    }

    #[test]
    fn a_good_download_with_two_algorithms_reports_the_reset_core_in_full() {
        let target = two_algorithm_target();
        let run = download(&target, false);
        assert!(run.result.is_ok(), "{:?}", run.result);
        // Each algorithm load resets and halts the one core, and both reset and halt
        // returned Ok on the fake core, so no reset is left unrecorded
        let expected = crate::flashing::TargetEffects {
            cores: vec![crate::flashing::CoreEffects {
                core: 0,
                algorithm_loaded: true,
                reset: true,
                ran_after_reset: true,
                unrecorded_reset_possible: false,
                flash_change_possible: true,
            }],
            host_sequence_ran: false,
            erase_sequence_ran: false,
            chip_erased_algorithms: Vec::new(),
        };
        assert_eq!(run.effects, expected);
    }

    #[test]
    fn a_later_algorithm_whose_chip_erase_fails_is_not_asked_to_erase_the_chip() {
        let target = two_algorithm_target();
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let run = download_failing_at(&target, true, b.erase_all);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(runs_at(&run.runs, b.erase_all), 0, "{:x?}", run.runs);
        assert_eq!(runs_at(&run.runs, a.erase_all), 1, "{:x?}", run.runs);
        assert!(
            runs_at(&run.runs, Some(b.program_page)) > 0,
            "{:x?}",
            run.runs
        );
    }

    #[test]
    fn a_chip_with_a_debug_erase_sequence_is_erased_once() {
        let erase = Arc::new(EraseSequence::default());
        let target = with_sequences(Sequences {
            erase: Some(Arc::clone(&erase)),
            ..Default::default()
        });
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let run = download(&target, true);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(erase.calls.load(Ordering::SeqCst), 1);
        assert_eq!(run.effects.chip_erased_algorithms, [ALGORITHM]);
        let algorithm_erases = runs_at(&run.runs, a.erase_all)
            + runs_at(&run.runs, b.erase_all)
            + runs_at(&run.runs, Some(a.erase_sector))
            + runs_at(&run.runs, Some(b.erase_sector));
        assert_eq!(algorithm_erases, 0, "{:x?}", run.runs);
        assert!(
            runs_at(&run.runs, Some(b.program_page)) > 0,
            "{:x?}",
            run.runs
        );
        assert_eq!(erase_bars(&run.events), (1, 1), "{:?}", run.events);
    }

    #[test]
    fn a_host_sequence_download_erases_the_chip_once() {
        let flash = Arc::new(FlashSequence::default());
        let target = with_sequences(Sequences {
            flash: Some(Arc::clone(&flash)),
            ..Default::default()
        });
        let run = download(&target, true);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(flash.erase_all_calls.load(Ordering::SeqCst), 1);
        assert_eq!(flash.sector_erases.load(Ordering::SeqCst), 0);
        assert!(flash.programs.load(Ordering::SeqCst) > 0);
        assert_eq!(
            run.effects.chip_erased_algorithms.len(),
            1,
            "{:?}",
            run.effects
        );
        assert_eq!(erase_bars(&run.events), (1, 1), "{:?}", run.events);
    }

    #[test]
    fn a_chip_erase_that_one_algorithm_cannot_run_falls_back_to_sector_erase() {
        let mut target = two_algorithm_target();
        target.flash_algorithms[1].pc_erase_all = None;
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let run = download(&target, true);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(runs_at(&run.runs, a.erase_all), 0, "{:x?}", run.runs);
        assert!(
            run.effects.chip_erased_algorithms.is_empty(),
            "{:?}",
            run.effects
        );
        assert!(
            runs_at(&run.runs, Some(a.erase_sector)) > 0,
            "{:x?}",
            run.runs
        );
        assert!(
            runs_at(&run.runs, Some(b.erase_sector)) > 0,
            "{:x?}",
            run.runs
        );
    }

    #[test]
    fn a_sequence_that_cannot_erase_sectors_erases_the_chip_once_unasked() {
        let flash = Arc::new(FlashSequence {
            chip_only: true,
            ..Default::default()
        });
        let target = with_sequences(Sequences {
            flash: Some(Arc::clone(&flash)),
            ..Default::default()
        });
        let run = download(&target, false);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(flash.erase_all_calls.load(Ordering::SeqCst), 1);
        assert_eq!(flash.sector_erases.load(Ordering::SeqCst), 0);
        assert!(flash.programs.load(Ordering::SeqCst) > 0);
        assert_eq!(erase_bars(&run.events), (1, 1), "{:?}", run.events);
    }

    #[test]
    fn a_failing_chip_erase_stops_the_download_before_any_program() {
        let erase = Arc::new(EraseSequence {
            fails: true,
            ..Default::default()
        });
        let target = with_sequences(Sequences {
            erase: Some(Arc::clone(&erase)),
            ..Default::default()
        });
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let run = download(&target, true);
        assert!(
            matches!(run.result, Err(FlashError::ChipEraseFailed { .. })),
            "{:?}",
            run.result
        );
        assert_eq!(erase.calls.load(Ordering::SeqCst), 1);
        let programs =
            runs_at(&run.runs, Some(a.program_page)) + runs_at(&run.runs, Some(b.program_page));
        assert_eq!(programs, 0, "{:x?}", run.runs);
        assert_eq!(run.effects.chip_erased_algorithms, [ALGORITHM]);
    }

    // A session on the fake core whose flash reads as zeros, and the routines it runs
    fn attach(target: &Target) -> (Session, RoutineRuns) {
        let (probe, _, runs) = FakeProbe::with_mocked_core_running_routines();
        let session = Probe::from_specific_probe(Box::new(probe))
            .attach(target.clone(), Permissions::default())
            .expect("attach fake probe");
        (session, runs)
    }

    // A loader with one page of `byte` at the start of the first flash region
    fn one_page(session: &Session, byte: u8) -> crate::flashing::FlashLoader {
        let mut loader = session.target().flash_loader();
        loader.add_data(0, &[byte; PAGE]).unwrap();
        loader
    }

    // Runs of the erase and program routines of an algorithm
    fn flash_routines(runs: &RoutineRuns, routines: &Routines) -> usize {
        let runs = runs.lock().unwrap();
        runs_at(&runs, routines.erase_all)
            + runs_at(&runs, Some(routines.erase_sector))
            + runs_at(&runs, Some(routines.program_page))
    }

    #[test]
    fn a_verify_reports_an_algorithm_only_when_it_ran_one() {
        let reads = two_algorithm_target();
        let mut calls = reads.clone();
        let algorithm = &mut calls.flash_algorithms[0];
        algorithm.pc_verify = algorithm.pc_init.map(|pc| pc + ENTRY_SHIFT_B);
        let verify = Flasher::new(&calls, 0, &calls.flash_algorithms[0])
            .expect("flasher")
            .flash_algorithm
            .pc_verify
            .map(|pc| pc & !1);
        assert!(verify.is_some());

        // The mocked flash reads as zeros, and the mocked `Verify` routine finds a mismatch
        for (target, byte, matches, verify_runs) in [
            (&reads, 0, true, 0),
            (&reads, 0x55, false, 0),
            (&calls, 0, false, 1),
        ] {
            let (mut session, runs) = attach(target);
            let loader = one_page(&session, byte);
            let (result, effects) =
                loader.verify_reporting(&mut session, &mut FlashProgress::empty());
            match matches {
                true => assert!(result.is_ok(), "{result:?}"),
                false => assert!(matches!(result, Err(FlashError::Verify)), "{result:?}"),
            }
            assert_eq!(runs_at(&runs.lock().unwrap(), verify), verify_runs);
            assert_eq!(flash_routines(&runs, &routines(target, 0)), 0);
            let mut expected = TargetEffects::default();
            if verify_runs > 0 {
                let core = expected.core_mut(0);
                core.algorithm_loaded = true;
                core.reset = true;
                core.ran_after_reset = true;
            }
            assert_eq!(effects, expected);
        }
    }

    #[test]
    fn an_erase_of_all_flash_names_each_algorithm_that_erased_its_part() {
        let target = two_algorithm_target();
        let (a, b) = (routines(&target, 0), routines(&target, 1));
        let (mut session, runs) = attach(&target);
        let (result, effects) = crate::flashing::erase_all_reporting(
            &mut session,
            &mut FlashProgress::empty(),
            Default::default(),
        );
        assert!(result.is_ok(), "{result:?}");
        assert_eq!(effects.chip_erased_algorithms, [ALGORITHM, "region_b"]);
        assert!(!effects.erase_sequence_ran);
        assert!(effects.flash_change_possible());
        let runs = runs.lock().unwrap();
        assert_eq!(runs_at(&runs, a.erase_all), 1, "{runs:x?}");
        assert_eq!(runs_at(&runs, b.erase_all), 1, "{runs:x?}");
    }

    #[test]
    fn an_erase_of_all_flash_by_the_debug_sequence_runs_it_once_and_says_so() {
        for fails in [false, true] {
            let erase = Arc::new(EraseSequence {
                fails,
                ..Default::default()
            });
            let target = with_sequences(Sequences {
                erase: Some(Arc::clone(&erase)),
                ..Default::default()
            });
            let (mut session, _) = attach(&target);
            let (result, effects) = crate::flashing::erase_all_reporting(
                &mut session,
                &mut FlashProgress::empty(),
                Default::default(),
            );
            assert_eq!(result.is_err(), fails, "{result:?}");
            assert_eq!(erase.calls.load(Ordering::SeqCst), 1);
            assert!(effects.erase_sequence_ran);
            assert!(effects.flash_change_possible());
            assert_eq!(effects.chip_erased_algorithms, [ALGORITHM]);
        }
    }

    #[test]
    fn a_preverified_download_of_an_image_the_flash_holds_changes_no_flash() {
        let target = two_algorithm_target();
        let a = routines(&target, 0);
        for (byte, held) in [(0, true), (0x55, false)] {
            let (mut session, runs) = attach(&target);
            let loader = one_page(&session, byte);
            let options = DownloadOptions {
                preverify: true,
                ..DownloadOptions::default()
            };
            let (result, effects) = loader.commit_reporting(&mut session, options);
            assert!(result.is_ok(), "{result:?}");
            assert_eq!(effects.flash_change_possible(), !held, "{effects:?}");
            assert_eq!(flash_routines(&runs, &a) == 0, held, "{runs:x?}");
        }
    }

    #[test]
    fn a_preverified_download_by_a_chip_only_sequence_skips_the_erase_only_when_the_image_is_held()
    {
        for (byte, held) in [(0, true), (0x55, false)] {
            let flash = Arc::new(FlashSequence {
                chip_only: true,
                ..Default::default()
            });
            let target = with_sequences(Sequences {
                flash: Some(Arc::clone(&flash)),
                ..Default::default()
            });
            let (mut session, _) = attach(&target);
            let loader = one_page(&session, byte);
            let options = DownloadOptions {
                preverify: true,
                ..DownloadOptions::default()
            };
            let (result, effects) = loader.commit_reporting(&mut session, options);
            assert!(result.is_ok(), "{result:?}");
            assert_eq!(
                flash.erase_all_calls.load(Ordering::SeqCst),
                usize::from(!held)
            );
            assert_eq!(flash.programs.load(Ordering::SeqCst) == 0, held);
            // The compare itself starts the sequence
            assert!(effects.host_sequence_ran);
            assert_eq!(effects.erase_sequence_ran, !held, "{effects:?}");
        }
    }

    // A part that erases while it programs supports neither erase
    #[test]
    fn a_sequence_that_supports_no_erase_gets_no_chip_erase() {
        let flash = Arc::new(FlashSequence {
            chip_only: true,
            no_chip_erase: true,
            ..Default::default()
        });
        let target = with_sequences(Sequences {
            flash: Some(Arc::clone(&flash)),
            ..Default::default()
        });
        let run = download(&target, false);
        assert!(run.result.is_ok(), "{:?}", run.result);
        assert_eq!(flash.erase_all_calls.load(Ordering::SeqCst), 0);
        assert!(flash.programs.load(Ordering::SeqCst) > 0);
        assert!(!run.effects.erase_sequence_ran, "{:?}", run.effects);
    }

    #[test]
    fn a_range_erase_with_restore_programs_the_kept_bytes_after_the_erase() {
        let target = two_algorithm_target();
        let a = routines(&target, 0);
        for restore in [false, true] {
            let (mut session, runs) = attach(&target);
            let options = crate::flashing::EraseOptions {
                restore,
                ..Default::default()
            };
            let (result, effects) = crate::flashing::erase_reporting(
                &mut session,
                &mut FlashProgress::empty(),
                0,
                PAGE as u64 / 2,
                options,
            );
            assert!(result.is_ok(), "{result:?}");
            assert!(effects.flash_change_possible());
            let runs = runs.lock().unwrap();
            assert_eq!(runs_at(&runs, Some(a.erase_sector)), 1, "{runs:x?}");
            let (erased, programmed) = (
                first_run(&runs, &[Some(a.erase_sector)]),
                first_run(&runs, &[Some(a.program_page)]),
            );
            assert_eq!(programmed.is_some(), restore, "{runs:x?}");
            assert!(!restore || erased < programmed, "{runs:x?}");
        }
    }

    #[test]
    fn a_first_flash_routine_that_fails_is_reported_as_a_possible_flash_change() {
        let target = two_algorithm_target();
        let a = routines(&target, 0);
        for (skip_erase, do_chip_erase, failing) in [
            (true, false, Some(a.program_page)),
            (false, true, a.erase_all),
        ] {
            let pc = failing.expect("the algorithm has the routine");
            let (probe, _, runs) = FakeProbe::with_mocked_core_failing_routine_at(pc);
            let mut session = Probe::from_specific_probe(Box::new(probe))
                .attach(target.clone(), Permissions::default())
                .expect("attach fake probe");
            let loader = one_page(&session, 0x55);
            let options = DownloadOptions {
                skip_erase,
                do_chip_erase,
                ..DownloadOptions::default()
            };
            let (result, effects) = loader.commit_reporting(&mut session, options);
            assert!(result.is_err(), "the routine at {pc:#x} fails");
            assert_eq!(flash_routines(&runs, &a), 1, "no other flash routine ran");
            assert!(effects.flash_change_possible(), "{effects:?}");
        }
    }
}
