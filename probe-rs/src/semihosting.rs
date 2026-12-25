//! ARM semihosting support.
//!
//! Specification: <https://github.com/ARM-software/abi-aa/blob/2024Q3/semihosting/semihosting.rst>

use std::{num::NonZeroU32, time::SystemTime};

use crate::{Core, CoreInterface, Error, MemoryInterface, RegisterValue};

/// The maximum number of bytes that one `SYS_READ` or `SYS_WRITE` transfers. The target sees a
/// partial transfer, and can repeat the call for the rest.
pub const MAX_TRANSFER_LEN: u32 = 64 * 1024;

/// The maximum length of a path that a target can use.
pub const MAX_PATH_LEN: u32 = 4 * 1024;

/// The maximum number of bytes that a string from the target contains.
const MAX_STRING_LEN: usize = 64 * 1024;

/// The maximum size of a buffer from the target, for example a test list.
const MAX_BUFFER_LEN: u32 = 16 * 1024 * 1024;

/// Indicates the operation the target would like the debugger to perform.
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum SemihostingCommand {
    /// The target indicates that it completed successfully and no-longer wishes
    /// to run.
    ExitSuccess,

    /// The target indicates that it completed unsuccessfully, with an error
    /// code, and no-longer wishes to run.
    ExitError(ExitErrorDetails),

    /// The target indicates that it would like to read the command line arguments.
    GetCommandLine(GetCommandLineRequest),

    /// The target requests to open a file on the host.
    Open(OpenRequest),

    /// The target requests to close a file on the host.
    Close(CloseRequest),

    /// The target indicated that it would like to write to the console.
    WriteConsole(WriteConsoleRequest),

    /// The target indicated that it would like to write to a file on the host.
    Write(WriteRequest),

    /// The target indicated that it would like to read from a file on the host.
    Read(ReadRequest),

    /// The target indicated that it would like to seek in a file on the host.
    Seek(SeekRequest),

    /// The target indicated that it would like to read the length of a file on the host.
    FileLength(FileLengthRequest),

    /// The target indicated that it would like to remove a file on the host.
    Remove(RemoveRequest),

    /// The target indicated that it would like to rename a file on the host.
    Rename(RenameRequest),

    /// The target indicated that it would like to read the current time.
    Time(TimeRequest),

    /// The target indicated that it would like to read the value of errno.
    Errno(ErrnoRequest),

    /// The target indicated that it would like to run a semihosting operation which we don't support yet,
    /// or whose parameter block could not be read because its address is not aligned.
    Unknown(UnknownCommandDetails),
}

/// Details of a semihosting exit with error
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct ExitErrorDetails {
    /// Some application specific exit reason:
    /// <https://github.com/ARM-software/abi-aa/blob/main/semihosting/semihosting.rst#651entry-32-bit>
    pub reason: u32,

    /// The exit status of the application, if present (only if reason == `ADP_Stopped_ApplicationExit` `0x20026`).
    /// This is an exit status code, as passed to the C standard library exit() function.
    pub exit_status: Option<u32>,

    /// The subcode of the exit, if present (only if reason != `ADP_Stopped_ApplicationExit` `0x20026`).
    pub subcode: Option<u32>,
}

impl std::fmt::Display for ExitErrorDetails {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // <https://github.com/ARM-software/abi-aa/blob/main/semihosting/semihosting.rst#651entry-32-bit>
        const REASON_APPLICATION_EXIT: u32 = 0x20026;

        // exit() codes
        const EXIT_SUCCESS: u32 = 0;
        const EXIT_ABORTED: u32 = 134;

        match self.reason {
            REASON_APPLICATION_EXIT => match self.exit_status {
                Some(EXIT_SUCCESS) => write!(f, "success")?,
                Some(EXIT_ABORTED) => write!(f, "exit_status: aborted")?,
                Some(other) => write!(f, "exit_status: {other:#x}")?,
                None => write!(f, "exit_status: unknown")?,
            },
            reason => {
                write!(f, "reason: {reason:#x}")?;
                if let Some(exit_status) = self.exit_status {
                    write!(f, ", exit_status: {exit_status}")?;
                }
            }
        }

        if let Some(subcode) = self.subcode {
            write!(f, ", subcode: {subcode:#x}")?;
        }
        Ok(())
    }
}

impl std::fmt::Display for SemihostingCommand {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ExitSuccess => write!(f, "SYS_EXIT (success)"),
            Self::ExitError(details) => write!(f, "SYS_EXIT ({details})"),
            Self::GetCommandLine(_) => write!(f, "SYS_GET_CMDLINE"),
            Self::Open(_) => write!(f, "SYS_OPEN"),
            Self::Close(_) => write!(f, "SYS_CLOSE"),
            Self::WriteConsole(_) => write!(f, "SYS_WRITEC/SYS_WRITE0"),
            Self::Write(_) => write!(f, "SYS_WRITE"),
            Self::Read(_) => write!(f, "SYS_READ"),
            Self::Seek(_) => write!(f, "SYS_SEEK"),
            Self::FileLength(_) => write!(f, "SYS_FLEN"),
            Self::Remove(_) => write!(f, "SYS_REMOVE"),
            Self::Rename(_) => write!(f, "SYS_RENAME"),
            Self::Time(_) => write!(f, "SYS_TIME"),
            Self::Errno(_) => write!(f, "SYS_ERRNO"),
            Self::Unknown(details) => write!(
                f,
                "operation {:#x} with parameter {:#x}",
                details.operation, details.parameter
            ),
        }
    }
}

/// Details of a semihosting operation that we don't support yet, or whose parameter block is not aligned
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct UnknownCommandDetails {
    /// The semihosting operation requested
    pub operation: u32,

    /// The parameter to the semihosting operation
    pub parameter: u32,
}

impl UnknownCommandDetails {
    /// Returns the buffer pointed-to by the parameter of the semihosting operation
    pub fn get_buffer(&self, core: &mut dyn CoreInterface) -> Result<Buffer, Error> {
        Buffer::from_block_at(core, self.parameter)
    }

    /// Writes the status of the semihosting operation to the return register of the target
    pub fn write_status(&self, core: &mut dyn CoreInterface, status: i32) -> Result<(), Error> {
        write_status(core, status)
    }
}

/// A request to read the command line arguments from the target
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct GetCommandLineRequest(Buffer);

impl GetCommandLineRequest {
    /// Address of the `block` argument the target passed to
    /// `SYS_GET_CMDLINE`.
    ///
    /// Useful when transporting semihosting halt metadata out of band
    /// (for example over RPC) without serializing the full request.
    pub fn block_address(&self) -> u32 {
        self.0.buffer_location
    }

    /// Writes the command line to the target. You have to continue the core manually afterwards.
    pub fn write_command_line_to_target(
        &self,
        core: &mut dyn CoreInterface,
        cmdline: &str,
    ) -> Result<(), Error> {
        let mut buf = cmdline.to_owned().into_bytes();
        buf.push(0);
        self.0.write(core, &buf)?;

        // signal to target: status = success
        write_status(core, 0)?;

        Ok(())
    }
}

/// A request to open a file on the host.
///
/// Note that this is not implemented by probe-rs yet.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct OpenRequest {
    path: ZeroTerminatedString,
    mode: &'static str,
}

impl OpenRequest {
    /// Reads the path from the target.
    pub fn path(&self, core: &mut dyn CoreInterface) -> Result<String, Error> {
        self.path.read(core)
    }

    /// Returns `true` if the path is longer than [`MAX_PATH_LEN`].
    pub fn path_is_too_long(&self) -> bool {
        self.path.length.is_some_and(|len| len > MAX_PATH_LEN)
    }

    /// Reads the path from the target. Returns `None` if the path is not valid UTF-8.
    pub fn path_utf8(&self, core: &mut dyn CoreInterface) -> Result<Option<String>, Error> {
        Ok(String::from_utf8(self.path.read_bytes(core)?).ok())
    }

    /// Reads the raw mode from the target.
    pub fn mode(&self) -> &'static str {
        self.mode
    }

    /// Responds with the opened file handle to the target.
    pub fn respond_with_handle(
        &self,
        core: &mut dyn CoreInterface,
        handle: NonZeroU32,
    ) -> Result<(), Error> {
        write_status(core, handle.get() as i32)
    }
}

/// A request to close a file on the host.
///
/// Note that this is not implemented by probe-rs yet.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct CloseRequest {
    handle: u32,
}

impl CloseRequest {
    /// Returns the handle of the file to close
    pub fn file_handle(&self) -> u32 {
        self.handle
    }

    /// Responds with success to the target.
    pub fn success(&self, core: &mut dyn CoreInterface) -> Result<(), Error> {
        write_status(core, 0)
    }
}

/// A request to write to the console
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct WriteConsoleRequest(ZeroTerminatedString);
impl WriteConsoleRequest {
    /// Creates a new request to write to the console
    pub fn new(address: u32, length: Option<u32>) -> Self {
        Self(ZeroTerminatedString { address, length })
    }

    /// Reads the string from the target
    pub fn read(&self, core: &mut Core<'_>) -> Result<String, Error> {
        self.0.read(core)
    }

    /// Reads the raw bytes of the string from the target, without a UTF-8 conversion
    pub fn read_bytes(&self, core: &mut Core<'_>) -> Result<Vec<u8>, Error> {
        self.0.read_bytes(core)
    }
}

/// A request to write to a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct WriteRequest {
    handle: u32,
    bytes: u32,
    len: u32,
}

impl WriteRequest {
    /// Returns the handle of the file to write to
    pub fn file_handle(&self) -> u32 {
        self.handle
    }

    /// Returns the number of bytes that the target wants to write.
    pub fn bytes_to_write(&self) -> u32 {
        self.len
    }

    /// Reads the buffer from the target, up to [`MAX_TRANSFER_LEN`] bytes.
    pub fn read(&self, core: &mut dyn MemoryInterface) -> Result<Vec<u8>, Error> {
        let mut buf = vec![0u8; self.len.min(MAX_TRANSFER_LEN) as usize];
        core.read(self.bytes as u64, &mut buf)?;
        Ok(buf)
    }

    /// Reads up to `max_len` bytes of the buffer from the target, from `offset`.
    pub fn read_chunk(
        &self,
        core: &mut Core<'_>,
        offset: u32,
        max_len: u32,
    ) -> Result<Vec<u8>, Error> {
        let mut buf = vec![0u8; self.len.saturating_sub(offset).min(max_len) as usize];
        core.read(self.bytes as u64 + offset as u64, &mut buf)?;
        Ok(buf)
    }

    /// Tells the target that the host wrote the first `written` bytes.
    pub fn finish(&self, core: &mut dyn CoreInterface, written: u32) -> Result<(), Error> {
        write_status(core, (self.len - written) as i32)
    }

    /// Writes the status of the semihosting operation to the return register of the target
    pub fn write_status(&self, core: &mut dyn CoreInterface, status: i32) -> Result<(), Error> {
        write_status(core, status)
    }
}

/// A request to read from a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct ReadRequest {
    handle: u32,
    bytes: u32,
    len: u32,
}

impl ReadRequest {
    /// Returns the handle of the file to read from
    pub fn file_handle(&self) -> u32 {
        self.handle
    }

    /// Returns the number of bytes to read
    pub fn bytes_to_read(&self) -> u32 {
        self.len
    }

    /// Writes a part of the buffer to the target, from `offset`.
    pub fn write_chunk_to_target(
        &self,
        core: &mut Core<'_>,
        offset: u32,
        buf: &[u8],
    ) -> Result<(), Error> {
        if !buf.is_empty() {
            core.write(self.bytes as u64 + offset as u64, buf)?;
        }
        Ok(())
    }

    /// Tells the target that the host filled the first `filled` bytes.
    pub fn finish(&self, core: &mut dyn CoreInterface, filled: u32) -> Result<(), Error> {
        // SYS_READ returns the number of bytes that were not filled in.
        write_status(core, (self.len - filled) as i32)
    }

    /// Writes the buffer to the target
    pub fn write_buffer_to_target(&self, core: &mut Core<'_>, buf: &[u8]) -> Result<(), Error> {
        assert!(buf.len() <= self.len as usize);

        if !buf.is_empty() {
            core.write(self.bytes as u64, buf)?;
        }

        // SYS_READ returns the number of bytes that were not filled in.
        let status = self.len - buf.len() as u32;

        write_status(core, status as i32)
    }
}

/// A request to seek in a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct SeekRequest {
    handle: u32,
    pos: u32,
}

impl SeekRequest {
    /// Returns the handle of the file to seek in
    pub fn file_handle(&self) -> u32 {
        self.handle
    }

    /// Returns the absolute byte position to search to
    pub fn position(&self) -> u32 {
        self.pos
    }

    /// Responds with success to the target
    pub fn success(&self, core: &mut dyn CoreInterface) -> Result<(), Error> {
        write_status(core, 0)
    }
}

/// A request to read the length of a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct FileLengthRequest {
    handle: u32,
}

impl FileLengthRequest {
    /// Returns the handle of the file to seek in
    pub fn file_handle(&self) -> u32 {
        self.handle
    }

    /// Writes the file length to the target
    pub fn write_length(&self, core: &mut dyn CoreInterface, len: i32) -> Result<(), Error> {
        write_status(core, len)
    }
}

/// A request to remove a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct RemoveRequest {
    path: ZeroTerminatedString,
}

impl RemoveRequest {
    /// Reads the path from the target.
    pub fn path(&self, core: &mut dyn CoreInterface) -> Result<String, Error> {
        self.path.read(core)
    }

    /// Responds with success to the target
    pub fn success(&self, core: &mut dyn CoreInterface) -> Result<(), Error> {
        write_status(core, 0)
    }
}

/// A request to rename a file on the host
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct RenameRequest {
    from_path: ZeroTerminatedString,
    to_path: ZeroTerminatedString,
}

impl RenameRequest {
    /// Reads the path of the old file from the target.
    pub fn from_path(&self, core: &mut dyn CoreInterface) -> Result<String, Error> {
        self.from_path.read(core)
    }

    /// Reads the path for the new file from the target.
    pub fn to_path(&self, core: &mut dyn CoreInterface) -> Result<String, Error> {
        self.to_path.read(core)
    }

    /// Responds with success to the target
    pub fn success(&self, core: &mut dyn CoreInterface) -> Result<(), Error> {
        write_status(core, 0)
    }
}

/// A request to read the current time
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct TimeRequest {}
impl TimeRequest {
    /// Writes the time to the target
    pub fn write_time(&self, core: &mut dyn CoreInterface, value: u32) -> Result<(), Error> {
        write_status(core, value as i32)
    }

    /// Writes the current time to the target
    pub fn write_current_time(&self, core: &mut dyn CoreInterface) -> Result<(), Error> {
        let duration = SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .expect("Failed to get system time");
        self.write_time(core, duration.as_secs() as u32)
    }
}

/// A request to read the errno
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct ErrnoRequest {}
impl ErrnoRequest {
    /// Writes the errno to the target
    pub fn write_errno(&self, core: &mut dyn CoreInterface, errno: i32) -> Result<(), Error> {
        // On exit, the RETURN REGISTER contains the value of the C library errno variable.
        write_status(core, errno)
    }
}

fn write_status(core: &mut dyn CoreInterface, value: i32) -> Result<(), crate::Error> {
    let reg = core.registers().get_argument_register(0).unwrap();
    core.write_core_reg(reg.into(), RegisterValue::U32(value as u32))?;

    Ok(())
}

/// When using some semihosting commands, the target usually allocates a buffer for the host to read/write to.
/// The targets just gives us an address pointing to two u32 values, the address of the buffer and
/// the length of the buffer.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub struct Buffer {
    buffer_location: u32, // The address where the buffer address and length are stored
    address: u32,         // The start of the buffer
    len: u32,             // The length of the buffer
}

impl Buffer {
    /// Constructs a new buffer, reading the address and length from the target.
    pub fn from_block_at(
        core: &mut dyn CoreInterface,
        block_addr: u32,
    ) -> Result<Self, crate::Error> {
        let mut block: [u32; 2] = [0, 0];
        core.read_32(block_addr as u64, &mut block)?;
        Ok(Self {
            buffer_location: block_addr,
            address: block[0],
            len: block[1],
        })
    }

    /// Reads the buffer contents from the target.
    pub fn read(&self, core: &mut dyn MemoryInterface) -> Result<Vec<u8>, Error> {
        if self.len > MAX_BUFFER_LEN {
            return Err(Error::Other(format!(
                "The semihosting buffer of {} bytes is too large",
                self.len
            )));
        }
        let mut buf = vec![0u8; self.len as usize];
        core.read(self.address as u64, &mut buf[..])?;
        Ok(buf)
    }

    /// Writes the passed buffer to the target buffer.
    /// The buffer must end with \0. Length written to target will not include \0.
    pub fn write(&self, core: &mut dyn CoreInterface, buf: &[u8]) -> Result<(), Error> {
        if buf.len() > self.len as usize {
            return Err(Error::Other("buffer not large enough".to_string()));
        }
        if buf.last() != Some(&0) {
            return Err(Error::Other("last byte of buffer must be 0".to_string()));
        }
        core.write_8(self.address as u64, buf)?;
        let block: [u32; 2] = [self.address, (buf.len() - 1) as u32];
        core.write_32(self.buffer_location as u64, &block)?;
        Ok(())
    }
}

#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub(crate) struct ZeroTerminatedString {
    pub address: u32,
    pub length: Option<u32>,
}

impl ZeroTerminatedString {
    /// Reads the buffer contents from the target, up to [`MAX_STRING_LEN`] bytes.
    pub fn read(&self, core: &mut dyn MemoryInterface) -> Result<String, Error> {
        Ok(String::from_utf8_lossy(&self.read_bytes(core)?).to_string())
    }

    /// Reads the raw buffer contents from the target, up to [`MAX_STRING_LEN`] bytes.
    pub fn read_bytes(&self, core: &mut dyn MemoryInterface) -> Result<Vec<u8>, Error> {
        let mut bytes = Vec::new();
        let mut complete = false;

        if let Some(len) = self.length {
            complete = len as usize <= MAX_STRING_LEN;
            bytes = vec![0; (len as usize).min(MAX_STRING_LEN)];
            core.read(self.address as u64, &mut bytes)?;
        } else {
            let mut buf = [0; 128];
            let mut from = self.address as u64;

            while bytes.len() < MAX_STRING_LEN {
                let end = match core.read(from, &mut buf) {
                    Ok(()) => buf.iter().position(|&x| x == 0),
                    // The block can run past the end of readable memory
                    Err(_) => read_in_small_reads(core, from, &mut buf)?,
                };
                if let Some(end) = end {
                    bytes.extend_from_slice(&buf[..end]);
                    complete = true;
                    break;
                }

                bytes.extend_from_slice(&buf);
                from += buf.len() as u64;
            }
        }

        if !complete {
            tracing::warn!("Truncated a semihosting string to {MAX_STRING_LEN} bytes.");
        }

        Ok(bytes)
    }
}

/// Reads `buf` from `address` in bytes up to the first word boundary, then in words,
/// and stops at the first zero, whose offset it returns. The first read that fails
/// gives the error.
fn read_in_small_reads(
    core: &mut dyn MemoryInterface,
    address: u64,
    buf: &mut [u8],
) -> Result<Option<usize>, Error> {
    const WORD_BYTES: usize = 4;

    let mut offset = 0;
    while offset < buf.len() {
        let at = address + offset as u64;
        let size = if at.is_multiple_of(WORD_BYTES as u64) && buf.len() - offset >= WORD_BYTES {
            WORD_BYTES
        } else {
            1
        };
        let chunk = &mut buf[offset..offset + size];
        core.read(at, chunk)?;
        if let Some(end) = chunk.iter().position(|&x| x == 0) {
            return Ok(Some(offset + end));
        }
        offset += size;
    }
    Ok(None)
}

/// Decodes a semihosting syscall without running the requested action.
/// Only supports SYS_EXIT, SYS_EXIT_EXTENDED and SYS_GET_CMDLINE at the moment
pub fn decode_semihosting_syscall(
    core: &mut dyn CoreInterface,
) -> Result<SemihostingCommand, Error> {
    let operation: u32 = core
        .read_core_reg(core.registers().get_argument_register(0).unwrap().id())?
        .try_into()?;
    let parameter: u32 = core
        .read_core_reg(core.registers().get_argument_register(1).unwrap().id())?
        .try_into()?;

    tracing::debug!("Semihosting found r0={operation:#x} r1={parameter:#x}");

    // A block pointer refused as not aligned decodes as unknown with
    // status -1, as any unknown call (every other error stays an error)
    match decode_call(core, operation, parameter) {
        Err(Error::MemoryNotAligned(error)) => {
            tracing::warn!("Semihosting operation={operation:#x} block not read: {error}");
            write_status(core, -1)?;
            Ok(SemihostingCommand::Unknown(UnknownCommandDetails {
                operation,
                parameter,
            }))
        }
        decoded => decoded,
    }
}

fn decode_call(
    core: &mut dyn CoreInterface,
    operation: u32,
    parameter: u32,
) -> Result<SemihostingCommand, Error> {
    // This is defined by the ARM Semihosting Specification:
    // <https://github.com/ARM-software/abi-aa/blob/main/semihosting/semihosting.rst#semihosting-operations>

    const SYS_GET_CMDLINE: u32 = 0x15;
    const SYS_EXIT: u32 = 0x18;
    const SYS_EXIT_EXTENDED: u32 = 0x20;
    const SYS_EXIT_ADP_STOPPED_APPLICATIONEXIT: u32 = 0x20026;
    const SYS_OPEN: u32 = 0x01;
    const SYS_CLOSE: u32 = 0x02;
    const SYS_WRITEC: u32 = 0x03;
    const SYS_WRITE0: u32 = 0x04;
    const SYS_WRITE: u32 = 0x05;
    const SYS_READ: u32 = 0x06;
    const SYS_SEEK: u32 = 0x0a;
    const SYS_FLEN: u32 = 0x0c;
    const SYS_REMOVE: u32 = 0x0e;
    const SYS_RENAME: u32 = 0x0f;
    const SYS_TIME: u32 = 0x11;
    const SYS_ERRNO: u32 = 0x13;

    Ok(match (operation, parameter) {
        (SYS_EXIT, SYS_EXIT_ADP_STOPPED_APPLICATIONEXIT) => SemihostingCommand::ExitSuccess,
        (SYS_EXIT, reason) => SemihostingCommand::ExitError(ExitErrorDetails {
            reason,
            exit_status: None,
            subcode: None,
        }),

        (SYS_EXIT_EXTENDED, block_address) => {
            // Parameter points to a block of memory containing two 32-bit words.
            let mut buf = [0u32; 2];
            core.read_32(block_address as u64, &mut buf)?;
            let reason = buf[0];
            let subcode = buf[1];
            match (reason, subcode) {
                (SYS_EXIT_ADP_STOPPED_APPLICATIONEXIT, 0) => SemihostingCommand::ExitSuccess,
                (SYS_EXIT_ADP_STOPPED_APPLICATIONEXIT, exit_status) => {
                    SemihostingCommand::ExitError(ExitErrorDetails {
                        reason,
                        exit_status: Some(exit_status),
                        subcode: None,
                    })
                }
                (reason, subcode) => SemihostingCommand::ExitError(ExitErrorDetails {
                    reason,
                    exit_status: None,
                    subcode: Some(subcode),
                }),
            }
        }

        (SYS_GET_CMDLINE, block_address) => {
            // signal to target: status = failure, in case the application does not answer this request
            // -1 is the error value for SYS_GET_CMDLINE
            write_status(core, -1)?;
            SemihostingCommand::GetCommandLine(GetCommandLineRequest(Buffer::from_block_at(
                core,
                block_address,
            )?))
        }

        (SYS_OPEN, pointer) => {
            let [string, mode, str_len] = param(core, pointer)?;

            // signal to target: status = failure, in case the application does not answer this request
            // -1 is the error value for SYS_OPEN
            write_status(core, -1)?;
            SemihostingCommand::Open(OpenRequest {
                path: ZeroTerminatedString {
                    address: string,
                    length: Some(str_len),
                },
                mode: match mode {
                    0 => "r",
                    1 => "rb",
                    2 => "r+",
                    3 => "r+b",
                    4 => "w",
                    5 => "wb",
                    6 => "w+",
                    7 => "w+b",
                    8 => "a",
                    9 => "ab",
                    10 => "a+",
                    11 => "a+b",
                    _ => "unknown",
                },
            })
        }

        (SYS_CLOSE, pointer) => {
            let [handle] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            // -1 is the error value for SYS_CLOSE
            write_status(core, -1)?;
            SemihostingCommand::Close(CloseRequest { handle })
        }

        (SYS_WRITEC, pointer) => {
            SemihostingCommand::WriteConsole(WriteConsoleRequest(ZeroTerminatedString {
                address: pointer,
                length: Some(1),
            }))
            // no response is given
        }

        (SYS_WRITE0, pointer) => {
            SemihostingCommand::WriteConsole(WriteConsoleRequest(ZeroTerminatedString {
                address: pointer,
                length: None,
            }))
            // no response is given
        }

        (SYS_WRITE, pointer) => {
            let [handle, bytes, len] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::Write(WriteRequest { handle, bytes, len })
        }

        (SYS_READ, pointer) => {
            let [handle, bytes, len] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::Read(ReadRequest { handle, bytes, len })
        }

        (SYS_SEEK, pointer) => {
            let [handle, pos] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::Seek(SeekRequest { handle, pos })
        }

        (SYS_FLEN, pointer) => {
            let [handle] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::FileLength(FileLengthRequest { handle })
        }

        (SYS_REMOVE, pointer) => {
            let [path, len] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::Remove(RemoveRequest {
                path: ZeroTerminatedString {
                    address: path,
                    length: Some(len),
                },
            })
        }

        (SYS_RENAME, pointer) => {
            let [from_path, from_len, to_path, to_len] = param(core, pointer)?;
            // signal to target: status = failure, in case the application does not answer this request
            write_status(core, -1)?;
            SemihostingCommand::Rename(RenameRequest {
                from_path: ZeroTerminatedString {
                    address: from_path,
                    length: Some(from_len),
                },
                to_path: ZeroTerminatedString {
                    address: to_path,
                    length: Some(to_len),
                },
            })
        }

        (SYS_TIME, 0) => SemihostingCommand::Time(TimeRequest {}),

        (SYS_ERRNO, 0) => SemihostingCommand::Errno(ErrnoRequest {}),

        _ => {
            // signal to target: status = failure, in case the application does not answer this request
            // It is not guaranteed that a value of -1 will be treated as an error by the target, but it is a common value to indicate an error.
            write_status(core, -1)?;

            tracing::debug!(
                "Unknown semihosting operation={operation:04x} parameter={parameter:04x}"
            );
            SemihostingCommand::Unknown(UnknownCommandDetails {
                operation,
                parameter,
            })
        }
    })
}

fn param<const N: usize>(
    core: &mut dyn CoreInterface,
    pointer: u32,
) -> Result<[u32; N], crate::Error> {
    let mut buf = [0; N];
    core.read_32(pointer as u64, &mut buf)?;
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::architecture::arm::{
        ArmError,
        core::{CortexMState, armv7m::Armv7m, mock::MockProbe},
        sequences::DefaultArmSequence,
    };
    use crate::core::{CommonCoreState, CoreDriver};
    use crate::test::MockMemory;
    use crate::{BreakpointCause, CoreStatus, HaltReason};

    const ADDRESS: u32 = 0x2000_0000;

    #[test]
    fn write_reads_at_most_max_transfer_len() {
        let mut memory = MockMemory::new();
        memory.add_range(ADDRESS as u64, vec![b'a'; MAX_TRANSFER_LEN as usize]);
        let request = WriteRequest {
            handle: 1,
            bytes: ADDRESS,
            len: u32::MAX,
        };

        let bytes = request.read(&mut memory).unwrap();

        assert_eq!(bytes.len(), MAX_TRANSFER_LEN as usize);
    }

    #[test]
    fn unterminated_string_stops_at_max_string_len() {
        let mut memory = MockMemory::new();
        memory.add_range(ADDRESS as u64, vec![b'a'; MAX_STRING_LEN]);
        let string = ZeroTerminatedString {
            address: ADDRESS,
            length: None,
        };

        assert_eq!(string.read(&mut memory).unwrap().len(), MAX_STRING_LEN);
    }

    #[test]
    fn string_with_length_stops_at_max_string_len() {
        let mut memory = MockMemory::new();
        memory.add_range(ADDRESS as u64, vec![b'a'; MAX_STRING_LEN]);
        let string = ZeroTerminatedString {
            address: ADDRESS,
            length: Some(u32::MAX),
        };

        assert_eq!(string.read(&mut memory).unwrap().len(), MAX_STRING_LEN);
    }

    // Debug registers, ARMv7-M ARM (DDI 0403E.e) C1.6
    const DHCSR: u64 = 0xE000_EDF0;
    const DCRSR: u64 = 0xE000_EDF4;
    const DCRDR: u64 = 0xE000_EDF8;
    const DFSR: u64 = 0xE000_ED30;
    const MVFR0: u64 = 0xE000_EF40;
    const S_HALT: u32 = 1 << 17;
    // DHCSR.C_DEBUGEN: a core whose debug was not reset since the attach
    const C_DEBUGEN: u32 = 1 << 0;
    const S_REGRDY: u32 = 1 << 16;
    const REGWNR: u32 = 1 << 16;
    const DFSR_BKPT: u32 = 1 << 1;
    const DFSR_CLEAR_ALL: u32 = 0b11111;
    const R0: u32 = 0;
    const R1: u32 = 1;
    const FAILED: u32 = -1i32 as u32;

    const SYS_CLOSE: u32 = 0x02;
    const SYS_EXIT_EXTENDED: u32 = 0x20;
    const ADP_STOPPED_APPLICATIONEXIT: u32 = 0x20026;

    fn expect_register_read(probe: &mut MockProbe, register: u32, value: u32) {
        probe.expected_write(DCRSR, register);
        probe.expected_read(DHCSR, S_REGRDY);
        probe.expected_read(DCRDR, value);
    }

    // Decodes r0 = operation, r1 = parameter on an Armv7-M core halted at a
    // BKPT. The probe takes the r0 and r1 reads, then only the accesses
    // `then` lists, in order: any other access, or a listed one left over,
    // panics.
    fn decode(
        operation: u32,
        parameter: u32,
        then: impl FnOnce(&mut MockProbe),
    ) -> Result<SemihostingCommand, Error> {
        let mut probe = MockProbe::new(0);
        probe.expected_read(DHCSR, S_HALT);
        probe.expected_read(DFSR, DFSR_BKPT);
        probe.expected_write(DFSR, DFSR_CLEAR_ALL);
        probe.expected_read(MVFR0, 0);
        expect_register_read(&mut probe, R0, operation);
        expect_register_read(&mut probe, R1, parameter);
        then(&mut probe);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = Armv7m::new(
            Box::new(probe),
            &mut state,
            &mut common,
            DefaultArmSequence::create(),
        )
        .unwrap();
        decode_semihosting_syscall(&mut core)
    }

    // The debug port refuses an unaligned word read before any bus access;
    // the probe stands in for it. r0 = -1 is the only write.
    #[test]
    fn an_unaligned_word_block_refused_as_not_aligned_is_unknown_with_r0_failed() {
        const PARAMETER: u32 = ADDRESS + 1;
        let command = decode(SYS_CLOSE, PARAMETER, |probe| {
            let refused = ArmError::alignment_error(PARAMETER.into(), 4);
            probe.expected_error(PARAMETER.into(), true, refused);
            probe.expected_write(DCRDR, FAILED);
            probe.expected_write(DCRSR, REGWNR | R0);
            probe.expected_read(DHCSR, S_REGRDY);
        })
        .unwrap();

        assert_eq!(
            command,
            SemihostingCommand::Unknown(UnknownCommandDetails {
                operation: SYS_CLOSE,
                parameter: PARAMETER,
            })
        );
    }

    // newlib's exit call with an unaligned block, seen by status() on a
    // core halted at its BKPT 0xAB: still halted at a semihosting call
    // the debugger cannot decode, r0 = -1 the only write
    #[test]
    fn status_at_an_exit_call_whose_block_is_refused_is_an_unknown_call() {
        const PC: u32 = 15;
        const CALL_AT: u32 = 0x0800_0102;
        const BKPT_0XAB: u32 = 0xBEAB << 16;
        let mut probe = MockProbe::new(0);
        probe.expected_read(DHCSR, S_HALT);
        probe.expected_read(DFSR, DFSR_BKPT);
        probe.expected_write(DFSR, DFSR_CLEAR_ALL);
        probe.expected_read(MVFR0, 0);
        probe.expected_read(DHCSR, S_HALT | C_DEBUGEN);
        probe.expected_read(DFSR, DFSR_BKPT);
        probe.expected_write(DFSR, DFSR_CLEAR_ALL);
        expect_register_read(&mut probe, PC, CALL_AT);
        probe.expected_read(u64::from(CALL_AT & !3), BKPT_0XAB);
        expect_register_read(&mut probe, R0, SYS_EXIT_EXTENDED);
        expect_register_read(&mut probe, R1, ADP_STOPPED_APPLICATIONEXIT);
        let block = u64::from(ADP_STOPPED_APPLICATIONEXIT);
        probe.expected_error(block, true, ArmError::alignment_error(block, 4));
        probe.expected_write(DCRDR, FAILED);
        probe.expected_write(DCRSR, REGWNR | R0);
        probe.expected_read(DHCSR, S_REGRDY);
        let mut state = CortexMState::new();
        let mut common = CommonCoreState::new(0);
        let mut core = Armv7m::new(
            Box::new(probe),
            &mut state,
            &mut common,
            DefaultArmSequence::create(),
        )
        .unwrap();

        let status = core.status().unwrap();

        let unknown = SemihostingCommand::Unknown(UnknownCommandDetails {
            operation: SYS_EXIT_EXTENDED,
            parameter: ADP_STOPPED_APPLICATIONEXIT,
        });
        assert_eq!(
            status,
            CoreStatus::Halted(HaltReason::Breakpoint(BreakpointCause::Semihosting(
                unknown
            )))
        );
    }

    // A lost probe on an aligned block is still an error, with no r0 write
    #[test]
    fn a_failed_read_of_an_aligned_block_is_an_error() {
        let result = decode(SYS_CLOSE, ADDRESS, |probe| {
            probe.expected_error(ADDRESS.into(), true, ArmError::Timeout);
        });

        assert!(matches!(result, Err(Error::Timeout)), "{result:?}");
    }

    #[test]
    fn too_large_buffer_fails_before_it_reads() {
        // The memory is empty, so a read panics.
        let mut memory = MockMemory::new();
        let buffer = Buffer {
            buffer_location: ADDRESS,
            address: ADDRESS,
            len: MAX_BUFFER_LEN + 1,
        };

        assert!(buffer.read(&mut memory).is_err());
    }
}

// Console string reads on a memory whose readable part ends
#[cfg(test)]
mod console_string_tests {
    use super::*;

    const BASE: u64 = 0x2000_0000;
    const BLOCK: usize = 128;

    /// Readable bytes at `BASE`; a read that runs past them fails. Each read is recorded.
    struct EdgedMemory {
        bytes: Vec<u8>,
        reads: Vec<(u64, usize)>,
    }

    impl EdgedMemory {
        fn new(bytes: Vec<u8>) -> Self {
            Self {
                bytes,
                reads: Vec::new(),
            }
        }

        fn end(&self) -> u64 {
            BASE + self.bytes.len() as u64
        }
    }

    impl MemoryInterface for EdgedMemory {
        fn read(&mut self, address: u64, data: &mut [u8]) -> Result<(), Error> {
            self.reads.push((address, data.len()));
            if address < BASE || address + data.len() as u64 > self.end() {
                return Err(Error::Other(format!("unreadable at {address:#x}")));
            }
            let at = (address - BASE) as usize;
            data.copy_from_slice(&self.bytes[at..at + data.len()]);
            Ok(())
        }
        fn supports_native_64bit_access(&mut self) -> bool {
            false
        }
        fn read_64(&mut self, _: u64, _: &mut [u64]) -> Result<(), Error> {
            unimplemented!("reads go through read")
        }
        fn read_32(&mut self, _: u64, _: &mut [u32]) -> Result<(), Error> {
            unimplemented!("reads go through read")
        }
        fn read_16(&mut self, _: u64, _: &mut [u16]) -> Result<(), Error> {
            unimplemented!("reads go through read")
        }
        fn read_8(&mut self, _: u64, _: &mut [u8]) -> Result<(), Error> {
            unimplemented!("reads go through read")
        }
        fn write_64(&mut self, _: u64, _: &[u64]) -> Result<(), Error> {
            unimplemented!("a string read writes nothing")
        }
        fn write_32(&mut self, _: u64, _: &[u32]) -> Result<(), Error> {
            unimplemented!("a string read writes nothing")
        }
        fn write_16(&mut self, _: u64, _: &[u16]) -> Result<(), Error> {
            unimplemented!("a string read writes nothing")
        }
        fn write_8(&mut self, _: u64, _: &[u8]) -> Result<(), Error> {
            unimplemented!("a string read writes nothing")
        }
        fn supports_8bit_transfers(&self) -> Result<bool, Error> {
            Ok(true)
        }
        fn flush(&mut self) -> Result<(), Error> {
            Ok(())
        }
    }

    fn string_at(address: u64) -> ZeroTerminatedString {
        ZeroTerminatedString {
            address: address as u32,
            length: None,
        }
    }

    // Text bytes, a zero at `zero`, then `fill` up to `len`
    fn memory(text: &[u8], zero: usize, len: usize, fill: u8) -> EdgedMemory {
        let mut bytes = vec![fill; len];
        bytes[..text.len()].copy_from_slice(text);
        bytes[zero] = 0;
        EdgedMemory::new(bytes)
    }

    #[test]
    fn console_bytes_come_back_raw_and_read_still_converts() {
        let text = [0xC2, 0xB0, 0xFF];
        let mut memory = memory(&text, text.len(), 2 * BLOCK, b'x');
        assert_eq!(string_at(BASE).read_bytes(&mut memory).unwrap(), text);
        assert_eq!(string_at(BASE).read(&mut memory).unwrap(), "\u{B0}\u{FFFD}");
    }

    #[test]
    fn a_string_ending_near_the_end_of_readable_memory_is_read_in_full() {
        let readable = 64;
        let text = vec![b'a'; readable - 4];
        let mut memory = memory(&text, text.len(), readable, 0);
        let bytes = string_at(BASE).read_bytes(&mut memory).unwrap();
        assert_eq!(bytes, text);
        assert_eq!(
            memory.reads[0],
            (BASE, BLOCK),
            "the block read is tried first"
        );
        assert!(
            memory.reads[1..].iter().all(|&(_, len)| len <= 4),
            "then small reads only: {:x?}",
            memory.reads
        );
    }

    #[test]
    fn an_unreadable_byte_before_the_zero_fails_with_the_error_of_its_small_read() {
        let readable = 64;
        let mut memory = EdgedMemory::new(vec![b'a'; readable]);
        let error = string_at(BASE).read_bytes(&mut memory).unwrap_err();
        let end = memory.end();
        assert_eq!(*memory.reads.last().unwrap(), (end, 4));
        assert_eq!(
            error.to_string(),
            Error::Other(format!("unreadable at {end:#x}")).to_string()
        );
    }

    #[test]
    fn a_readable_string_longer_than_a_block_is_read_in_blocks() {
        let zero = 2 * BLOCK + 44;
        let text = vec![b'b'; zero];
        let mut memory = memory(&text, zero, 4 * BLOCK, b'c');
        assert_eq!(string_at(BASE).read_bytes(&mut memory).unwrap(), text);
        let blocks: Vec<_> = (0..3).map(|n| (BASE + (n * BLOCK) as u64, BLOCK)).collect();
        assert_eq!(memory.reads, blocks);
    }

    #[test]
    fn an_unaligned_string_is_read_in_bytes_to_the_word_boundary_then_in_words() {
        let readable = 64;
        let start = BASE + 1;
        let mut bytes = vec![b'd'; readable];
        bytes[20] = 0;
        let mut memory = EdgedMemory::new(bytes);
        assert_eq!(
            string_at(start).read_bytes(&mut memory).unwrap(),
            vec![b'd'; 19]
        );
        let small = &memory.reads[1..];
        assert_eq!(
            &small[..4],
            &[(BASE + 1, 1), (BASE + 2, 1), (BASE + 3, 1), (BASE + 4, 4)],
            "{:x?}",
            memory.reads
        );
        assert!(
            small[3..]
                .windows(2)
                .all(|w| w[1].0 == w[0].0 + 4 && w[1].1 == 4),
            "{:x?}",
            memory.reads
        );
    }
}
