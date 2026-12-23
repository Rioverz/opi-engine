ST-Link 16-bit and 32-bit memory reads and writes at an unaligned address now fail with `Error::MemoryNotAligned`, as the `MemoryInterface` docs promise, instead of a probe-specific error.
