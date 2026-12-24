Armv6-M now refuses a hardware breakpoint at or above 0x2000_0000 with `ArmError::UnsupportedBreakpointAddress`, as Armv7-M does, in place of an untyped error.
