Fixed reading a zero-terminated semihosting string that ends close to memory the probe cannot read: it is read in bytes up to the first word boundary, then in words, and stops at the zero.
