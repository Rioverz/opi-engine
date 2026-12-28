Fixed erase and program on 256 KB STM32G47x devices: they use the
flash algorithm that reads flash size and bank mode from the chip
and reports program errors.
