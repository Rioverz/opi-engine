Added `FlashLoader::written_skipped_sections`, which lists the ELF sections that `skip_sections` named but that are written anyway, because they share a load segment with a section it did not name.
