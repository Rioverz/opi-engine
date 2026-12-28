//! What a flash operation did to the target.

/// What a flash operation did to the target, as far as probe-rs ran it.
///
/// A fact that a step may have done something is set when the step starts, so a step that
/// fails part way counts. `CoreEffects::reset` is set only once the reset returned `Ok`.
///
/// Halting a core and writing an image to RAM are not reported.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TargetEffects {
    /// One entry per core that a flash algorithm or a host flash sequence used, or that
    /// probe-rs reset before it wrote an image that boots from RAM.
    pub cores: Vec<CoreEffects>,
    /// A host-side flash sequence was started (its `prepare_flash` was called).
    pub host_sequence_ran: bool,
    /// The chip's own erase code was started: the debug erase sequence or a host-side `erase_all`.
    pub erase_sequence_ran: bool,
    /// The flash algorithms whose chip erase was started, by name, in order. A chip erase
    /// was started if this is not empty or `erase_sequence_ran` is set.
    ///
    /// With a debug erase sequence or a host-side flash sequence, one erase covers the
    /// flash of every algorithm, and this names only the algorithm whose flasher started it.
    pub chip_erased_algorithms: Vec<String>,
}

/// What a flash operation did to one core.
///
/// With `EraseOptions::keep_core` the registers, RAM and run state are restored after a
/// successful erase. The facts still say what ran.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct CoreEffects {
    /// The index of the core.
    pub core: usize,
    /// probe-rs started to write a flash algorithm into target RAM for this core.
    pub algorithm_loaded: bool,
    /// probe-rs reset and halted this core, and the reset and halt returned `Ok`: to load
    /// a flash algorithm, or before it writes an image that boots from RAM.
    ///
    /// This records the resets probe-rs runs for this core. A system reset, which is the
    /// default Cortex-M reset, may also reset the other cores of the chip, and their
    /// entries do not record that. See `unrecorded_reset_possible`.
    pub reset: bool,
    /// After the last `reset` of this core, or at all if `reset` is false, probe-rs ran a
    /// flash algorithm routine on it or a host flash sequence for it.
    ///
    /// A debug erase sequence may run code on the core too. See
    /// `unrecorded_reset_possible`.
    pub ran_after_reset: bool,
    /// After the last `reset` of this core, or at all if `reset` is false, a step ran that
    /// may reset the target without probe-rs knowing: a host flash sequence for this core,
    /// the debug erase sequence from this core's flasher, a reset and halt of this core
    /// that returned an error, as the reset may have run before the halt failed, or a
    /// `keep_core` erase that found the core reset during the erase.
    ///
    /// Only the core of that step is marked, although such a reset may also reset the
    /// other cores of the chip.
    ///
    /// A reset that the chip makes during a flash algorithm routine, for example by a
    /// watchdog or by the routine itself, is not marked, apart from the `keep_core` erase
    /// above. `ran_after_reset` is set for such a core, so a caller that treats it as a
    /// possible reset stays right.
    pub unrecorded_reset_possible: bool,
    /// probe-rs started a step that may change flash for this core: an erase or program
    /// routine of a flash algorithm, the debug erase sequence from this core's flasher, or a
    /// host flash sequence, from its `prepare_flash` on. See
    /// [`TargetEffects::flash_change_possible`].
    pub flash_change_possible: bool,
}

impl TargetEffects {
    /// Returns `false` if no step that may change flash was started, on any core. probe-rs
    /// then started no erase or program step. A flash algorithm's `Init` is not counted as such a
    /// step, so an `Init` that changes non-volatile state is not reported.
    pub fn flash_change_possible(&self) -> bool {
        self.cores.iter().any(|core| core.flash_change_possible)
    }

    /// Returns the entry of `core`, and adds it if it is missing.
    pub(crate) fn core_mut(&mut self, core: usize) -> &mut CoreEffects {
        let index = match self.cores.iter().position(|entry| entry.core == core) {
            Some(index) => index,
            None => {
                self.cores.push(CoreEffects {
                    core,
                    ..Default::default()
                });
                self.cores.len() - 1
            }
        };
        &mut self.cores[index]
    }

    /// Records a chip erase by the flash algorithm `name`.
    pub(crate) fn chip_erase(&mut self, name: &str) {
        self.chip_erased_algorithms.push(name.to_owned());
    }

    /// Adds the effects of a later step.
    ///
    /// A reset of a core in the later step replaces what ran on that core before it.
    pub(crate) fn join(&mut self, later: TargetEffects) {
        for core in later.cores {
            let entry = self.core_mut(core.core);
            entry.algorithm_loaded |= core.algorithm_loaded;
            entry.flash_change_possible |= core.flash_change_possible;
            if core.reset {
                entry.reset = true;
                entry.ran_after_reset = core.ran_after_reset;
                entry.unrecorded_reset_possible = core.unrecorded_reset_possible;
            } else {
                entry.ran_after_reset |= core.ran_after_reset;
                entry.unrecorded_reset_possible |= core.unrecorded_reset_possible;
            }
        }
        self.host_sequence_ran |= later.host_sequence_ran;
        self.erase_sequence_ran |= later.erase_sequence_ran;
        self.chip_erased_algorithms
            .extend(later.chip_erased_algorithms);
    }
}

#[cfg(test)]
mod tests {
    use super::{CoreEffects, TargetEffects};

    fn core(core: usize) -> CoreEffects {
        CoreEffects {
            core,
            ..Default::default()
        }
    }

    fn one(entry: CoreEffects) -> TargetEffects {
        TargetEffects {
            cores: vec![entry],
            ..Default::default()
        }
    }

    // Reset and routine on core 0, the state a load then a routine leaves
    fn reset_and_ran() -> CoreEffects {
        CoreEffects {
            reset: true,
            ran_after_reset: true,
            ..core(0)
        }
    }

    #[test]
    fn a_later_reset_on_the_same_core_replaces_what_ran_before() {
        let mut effects = one(reset_and_ran());
        effects.join(one(CoreEffects {
            reset: true,
            ..core(0)
        }));
        assert_eq!(effects.cores.len(), 1);
        assert!(effects.cores[0].reset);
        assert!(!effects.cores[0].ran_after_reset);
    }

    #[test]
    fn a_later_step_without_a_reset_keeps_what_ran_before() {
        let mut effects = one(reset_and_ran());
        effects.join(one(core(0)));
        assert!(effects.cores[0].reset);
        assert!(effects.cores[0].ran_after_reset);
    }

    #[test]
    fn cores_stay_apart_and_an_unused_core_has_no_entry() {
        let mut effects = one(reset_and_ran());
        effects.join(one(CoreEffects {
            algorithm_loaded: true,
            ..core(1)
        }));
        assert_eq!(effects.cores.len(), 2);
        let first = effects.cores.iter().find(|e| e.core == 0).unwrap();
        let second = effects.cores.iter().find(|e| e.core == 1).unwrap();
        assert_eq!(*first, reset_and_ran());
        assert_eq!(
            *second,
            CoreEffects {
                algorithm_loaded: true,
                ..core(1)
            }
        );
        assert!(effects.cores.iter().all(|e| e.core != 2));
    }

    #[test]
    fn session_flags_or_and_erased_algorithms_append_in_order() {
        let mut effects = TargetEffects::default();
        effects.chip_erase("A");
        effects.host_sequence_ran = true;
        let mut later = TargetEffects::default();
        later.chip_erase("B");
        later.erase_sequence_ran = true;
        effects.join(later);
        assert!(effects.host_sequence_ran);
        assert!(effects.erase_sequence_ran);
        assert_eq!(effects.chip_erased_algorithms, ["A", "B"]);
        effects.join(TargetEffects::default());
        assert!(effects.host_sequence_ran && effects.erase_sequence_ran);
        assert_eq!(effects.chip_erased_algorithms, ["A", "B"]);
    }

    #[test]
    fn an_unrecorded_reset_is_replaced_by_a_later_reset_and_ored_otherwise() {
        let possible = || CoreEffects {
            unrecorded_reset_possible: true,
            ..core(0)
        };
        let mut replaced = one(possible());
        replaced.join(one(CoreEffects {
            reset: true,
            ..core(0)
        }));
        assert!(!replaced.cores[0].unrecorded_reset_possible);

        let mut kept = one(possible());
        kept.join(one(core(0)));
        assert!(kept.cores[0].unrecorded_reset_possible);

        let mut added = one(core(0));
        added.join(one(possible()));
        assert!(added.cores[0].unrecorded_reset_possible);
    }
}
