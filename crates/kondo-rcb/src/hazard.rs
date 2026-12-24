//! Classification of operations that must not happen by accident.

/// Why a command needs an explicit confirmation before a transport sends it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Hazard {
    /// Writes ROM/EEPROM, or a setting the board keeps.
    Storage,
    /// Writes home positions (trim).
    HomePosition,
    /// Changes settings stored in or sent to a servo.
    ServoSettings,
    /// Writes board system state: system register (which holds both baud rates),
    /// program counter, servo assignment table or servo registers.
    SystemState,
    /// A command Kondo documents as "must not be used".
    Forbidden,
}

/// Proof that the caller meant to run a hazardous command.
///
/// Transports refuse hazardous commands unless this value is passed to the
/// `*_confirmed` method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistentWrite(());

impl PersistentWrite {
    /// The caller states that changing the board or servo settings is intended.
    #[must_use]
    pub const fn i_intend_to_change_the_board() -> Self {
        Self(())
    }
}
