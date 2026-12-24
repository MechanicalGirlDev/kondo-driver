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
    /// The word `0x7FFF`, whose meaning the sources contradict. Only
    /// [`HoldMayFree`] confirms it; [`PersistentWrite`] does not.
    HoldMayFree,
}

impl core::fmt::Display for Hazard {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Storage => "writes what the board keeps",
            Self::HomePosition => "writes home positions",
            Self::ServoSettings => "changes servo settings",
            Self::SystemState => "writes board state",
            Self::Forbidden => "Kondo says this command must not be used",
            Self::HoldMayFree => HoldMayFree::TEXT,
        })
    }
}

/// Proof that the caller knows that `0x7FFF` may switch the torque off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HoldMayFree(());

impl HoldMayFree {
    /// What is being accepted.
    pub const TEXT: &str = "0x7FFF: the firmware reference p.17 calls +32767 FREE, \
        Kondo's Rcb4BaseLib calls it HOLD";

    /// The caller accepts that the servo may go limp instead of holding.
    #[must_use]
    pub const fn i_accept_that_0x7fff_may_free_the_servo() -> Self {
        Self(())
    }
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
