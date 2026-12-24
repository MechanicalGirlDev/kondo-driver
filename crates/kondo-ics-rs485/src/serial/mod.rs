//! Serial communication module

mod eeprom;
#[cfg(any(test, feature = "testing"))]
pub mod fake;
pub mod port;
pub mod transaction;

pub use eeprom::EepromWrite;
pub use port::IcsSerialPort;
pub use transaction::IcsTransaction;
