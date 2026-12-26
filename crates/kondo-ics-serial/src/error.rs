//! Error type definitions

use kondo_ics::ServoId;
use thiserror::Error;

/// CLI application error type
#[derive(Error, Debug)]
#[allow(dead_code)]
pub enum CliError {
    /// Serial port error
    #[error("Serial port error: {0}")]
    Serial(#[from] serialport::Error),

    /// I/O error
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    /// ICS protocol error
    #[error("ICS protocol error: {0}")]
    Ics(kondo_ics::Error),

    /// Timeout
    #[error("Timeout: no response")]
    Timeout,

    /// Invalid argument
    #[error("Invalid argument: {0}")]
    InvalidArgument(String),

    /// Servo not found
    #[error("Servo not found: ID {0}")]
    ServoNotFound(u8),

    /// File error
    #[error("File error: {0}")]
    File(String),

    /// Unexpected response
    #[error("Unexpected response: {0}")]
    UnexpectedResponse(String),

    /// A persistent write failed; [`WriteStage`] says whether the servo may
    /// have been changed.
    #[error("{stage}: {source}")]
    WriteFailed {
        /// How far the write got.
        stage: WriteStage,
        /// What went wrong there.
        source: Box<CliError>,
    },

    /// Some servo of a scan answered with something that is not a valid reply.
    /// The other IDs were still asked.
    #[error("{}", describe_scan(found, garbled))]
    ScanIncomplete {
        /// IDs that answered correctly.
        found: Vec<ServoId>,
        /// IDs that answered wrongly, with the reason. There may be a servo there.
        garbled: Vec<(ServoId, CliError)>,
    },
}

fn describe_scan(found: &[ServoId], garbled: &[(ServoId, CliError)]) -> String {
    let list = |ids: &mut dyn Iterator<Item = ServoId>| {
        let ids: Vec<String> = ids.map(|id| id.value().to_string()).collect();
        if ids.is_empty() {
            "none".into()
        } else {
            ids.join(", ")
        }
    };
    let reasons: Vec<String> = garbled
        .iter()
        .map(|(id, error)| format!("\n  ID {}: {error}", id.value()))
        .collect();
    format!(
        "scan: garbled reply from ID {}; answered: {}{}",
        list(&mut garbled.iter().map(|(id, _)| *id)),
        list(&mut found.iter().copied()),
        reasons.concat()
    )
}

/// Where an EEPROM or ID write failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteStage {
    /// Reading the EEPROM in front of a write. Nothing was written.
    ReadBeforeWrite,
    /// The acknowledge of an EEPROM write. The write may have happened.
    Acknowledge,
    /// Reading back an acknowledged EEPROM write, or comparing what was read.
    ReadBack,
    /// The reply to an ID write. The write may have happened.
    IdAcknowledge,
}

impl core::fmt::Display for WriteStage {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let (what, state) = match self {
            Self::ReadBeforeWrite => (
                "EEPROM write: reading before the write failed, so nothing was written",
                false,
            ),
            Self::Acknowledge => (
                "EEPROM write: no valid acknowledge; the EEPROM may have been written",
                true,
            ),
            Self::ReadBack => (
                "EEPROM write: acknowledged, but the read-back after the write failed",
                true,
            ),
            Self::IdAcknowledge => (
                "ID write: no valid acknowledge; the ID may have been changed",
                true,
            ),
        };
        f.write_str(what)?;
        if state {
            f.write_str("; the servo's state is unknown: power-cycle it and read it again")?;
        }
        Ok(())
    }
}

impl CliError {
    /// Wrap `source` as the failure of a persistent write at `stage`.
    pub(crate) fn write_failed(stage: WriteStage) -> impl FnOnce(Self) -> Self {
        move |source| Self::WriteFailed {
            stage,
            source: Box::new(source),
        }
    }
}

impl From<kondo_ics::Error> for CliError {
    fn from(err: kondo_ics::Error) -> Self {
        Self::Ics(err)
    }
}

/// Result type alias
pub type Result<T> = core::result::Result<T, CliError>;
