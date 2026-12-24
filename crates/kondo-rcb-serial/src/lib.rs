//! Serial transport and transactions for the Kondo RCB-4 and RCB-3 boards.
//!
//! Every failure of an exchange (timeout, bad frame, I/O error) latches the client as
//! desynchronised, because neither protocol lets a late reply be told apart from the
//! next one in all cases. Call `recover` before the next request. FREE and stopping
//! have `send_*` methods that need neither a reply nor recovery.
//!
//! An ACK only says that the board accepted a frame.

extern crate alloc;

pub mod cli;
pub mod error;
pub mod identify;
mod link;
pub mod rcb3;
pub mod rcb4;
mod sent;

#[cfg(any(test, feature = "testing"))]
pub mod fake;

pub use error::{Error, Result};
pub use identify::{Board, identify};
pub use kondo_rcb;
pub use rcb3::Rcb3;
pub use rcb4::Rcb4;
pub use sent::{REPEATS, Sent};
