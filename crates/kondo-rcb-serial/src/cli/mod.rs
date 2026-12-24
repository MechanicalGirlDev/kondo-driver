//! CLI for bring-up.

pub mod args;
pub mod commands;

pub use args::{Cli, Commands};
pub use commands::run;
