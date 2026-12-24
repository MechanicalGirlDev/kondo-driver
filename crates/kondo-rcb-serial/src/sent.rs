//! What the send-only path can say.

/// Times each frame of the send-only path goes out.
pub const REPEATS: usize = 3;

/// Frames handed to the serial driver. **Sent, not acknowledged**: nothing says that
/// the board received them, accepted them, or that a servo is limp. The client is
/// left desynchronised.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "nothing was acknowledged"]
pub struct Sent {
    /// Frames written, repeats included.
    pub frames: usize,
}
