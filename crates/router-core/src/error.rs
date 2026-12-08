//! The error type of the core's fallible entry points. The core has no
//! Python dependency, so it cannot return a Python exception itself.
//! Each variant names the Python exception the binding raises for it
//! (`py_err` in `router-py`); the message is carried unchanged.

use std::fmt;

/// An error of one of the core's fallible entry points. The variant
/// decides which Python exception the binding raises.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RouterError {
    /// An invalid configuration or argument value; Python `ValueError`.
    Config(String),
}

impl RouterError {
    /// The message without the kind.
    pub fn message(&self) -> &str {
        match self {
            RouterError::Config(message) => message,
        }
    }
}

impl fmt::Display for RouterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.message())
    }
}

impl std::error::Error for RouterError {}
