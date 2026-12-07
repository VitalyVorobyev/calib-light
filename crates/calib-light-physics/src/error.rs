use thiserror::Error;

/// Errors returned by `calib-light-core` operations.
#[derive(Debug, Error)]
pub enum CoreError {
    /// Invalid user-supplied or deserialized configuration.
    #[error("invalid configuration: {0}")]
    InvalidConfig(String),
    /// Singular or invalid optical/geometric transform.
    #[error("singular transform: {0}")]
    SingularTransform(String),
    /// Referenced camera or resource ID was not found.
    #[error("not found: {0}")]
    NotFound(String),
    /// Failed to parse or import an external JSON document.
    #[error("import error: {0}")]
    ImportError(String),
}
