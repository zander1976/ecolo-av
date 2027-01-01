//! A parameter read once, at the start, that stays declared.
//!
//! In rclrs a parameter lives as long as its handle, by design: `.read_only()?.get()` reads the
//! value and then undeclares it, so `ros2 param list` no longer shows what the node runs with
//! (ros2-rust issue 720). [`Keep::keep`] reads it and leaves it declared:
//!
//! ```ignore
//! let period = node.declare_parameter("period").default(2.0).read_only()?.keep();
//! ```
//!
//! Only for a read-only one. A parameter somebody may change needs its handle, to be read again.

use rclrs::{ParameterVariant, ReadOnlyParameter};

/// Reads a parameter and leaves it declared for as long as its node.
pub trait Keep<T> {
    /// The value. The parameter can still be read from outside, and still can't be set.
    fn keep(self) -> T;
}

impl<T: ParameterVariant> Keep<T> for ReadOnlyParameter<T> {
    fn keep(self) -> T {
        let value = self.get();
        // Its handle's `drop` is what undeclares it. A few bytes a parameter, once, in a
        // program whose node lives as long as it does.
        std::mem::forget(self);
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rclrs::{Context, CreateBasicExecutor};

    #[test]
    fn a_kept_parameter_is_still_seen_and_still_refuses() -> anyhow::Result<()> {
        let node = Context::default()
            .create_basic_executor()
            .create_node("kept_param_test")?;
        let speed: f64 = node
            .declare_parameter("speed")
            .default(1.5)
            .read_only()?
            .keep();
        let seen = node.use_undeclared_parameters();
        assert_eq!((speed, seen.get::<f64>("speed")), (1.5, Some(1.5)));
        assert!(seen.set("speed", 2.0).is_err());
        Ok(())
    }
}
