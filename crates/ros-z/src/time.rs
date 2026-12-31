use std::{
    fmt,
    ops::{Add, Sub},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use serde::{Deserialize, Serialize};

use crate::{Message, SerdeCdrCodec};
use ros_z_schema::{SchemaError, TypeDef, TypeName};

/// A clock-relative instant used throughout ros-z.
///
/// `Time` is intentionally generic: it represents an instant on some clock's
/// timeline and only becomes wallclock time when interpreted through a
/// wallclock-backed `Clock` or converted with [`Time::from_wallclock`] /
/// [`Time::to_wallclock`].
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct Time {
    since_origin: Duration,
}

impl Message for Time {
    type Codec = SerdeCdrCodec<Self>;

    fn type_name() -> String {
        "ros_z::Time".to_string()
    }
}

impl crate::schema::MessageSchema for Time {
    fn build_schema(builder: &mut crate::schema::SchemaBuilder) -> Result<TypeDef, SchemaError> {
        let duration = duration_schema(builder)?;
        let name = TypeName::new(Self::type_name())?;
        builder.define_struct(name, |fields| {
            fields.field_with_shape("duration", duration);
            Ok(())
        })
    }
}

fn duration_schema(builder: &mut crate::schema::SchemaBuilder) -> Result<TypeDef, SchemaError> {
    let name = TypeName::new("builtin_interfaces::Duration")?;
    builder.define_struct(name, |fields| {
        fields.field::<u64>("secs")?;
        fields.field::<u32>("nanos")?;
        Ok(())
    })
}

impl fmt::Debug for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Time")
            .field("secs", &self.since_origin.as_secs())
            .field("nanos", &self.since_origin.subsec_nanos())
            .finish()
    }
}

impl Time {
    pub fn zero() -> Self {
        Self {
            since_origin: Duration::ZERO,
        }
    }

    /// Convert a wallclock timestamp into a `Time` instant.
    pub fn from_wallclock(time: SystemTime) -> Self {
        let since_origin = time.duration_since(UNIX_EPOCH).unwrap_or(Duration::ZERO);
        Self { since_origin }
    }

    #[deprecated(note = "use Time::from_wallclock instead")]
    pub fn from_system_time(time: SystemTime) -> Self {
        Self::from_wallclock(time)
    }

    /// Construct a `Time` from a raw nanosecond count on the active timeline.
    pub fn from_nanos(nanos: i64) -> Self {
        let nanos = u64::try_from(nanos).unwrap_or_default();
        Self {
            since_origin: Duration::from_nanos(nanos),
        }
    }

    #[deprecated(note = "use Time::from_nanos instead")]
    pub fn from_unix_nanos(nanos: i64) -> Self {
        Self::from_nanos(nanos)
    }

    /// Interpret this instant as wallclock time.
    pub fn to_wallclock(self) -> SystemTime {
        UNIX_EPOCH + self.since_origin
    }

    #[deprecated(note = "use Time::to_wallclock instead")]
    pub fn to_system_time(self) -> SystemTime {
        self.to_wallclock()
    }

    /// Return the raw nanosecond position of this instant on its timeline.
    pub fn as_nanos(self) -> i64 {
        self.since_origin.as_nanos().min(i64::MAX as u128) as i64
    }

    #[deprecated(note = "use Time::as_nanos instead")]
    pub fn as_unix_nanos(self) -> i64 {
        self.as_nanos()
    }

    pub fn saturating_add(self, duration: Duration) -> Self {
        Self {
            since_origin: self.since_origin.saturating_add(duration),
        }
    }

    pub fn saturating_sub(self, duration: Duration) -> Self {
        Self {
            since_origin: self.since_origin.saturating_sub(duration),
        }
    }

    pub fn duration_since(self, earlier: Time) -> Duration {
        self.since_origin.saturating_sub(earlier.since_origin)
    }

    /// Absolute duration between two clock-relative instants.
    pub fn abs_diff(self, other: Time) -> Duration {
        if self >= other {
            self.duration_since(other)
        } else {
            other.duration_since(self)
        }
    }
}

impl From<SystemTime> for Time {
    fn from(value: SystemTime) -> Self {
        Self::from_wallclock(value)
    }
}

impl Add<Duration> for Time {
    type Output = Self;

    fn add(self, rhs: Duration) -> Self::Output {
        self.saturating_add(rhs)
    }
}

impl Sub<Duration> for Time {
    type Output = Self;

    fn sub(self, rhs: Duration) -> Self::Output {
        self.saturating_sub(rhs)
    }
}

impl Default for Time {
    fn default() -> Self {
        Self::zero()
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod clock;
#[cfg(not(target_arch = "wasm32"))]
pub use clock::*;
