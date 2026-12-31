use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default, ros_z::Message)]
#[message(name = "ros_z_parameter::ParameterTimestamp")]
pub struct ParameterTimestamp {
    pub sec: i64,
    pub nanosec: u32,
}

pub type ParameterKey = String;
pub type FieldPath = String;
pub type LayerPath = String;
pub type ProvenanceMap = BTreeMap<FieldPath, LayerPath>;
