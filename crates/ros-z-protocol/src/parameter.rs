//! Wire types for a single remote parameter value read.

use serde::{Deserialize, Serialize};

pub const GET_VALUE_SERVICE_TYPE: &str = "ros_z_parameter::GetNodeParameterValue";
pub const GET_VALUE_REQUEST_TYPE: &str = "ros_z_parameter::GetNodeParameterValueRequest";
pub const GET_VALUE_RESPONSE_TYPE: &str = "ros_z_parameter::GetNodeParameterValueResponse";

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GetNodeParameterValueRequest {
    pub path: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GetNodeParameterValueResponse {
    pub success: bool,
    pub message: String,
    pub revision: u64,
    pub path: String,
    pub effective_source_layer: String,
    pub value_json: String,
}
