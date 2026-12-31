#[cfg(not(target_arch = "wasm32"))]
use std::time::Duration;

#[cfg(not(target_arch = "wasm32"))]
use tracing::{debug, warn};

#[cfg(not(target_arch = "wasm32"))]
use super::{
    discovery::TopicSchemaCandidate,
    schema_wire::{GetSchema, GetSchemaRequest},
};
use super::{error::DynamicError, schema::Schema, schema_wire::GetSchemaResponse};
#[cfg(not(target_arch = "wasm32"))]
use crate::endpoint_builder::{EndpointBuilderContext, service_endpoint_type};
use crate::entity::SchemaHash;
#[cfg(not(target_arch = "wasm32"))]
use crate::{service::ServiceClientBuilder, topic_name::qualify_remote_private_service_name};
use std::sync::Arc;

fn response_schema(response: &GetSchemaResponse) -> Result<Schema, DynamicError> {
    response
        .schema
        .validate()
        .map_err(|error| DynamicError::schema("reading schema service response", error))?;
    Ok(Arc::new(response.schema.clone()))
}

fn bundle_root_name(bundle: &ros_z_schema::SchemaBundle) -> Result<&str, DynamicError> {
    let ros_z_schema::TypeDef::Named(name) = &bundle.root else {
        return Err(DynamicError::SerializationError(
            "schema response root is not a named type".into(),
        ));
    };
    Ok(name.as_str())
}

#[cfg(not(target_arch = "wasm32"))]
fn request_schema_hash(discovered_hash: &SchemaHash) -> String {
    discovered_hash.to_hash_string()
}

#[cfg(not(target_arch = "wasm32"))]
fn build_schema_request(candidate: &TopicSchemaCandidate) -> GetSchemaRequest {
    GetSchemaRequest {
        root_type_name: candidate.type_name.clone(),
        schema_hash: request_schema_hash(&candidate.schema_hash),
    }
}

fn response_schema_hash(response: &GetSchemaResponse) -> Result<SchemaHash, DynamicError> {
    SchemaHash::from_hash_string(&response.schema_hash).map_err(|error| {
        DynamicError::SerializationError(format!(
            "schema response returned invalid schema_hash '{}': {error}",
            response.schema_hash
        ))
    })
}

fn validate_response_hash(
    response: &GetSchemaResponse,
    expected_hash: Option<SchemaHash>,
) -> Result<SchemaHash, DynamicError> {
    let declared_hash = response_schema_hash(response)?;
    let schema_hash = ros_z_schema::compute_hash(&response.schema)
        .map_err(|error| DynamicError::schema("hashing schema service response", error))?;

    if declared_hash != schema_hash {
        return Err(DynamicError::SerializationError(format!(
            "schema_hash '{}' does not match bundle hash '{}'",
            response.schema_hash,
            schema_hash.to_hash_string()
        )));
    }

    if let Some(expected_hash) = expected_hash
        && expected_hash != declared_hash
    {
        return Err(DynamicError::SerializationError(format!(
            "requested hash '{}' does not match response schema hash '{}' for '{}'",
            expected_hash.to_hash_string(),
            declared_hash.to_hash_string(),
            bundle_root_name(&response.schema)?
        )));
    }

    Ok(declared_hash)
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) async fn query_schema(
    context: &EndpointBuilderContext,
    candidate: &TopicSchemaCandidate,
    timeout: Duration,
) -> Result<(String, Schema, SchemaHash), DynamicError> {
    debug!(
        "[SCH] Querying schema: node={}/{}, type={}",
        candidate.namespace, candidate.node_name, candidate.type_name
    );

    let service_name = candidate.schema_service_name("querying remote schema")?;
    let node_fqn =
        qualify_remote_private_service_name("", &candidate.namespace, &candidate.node_name)
            .map_err(|error| DynamicError::name("querying remote schema", error))?;

    let client = ServiceClientBuilder::<GetSchema>::new(
        context.clone(),
        service_name.clone(),
        service_endpoint_type::<GetSchema>(),
    )
    .build()
    .await
    .map_err(|error| DynamicError::runtime("create schema service client", error))?;
    let request = build_schema_request(candidate);

    let response = match client.call_with_timeout_async(&request, timeout).await {
        Ok(response) => response,
        Err(crate::Error::ServiceCall(source)) => {
            return Err(DynamicError::schema_service(node_fqn, service_name, source));
        }
        Err(source) => {
            return Err(DynamicError::runtime("query remote schema service", source));
        }
    };

    if response.successful {
        schema_from_response_for_candidate(&response, candidate)
    } else {
        warn!("[SCH] Schema query failed: {}", response.failure_reason);
        Err(DynamicError::SerializationError(response.failure_reason))
    }
}

pub fn schema_from_response(response: &GetSchemaResponse) -> Result<Schema, DynamicError> {
    if !response.successful {
        return Err(DynamicError::SerializationError(format!(
            "Response indicates failure: {}",
            response.failure_reason
        )));
    }

    validate_response_hash(response, None)?;
    response_schema(response)
}

pub fn root_schema_from_response(
    response: &GetSchemaResponse,
) -> Result<(String, Schema, SchemaHash), DynamicError> {
    if !response.successful {
        return Err(DynamicError::SerializationError(format!(
            "Response indicates failure: {}",
            response.failure_reason
        )));
    }

    let schema_hash = validate_response_hash(response, None)?;
    let schema = response_schema(response)?;
    Ok((
        bundle_root_name(&response.schema)?.to_string(),
        schema,
        schema_hash,
    ))
}

pub fn schema_from_response_with_hash(
    response: &GetSchemaResponse,
    expected_hash: SchemaHash,
) -> Result<Schema, DynamicError> {
    if !response.successful {
        return Err(DynamicError::SerializationError(format!(
            "Response indicates failure: {}",
            response.failure_reason
        )));
    }

    validate_response_hash(response, Some(expected_hash))?;
    response_schema(response)
}

/// Validate a schema response against the type name and hash advertised by a publisher.
/// Primitive and collection roots have no embedded name, so only the hash can be checked.
pub fn schema_from_response_for_type(
    response: &GetSchemaResponse,
    expected_type_name: &str,
    expected_hash: SchemaHash,
) -> Result<Schema, DynamicError> {
    if !response.successful {
        return Err(DynamicError::SerializationError(format!(
            "Response indicates failure: {}",
            response.failure_reason
        )));
    }

    validate_response_hash(response, Some(expected_hash))?;
    if let ros_z_schema::TypeDef::Named(name) = &response.schema.root
        && name.as_str() != expected_type_name
    {
        return Err(DynamicError::SerializationError(format!(
            "schema response root '{name}' does not match requested type name '{expected_type_name}'"
        )));
    }
    response_schema(response)
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn schema_from_response_for_candidate(
    response: &GetSchemaResponse,
    candidate: &TopicSchemaCandidate,
) -> Result<(String, Schema, SchemaHash), DynamicError> {
    let schema =
        schema_from_response_for_type(response, &candidate.type_name, candidate.schema_hash)?;
    Ok((candidate.type_name.clone(), schema, candidate.schema_hash))
}

#[cfg(test)]
mod tests {
    use ros_z_schema::{SchemaBundle, StructDef, TypeDef, TypeDefinition, TypeName};

    use super::*;
    fn empty_struct_bundle(root_type: &str) -> SchemaBundle {
        let root_type = TypeName::new(root_type).unwrap();
        SchemaBundle {
            root: TypeDef::Named(root_type.clone()),
            definitions: [(
                root_type,
                TypeDefinition::Struct(StructDef { fields: vec![] }),
            )]
            .into(),
        }
    }

    #[test]
    fn schema_response_rejects_mismatched_root_even_when_hash_matches() {
        let schema = empty_struct_bundle("test_msgs::Wrong");
        let schema_hash = ros_z_schema::compute_hash(&schema).unwrap();
        let response = GetSchemaResponse {
            successful: true,
            schema_hash: schema_hash.to_hash_string(),
            schema,
            failure_reason: String::new(),
        };
        let error = schema_from_response_for_type(&response, "test_msgs::Expected", schema_hash)
            .unwrap_err();

        assert!(error.to_string().contains("root"));
        assert!(error.to_string().contains("test_msgs::Expected"));
        assert!(error.to_string().contains("test_msgs::Wrong"));
    }

    #[test]
    fn schema_response_checks_both_bundle_and_publisher_hash() {
        let schema = empty_struct_bundle("test_msgs::Expected");
        let hash = ros_z_schema::compute_hash(&schema).unwrap();
        let mut response = GetSchemaResponse {
            successful: true,
            schema_hash: hash.to_hash_string(),
            schema,
            failure_reason: String::new(),
        };
        assert!(schema_from_response_for_type(&response, "test_msgs::Expected", hash).is_ok());
        assert!(
            schema_from_response_for_type(&response, "test_msgs::Expected", SchemaHash::zero())
                .is_err()
        );
        response.schema_hash = SchemaHash::zero().to_hash_string();
        assert!(
            schema_from_response_for_type(&response, "test_msgs::Expected", SchemaHash::zero())
                .is_err()
        );
    }
}
