use ros_z_schema::{SchemaBundle, SchemaError, ServiceDef, TypeDef};
use serde::{Deserialize, Serialize};

use crate::{
    Message, ServiceTypeInfo,
    entity::TypeInfo,
    message::{SerdeCdrCodec, Service},
    schema::{MessageSchema, SchemaBuilder},
};

pub(super) fn empty_schema_bundle() -> SchemaBundle {
    let type_name = ros_z_schema::TypeName::new("ros_z::Empty").unwrap();
    SchemaBundle {
        root: TypeDef::Named(type_name.clone()),
        definitions: [(
            type_name,
            ros_z_schema::TypeDefinition::Struct(ros_z_schema::StructDef { fields: Vec::new() }),
        )]
        .into(),
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GetSchemaRequest {
    pub root_type_name: String,
    pub schema_hash: String,
}

impl Message for GetSchemaRequest {
    type Codec = SerdeCdrCodec<Self>;

    fn type_name() -> String {
        "ros_z::GetSchemaRequest".to_string()
    }
}

impl MessageSchema for GetSchemaRequest {
    fn build_schema(builder: &mut SchemaBuilder) -> Result<TypeDef, SchemaError> {
        builder.define_message_struct::<Self>(|fields| {
            fields.field::<String>("root_type_name")?;
            fields.field::<String>("schema_hash")?;
            Ok(())
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GetSchemaResponse {
    pub successful: bool,
    pub failure_reason: String,
    pub schema_hash: String,
    pub schema: SchemaBundle,
}

impl Default for GetSchemaResponse {
    fn default() -> Self {
        Self {
            successful: false,
            failure_reason: String::new(),
            schema_hash: String::new(),
            schema: empty_schema_bundle(),
        }
    }
}

impl Message for GetSchemaResponse {
    type Codec = SerdeCdrCodec<Self>;

    fn type_name() -> String {
        "ros_z::GetSchemaResponse".to_string()
    }
}

impl MessageSchema for GetSchemaResponse {
    fn build_schema(builder: &mut SchemaBuilder) -> Result<TypeDef, SchemaError> {
        builder.define_message_struct::<Self>(|fields| {
            fields.field::<bool>("successful")?;
            fields.field::<String>("failure_reason")?;
            fields.field::<String>("schema_hash")?;
            fields.field::<SchemaBundle>("schema")?;
            Ok(())
        })
    }
}

pub struct GetSchema;

impl Service for GetSchema {
    type Request = GetSchemaRequest;
    type Response = GetSchemaResponse;
}

impl ServiceTypeInfo for GetSchema {
    fn service_type_info() -> TypeInfo {
        let descriptor = ServiceDef::new(
            "ros_z::GetSchema",
            "ros_z::GetSchemaRequest",
            "ros_z::GetSchemaResponse",
        )
        .expect("schema service descriptor should be static and valid");

        let hash = ros_z_schema::compute_hash(&descriptor)
            .expect("schema service hash should be static and valid");
        TypeInfo::new(descriptor.type_name.as_str(), hash)
    }
}
