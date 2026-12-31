use std::sync::Arc;

use color_eyre::{Result, eyre::Context as _};
use ros_z::{context::ContextBuilder, graph::Graph, node::Node, prelude::*};
use ros_z_debug::query::{Connection, Cursor, CursorHandle, Live, LiveRetention, RemoteConnector};
use tokio::runtime::Handle;
use uuid::Uuid;

use super::RobotBackend;

pub(super) struct Resources {
    runtime_handle: Handle,
    context: Arc<Context>,
    node: Arc<Node>,
}

impl RobotBackend {
    pub(crate) fn spawn(&self, task: impl Future<Output = ()> + Send + 'static) {
        self.runtime_handle().spawn(task);
    }

    #[cfg(test)]
    pub(crate) async fn isolated_for_test(
        runtime_handle: Handle,
        namespace: String,
    ) -> Result<Self> {
        Self::new(runtime_handle, namespace, ros_z::config::isolated_config()).await
    }

    pub async fn new(
        runtime_handle: Handle,
        namespace: String,
        config: zenoh::Config,
    ) -> Result<Self> {
        let context = Arc::new(
            ContextBuilder::default()
                .with_zenoh_config(config)
                .with_namespace("/_twix")
                .build()
                .await
                .wrap_err("failed to build ROS-Z context")?,
        );
        let node_name = twix_node_name();
        let node = Arc::new(
            context
                .create_node(node_name)
                .build()
                .await
                .wrap_err("failed to create Twix ROS-Z node")?,
        );
        let live = Arc::new(Live::new(Arc::clone(&node), LiveRetention::default()));
        let connection = Connection {
            backend: live,
            cursor: CursorHandle::new(Cursor::Live),
        };
        let resources = Resources {
            runtime_handle,
            context,
            node,
        };
        Self::from_connection(resources, connection, namespace)
    }

    pub fn runtime_handle(&self) -> &Handle {
        &self.resources.runtime_handle
    }

    pub fn node(&self) -> Arc<Node> {
        self.resources.node.clone()
    }

    pub(crate) fn remote_connector(&self) -> Option<RemoteConnector> {
        Some(RemoteConnector::from_node(self.node()))
    }

    pub fn graph(&self) -> &Graph {
        self.resources.context.graph().as_ref()
    }

    pub fn namespaces(&self) -> Vec<String> {
        Self::discovered_namespaces(self.graph().lock().nodes())
    }
}

impl Drop for Resources {
    fn drop(&mut self) {
        if let Err(error) = self.context.shutdown() {
            log::error!("failed to shut down ROS-Z context: {error:#}");
        }
    }
}

fn twix_node_name() -> String {
    let host = std::env::var("HOSTNAME").unwrap_or_else(|_| "unknown-host".to_string());
    let host = sanitize_node_component(&host);
    let id = Uuid::new_v4().simple().to_string();
    let short_id = &id[..8];
    format!("twix_{short_id}_{host}")
}

fn sanitize_node_component(value: &str) -> String {
    let sanitized: String = value
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '_' || character == '-' {
                character
            } else {
                '_'
            }
        })
        .collect();

    if sanitized.is_empty() {
        "unknown-host".to_string()
    } else {
        sanitized
    }
}
