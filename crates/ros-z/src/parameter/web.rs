mod types;
#[path = "remote/types.rs"]
mod wire;

use std::io;

use tokio::sync::{mpsc, oneshot, watch};
pub use types::{FieldPath, LayerPath, ParameterKey, ParameterTimestamp, ProvenanceMap};
pub use wire::*;

type Reply<T> = oneshot::Sender<io::Result<T>>;

/// Owned operations driven by the borrowed browser session in ros-z-web.
pub enum ParameterOperation {
    Snapshot(Reply<GetNodeParametersSnapshotResponse>),
    Value(
        GetNodeParameterValueRequest,
        Reply<GetNodeParameterValueResponse>,
    ),
    Set(SetNodeParameterRequest, Reply<SetNodeParameterResponse>),
    Events(mpsc::UnboundedSender<NodeParameterEvent>),
}

#[derive(Clone)]
pub struct Parameters {
    services: watch::Receiver<Vec<String>>,
    requests: mpsc::UnboundedSender<(String, ParameterOperation)>,
}

impl Parameters {
    pub fn from_session(
        services: watch::Receiver<Vec<String>>,
        requests: mpsc::UnboundedSender<(String, ParameterOperation)>,
    ) -> Self {
        Self { services, requests }
    }

    pub fn service_names(&self) -> Vec<String> {
        self.services.borrow().clone()
    }
}

pub struct RemoteParameterClient {
    parameters: Parameters,
    node: String,
}

fn disconnected() -> io::Error {
    io::Error::new(
        io::ErrorKind::NotConnected,
        "parameter session disconnected",
    )
}

impl RemoteParameterClient {
    pub fn new(parameters: Option<Parameters>, node: String) -> io::Result<Self> {
        if !node.starts_with('/') {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "expected absolute node name",
            ));
        }
        Ok(Self {
            parameters: parameters.ok_or_else(disconnected)?,
            node,
        })
    }

    fn send(&self, operation: ParameterOperation) -> io::Result<()> {
        self.parameters
            .requests
            .send((self.node.clone(), operation))
            .map_err(|_| disconnected())
    }

    async fn call<T>(
        &self,
        operation: impl FnOnce(Reply<T>) -> ParameterOperation,
    ) -> io::Result<T> {
        let (reply, result) = oneshot::channel();
        self.send(operation(reply))?;
        result.await.map_err(|_| disconnected())?
    }

    pub async fn get_snapshot(&self) -> io::Result<GetNodeParametersSnapshotResponse> {
        self.call(ParameterOperation::Snapshot).await
    }

    pub async fn get_value(&self, path: String) -> io::Result<GetNodeParameterValueResponse> {
        self.call(|reply| ParameterOperation::Value(GetNodeParameterValueRequest { path }, reply))
            .await
    }

    pub async fn set_json(
        &self,
        path: String,
        value: &serde_json::Value,
        target_layer: String,
        expected_revision: Option<u64>,
    ) -> io::Result<SetNodeParameterResponse> {
        let request = SetNodeParameterRequest {
            path,
            value_json: serde_json::to_string(value)?,
            target_layer,
            expected_revision,
        };
        self.call(|reply| ParameterOperation::Set(request, reply))
            .await
    }

    pub async fn subscribe_events(
        &self,
    ) -> io::Result<mpsc::UnboundedReceiver<NodeParameterEvent>> {
        let (events, receiver) = mpsc::unbounded_channel();
        self.send(ParameterOperation::Events(events))?;
        Ok(receiver)
    }
}
