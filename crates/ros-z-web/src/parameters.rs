//! Drive parameter RPCs and event subscriptions on the browser session.
use std::{io, time::Duration};

use embassy_time::with_timeout;
use futures_util::{StreamExt, stream::FuturesUnordered};
pub use ros_z::parameter::Parameters;
use ros_z::{
    Message, Service, ServiceTypeInfo,
    parameter::{
        GetNodeParameterValueSrv, GetNodeParametersSnapshotRequest, GetNodeParametersSnapshotSrv,
        NodeParameterEvent, ParameterOperation, SetNodeParameterSrv,
    },
};
use ros_z_protocol::{EndpointEntity, EndpointKind, Entity, TypeInfo};
use serde::{Serialize, de::DeserializeOwned};
use tokio::sync::{mpsc, watch};

use super::{Client, Result};

const TIMEOUT: Duration = Duration::from_secs(3);

impl Client<'_, '_> {
    pub async fn with_parameters<T>(
        &self,
        task: impl AsyncFnOnce(Parameters) -> Result<T>,
    ) -> Result<T> {
        let (services, names) = watch::channel(Vec::new());
        let (sender, mut requests) = mpsc::unbounded_channel();
        let (shutdown, stop) = watch::channel(());
        let task = task(Parameters::from_session(names, sender));
        tokio::pin!(task);
        let mut active = FuturesUnordered::new();
        let snapshot = GetNodeParametersSnapshotSrv::service_type_info();
        let result = 'session: loop {
            let changed = self.discovery.changed.listen();
            let names = self
                .discovery
                .entities
                .borrow()
                .values()
                .filter_map(|entity| {
                    let Entity::Endpoint(endpoint) = entity else {
                        return None;
                    };
                    (endpoint.kind == EndpointKind::Service && endpoint.type_info == snapshot)
                        .then(|| endpoint.topic.clone())
                })
                .collect();
            services.send_replace(names);
            tokio::pin!(changed);
            loop {
                tokio::select! {
                    result = &mut task => break 'session result,
                    _ = &mut changed => break,
                    Some((node, op)) = requests.recv() => active.push(self.parameter_operation(node, op, stop.clone())),
                    Some(result) = active.next(), if !active.is_empty() => result?,
                }
            }
        };
        drop(shutdown);
        while let Some(result) = active.next().await {
            result?;
        }
        result
    }

    async fn parameter_operation(
        &self,
        node: String,
        operation: ParameterOperation,
        mut stop: watch::Receiver<()>,
    ) -> Result<()> {
        match operation {
            ParameterOperation::Snapshot(reply) => {
                let _ = reply.send(
                    self.parameter_call::<GetNodeParametersSnapshotSrv>(
                        &node,
                        "get_snapshot",
                        &GetNodeParametersSnapshotRequest {},
                        stop,
                    )
                    .await,
                );
            }
            ParameterOperation::Value(request, reply) => {
                let _ = reply.send(
                    self.parameter_call::<GetNodeParameterValueSrv>(
                        &node,
                        "get_value",
                        &request,
                        stop,
                    )
                    .await,
                );
            }
            ParameterOperation::Set(request, reply) => {
                let _ = reply.send(
                    self.parameter_call::<SetNodeParameterSrv>(&node, "set", &request, stop)
                        .await,
                );
            }
            ParameterOperation::Events(events) => {
                let endpoint = tokio::select! {
                    _ = events.closed() => return Ok(()),
                    _ = stop.changed() => return Ok(()),
                    endpoint = self.parameter_endpoint(&node, "events", EndpointKind::Publisher, NodeParameterEvent::type_info()) => endpoint,
                };
                let sender = events.clone();
                let subscription = self
                    .subscribe::<NodeParameterEvent>(&endpoint, move |sample| {
                        if let Ok(event) = sample
                            && event.node_fqn == node
                        {
                            let _ = sender.send(event);
                        }
                    })
                    .await?;
                tokio::select! {
                    _ = events.closed() => {},
                    _ = stop.changed() => {},
                }
                subscription.close().await?;
            }
        }
        Ok(())
    }

    async fn parameter_endpoint(
        &self,
        node: &str,
        suffix: &str,
        kind: EndpointKind,
        info: TypeInfo,
    ) -> EndpointEntity {
        let topic = format!("{node}/parameter/{suffix}");
        self.wait_for(|mut entities| {
            entities.find_map(|entity| match entity {
                Entity::Endpoint(e)
                    if e.kind == kind
                        && e.topic == topic
                        && e.node.fully_qualified_name() == node
                        && e.type_info == info =>
                {
                    Some(e.clone())
                }
                _ => None,
            })
        })
        .await
    }

    async fn parameter_call<S: Service + ServiceTypeInfo>(
        &self,
        node: &str,
        suffix: &str,
        request: &S::Request,
        mut stop: watch::Receiver<()>,
    ) -> io::Result<S::Response>
    where
        S::Request: Serialize,
        S::Response: DeserializeOwned,
    {
        with_timeout(
            embassy_time::Duration::from_secs(TIMEOUT.as_secs()),
            async {
                let endpoint = tokio::select! {
                    biased;
                    _ = stop.changed() => return Err(io::Error::other("parameter session closed")),
                    endpoint = self.parameter_endpoint(node, suffix, EndpointKind::Service, S::service_type_info()) => endpoint,
                };
                self.request(&endpoint, request, TIMEOUT)
                    .await
                    .map_err(|error| io::Error::other(error.to_string()))
            },
        )
        .await
        .map_err(|_| io::Error::new(io::ErrorKind::TimedOut, format!("{node}/parameter/{suffix} timed out")))?
    }
}
