//! Session-scoped ROS-Z client for browser WASM.

use std::{
    cell::RefCell,
    collections::{BTreeMap, btree_map::Values},
    io,
    rc::Rc,
    sync::Arc,
    time::Duration,
};

use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::with_timeout;
use event_listener::Event;
use ros_z::dynamic::{
    DynamicCdrCodec, DynamicJsonRenderPolicy, DynamicPayload, GetSchema, GetSchemaRequest,
    GetSchemaResponse, Schema, dynamic_value_to_json, schema_from_response_for_type,
};
use ros_z::{ServiceTypeInfo, attachment::Attachment, pubsub::Received, time::Time};
use ros_z_cdr::{
    CDR_HEADER_LE, CdrError, LittleEndian, SerdeCdrSerializer, from_encapsulated_bytes,
};
use ros_z_protocol::{
    EndpointEntity, EndpointKind, Entity, NodeEntity,
    format::{parse_liveliness_str, topic_key_expr},
    parameter::{
        GET_VALUE_SERVICE_TYPE, GetNodeParameterValueRequest, GetNodeParameterValueResponse,
    },
};
use serde::{Serialize, de::DeserializeOwned};
use zenoh_nostd::session::*;
use zenoh_wasm::WasmLinkManager;

#[cfg(feature = "debug")]
mod debug;
#[cfg(feature = "debug")]
mod parameters;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn raw_record(sample: &Sample<'_>) -> Result<Received<Arc<[u8]>>> {
    let attachment = sample
        .attachment()
        .and_then(Attachment::from_bytes)
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                "missing or invalid ROS-Z attachment",
            )
        })?;
    let timestamp = sample
        .timestamp()
        .map(|duration| Time::zero().saturating_add(duration));
    Ok(Received::from_attachment(
        sample.payload().into(),
        timestamp,
        attachment,
    ))
}

struct BrowserConfig(TransportLinkManager<WasmLinkManager>);

impl ZSessionConfig for BrowserConfig {
    type LinkManager = WasmLinkManager;
    type Buff = Vec<u8>;
    type SubCallbacks<'res> = AllocSubCallbacks<'res, zenoh::storage::Box, zenoh::storage::Box>;
    type GetCallbacks<'res> = AllocGetCallbacks<'res, zenoh::storage::Box, zenoh::storage::Box>;
    type QueryableCallbacks<'res> =
        AllocQueryableCallbacks<'res, Self, zenoh::storage::Box, zenoh::storage::Box>;

    fn buff(&self) -> Self::Buff {
        vec![0; (u16::MAX / 2) as usize]
    }

    fn transports(&self) -> &TransportLinkManager<Self::LinkManager> {
        &self.0
    }
}

#[derive(Default)]
struct Discovery {
    entities: RefCell<BTreeMap<String, Entity>>,
    changed: Event,
}

/// Run a task with a fresh browser session and discovery graph. Call again to
/// reconnect; graph state and callbacks never carry over between sessions.
pub async fn connect<T>(
    endpoint: &str,
    task: impl for<'a, 'res> AsyncFnOnce(&'a Client<'a, 'res>) -> Result<T>,
) -> Result<T> {
    let config = BrowserConfig(TransportLinkManager::from(WasmLinkManager));
    let mut resources = Resources::default();
    let session = zenoh::connect(&mut resources, &config, Endpoint::try_from(endpoint)?).await?;
    let discovery = Rc::new(Discovery::default());
    let graph = discovery.clone();
    let _liveliness = session
        .declare_liveliness_subscriber(zenoh::keyexpr::new("@ros_z/**")?)
        .callback_sync(move |sample| {
            let key = sample.keyexpr().as_str();
            let mut entities = graph.entities.borrow_mut();
            let changed = match sample.payload() {
                [1] => {
                    if let Ok(entity) = parse_liveliness_str(key) {
                        entities.insert(key.to_owned(), entity);
                        true
                    } else {
                        false
                    }
                }
                [0] => entities.remove(key).is_some(),
                _ => false,
            };
            if changed {
                graph.changed.notify(usize::MAX);
            }
        })
        .finish()
        .await?;

    let client = Client {
        session: &session,
        discovery,
    };
    match select(session.run(), task(&client)).await {
        Either::Second(result) => result,
        Either::First(result) => {
            result?;
            Err(io::Error::new(io::ErrorKind::ConnectionAborted, "ROS-Z session ended").into())
        }
    }
}

pub struct Client<'a, 'res> {
    session: &'a Session<'res, BrowserConfig>,
    discovery: Rc<Discovery>,
}

impl<'a, 'res> Client<'a, 'res> {
    /// Wait for `find` to produce a value from the current graph. `find` runs
    /// immediately and after graph updates; use a timeout if it may never match.
    pub async fn wait_for<T>(
        &self,
        mut find: impl FnMut(Values<'_, String, Entity>) -> Option<T>,
    ) -> T {
        loop {
            let changed = self.discovery.changed.listen();
            if let Some(value) = find(self.discovery.entities.borrow().values()) {
                return value;
            }
            changed.await;
        }
    }

    /// Subscribe to live CDR samples from a discovered publisher. The callback
    /// runs synchronously on the session driver and must return promptly.
    pub async fn subscribe<T: DeserializeOwned>(
        &self,
        endpoint: &EndpointEntity,
        mut on_sample: impl FnMut(std::result::Result<T, CdrError>) + 'res,
    ) -> Result<Subscription<'a, 'res>> {
        self.subscribe_with(endpoint, move |sample| {
            on_sample(from_encapsulated_bytes(sample.payload()))
        })
        .await
    }

    /// Subscribe to live JSON values without a Rust message type. The schema
    /// comes from the discovered publisher's own ROS-Z schema service.
    pub async fn subscribe_json(
        &self,
        publisher: &EndpointEntity,
        timeout: Duration,
        mut on_sample: impl FnMut(Result<serde_json::Value>) + 'res,
    ) -> Result<Subscription<'a, 'res>> {
        self.subscribe_dynamic(publisher, timeout, move |sample| {
            on_sample(sample.map(|payload| {
                dynamic_value_to_json(&payload.value, DynamicJsonRenderPolicy::default())
            }));
        })
        .await
    }

    /// Subscribe to a discovered publisher using its validated remote schema.
    pub async fn subscribe_dynamic(
        &self,
        publisher: &EndpointEntity,
        timeout: Duration,
        mut on_sample: impl FnMut(Result<DynamicPayload>) + 'res,
    ) -> Result<Subscription<'a, 'res>> {
        let schema = self.fetch_schema(publisher, timeout).await?;
        self.subscribe_with(publisher, move |sample| {
            on_sample(DynamicCdrCodec::decode(sample.payload(), &schema).map_err(Into::into));
        })
        .await
    }

    /// Preserve the ROS-Z publisher identity and timestamps alongside raw CDR.
    pub async fn subscribe_raw(
        &self,
        endpoint: &EndpointEntity,
        mut on_sample: impl FnMut(Result<Received<Arc<[u8]>>>) + 'res,
    ) -> Result<Subscription<'a, 'res>> {
        self.subscribe_with(endpoint, move |sample| on_sample(raw_record(sample)))
            .await
    }

    async fn subscribe_with(
        &self,
        endpoint: &EndpointEntity,
        on_sample: impl FnMut(&Sample<'_>) + 'res,
    ) -> Result<Subscription<'a, 'res>> {
        if endpoint.kind != EndpointKind::Publisher {
            return Err(
                io::Error::new(io::ErrorKind::InvalidInput, "endpoint is not a publisher").into(),
            );
        }
        let subscriber = self
            .session
            .declare_subscriber_owned(topic_key_expr(endpoint)?.to_string())?
            .callback_sync(on_sample)
            .finish()
            .await?;
        Ok(Subscription(subscriber))
    }

    /// Fetch and validate the schema advertised by a discovered publisher.
    pub async fn fetch_schema(
        &self,
        publisher: &EndpointEntity,
        timeout: Duration,
    ) -> Result<Schema> {
        if publisher.kind != EndpointKind::Publisher {
            return Err(
                io::Error::new(io::ErrorKind::InvalidInput, "endpoint is not a publisher").into(),
            );
        }
        let topic = format!("{}/get_schema", publisher.node.fully_qualified_name());
        let type_info = GetSchema::service_type_info();
        with_timeout(web_timeout(timeout)?, async {
            let endpoint = self
                .wait_for(|mut entities| {
                    entities.find_map(|entity| match entity {
                        Entity::Endpoint(endpoint)
                            if endpoint.kind == EndpointKind::Service
                                && endpoint.node == publisher.node
                                && endpoint.topic == topic
                                && endpoint.type_info == type_info =>
                        {
                            Some(endpoint.clone())
                        }
                        _ => None,
                    })
                })
                .await;
            let response: GetSchemaResponse = self
                .request(
                    &endpoint,
                    &GetSchemaRequest {
                        root_type_name: publisher.type_info.name.clone(),
                        schema_hash: publisher.type_info.hash.to_hash_string(),
                    },
                    timeout,
                )
                .await?;
            Ok(schema_from_response_for_type(
                &response,
                &publisher.type_info.name,
                publisher.type_info.hash,
            )?)
        })
        .await
        .map_err(|_| io::Error::new(io::ErrorKind::TimedOut, "schema lookup timed out"))?
    }

    /// Read one parameter using a discovered service endpoint. An unreachable
    /// service returns an `io::Error` of kind `TimedOut`.
    pub async fn get_parameter(
        &self,
        endpoint: &EndpointEntity,
        path: &str,
        timeout: Duration,
    ) -> Result<GetNodeParameterValueResponse> {
        if !is_get_parameter_service(endpoint, &endpoint.node) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "endpoint is not a parameter value service",
            )
            .into());
        }
        self.request(
            endpoint,
            &GetNodeParameterValueRequest {
                path: path.to_owned(),
            },
            timeout,
        )
        .await
    }

    async fn request<R: DeserializeOwned + 'static>(
        &self,
        endpoint: &EndpointEntity,
        request: &impl Serialize,
        timeout: Duration,
    ) -> Result<R> {
        let mut payload = CDR_HEADER_LE.to_vec();
        request.serialize(&mut SerdeCdrSerializer::<LittleEndian>::new(&mut payload))?;
        let reply = Rc::new(Signal::<NoopRawMutex, Result<R>>::new());
        let send = reply.clone();
        with_timeout(web_timeout(timeout)?, async {
            self.session
                .get_owned(topic_key_expr(endpoint)?.to_string())?
                .payload(&payload)
                .timeout(timeout)
                .callback_sync(move |response| {
                    let decoded = match response {
                        GetResponse::Ok(sample) => {
                            from_encapsulated_bytes(sample.payload()).map_err(Into::into)
                        }
                        GetResponse::Err(_) => {
                            Err(io::Error::other("Zenoh returned a query error").into())
                        }
                    };
                    send.signal(decoded);
                })
                .finish()
                .await?;
            reply.wait().await
        })
        .await
        .map_err(|_| io::Error::new(io::ErrorKind::TimedOut, "ROS-Z query timed out"))?
    }
}

fn web_timeout(timeout: Duration) -> io::Result<embassy_time::Duration> {
    timeout
        .try_into()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "query timeout is too large"))
}

/// Check whether a discovered endpoint provides the node's parameter value service.
pub fn is_get_parameter_service(endpoint: &EndpointEntity, node: &NodeEntity) -> bool {
    endpoint.kind == EndpointKind::Service
        && endpoint.node == *node
        && endpoint.type_info.name == GET_VALUE_SERVICE_TYPE
        && endpoint.topic == format!("{}/parameter/get_value", node.fully_qualified_name())
}

#[must_use = "close the subscription when it is no longer needed"]
pub struct Subscription<'a, 'res>(Subscriber<'a, 'res, BrowserConfig>);

impl Subscription<'_, '_> {
    pub async fn close(self) -> Result<()> {
        Ok(self.0.undeclare().await?)
    }
}
