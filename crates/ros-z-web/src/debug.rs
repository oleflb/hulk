//! Keep borrowed subscribers and queries inside the session. Only owned data
//! and request channels cross into the shared query engine.
use std::{sync::Arc, time::Duration};

use futures_util::{StreamExt, stream::FuturesUnordered};
use ros_z::time::Time;
use ros_z_debug::query::{
    Live, LiveFeed, LiveRetention, RemoteConnector, TopicList, TopicSnapshot, query_error,
    remote::{QUERY_TIMEOUT, RemoteQuery, decode},
};
use ros_z_protocol::{
    EndpointEntity, EndpointKind, Entity,
    entity::EndpointGlobalId,
    format::{topic_key_expr, transient_local_replay_key},
    qos::QosDurability,
};
use tokio::sync::{mpsc, oneshot, watch};
use web_time::{SystemTime, UNIX_EPOCH};
use zenoh_nostd::session::GetResponse;

use super::{Client, Result};

struct Catalog(watch::Sender<Arc<TopicSnapshot>>);

impl Drop for Catalog {
    fn drop(&mut self) {
        self.0.send_replace(Arc::new(TopicSnapshot {
            error: Some("session closed".into()),
            ..Default::default()
        }));
    }
}

impl Client<'_, '_> {
    /// Drive all three clients on the same socket, scoped to this connection.
    pub async fn with_debug<T>(
        &self,
        retention: LiveRetention,
        task: impl AsyncFnOnce(Live, RemoteConnector, ros_z::parameter::Parameters) -> Result<T>,
    ) -> Result<T> {
        self.with_parameters(async |parameters| {
            self.with_remote(async |remote| {
                self.with_live(retention, async |live| task(live, remote, parameters).await)
                    .await
            })
            .await
        })
        .await
    }

    /// Serve concurrent recording queries for the lifetime of `task`.
    pub async fn with_remote<T>(
        &self,
        task: impl AsyncFnOnce(RemoteConnector) -> Result<T>,
    ) -> Result<T> {
        let (start, mut requests) = mpsc::channel(16);
        let task = task(RemoteConnector::from_source(start));
        tokio::pin!(task);
        let mut queries = FuturesUnordered::new();
        let (shutdown, stop) = watch::channel(());
        let result = loop {
            tokio::select! {
                result = &mut task => break result,
                Some(query) = requests.recv() => queries.push(self.run_query(query, stop.clone())),
                Some(result) = queries.next(), if !queries.is_empty() => result?,
            }
        };
        drop(requests);
        drop(shutdown);
        while let Some(closed) = queries.next().await {
            closed?;
        }
        result
    }

    async fn run_query(&self, query: RemoteQuery, mut stop: watch::Receiver<()>) -> Result<()> {
        let RemoteQuery {
            key,
            payload,
            replies,
        } = query;
        if replies.is_closed() || stop.has_changed().is_err() {
            return Ok(());
        }
        let (done, finished) = oneshot::channel::<()>();
        let send = replies.downgrade();
        let mut shutdown = stop.clone();
        let request = async {
            let handle = self
                .session
                .get_owned(key)?
                .payload(&payload)
                .timeout(QUERY_TIMEOUT)
                .callback(async move |response| {
                    // ResponseFinal removes the callback, dropping the completion sender.
                    let _keep_alive = &done;
                    let Some(send) = send.upgrade() else { return };
                    if send.is_closed() {
                        return;
                    }
                    let result = match response {
                        GetResponse::Ok(sample) => decode(sample.payload()),
                        GetResponse::Err(sample) => {
                            Err(query_error(String::from_utf8_lossy(sample.payload())))
                        }
                    };
                    tokio::select! {
                        _ = shutdown.changed() => {},
                        _ = send.send(result) => {},
                    }
                })
                .finish()
                .await?;
            Result::Ok(handle)
        };
        let handle = match request.await {
            Ok(handle) => handle,
            Err(error) => {
                let _ = replies.send(Err(query_error(error))).await;
                return Ok(());
            }
        };
        tokio::select! {
            _ = finished => return Ok(()),
            _ = replies.closed() => {},
            _ = stop.changed() => {},
            _ = embassy_time::Timer::after(super::web_timeout(QUERY_TIMEOUT)?) => {
                let _ = replies.try_send(Err(query_error("recording query timed out")));
            }
        }
        handle.cancel(self.session).await?;
        Ok(())
    }

    /// Run `task` with a live debug backend tied to this browser session.
    pub async fn with_live<T>(
        &self,
        retention: LiveRetention,
        task: impl AsyncFnOnce(Live) -> Result<T>,
    ) -> Result<T> {
        let (sender, topics) = watch::channel(Arc::new(TopicSnapshot {
            loading: true,
            ..Default::default()
        }));
        let catalog = Catalog(sender);
        let (start, mut requests) = mpsc::unbounded_channel();
        let live = Live::from_source(
            "/".into(),
            TopicList::new(topics),
            retention,
            || {
                Time::zero().saturating_add(
                    SystemTime::now()
                        .duration_since(UNIX_EPOCH)
                        .unwrap_or_default(),
                )
            },
            move |feed| {
                let _ = start.send(feed);
            },
        );
        let task = task(live);
        tokio::pin!(task);
        let mut feeds = FuturesUnordered::new();
        let (shutdown, stop) = watch::channel(());
        let result = 'session: loop {
            let changed = self.discovery.changed.listen();
            let snapshot = TopicSnapshot::from_publishers(
                self.discovery
                    .entities
                    .borrow()
                    .values()
                    .filter_map(publisher),
            );
            catalog.0.send_replace(Arc::new(snapshot));
            tokio::pin!(changed);
            loop {
                tokio::select! {
                    result = &mut task => break 'session result,
                    _ = &mut changed => break,
                    Some(feed) = requests.recv() => feeds.push(self.run_feed(feed, stop.clone())),
                    Some(result) = feeds.next(), if !feeds.is_empty() => {
                        if let Err(error) = result { break 'session Err(error); }
                    }
                }
            }
        };
        // The client may continue to use this session after the debug scope.
        drop(shutdown);
        while let Some(closed) = feeds.next().await {
            closed?;
        }
        result
    }

    async fn run_feed(&self, feed: LiveFeed, mut shutdown: watch::Receiver<()>) -> Result<()> {
        let stop = async {
            tokio::select! {
                _ = feed.cancelled() => {},
                _ = shutdown.changed() => {},
            }
        };
        tokio::pin!(stop);
        loop {
            let matches = |p: &&EndpointEntity| p.topic == feed.topic;
            let publishers: Vec<_> = self
                .discovery
                .entities
                .borrow()
                .values()
                .filter_map(publisher)
                .filter(matches)
                .cloned()
                .collect();
            let changed = self.wait_for(|entities| {
                entities
                    .filter_map(publisher)
                    .filter(matches)
                    .ne(&publishers)
                    .then_some(())
            });
            tokio::pin!(changed);
            let Some(publisher) = publishers
                .first()
                .filter(|first| publishers.iter().all(|p| p.type_info == first.type_info))
            else {
                feed.reset(None);
                tokio::select! {
                    _ = &mut stop => return Ok(()),
                    _ = &mut changed => continue,
                }
            };
            feed.reset(Some(publisher.type_info.clone()));
            let sink = feed.clone();
            let subscription = self
                .subscribe_raw(publisher, move |sample| match sample {
                    Ok(record) => sink.ingest(record),
                    Err(error) => sink.report_error(error.to_string()),
                })
                .await?;
            // Subscribe first so a transient publication cannot fall between lookup and attach.
            let mut retained = Vec::new();
            let replay = feed.policy.subscriber_qos().map_or_else(
                || {
                    publishers
                        .iter()
                        .all(|p| p.qos.durability == QosDurability::TransientLocal)
                },
                |qos| qos.durability == ros_z::qos::QosDurability::TransientLocal,
            );
            if replay {
                for publisher in &publishers {
                    if publisher.qos.durability != QosDurability::TransientLocal {
                        continue;
                    }
                    let topic = topic_key_expr(publisher)?.to_string();
                    let id = EndpointGlobalId::from(publisher);
                    let sink = feed.clone();
                    let query = self
                        .session
                        .get_owned(transient_local_replay_key(&topic, id))?
                        .parameters("_anyke")
                        .timeout(Duration::from_secs(3))
                        .callback_sync(move |reply| {
                            if let GetResponse::Ok(sample) = reply
                                && sample.keyexpr().as_str() == topic
                                && let Ok(record) = super::raw_record(sample)
                                && record.source_global_id == id
                            {
                                sink.ingest_retained(record);
                            }
                        })
                        .finish()
                        .await?;
                    retained.push(query);
                }
            }
            let discovery = async {
                loop {
                    match self.fetch_schema(publisher, Duration::from_secs(3)).await {
                        Ok(schema) => {
                            feed.set_schema(Ok(schema));
                            break;
                        }
                        Err(error) => feed.set_schema(Err(error.to_string())),
                    }
                    embassy_time::Timer::after_secs(1).await;
                }
            };
            tokio::pin!(discovery);
            let mut discovering = true;
            let done = loop {
                tokio::select! {
                    _ = &mut stop => break true,
                    _ = &mut changed => break false,
                    _ = &mut discovery, if discovering => discovering = false,
                }
            };
            subscription.close().await?;
            for query in retained {
                query.cancel(self.session).await?;
            }
            if done {
                return Ok(());
            }
        }
    }
}

fn publisher(entity: &Entity) -> Option<&EndpointEntity> {
    match entity {
        Entity::Endpoint(endpoint) if endpoint.kind == EndpointKind::Publisher => Some(endpoint),
        _ => None,
    }
}
