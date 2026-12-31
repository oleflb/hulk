use super::*;
use crate::{CachedSubscriptionBuilder, Error, builder::inferred_durability};
use ros_z::{
    dynamic::{TopicSchemaFingerprint, topic_schema_fingerprints_from_publishers},
    entity::{EndpointEntity, TypeInfo},
    qos::QosDurability,
    topic_name::qualify_service_name,
};
use std::collections::BTreeSet;

pub(super) struct ObservationTaskContext {
    pub(super) _observer: Arc<TopicObserverInner>,
    pub(super) node: Arc<Node>,
    pub(super) schema_discovery_timeout: Duration,
    pub(super) retry_delay: Duration,
    pub(super) target_receiver: watch::Receiver<InheritedTarget>,
    pub(super) graph_revisions: ros_z::graph::GraphRevisionWatch,
}
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct TopicGraphFingerprint {
    pub(super) publishers: Vec<TopicSchemaFingerprint>,
    durability: QosDurability,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct SchemaServiceFingerprint {
    service_name: String,
    node_namespace: String,
    node_name: String,
    endpoint_id: usize,
    type_info: TypeInfo,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct DynamicGraphFingerprint {
    topic: TopicGraphFingerprint,
    schema_services: Vec<SchemaServiceFingerprint>,
}

struct ResolvedObservationTarget {
    identity: TargetIdentity,
    resolved_topic: String,
    build_key: ObservationBuildKey,
    graph_fingerprint: TopicGraphFingerprint,
}

enum GraphChangeFilter<'a> {
    Topic {
        node: &'a Node,
        resolved_topic: &'a str,
        fingerprint: TopicGraphFingerprint,
    },
    Dynamic {
        node: &'a Node,
        resolved_topic: &'a str,
        fingerprint: DynamicGraphFingerprint,
    },
}

pub(super) fn topic_graph_fingerprint_from_publishers(
    publishers: &[EndpointEntity],
) -> TopicGraphFingerprint {
    TopicGraphFingerprint {
        publishers: topic_schema_fingerprints_from_publishers(publishers),
        durability: inferred_durability(publishers.iter()),
    }
}

pub(super) fn topic_graph_fingerprint(node: &Node, resolved_topic: &str) -> TopicGraphFingerprint {
    let graph = node.graph().lock();
    let publishers = graph
        .publishers_on(resolved_topic)
        .cloned()
        .collect::<Vec<_>>();
    topic_graph_fingerprint_from_publishers(&publishers)
}

pub(super) fn schema_service_name_for_publisher(publisher: &EndpointEntity) -> Option<String> {
    qualify_service_name(
        "~get_schema",
        publisher.node.namespace.as_str(),
        publisher.node.name.as_str(),
    )
    .ok()
}

pub(super) fn dynamic_graph_fingerprint(
    node: &Node,
    resolved_topic: &str,
) -> DynamicGraphFingerprint {
    let (publishers, mut schema_services) = {
        let graph = node.graph().lock();
        let publishers = graph
            .publishers_on(resolved_topic)
            .cloned()
            .collect::<Vec<_>>();
        let schema_service_names = publishers
            .iter()
            .filter_map(schema_service_name_for_publisher)
            .collect::<BTreeSet<_>>();
        let schema_services = if schema_service_names.is_empty() {
            Vec::new()
        } else {
            graph
                .services()
                .filter(|endpoint| schema_service_names.contains(&endpoint.topic))
                .map(|service| SchemaServiceFingerprint {
                    service_name: service.topic.clone(),
                    node_namespace: service.node.namespace.clone(),
                    node_name: service.node.name.clone(),
                    endpoint_id: service.id,
                    type_info: service.type_info.clone(),
                })
                .collect::<Vec<_>>()
        };
        (publishers, schema_services)
    };
    let topic = topic_graph_fingerprint_from_publishers(&publishers);
    schema_services.sort_by(|left, right| {
        (
            &left.service_name,
            &left.node_namespace,
            &left.node_name,
            left.endpoint_id,
            &left.type_info.name,
            &left.type_info.hash.0,
        )
            .cmp(&(
                &right.service_name,
                &right.node_namespace,
                &right.node_name,
                right.endpoint_id,
                &right.type_info.name,
                &right.type_info.hash.0,
            ))
    });
    schema_services.dedup();

    DynamicGraphFingerprint {
        topic,
        schema_services,
    }
}

fn topic_graph_fingerprint_changed(
    node: &Node,
    resolved_topic: &str,
    current: &mut TopicGraphFingerprint,
) -> bool {
    let next = topic_graph_fingerprint(node, resolved_topic);
    if next == *current {
        return false;
    }
    *current = next;
    true
}

pub(super) fn topic_graph_fingerprint_changed_from(
    node: &Node,
    resolved_topic: &str,
    previous: &TopicGraphFingerprint,
) -> bool {
    topic_graph_fingerprint(node, resolved_topic) != *previous
}

fn dynamic_graph_fingerprint_changed(
    node: &Node,
    resolved_topic: &str,
    current: &mut DynamicGraphFingerprint,
) -> bool {
    let next = dynamic_graph_fingerprint(node, resolved_topic);
    if next == *current {
        return false;
    }
    *current = next;
    true
}

fn dynamic_graph_fingerprint_changed_from(
    node: &Node,
    resolved_topic: &str,
    previous: &DynamicGraphFingerprint,
) -> bool {
    dynamic_graph_fingerprint(node, resolved_topic) != *previous
}

pub(super) fn preinstall_observing_graph_fingerprint(
    graph_revisions: &mut ros_z::graph::GraphRevisionWatch,
    node: &Node,
    resolved_topic: &str,
    build_fingerprint: &TopicGraphFingerprint,
) -> Option<TopicGraphFingerprint> {
    graph_revisions.mark_seen();
    let current = topic_graph_fingerprint(node, resolved_topic);
    (&current == build_fingerprint).then_some(current)
}

pub(super) fn preinstall_dynamic_observing_graph_fingerprint(
    graph_revisions: &mut ros_z::graph::GraphRevisionWatch,
    node: &Node,
    resolved_topic: &str,
    build_fingerprint: &DynamicGraphFingerprint,
) -> Option<TopicGraphFingerprint> {
    graph_revisions.mark_seen();
    let current = dynamic_graph_fingerprint(node, resolved_topic);
    (&current == build_fingerprint).then_some(current.topic)
}

async fn build_typed_cache<T>(
    node: Arc<Node>,
    schema_discovery_timeout: Duration,
    identity: TargetIdentity,
    desired: DesiredObservation,
    connection: Option<Connection>,
) -> Result<CachedSubscription<T>>
where
    T: Message + Send + Sync + 'static,
    T::Codec: Send + Sync,
{
    if let Some(connection) = &connection {
        return crate::query::typed::typed_cache(
            connection,
            desired.topic,
            &identity,
            desired.policy,
            desired.projection,
        );
    }
    CachedSubscriptionBuilder::new(node, desired.topic.as_str())?
        .target_identity(identity)
        .schema_discovery_timeout(schema_discovery_timeout)
        .policy(desired.policy)
        .build_typed::<T>()
        .await
}

async fn build_dynamic_cache(
    node: Arc<Node>,
    schema_discovery_timeout: Duration,
    identity: TargetIdentity,
    desired: DesiredObservation,
    connection: Option<Connection>,
) -> Result<CachedSubscription<DynamicPayload>> {
    if let Some(connection) = &connection {
        return crate::query::typed::dynamic_cache(
            connection,
            desired.topic,
            &identity,
            desired.policy,
            desired.projection,
        );
    }
    CachedSubscriptionBuilder::new(node, desired.topic.as_str())?
        .target_identity(identity)
        .schema_discovery_timeout(schema_discovery_timeout)
        .policy(desired.policy)
        .build_dynamic()
        .await
}

enum BuildWait<T> {
    Completed(Result<CachedSubscription<T>>),
    RebuildRequested,
    Closed,
}

async fn wait_for_build<T, F>(
    build: F,
    current_key: &ObservationBuildKey,
    desired_receiver: &mut watch::Receiver<DesiredObservation>,
    target_receiver: &mut watch::Receiver<InheritedTarget>,
    graph_revisions: &mut ros_z::graph::GraphRevisionWatch,
    graph_filter: Option<GraphChangeFilter<'_>>,
) -> BuildWait<T>
where
    F: Future<Output = Result<CachedSubscription<T>>>,
{
    let mut graph_filter = graph_filter;
    tokio::pin!(build);
    loop {
        tokio::select! {
            result = &mut build => return BuildWait::Completed(result),
            result = desired_receiver.changed() => {
                match result {
                    Ok(()) if current_build_key_changed(
                        desired_receiver,
                        target_receiver,
                        current_key,
                    ) => return BuildWait::RebuildRequested,
                    Ok(()) => {}
                    Err(_) => return BuildWait::Closed,
                }
            }
            result = target_receiver.changed() => {
                match result {
                    Ok(()) if current_build_key_changed(
                        desired_receiver,
                        target_receiver,
                        current_key,
                    ) => return BuildWait::RebuildRequested,
                    Ok(()) => {}
                    Err(_) => return BuildWait::Closed,
                }
            }
            revision = graph_revisions.changed(), if target_receiver.borrow().connection.is_none() => {
                if revision.is_none() {
                    return BuildWait::Closed;
                }
                if let Some(filter) = &mut graph_filter
                    && graph_change_filter_changed(filter)
                {
                    return BuildWait::RebuildRequested;
                }
            }
        }
    }
}

pub(super) fn build_inputs_changed(
    desired_receiver: &mut watch::Receiver<DesiredObservation>,
    target_receiver: &mut watch::Receiver<InheritedTarget>,
    current_key: &ObservationBuildKey,
) -> std::result::Result<bool, watch::error::RecvError> {
    let desired_changed = desired_receiver.has_changed()?;
    let target_changed = target_receiver.has_changed()?;
    if !desired_changed && !target_changed {
        return Ok(false);
    }

    Ok(current_build_key_changed_after_pending_update(
        desired_receiver,
        target_receiver,
        desired_changed,
        target_changed,
        current_key,
    ))
}

fn current_build_key_changed_after_pending_update(
    desired_receiver: &mut watch::Receiver<DesiredObservation>,
    target_receiver: &mut watch::Receiver<InheritedTarget>,
    desired_changed: bool,
    target_changed: bool,
    current_key: &ObservationBuildKey,
) -> bool {
    let desired = if desired_changed {
        desired_receiver.borrow_and_update().clone()
    } else {
        desired_receiver.borrow().clone()
    };
    let inherited = if target_changed {
        target_receiver.borrow_and_update().clone()
    } else {
        target_receiver.borrow().clone()
    };

    observation_build_key(&inherited, &desired).is_none_or(|next_key| next_key != *current_key)
}

pub(super) async fn run_typed_observation<T>(
    mut task: ObservationTaskContext,
    mut desired_receiver: watch::Receiver<DesiredObservation>,
    state: Weak<Mutex<TopicObservationState<T>>>,
) where
    T: Message + Send + Sync + 'static,
    T::Codec: Send + Sync,
{
    loop {
        task.graph_revisions.mark_seen();
        let desired = desired_receiver.borrow_and_update().clone();
        let inherited = task.target_receiver.borrow_and_update().clone();

        if !set_rebuild_status(&state) {
            return;
        }

        let target = match resolve_build_target(&task.node, &inherited, &desired) {
            Ok(target) => target,
            Err(Error::MissingTargetNodeName { .. }) => {
                if !set_blocked_status(
                    &state,
                    TopicObservationBlockReason::MissingTargetNodeName {
                        topic: desired.topic.as_str().to_string(),
                    },
                ) {
                    return;
                }
                if !wait_for_blocked_signal(&mut desired_receiver, &mut task.target_receiver).await
                {
                    close_observation(&state);
                    return;
                }
                continue;
            }
            Err(error) => {
                if !set_retrying_status(&state, &error) {
                    return;
                }
                if !wait_for_retry_signal(
                    task.retry_delay,
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    None,
                    None,
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
                continue;
            }
        };

        let build = build_typed_cache::<T>(
            Arc::clone(&task.node),
            task.schema_discovery_timeout,
            target.identity,
            desired,
            inherited.connection,
        );
        match wait_for_build(
            build,
            &target.build_key,
            &mut desired_receiver,
            &mut task.target_receiver,
            &mut task.graph_revisions,
            Some(GraphChangeFilter::Topic {
                node: task.node.as_ref(),
                resolved_topic: target.resolved_topic.as_str(),
                fingerprint: target.graph_fingerprint.clone(),
            }),
        )
        .await
        {
            BuildWait::Completed(Ok(built_cache)) => {
                match build_inputs_changed(
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &target.build_key,
                ) {
                    Ok(true) => continue,
                    Ok(false) => {}
                    Err(_) => {
                        close_observation(&state);
                        return;
                    }
                }
                let Some(mut cache_updates) = subscribe_built_cache_updates(&built_cache) else {
                    continue;
                };
                let fingerprint = if task.target_receiver.borrow().connection.is_some() {
                    Some(target.graph_fingerprint.clone())
                } else {
                    preinstall_observing_graph_fingerprint(
                        &mut task.graph_revisions,
                        task.node.as_ref(),
                        target.resolved_topic.as_str(),
                        &target.graph_fingerprint,
                    )
                };
                let Some(graph_fingerprint) = fingerprint else {
                    continue;
                };
                if !install_cache(&state, built_cache, target.build_key.backend_generation) {
                    return;
                }
                if !refresh_observing_status(&state) {
                    return;
                }

                if !wait_for_observing_rebuild(
                    &state,
                    (
                        task.node.as_ref(),
                        target.resolved_topic.as_str(),
                        target.build_key,
                        graph_fingerprint,
                    ),
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    &mut cache_updates,
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
            }
            BuildWait::Completed(Err(error)) => {
                if topic_graph_fingerprint_changed_from(
                    task.node.as_ref(),
                    target.resolved_topic.as_str(),
                    &target.graph_fingerprint,
                ) {
                    continue;
                }
                if !set_retrying_status(&state, &error) {
                    return;
                }
                let retry_build_key = target.build_key.clone();
                if !wait_for_retry_signal(
                    task.retry_delay,
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    Some(&retry_build_key),
                    Some(GraphChangeFilter::Topic {
                        node: task.node.as_ref(),
                        resolved_topic: target.resolved_topic.as_str(),
                        fingerprint: target.graph_fingerprint,
                    }),
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
            }
            BuildWait::RebuildRequested => continue,
            BuildWait::Closed => {
                close_observation(&state);
                return;
            }
        }
    }
}

pub(super) async fn run_dynamic_observation(
    mut task: ObservationTaskContext,
    mut desired_receiver: watch::Receiver<DesiredObservation>,
    state: Weak<Mutex<TopicObservationState<DynamicPayload>>>,
) {
    loop {
        task.graph_revisions.mark_seen();
        let desired = desired_receiver.borrow_and_update().clone();
        let inherited = task.target_receiver.borrow_and_update().clone();

        if !set_rebuild_status(&state) {
            return;
        }

        let target = match resolve_build_target(&task.node, &inherited, &desired) {
            Ok(target) => target,
            Err(Error::MissingTargetNodeName { .. }) => {
                if !set_blocked_status(
                    &state,
                    TopicObservationBlockReason::MissingTargetNodeName {
                        topic: desired.topic.as_str().to_string(),
                    },
                ) {
                    return;
                }
                if !wait_for_blocked_signal(&mut desired_receiver, &mut task.target_receiver).await
                {
                    close_observation(&state);
                    return;
                }
                continue;
            }
            Err(error) => {
                if !set_retrying_status(&state, &error) {
                    return;
                }
                if !wait_for_retry_signal(
                    task.retry_delay,
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    None,
                    None,
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
                continue;
            }
        };

        let dynamic_graph_fingerprint =
            dynamic_graph_fingerprint(task.node.as_ref(), target.resolved_topic.as_str());

        let build = build_dynamic_cache(
            Arc::clone(&task.node),
            task.schema_discovery_timeout,
            target.identity,
            desired,
            inherited.connection,
        );
        match wait_for_build(
            build,
            &target.build_key,
            &mut desired_receiver,
            &mut task.target_receiver,
            &mut task.graph_revisions,
            Some(GraphChangeFilter::Dynamic {
                node: task.node.as_ref(),
                resolved_topic: target.resolved_topic.as_str(),
                fingerprint: dynamic_graph_fingerprint.clone(),
            }),
        )
        .await
        {
            BuildWait::Completed(Ok(built_cache)) => {
                match build_inputs_changed(
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &target.build_key,
                ) {
                    Ok(true) => continue,
                    Ok(false) => {}
                    Err(_) => {
                        close_observation(&state);
                        return;
                    }
                }
                let Some(mut cache_updates) = subscribe_built_cache_updates(&built_cache) else {
                    continue;
                };
                let fingerprint = if task.target_receiver.borrow().connection.is_some() {
                    Some(target.graph_fingerprint.clone())
                } else {
                    preinstall_dynamic_observing_graph_fingerprint(
                        &mut task.graph_revisions,
                        task.node.as_ref(),
                        target.resolved_topic.as_str(),
                        &dynamic_graph_fingerprint,
                    )
                };
                let Some(graph_fingerprint) = fingerprint else {
                    continue;
                };
                if !install_cache(&state, built_cache, target.build_key.backend_generation) {
                    return;
                }
                if !refresh_observing_status(&state) {
                    return;
                }

                if !wait_for_observing_rebuild(
                    &state,
                    (
                        task.node.as_ref(),
                        target.resolved_topic.as_str(),
                        target.build_key,
                        graph_fingerprint,
                    ),
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    &mut cache_updates,
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
            }
            BuildWait::Completed(Err(error)) => {
                if dynamic_graph_fingerprint_changed_from(
                    task.node.as_ref(),
                    target.resolved_topic.as_str(),
                    &dynamic_graph_fingerprint,
                ) {
                    continue;
                }
                if !set_retrying_status(&state, &error) {
                    return;
                }
                let retry_build_key = target.build_key.clone();
                if !wait_for_retry_signal(
                    task.retry_delay,
                    &mut desired_receiver,
                    &mut task.target_receiver,
                    &mut task.graph_revisions,
                    Some(&retry_build_key),
                    Some(GraphChangeFilter::Dynamic {
                        node: task.node.as_ref(),
                        resolved_topic: target.resolved_topic.as_str(),
                        fingerprint: dynamic_graph_fingerprint,
                    }),
                )
                .await
                {
                    close_observation(&state);
                    return;
                }
            }
            BuildWait::RebuildRequested => continue,
            BuildWait::Closed => {
                close_observation(&state);
                return;
            }
        }
    }
}

fn resolve_build_target(
    node: &Node,
    inherited: &InheritedTarget,
    desired: &DesiredObservation,
) -> Result<ResolvedObservationTarget> {
    let identity = effective_identity(&inherited.target_identity, desired)?;
    let resolved_topic = desired.topic.resolve(&identity)?;
    let build_key = ObservationBuildKey {
        backend_generation: inherited.backend_generation,
        resolved_topic: resolved_topic.clone(),
        policy: desired.policy,
        reconnect_revision: desired.reconnect_revision,
    };
    let graph_fingerprint = topic_graph_fingerprint(node, &resolved_topic);
    Ok(ResolvedObservationTarget {
        identity,
        resolved_topic,
        build_key,
        graph_fingerprint,
    })
}

async fn wait_for_retry_signal(
    retry_delay: Duration,
    desired_receiver: &mut watch::Receiver<DesiredObservation>,
    target_receiver: &mut watch::Receiver<InheritedTarget>,
    graph_revisions: &mut ros_z::graph::GraphRevisionWatch,
    current_key: Option<&ObservationBuildKey>,
    graph_filter: Option<GraphChangeFilter<'_>>,
) -> bool {
    let mut graph_filter = graph_filter;
    let retry_sleep = tokio::time::sleep(retry_delay);
    tokio::pin!(retry_sleep);
    loop {
        tokio::select! {
            _ = &mut retry_sleep => return true,
            result = desired_receiver.changed() => {
                match result {
                    Ok(()) if retry_build_key_changed(
                        desired_receiver,
                        target_receiver,
                        current_key,
                    ) => return true,
                    Ok(()) => {}
                    Err(_) => return false,
                }
            }
            result = target_receiver.changed() => {
                match result {
                    Ok(()) if retry_build_key_changed(
                        desired_receiver,
                        target_receiver,
                        current_key,
                    ) => return true,
                    Ok(()) => {}
                    Err(_) => return false,
                }
            }
            revision = graph_revisions.changed(), if target_receiver.borrow().connection.is_none() => {
                if revision.is_none() {
                    return false;
                }
                if let Some(filter) = &mut graph_filter
                    && graph_change_filter_changed(filter)
                {
                    return true;
                }
            }
        }
    }
}

fn retry_build_key_changed(
    desired_receiver: &watch::Receiver<DesiredObservation>,
    target_receiver: &watch::Receiver<InheritedTarget>,
    current_key: Option<&ObservationBuildKey>,
) -> bool {
    current_key.is_none_or(|current_key| {
        current_build_key_changed(desired_receiver, target_receiver, current_key)
    })
}

fn graph_change_filter_changed(filter: &mut GraphChangeFilter<'_>) -> bool {
    match filter {
        GraphChangeFilter::Topic {
            node,
            resolved_topic,
            fingerprint,
        } => topic_graph_fingerprint_changed(node, resolved_topic, fingerprint),
        GraphChangeFilter::Dynamic {
            node,
            resolved_topic,
            fingerprint,
        } => dynamic_graph_fingerprint_changed(node, resolved_topic, fingerprint),
    }
}

pub(super) async fn wait_for_observing_rebuild<T>(
    state: &Weak<Mutex<TopicObservationState<T>>>,
    graph_filter: (&Node, &str, ObservationBuildKey, TopicGraphFingerprint),
    desired_receiver: &mut watch::Receiver<DesiredObservation>,
    target_receiver: &mut watch::Receiver<InheritedTarget>,
    graph_revisions: &mut ros_z::graph::GraphRevisionWatch,
    cache_updates: &mut CachedSubscriptionUpdateReceiver,
) -> bool {
    let (node, resolved_topic, build_key, mut graph_fingerprint) = graph_filter;
    let changed = async {
        loop {
            graph_revisions.changed().await?;
            if topic_graph_fingerprint_changed(node, resolved_topic, &mut graph_fingerprint) {
                return Some(());
            }
        }
    };
    wait_for_cache_change(
        state,
        build_key,
        desired_receiver,
        target_receiver,
        cache_updates,
        changed,
    )
    .await
}
