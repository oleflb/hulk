#![no_main]

use std::{io, rc::Rc, sync::Arc};

use embassy_sync::{blocking_mutex::raw::NoopRawMutex, signal::Signal};
use embassy_time::{Duration, with_timeout};
use ros_z_debug::{
    RetentionPolicy, TopicObserver, TopicObserverOptions,
    query::{Connection, Cursor, CursorHandle, LiveRetention},
};
use ros_z_protocol::{EndpointKind, Entity, entity::EndpointGlobalId};
use ros_z_web::{Result as WebResult, connect, is_get_parameter_service};
use wasm_bindgen::prelude::*;

#[wasm_bindgen(module = "/report.js")]
extern "C" {
    fn report(message: &str);
}

const ENDPOINT: &str = "ws/127.0.0.1:7446";

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    std::panic::set_hook(Box::new(|error| report(&format!("FAIL: {error}"))));
    match with_timeout(Duration::from_secs(30), smoke()).await {
        Ok(Ok(message)) => report(&format!("PASS: {message}")),
        Ok(Err(error)) => report(&format!("FAIL: {error}")),
        Err(_) => report("FAIL: smoke test did not finish within 30 seconds"),
    }
}

async fn smoke() -> WebResult<String> {
    let removed = connect(ENDPOINT, async |client| {
        let talker = client
            .wait_for(|mut entities| {
                entities.find_map(|entity| match entity {
                    Entity::Node(node) if node.fully_qualified_name() == "/talker" => {
                        Some(node.clone())
                    }
                    _ => None,
                })
            })
            .await;
        let (publisher, service) = client
            .wait_for(|entities| {
                let mut publisher = None;
                let mut service = None;
                for entity in entities {
                    if let Entity::Endpoint(endpoint) = entity {
                        if endpoint.node == talker
                            && endpoint.kind == EndpointKind::Publisher
                            && endpoint.topic == "/chatter"
                            && endpoint.type_info.name == "String"
                        {
                            publisher = Some(endpoint.clone());
                        } else if is_get_parameter_service(endpoint, &talker) {
                            service = Some(endpoint.clone());
                        }
                    }
                }
                publisher.zip(service)
            })
            .await;

        let sample = Rc::new(Signal::<NoopRawMutex, _>::new());
        let send = sample.clone();
        let subscription = client
            .subscribe::<String>(&publisher, move |value| send.signal(value))
            .await?;
        let message = sample.wait().await?;
        subscription.close().await?;
        if !message.starts_with("Hello ros-z: ") {
            return Err(format!("unexpected talker payload: {message:?}").into());
        }
        let timeout = std::time::Duration::from_secs(3);
        let telemetry = client
            .wait_for(|mut entities| {
                entities.find_map(|entity| match entity {
                    Entity::Endpoint(endpoint)
                        if endpoint.node == talker
                            && endpoint.kind == EndpointKind::Publisher
                            && endpoint.topic == "/telemetry" =>
                    {
                        Some(endpoint.clone())
                    }
                    _ => None,
                })
            })
            .await;
        let sample = Rc::new(Signal::<NoopRawMutex, _>::new());
        let send = sample.clone();
        let subscription = client
            .subscribe_json(&telemetry, timeout, move |value| send.signal(value))
            .await?;
        let json = sample.wait().await?;
        subscription.close().await?;
        if json["sequence"].as_u64().is_none_or(|sequence| sequence == 0)
            || json["active"].as_bool() != Some(true)
            || json["label"].as_str() != Some("browser smoke")
        {
            return Err(format!("unexpected dynamic telemetry: {json}").into());
        }
        let response = client.get_parameter(&service, "threshold", timeout).await?;
        if !response.success
            || !response.message.is_empty()
            || response.path != "threshold"
            || response.value_json != "0.5"
            || response.revision != 0
            || response.effective_source_layer.is_empty()
        {
            return Err(format!("unexpected parameter response: {response:?}").into());
        }
        client.with_live(LiveRetention::default(), async |live| {
        let observer = TopicObserver::from_connection(
            Connection { backend: Arc::new(live), cursor: CursorHandle::new(Cursor::Live) },
            TopicObserverOptions::default(),
        );
        let history = observer.observe_typed::<String>("chatter")?
            .retention(RetentionPolicy::time_window(std::time::Duration::from_secs(8))?).spawn();
        let dynamic = observer.observe_dynamic("telemetry")?.spawn();
        let mut updates = history.subscribe_updates()?;
        let mut telemetry_updates = dynamic.subscribe_updates()?;
        while history.get_all().len() < 2 {
            updates.recv().await?;
        }
        let records = history.get_all();
        if !records.windows(2).all(|pair| {
            pair[0].source_time < pair[1].source_time
                && pair[0].publication_id.sequence_number() < pair[1].publication_id.sequence_number()
        }) || records.iter().any(|r| {
            r.publication_id.endpoint_global_id() != EndpointGlobalId::from(&publisher)
                || !r.value.starts_with("Hello ros-z: ")
                || r.source_time.as_nanos() == 0 || r.source_time != r.effective_time
        }) {
            return Err("invalid typed history or publication metadata".into());
        }
        while dynamic.latest().is_none() {
            telemetry_updates.recv().await?;
        }
        let record = dynamic.latest_json_record().unwrap();
        if record.value["label"] != "browser smoke"
            || record.publication_id.endpoint_global_id() != EndpointGlobalId::from(&telemetry)
        {
            return Err("unexpected dynamic observation".into());
        }
        let key = talker.liveliness_key_expr()?;
        report(&format!(
            "READY: {message} ({}); JSON={json}; threshold={} (revision {}); debug history and metadata OK. Stop the native talker.",
            key.as_str(),
            response.value_json,
            response.revision,
        ));
        client
            .wait_for(|mut entities| {
                (!entities.any(|entity| match entity {
                    Entity::Node(node) => node == &talker,
                    Entity::Endpoint(endpoint) => endpoint == &service,
                }))
                .then_some(())
            })
            .await;
        while history.latest().is_some() {
            updates.recv().await?;
        }
        while dynamic.latest().is_some() {
            telemetry_updates.recv().await?;
        }
        Ok(())
        }).await?;
        match client.get_parameter(&service, "threshold", timeout).await {
            Err(error)
                if error
                    .downcast_ref::<io::Error>()
                    .is_some_and(|error| error.kind() == io::ErrorKind::TimedOut) => {}
            Err(error) => return Err(error),
            Ok(_) => return Err("parameter query returned a reply after removal".into()),
        }
        Ok(talker)
    })
    .await?;

    connect(ENDPOINT, async |client| {
        if with_timeout(
            Duration::from_millis(500),
            client.wait_for(|mut entities| {
                entities.find_map(|entity| match entity {
                    Entity::Node(node) if node == &removed => Some(()),
                    _ => None,
                })
            }),
        )
        .await
        .is_ok()
        {
            return Err("reconnected session rediscovered the removed talker".into());
        }
        Ok(format!(
            "removed {}; parameter query timed out; reconnected without stale node",
            removed.liveliness_key_expr()?.as_str(),
        ))
    })
    .await
}
