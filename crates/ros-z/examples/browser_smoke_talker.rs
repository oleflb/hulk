use std::{fs, time::Duration};

use ros_z::{context::ContextBuilder, parameter::NodeParametersExt};
use serde::{Deserialize, Serialize};

#[derive(Deserialize, Serialize, ros_z::Message)]
#[message(name = "smoke::TalkerParameters")]
struct TalkerParameters {
    threshold: f64,
}

#[derive(Deserialize, Serialize, ros_z::Message)]
#[message(name = "smoke::TalkerTelemetry")]
struct TalkerTelemetry {
    sequence: u64,
    active: bool,
    label: String,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let layer = tempfile::tempdir()?;
    fs::write(layer.path().join("talker.json5"), "{ threshold: 0.5 }")?;
    let context = ContextBuilder::default()
        .with_zenoh_config(zenoh::Config::from_json5(
            "{ mode: 'client', connect: { endpoints: ['tcp/127.0.0.1:7447'] } }",
        )?)
        .with_parameter_layers([layer.path().to_owned()])
        .build()
        .await?;
    let namespace = std::env::args().nth(1).unwrap_or_else(|| "/".into());
    let node = context
        .create_node("talker")
        .with_namespace(namespace)
        .build()
        .await?;
    let _parameters = node.bind_parameter_as::<TalkerParameters>("talker")?;
    let publisher = node.publisher::<String>("chatter").build().await?;
    let telemetry = node
        .publisher::<TalkerTelemetry>("telemetry")
        .build()
        .await?;

    let mut count = 1_u64;
    loop {
        let message = format!("Hello ros-z: {count}");
        let time = node.clock().now();
        publisher.publish(time, &message).await?;
        telemetry
            .publish(
                time,
                &TalkerTelemetry {
                    sequence: count,
                    active: true,
                    label: "browser smoke".into(),
                },
            )
            .await?;
        println!("Publishing: {message}");
        count += 1;
        tokio::time::sleep(Duration::from_secs(1)).await;
    }
}
