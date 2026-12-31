//! Native publisher for the default Twix web panels in namespace /42.
use std::time::Duration;

use coordinate_systems::Field;
use linear_algebra::{point, vector};
use ros_z::{
    context::ContextBuilder,
    qos::{QosDurability, QosProfile},
};
use types::{
    ball_position::BallPosition,
    behavior_tree::{NodeTrace, Status},
    field_dimensions::FieldDimensions,
    nv12_image::Nv12Image,
    whistle::{AudioSpectrum, AudioSpectrumBin},
};

fn spectrum(peak: f32) -> AudioSpectrum {
    (0..=128)
        .map(|bin| {
            let frequency = bin as f32 * 62.5;
            AudioSpectrumBin {
                frequency,
                magnitude: 1.0 / (1.0 + ((frequency - peak) / 150.0).powi(2)),
            }
        })
        .collect()
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let context = ContextBuilder::default()
        .with_zenoh_config(zenoh::Config::from_json5(
            "{ mode: 'client', connect: { endpoints: ['tcp/127.0.0.1:7447'] } }",
        )?)
        .build()
        .await?;
    let node = context
        .create_node("web_panels")
        .with_namespace("/42")
        .build()
        .await?;
    let retained = QosProfile {
        durability: QosDurability::TransientLocal,
        ..Default::default()
    };
    let images = node
        .publisher::<Nv12Image>("inputs/left_image")
        .build()
        .await?;
    let layouts = node
        .publisher::<NodeTrace>("behavior/tree_layout")
        .qos(retained)
        .build()
        .await?;
    let traces = node
        .publisher::<NodeTrace>("behavior/trace")
        .build()
        .await?;
    let fields = node
        .publisher::<FieldDimensions>("field_dimensions")
        .qos(retained)
        .build()
        .await?;
    let balls = node
        .publisher::<Option<BallPosition<Field>>>("team_ball")
        .build()
        .await?;
    let audio = node
        .publisher::<Vec<AudioSpectrum>>("audio_spectrums")
        .build()
        .await?;

    let layout = NodeTrace {
        name: "Selection".into(),
        status: Status::Idle,
        children: ["Kick", "Search"]
            .map(|name| NodeTrace {
                name: name.into(),
                status: Status::Idle,
                children: vec![],
            })
            .into(),
    };
    let mut image = Nv12Image {
        width: 320,
        height: 180,
        frame_identifier: 0,
        data: vec![128; 320 * 180 * 3 / 2],
    };
    for (i, uv) in image.data[320 * 180..]
        .as_chunks_mut::<2>()
        .0
        .iter_mut()
        .enumerate()
    {
        uv.copy_from_slice(if i % 160 < 80 { &[180, 90] } else { &[80, 175] });
    }

    // Late-joining panels must recover these once-only publications.
    let now = node.clock().now();
    fields.publish(now, &FieldDimensions::SPL_2025).await?;
    layouts.publish(now, &layout).await?;
    let mut timer = tokio::time::interval(Duration::from_millis(64));
    loop {
        timer.tick().await;
        let now = node.clock().now();
        let frame = image.frame_identifier;
        let phase = frame as f32 * 0.064;
        let mut trace = layout.clone();
        trace.status = Status::Success;
        if phase.sin() > 0.0 {
            trace.children[0].status = Status::Success;
        } else {
            trace.children[0].status = Status::Failure;
            trace.children[1].status = Status::Success;
        }
        traces.publish(now, &trace).await?;
        let ball = BallPosition {
            position: point![0.55 * phase.cos(), 0.55 * phase.sin()],
            velocity: vector![-0.55 * phase.sin(), 0.55 * phase.cos()],
            last_seen: now,
        };
        balls.publish(now, &Some(ball)).await?;
        let sweep = 1200.0 * phase.sin();
        audio
            .publish(
                now,
                &vec![spectrum(2000.0 + sweep), spectrum(6000.0 - sweep)],
            )
            .await?;
        for (y, row) in image.data[..320 * 180]
            .as_chunks_mut::<320>()
            .0
            .iter_mut()
            .enumerate()
        {
            row.fill(if (y + frame as usize * 3) % 60 < 30 {
                80
            } else {
                180
            });
        }
        images.publish(now, &image).await?;
        image.frame_identifier += 1;
    }
}
