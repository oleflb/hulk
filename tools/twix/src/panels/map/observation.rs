use std::time::Duration;

use color_eyre::Result;
use coordinate_systems::{Field, Ground, Robot};
use linear_algebra::{Isometry2, Isometry3};
use ros_z::qos::{QosDurability, QosProfile};
use ros_z_debug::{
    ObservationPolicy, TargetIdentity,
    query::{
        TimeEncoding, TimeProjection,
        plan::{self, Frame, InputSpec, Selection, Source},
    },
};
use types::{
    field_dimensions::FieldDimensions,
    localization::{LocalizationEstimate, LocalizationStatus},
    time_wrapper::TimeWrapper,
};

use crate::{
    panels::map_observation::{MapObservation, input, nearest, source},
    repaint::ObservationContext,
};

#[derive(Default)]
pub(super) struct MapData {
    pub(super) field_dimensions: Option<FieldDimensions>,
    pub(super) ground_to_field: Option<Isometry2<Ground, Field>>,
}

impl MapData {
    pub(super) fn observe(context: &impl ObservationContext) -> Result<MapObservation> {
        let target = TargetIdentity::new(context.backend().namespace())?;
        let payload_time = TimeProjection::field(".time", TimeEncoding::RosZTime)?;
        let mut dimensions =
            source::<FieldDimensions>(&target, "field_dimensions", TimeProjection::SourceTime)?;
        let mut status =
            source::<LocalizationStatus>(&target, "localization/status", payload_time.clone())?;
        let latched = ObservationPolicy::default().with_subscriber_qos(QosProfile {
            durability: QosDurability::TransientLocal,
            ..Default::default()
        });
        dimensions.live_policy = latched;
        status.live_policy = latched;
        let estimate =
            source::<LocalizationEstimate>(&target, "localization/estimate", payload_time.clone())?;
        let primary = Source::from(estimate.clone())
            .latest(plan::cursor())
            .or_else(Source::from(dimensions.clone()).latest(plan::cursor()));
        let inputs = vec![
            InputSpec {
                source: dimensions.into(),
                selection: Selection::latest(),
            },
            InputSpec {
                source: status.into(),
                selection: Selection::latest(),
            },
            InputSpec {
                source: estimate.into(),
                selection: Selection::latest(),
            },
            InputSpec {
                source: source::<TimeWrapper<Option<Isometry3<Ground, Robot>>>>(
                    &target,
                    "ground_to_robot",
                    payload_time,
                )?
                .into(),
                selection: Selection::Bracket {
                    max_gap: Duration::from_millis(200),
                },
            },
        ];
        MapObservation::new(context, primary.attach(inputs))
    }

    pub(super) fn from_frame(frame: &Frame) -> Result<Self> {
        let dimensions = input::<FieldDimensions>(frame, 0)?;
        let status = input::<LocalizationStatus>(frame, 1)?;
        let estimate = input::<LocalizationEstimate>(frame, 2)?;
        let ground = input::<TimeWrapper<Option<Isometry3<Ground, Robot>>>>(frame, 3)?;
        let ground_to_field = estimate
            .last()
            .zip(status.last())
            .and_then(|(estimate, status)| {
                let ground = nearest(
                    ground,
                    estimate.value.time,
                    Duration::from_millis(100),
                    |record| record.value.time,
                )?;
                super::ground_to_field_at(&estimate.value, &status.value, &ground.value)
            });
        Ok(Self {
            field_dimensions: dimensions.last().map(|record| record.value),
            ground_to_field,
        })
    }
}
