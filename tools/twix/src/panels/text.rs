use std::sync::Arc;

use color_eyre::{Report, eyre::Context as _};
use eframe::egui::Ui;
use ros_z::dynamic::DynamicPayload;
use ros_z_debug::{DynamicTopicObservation, SampleRecord};
use serde_json::{Value, json};

use crate::{
    panel::{Panel, PanelCreationContext, PanelUiContext},
    repaint::{ObservationContext, ObservationRepaint, RepaintOnUpdates},
    text_view::TextView,
    topic_source::TopicSourceEditor,
};

pub struct TextPanel {
    source: TopicSourceEditor,
    pretty: bool,
    observation: ObservationState,
}

enum ObservationState {
    Idle,
    Observing(Box<ObservedTopic>),
    Error(String),
}

struct ObservedTopic {
    observation: DynamicTopicObservation,
    _repaint: ObservationRepaint,
    render_cache: RenderedRecordCache,
}

#[derive(Default)]
struct RenderedRecordCache {
    sample: Option<Arc<SampleRecord<DynamicPayload>>>,
    field_path: String,
    view: TextView,
}

impl Panel for TextPanel {
    const STORAGE_ID: &'static str = "text";
    const DISPLAY_NAME: &'static str = "Text";
    const ICON: &'static str = egui_material_icons::icons::ICON_TEXT_FIELDS.codepoint;

    fn new(context: PanelCreationContext<'_>) -> Self {
        let topic = context
            .value
            .and_then(|value| value.get("topic"))
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string();
        let pretty = context
            .value
            .and_then(|value| value.get("pretty"))
            .and_then(Value::as_bool)
            .unwrap_or(true);
        let field_path = context
            .value
            .and_then(|value| value.get("field_path"))
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned();

        let mut panel = Self {
            source: TopicSourceEditor::new(topic, field_path),
            pretty,
            observation: ObservationState::Idle,
        };
        panel.recreate_observation(&context);
        panel
    }

    fn focus_topic(&mut self) {
        self.source.request_focus();
    }

    fn header_ui(&mut self, ui: &mut Ui, context: PanelUiContext<'_>) {
        let sample = match &self.observation {
            ObservationState::Observing(observed) => observed.observation.latest(),
            _ => None,
        };
        ui.vertical(|ui| {
            ui.spacing_mut().text_edit_width = ui
                .spacing()
                .text_edit_width
                .min((ui.available_width() - 55.0).max(0.0));
            ui.horizontal_wrapped(|ui| {
                if self.source.ui(
                    ui,
                    context.backend,
                    sample.as_ref().map(|sample| &sample.value),
                ) {
                    self.recreate_observation(&context);
                }
                ui.checkbox(&mut self.pretty, "Pretty");
            });
        });
    }

    fn ui(&mut self, ui: &mut Ui, _context: PanelUiContext<'_>) {
        if self.source.topic().is_empty() {
            ui.label("Enter a topic.");
            return;
        }

        match &mut self.observation {
            ObservationState::Idle => {
                ui.label("No observation.");
            }
            ObservationState::Error(error) => {
                ui.colored_label(ui.visuals().error_fg_color, error);
            }
            ObservationState::Observing(observed) => {
                if let ros_z_debug::TopicObservationStatus::Observing { cache } =
                    observed.observation.status()
                    && let Some(message) = cache.message()
                {
                    ui.colored_label(ui.visuals().error_fg_color, message);
                    return;
                }
                let cache = &mut observed.render_cache;
                cache.refresh(observed.observation.latest(), self.source.field_path());
                cache.view.ui(ui, cache.sample.is_some(), self.pretty);
            }
        }
    }

    fn save(&self) -> Value {
        json!({
            "topic": self.source.topic(),
            "field_path": self.source.field_path(),
            "pretty": self.pretty,
        })
    }
}

impl TextPanel {
    fn recreate_observation<C>(&mut self, context: &C)
    where
        C: ObservationContext,
    {
        self.observation = ObservationState::Idle;

        if self.source.topic().is_empty() {
            return;
        }

        match create_observation(context, self.source.topic()) {
            Ok((observation, repaint)) => {
                self.observation = ObservationState::Observing(Box::new(ObservedTopic {
                    observation,
                    _repaint: repaint,
                    render_cache: RenderedRecordCache::default(),
                }));
            }
            Err(error) => {
                self.observation = ObservationState::Error(format!("{error:#}"));
            }
        }
    }
}

impl RenderedRecordCache {
    fn refresh(&mut self, sample: Option<Arc<SampleRecord<DynamicPayload>>>, field_path: &str) {
        if same_sample(self.sample.as_ref(), sample.as_ref()) && self.field_path == field_path {
            return;
        }

        self.sample = sample;
        self.field_path = field_path.to_owned();
        self.view
            .refresh(self.sample.as_ref().map(|record| &record.value), field_path);
    }
}

fn same_sample(
    current: Option<&Arc<SampleRecord<DynamicPayload>>>,
    next: Option<&Arc<SampleRecord<DynamicPayload>>>,
) -> bool {
    match (current, next) {
        (Some(current), Some(next)) => Arc::ptr_eq(current, next),
        (None, None) => true,
        _ => false,
    }
}

fn create_observation(
    context: &impl ObservationContext,
    topic: &str,
) -> Result<(DynamicTopicObservation, ObservationRepaint), Report> {
    let observation = context
        .backend()
        .observe_dynamic(topic)
        .wrap_err("failed to create dynamic topic observation")?;
    let repaint = observation.repaint_on_updates(context);
    Ok((observation, repaint))
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use eframe::egui::Context;
    use serde_json::json;

    use crate::{backend::RobotBackend, panel::PanelCreationContext};

    use super::{ObservationState, Panel, TextPanel};

    #[test]
    fn save_preserves_topic_field_and_pretty_flag() {
        let panel = TextPanel {
            source: crate::topic_source::TopicSourceEditor::new(
                "/output/text".to_owned(),
                ".pose.x".to_owned(),
            ),
            pretty: false,
            observation: ObservationState::Idle,
        };

        assert_eq!(
            panel.save(),
            json!({
                "topic": "/output/text",
                "field_path": ".pose.x",
                "pretty": false,
            })
        );
        assert_eq!(
            serde_json::to_value(crate::SelectablePanel::TextPanel(Box::new(panel))).unwrap(),
            json!({"kind": "text", "state": {"topic": "/output/text", "field_path": ".pose.x", "pretty": false}})
        );
    }

    #[test]
    fn new_restores_saved_topic_without_current_tokio_runtime() {
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .expect("runtime should build");
        let backend = Arc::new(
            runtime
                .block_on(RobotBackend::isolated_for_test(
                    runtime.handle().clone(),
                    "/".to_string(),
                ))
                .expect("backend should build"),
        );
        for field_path in [None, Some(".pose.x")] {
            let mut saved = json!({
                "topic": "/output/text",
                "pretty": true,
                "time_projection": {"Field": {"path": ".legacy_stamp", "encoding": "RosZTime"}},
            });
            if let Some(path) = field_path {
                saved["field_path"] = path.into();
            }
            let panel = TextPanel::new(PanelCreationContext {
                backend: Arc::clone(&backend),
                value: Some(&saved),
                egui_context: Context::default(),
            });
            assert_eq!(panel.source.topic(), "/output/text");
            assert_eq!(panel.source.field_path(), field_path.unwrap_or_default());
            assert_eq!(
                panel.save(),
                json!({
                    "topic": "/output/text", "field_path": field_path.unwrap_or_default(), "pretty": true,
                })
            );
        }
    }
}
