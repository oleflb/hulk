use eframe::egui::{ScrollArea, TextEdit, TextStyle, Ui};
use ros_z::dynamic::{DynamicPayload, SelectionError, ValuePath};
use serde_json::Value;

#[derive(Default)]
pub(crate) struct TextView {
    selection_error: Option<SelectionError>,
    value: Option<Value>,
    pretty: Option<String>,
    compact: Option<String>,
}

impl TextView {
    pub(crate) fn refresh(&mut self, sample: Option<&DynamicPayload>, path: &str) {
        *self = Self::default();
        if let Some(sample) = sample {
            match path
                .parse::<ValuePath>()
                .and_then(|path| path.select(sample))
            {
                Ok(value) => self.value = Some(value.to_json(Default::default())),
                Err(error) => self.selection_error = Some(error),
            }
        }
    }

    pub(crate) fn ui(&mut self, ui: &mut Ui, has_sample: bool, pretty: bool) {
        ScrollArea::both()
            .id_salt("text-panel-content")
            .auto_shrink([false; 2])
            .show(ui, |ui| {
                if let Some(error) = &self.selection_error {
                    let color = if error.is_unavailable() {
                        ui.visuals().warn_fg_color
                    } else {
                        ui.visuals().error_fg_color
                    };
                    ui.colored_label(color, error.to_string());
                }
                if !has_sample {
                    ui.label("no data yet");
                }
                if let Some(rendered) = self.rendered_json_buffer(pretty) {
                    ui.add(
                        TextEdit::multiline(rendered)
                            .font(TextStyle::Monospace)
                            .desired_width(f32::INFINITY)
                            .interactive(false),
                    );
                }
            });
    }

    fn rendered_json_buffer(&mut self, pretty: bool) -> Option<&mut String> {
        let value = self.value.as_ref()?;
        let rendered = if pretty {
            &mut self.pretty
        } else {
            &mut self.compact
        };
        Some(rendered.get_or_insert_with(|| {
            let json = if pretty {
                serde_json::to_string_pretty(value)
            } else {
                serde_json::to_string(value)
            };
            json.unwrap_or_else(|error| format!("failed to render JSON: {error}"))
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn unchanged_sample_and_format_reuse_the_display_buffer() {
        let mut view = TextView {
            value: Some(json!({ "answer": 42 })),
            ..Default::default()
        };
        let rendered = view.rendered_json_buffer(true).unwrap();
        rendered.push_str("\nlocal display state");
        let bytes = rendered.as_ptr();
        let rendered = view.rendered_json_buffer(true).unwrap();
        assert_eq!(bytes, rendered.as_ptr());
        assert!(rendered.ends_with("local display state"));
    }
}
