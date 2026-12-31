pub mod keybind_plugin;
pub mod keys;

#[cfg(not(target_arch = "wasm32"))]
use std::path::{Path, PathBuf};

use serde::Deserialize;
use toml::{Value, map::Entry};

const DEFAULT_CONFIG: &str = r#"
[keys]
C-t = "open_split"
C-T = "open_tab"

C-o = "focus_namespace"
C-p = "focus_panel"
C-f = "focus_topic"

C-h = "focus_left"
C-j = "focus_below"
C-k = "focus_above"
C-l = "focus_right"

C-Up = "focus_above"
C-Down = "focus_below"
C-Left = "focus_left"
C-Right = "focus_right"

C-w = "close_tab"
C-d = "duplicate_tab"

C-S-Backspace = "close_all"

Space = "timeline_toggle_playback"
ArrowLeft = "timeline_step_backward"
ArrowRight = "timeline_step_forward"
S-ArrowLeft = "timeline_fine_step_backward"
S-ArrowRight = "timeline_fine_step_forward"
Comma = "timeline_nudge_backward"
Period = "timeline_nudge_forward"
Home = "timeline_start"
End = "timeline_end"
f = "timeline_frame_all"
"#;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("TOML parsing error: {0}")]
    Parsing(#[from] toml::de::Error),
}

#[cfg(not(target_arch = "wasm32"))]
fn config_path() -> PathBuf {
    let mut result = dirs::config_dir().unwrap();
    result.extend(["hulks", "twix-ros-z.toml"]);

    result
}

#[cfg_attr(test, derive(PartialEq))]
#[derive(Debug, Deserialize)]
pub struct Configuration {
    pub keys: keys::Keybinds,
}

impl Configuration {
    #[cfg(not(target_arch = "wasm32"))]
    pub fn load() -> Result<Self, Error> {
        Self::load_from_file(config_path())
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn load_from_file(path: impl AsRef<Path>) -> Result<Self, Error> {
        match std::fs::read_to_string(&path) {
            Ok(config_file) => Self::with_overrides(&config_file),
            Err(error) => {
                log::info!(
                    "Could not load config file at {}: {error}",
                    path.as_ref().display()
                );

                Ok(Self::default())
            }
        }
    }

    #[cfg(target_arch = "wasm32")]
    pub fn load_from_storage(storage: Option<&dyn eframe::Storage>) -> Self {
        let Some(config) = storage.and_then(|storage| storage.get_string("twix-ros-z.toml")) else {
            return Self::default();
        };
        Self::with_overrides(&config).unwrap_or_else(|error| {
            log::warn!("Ignoring invalid stored Twix configuration: {error}");
            Self::default()
        })
    }

    fn with_overrides(config: &str) -> Result<Self, Error> {
        let mut configuration = defaults(cfg!(target_arch = "wasm32"));
        configuration.update(toml::from_str(config)?);
        Ok(configuration.try_into()?)
    }
}

fn defaults(web: bool) -> Value {
    let mut config: Value = toml::from_str(DEFAULT_CONFIG).unwrap();
    if web {
        // Browsers reserve command shortcuts for tabs, bookmarks, history and search.
        let keys = config["keys"].as_table_mut().unwrap();
        for (desktop, browser) in [
            ("C-t", "s"),
            ("C-T", "t"),
            ("C-w", "w"),
            ("C-d", "d"),
            ("C-f", "g"),
            ("C-h", "h"),
            ("C-j", "j"),
            ("C-k", "k"),
            ("C-l", "l"),
        ] {
            let action = keys[desktop].clone();
            keys.insert(browser.into(), action);
        }
    }
    config
}

impl Default for Configuration {
    fn default() -> Self {
        defaults(cfg!(target_arch = "wasm32")).try_into().unwrap()
    }
}

trait Update {
    fn update(&mut self, other: Self);
}

impl Update for Value {
    fn update(&mut self, other: Self) {
        match (self, other) {
            (Value::Table(self_table), Value::Table(other_table)) => {
                for (key, value) in other_table {
                    match self_table.entry(key) {
                        Entry::Vacant(entry) => {
                            entry.insert(value);
                        }
                        Entry::Occupied(entry) => {
                            entry.into_mut().update(value);
                        }
                    }
                }
            }
            (other_self, other) => {
                *other_self = other;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        Configuration, DEFAULT_CONFIG, Update, defaults,
        keys::{KeybindAction, parse_shortcut},
    };

    #[test]
    fn parse_default_config() {
        toml::from_str::<Configuration>(DEFAULT_CONFIG).expect("failed to parse default.toml");
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[test]
    fn config_path_uses_ros_z_specific_file() {
        assert_eq!(
            super::config_path()
                .file_name()
                .and_then(|name| name.to_str()),
            Some("twix-ros-z.toml")
        );
    }

    #[test]
    fn browser_shortcuts_keep_desktop_bindings_and_add_tab_aliases() {
        let desktop: Configuration = defaults(false).try_into().unwrap();
        let web: Configuration = defaults(true).try_into().unwrap();
        for binding in desktop.keys.iter() {
            assert!(web.keys.iter().any(|other| other == binding));
        }
        for key in ["s", "t", "w"] {
            assert!(
                web.keys
                    .iter()
                    .any(|(shortcut, _)| *shortcut == parse_shortcut(key).unwrap())
            );
        }
    }

    #[test]
    fn default_config_contains_only_current_ros_z_actions() {
        let config: toml::Value = toml::from_str(DEFAULT_CONFIG).unwrap();
        let keys = config
            .get("keys")
            .and_then(toml::Value::as_table)
            .expect("default config should contain keys");

        assert_eq!(
            keys.get("C-o").and_then(toml::Value::as_str),
            Some("focus_namespace")
        );
        assert_eq!(
            keys.get("C-f").and_then(toml::Value::as_str),
            Some("focus_topic")
        );
        assert!(
            !keys
                .values()
                .any(|action| action.as_str() == Some("reconnect"))
        );
        assert!(config.get("robots").is_none());
    }

    #[test]
    fn merge_configs() {
        let mut config_1: toml::Value = toml::from_str(
            r#"
                [keys]
                C-a = "focus_left"
                C-S-a = "focus_namespace"
            "#,
        )
        .unwrap();

        let config_2: toml::Value = toml::from_str(
            r#"
                [keys]
                C-b = "focus_left"
                C-A = "focus_right"
            "#,
        )
        .unwrap();

        config_1.update(config_2);

        assert_eq!(
            config_1,
            toml::from_str(
                r#"
                    [keys]
                    C-a = "focus_left"
                    C-S-a = "focus_namespace"
                    C-A = "focus_right"
                    C-b = "focus_left"
                "#
            )
            .unwrap()
        );
    }

    #[test]
    fn merge_partial_config() {
        let mut default_config: toml::Value = toml::from_str(
            r#"
                [keys]
                C-a = "focus_left"
                C-S-a = "focus_namespace"
            "#,
        )
        .unwrap();

        let user_config: toml::Value = toml::from_str(
            r#"
                [keys]
                C-a = "focus_right"
            "#,
        )
        .unwrap();

        default_config.update(user_config);

        assert_eq!(
            default_config,
            toml::from_str(
                r#"
                    [keys]
                    C-a = "focus_right"
                    C-S-a = "focus_namespace"
                "#,
            )
            .unwrap()
        );
    }

    #[test]
    fn timeline_bindings_can_be_overridden_without_losing_other_defaults() {
        let config = Configuration::with_overrides(
            r#"
            [keys]
            Space = "no_op"
            p = "timeline_toggle_playback"
        "#,
        )
        .unwrap();
        for (key, action) in [
            ("Space", KeybindAction::NoOp),
            ("p", KeybindAction::TimelineTogglePlayback),
            ("ArrowRight", KeybindAction::TimelineStepForward),
        ] {
            assert!(config.keys.iter().any(|(trigger, configured)| *trigger
                == parse_shortcut(key).unwrap()
                && *configured == action));
        }
    }
}
