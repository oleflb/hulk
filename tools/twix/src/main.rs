use std::{env::current_dir, path::PathBuf, sync::Arc};

use clap::Parser;
use color_eyre::{
    Result,
    eyre::{Context as _, ContextCompat as _},
};
use eframe::{NativeOptions, run_native};
use log::{error, warn};
use repository::{Repository, inspect_version::check_for_update};
use tracing_subscriber::{EnvFilter, fmt, layer::SubscriberExt, util::SubscriberInitExt};
use twix::{Configuration, RobotBackend, TwixApp};

#[derive(Debug, Clone, clap::Parser)]
struct Arguments {
    /// Target ROS-Z namespace, for example /42.
    namespace: Option<String>,

    /// Native Zenoh session configuration file.
    #[arg(long, env = "ZENOH_CONFIG", value_name = "PATH")]
    config: Option<PathBuf>,

    /// Replace the Zenoh connection endpoints (repeatable).
    #[arg(long, value_name = "ENDPOINT")]
    connect: Vec<String>,

    /// Alternative repository root for local Twix version checks.
    #[arg(long)]
    repository_root: Option<PathBuf>,

    /// Start with one blank workspace, ignoring the saved session.
    #[arg(long)]
    clear: bool,
}

impl Arguments {
    fn zenoh_config(&self) -> zenoh::Result<zenoh::Config> {
        let mut config = self
            .config
            .as_deref()
            .map(zenoh::Config::from_file)
            .transpose()?
            .unwrap_or_default();
        if !self.connect.is_empty() {
            config.insert_json5(
                "connect/endpoints",
                &serde_json::json!(self.connect).to_string(),
            )?;
        }
        Ok(config)
    }
}

fn setup_logger() -> Result<()> {
    let filter = EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| EnvFilter::new("info,bevy_render=warn"));
    let layer = fmt::layer()
        .with_target(true)
        .with_thread_ids(false)
        .with_level(true)
        .with_file(false)
        .with_line_number(true)
        .compact();

    tracing_subscriber::registry()
        .with(filter)
        .with(layer)
        .try_init()
        .wrap_err("failed to initialize tracing subscriber")?;

    Ok(())
}

fn main() -> eframe::Result<()> {
    color_eyre::install().expect("failed to install color-eyre");
    setup_logger().expect("failed to setup logger");
    let arguments = Arguments::parse();
    let zenoh_config = arguments
        .zenoh_config()
        .map_err(eframe::Error::AppCreation)?;
    let repository = arguments
        .repository_root
        .clone()
        .map(Repository::new)
        .map(Ok)
        .unwrap_or_else(|| {
            let current_directory = current_dir().wrap_err("failed to get current directory")?;
            Repository::find_root(current_directory).wrap_err("failed to find repository root")
        });
    match &repository {
        Ok(repository) => {
            if let Err(error) = check_for_update(
                env!("CARGO_PKG_VERSION"),
                repository.root.join("tools/twix/Cargo.toml"),
                "twix",
            ) {
                error!("{error:#}");
            }
        }
        Err(error) => {
            warn!("{error:#}");
        }
    }

    let configuration = Configuration::load()
        .unwrap_or_else(|error| panic!("failed to load configuration: {error}"));
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("failed to build Tokio runtime");
    let runtime_handle = runtime.handle().clone();

    run_native(
        "Twix",
        NativeOptions::default(),
        Box::new(move |creation_context| {
            let namespace = arguments
                .namespace
                .clone()
                .or_else(|| creation_context.storage?.get_string("namespace"))
                .unwrap_or_else(|| "/".to_string());
            let backend = runtime.block_on(RobotBackend::new(
                runtime_handle.clone(),
                namespace,
                zenoh_config,
            ))?;
            Ok(Box::new(TwixApp::create(
                creation_context,
                arguments.clear,
                Arc::new(backend),
                configuration,
                runtime,
            )))
        }),
    )
}

#[cfg(test)]
mod tests {
    use std::{env, fs};

    use super::*;

    #[test]
    fn connect_replaces_only_the_configured_endpoints() {
        let base = r#"{
            mode: "client",
            connect: { endpoints: ["tcp/127.0.0.1:7447"], timeout_ms: 500 },
            listen: { endpoints: ["tcp/127.0.0.1:0"] },
            scouting: { multicast: { enabled: false } },
        }"#;
        let path = env::temp_dir().join(format!("twix-connect-{}.json5", uuid::Uuid::new_v4()));
        fs::write(&path, base).unwrap();

        let mut command = vec!["twix", "/42", "--config", path.to_str().unwrap()];
        let without_connect = Arguments::parse_from(&command).zenoh_config();
        command.extend([
            "--connect",
            "tcp/10.0.24.42:7447",
            "--connect",
            "tcp/10.0.24.43:7447",
        ]);
        let with_connect = Arguments::parse_from(&command).zenoh_config();
        fs::remove_file(path).unwrap();

        let mut expected = serde_json::to_value(zenoh::Config::from_json5(base).unwrap()).unwrap();
        assert_eq!(
            serde_json::to_value(without_connect.unwrap()).unwrap(),
            expected
        );
        expected["connect"]["endpoints"] =
            serde_json::json!(["tcp/10.0.24.42:7447", "tcp/10.0.24.43:7447"]);
        assert_eq!(
            serde_json::to_value(with_connect.unwrap()).unwrap(),
            expected
        );
    }

    #[test]
    fn invalid_endpoint_is_rejected_during_config_construction() {
        let arguments = Arguments {
            namespace: None,
            config: None,
            connect: vec!["not-an-endpoint".to_owned()],
            repository_root: None,
            clear: false,
        };
        assert!(arguments.zenoh_config().is_err());
    }
}
