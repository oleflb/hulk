use std::sync::Arc;

use eframe::egui::Context;
use embassy_futures::select::{Either, select};
use ros_z_debug::query::{Connection, Cursor, CursorHandle, LiveRetention};
use ros_z_protocol::Entity;
use tokio::sync::watch;
use twix::{Configuration, RobotBackend, Router, TwixApp};
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::spawn_local;

#[wasm_bindgen]
pub struct WebTwix(eframe::WebRunner);

impl Default for WebTwix {
    fn default() -> Self {
        Self(eframe::WebRunner::new())
    }
}

#[wasm_bindgen]
impl WebTwix {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self::default()
    }

    pub async fn start(
        &self,
        canvas: web_sys::HtmlCanvasElement,
        address: String,
    ) -> Result<(), JsValue> {
        self.0
            .start(
                canvas,
                eframe::WebOptions::default(),
                Box::new(move |context| {
                    let backend = RobotBackend::offline();
                    if let Some(namespace) = context.storage.and_then(|s| s.get_string("namespace"))
                    {
                        backend.set_namespace(namespace)?;
                    }
                    let (connect, requests) = watch::channel(address.clone());
                    let (status_tx, status) = watch::channel(String::new());
                    spawn_local(run_sessions(
                        backend.clone(),
                        context.egui_ctx.clone(),
                        requests,
                        status_tx,
                    ));
                    Ok(Box::new(TwixApp::create(
                        context,
                        false,
                        backend,
                        Configuration::load_from_storage(context.storage),
                        Router {
                            address,
                            connect,
                            status,
                        },
                    )))
                }),
            )
            .await
    }
}

async fn run_sessions(
    backend: Arc<RobotBackend>,
    context: Context,
    mut requests: watch::Receiver<String>,
    status: watch::Sender<String>,
) {
    let report = |message| {
        status.send_replace(message);
        context.request_repaint();
    };
    loop {
        let endpoint = requests.borrow_and_update().clone();
        report(format!("Connecting to {endpoint}…"));
        let session = ros_z_web::connect(&endpoint, async |client| {
            client
                .with_debug::<()>(
                    LiveRetention::default(),
                    async |live, remote, parameters| {
                        backend.connect_live(
                            Connection {
                                backend: Arc::new(live),
                                cursor: CursorHandle::new(Cursor::Live),
                            },
                            remote,
                            parameters,
                        );
                        report(format!("Connected to {endpoint}"));
                        loop {
                            let namespaces = client
                                .wait_for(|entities| {
                                    let next = RobotBackend::discovered_namespaces(
                                        entities.filter_map(|entity| match entity {
                                            Entity::Node(node) => Some(node),
                                            _ => None,
                                        }),
                                    );
                                    (next != backend.namespaces()).then_some(next)
                                })
                                .await;
                            backend.set_namespaces(namespaces);
                        }
                    },
                )
                .await
        });
        let event = select(session, requests.changed()).await;
        backend.disconnect();
        match event {
            Either::First(result) => {
                report(
                    result
                        .err()
                        .map_or_else(|| "Disconnected".into(), |e| e.to_string()),
                );
                if requests.changed().await.is_err() {
                    break;
                }
            }
            Either::Second(Err(_)) => break,
            Either::Second(Ok(())) => {}
        }
    }
}
