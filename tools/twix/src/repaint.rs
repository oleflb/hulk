use std::sync::Arc;

use eframe::egui::Context;
use ros_z_debug::{
    DynamicTopicObservation, TopicObservationUpdateClosed, TopicObservationUpdateReceiver,
};
use ros_z_debug::{TopicObservation, query::PlanObservation};
use tokio::sync::watch;
use tokio_util::sync::{CancellationToken, DropGuard};

use crate::{
    backend::RobotBackend,
    panel::{PanelCreationContext, PanelUiContext},
};

pub trait ObservationContext {
    fn backend(&self) -> &Arc<RobotBackend>;
    fn egui_context(&self) -> Context;
}

impl ObservationContext for PanelCreationContext<'_> {
    fn backend(&self) -> &Arc<RobotBackend> {
        &self.backend
    }

    fn egui_context(&self) -> Context {
        self.egui_context.clone()
    }
}

impl ObservationContext for PanelUiContext<'_> {
    fn backend(&self) -> &Arc<RobotBackend> {
        self.backend
    }

    fn egui_context(&self) -> Context {
        self.egui_context.clone()
    }
}

pub struct ObservationRepaint {
    _cancel: DropGuard,
}

impl ObservationRepaint {
    fn run(backend: &RobotBackend, task: impl Future<Output = ()> + Send + 'static) -> Self {
        let token = CancellationToken::new();
        let _cancel = token.clone().drop_guard();
        backend.spawn(async move {
            token.run_until_cancelled(task).await;
        });
        Self { _cancel }
    }

    #[cfg(target_arch = "wasm32")]
    pub fn graph(backend: &RobotBackend, egui: Context) -> Self {
        Self::watch(backend, egui, backend.watch_namespaces())
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn graph(backend: &RobotBackend, egui: Context) -> Self {
        let mut updates = backend.graph().watch_revisions();
        Self::run(backend, async move {
            while updates.changed().await.is_some() {
                egui.request_repaint();
            }
        })
    }

    fn watch<T: Send + Sync + 'static>(
        backend: &RobotBackend,
        egui: Context,
        mut updates: watch::Receiver<T>,
    ) -> Self {
        Self::run(backend, async move {
            while updates.changed().await.is_ok() {
                egui.request_repaint();
            }
        })
    }

    fn spawn(
        context: &impl ObservationContext,
        updates: Result<TopicObservationUpdateReceiver, TopicObservationUpdateClosed>,
    ) -> Self {
        let egui_context = context.egui_context();
        Self::run(context.backend(), async move {
            let Ok(mut updates) = updates else {
                egui_context.request_repaint();
                return;
            };

            loop {
                match updates.recv().await {
                    Ok(_) => egui_context.request_repaint(),
                    Err(_) => {
                        egui_context.request_repaint();
                        break;
                    }
                }
            }
        })
    }
}

pub trait RepaintOnUpdates {
    fn repaint_on_updates<C>(&self, context: &C) -> ObservationRepaint
    where
        C: ObservationContext;
}

impl RepaintOnUpdates for PlanObservation {
    fn repaint_on_updates<C: ObservationContext>(&self, context: &C) -> ObservationRepaint {
        ObservationRepaint::watch(
            context.backend(),
            context.egui_context(),
            self.subscribe_updates(),
        )
    }
}

impl RepaintOnUpdates for DynamicTopicObservation {
    fn repaint_on_updates<C>(&self, context: &C) -> ObservationRepaint
    where
        C: ObservationContext,
    {
        ObservationRepaint::spawn(context, self.subscribe_updates())
    }
}

impl<T> RepaintOnUpdates for TopicObservation<T> {
    fn repaint_on_updates<C>(&self, context: &C) -> ObservationRepaint
    where
        C: ObservationContext,
    {
        ObservationRepaint::spawn(context, self.subscribe_updates())
    }
}
