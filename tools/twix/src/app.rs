use std::sync::Arc;

use crate::{
    backend::RobotBackend,
    configuration::{
        Configuration,
        keybind_plugin::{self, KeybindSystem},
        keys::KeybindAction,
    },
    layout::{FocusDirection, TwixLayout},
    repaint::ObservationRepaint,
    visuals::Visuals,
};
use eframe::{
    App, CreationContext, Frame, Storage,
    egui::{CentralPanel, Layout, Panel as EguiPanel, Ui},
    emath::Align,
};
use hulk_widgets::CompletionEdit;

#[cfg(target_arch = "wasm32")]
pub struct Router {
    pub address: String,
    pub connect: tokio::sync::watch::Sender<String>,
    pub status: tokio::sync::watch::Receiver<String>,
}

pub struct TwixApp {
    layout: TwixLayout,
    namespace_editor: String,
    _graph_repaint: ObservationRepaint,
    visual: Visuals,
    backend: Arc<RobotBackend>,
    #[cfg(not(target_arch = "wasm32"))]
    runtime: tokio::runtime::Runtime,
    #[cfg(target_arch = "wasm32")]
    router: Router,
}

impl TwixApp {
    pub fn create(
        creation_context: &CreationContext,
        clear: bool,
        backend: Arc<RobotBackend>,
        configuration: Configuration,
        #[cfg(not(target_arch = "wasm32"))] runtime: tokio::runtime::Runtime,
        #[cfg(target_arch = "wasm32")] router: Router,
    ) -> Self {
        egui_extras::install_image_loaders(&creation_context.egui_ctx);
        egui_material_icons::initialize(&creation_context.egui_ctx);
        let namespace_editor = backend.namespace();
        let graph_repaint = ObservationRepaint::graph(&backend, creation_context.egui_ctx.clone());

        let layout = TwixLayout::load(
            creation_context.storage,
            &creation_context.egui_ctx,
            &backend,
            clear,
        );

        keybind_plugin::register(&creation_context.egui_ctx);
        creation_context
            .egui_ctx
            .set_keybinds(Arc::new(configuration.keys));

        let visual = Visuals::load(creation_context.storage);
        visual.set_visual(&creation_context.egui_ctx);

        Self {
            layout,
            namespace_editor,
            _graph_repaint: graph_repaint,
            visual,
            backend,
            #[cfg(not(target_arch = "wasm32"))]
            runtime,
            #[cfg(target_arch = "wasm32")]
            router,
        }
    }
}

impl App for TwixApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut Frame) {
        #[cfg(not(target_arch = "wasm32"))]
        let _runtime_guard = self.runtime.enter();
        let context = ui.ctx().clone();
        let shortcuts_enabled = !self.layout.dialog_open();

        EguiPanel::top("top_bar").show(ui, |ui| {
            #[cfg(target_arch = "wasm32")]
            ui.horizontal_wrapped(|ui| {
                ui.label("Router:");
                let address = ui.text_edit_singleline(&mut self.router.address);
                if ui.button("Connect").clicked()
                    || (address.lost_focus()
                        && ui.input(|i| i.key_pressed(eframe::egui::Key::Enter)))
                {
                    self.router
                        .connect
                        .send_replace(self.router.address.trim().to_owned());
                }
                ui.label(self.router.status.borrow().as_str());
            });
            ui.horizontal(|ui| {
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    ui.label("Namespace:");
                    let namespaces = self.backend.namespaces();
                    let namespace_response = ui
                        .add(
                            CompletionEdit::new(
                                ui.scope_id().with("namespace"),
                                &namespaces,
                                &mut self.namespace_editor,
                            )
                            .request_focus(
                                shortcuts_enabled
                                    && context.keybind_pressed(KeybindAction::FocusNamespace),
                            ),
                        )
                        .on_hover_text(
                            "Discovered namespaces. You can also enter a namespace manually.",
                        );

                    if (namespace_response.changed() || namespace_response.lost_focus())
                        && self.namespace_editor != self.backend.namespace()
                        && let Err(error) =
                            self.backend.set_namespace(self.namespace_editor.clone())
                    {
                        log::error!("failed to set namespace: {error:#}");
                        self.namespace_editor = self.backend.namespace();
                    }
                });

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.menu_button("Settings", |ui| {
                        ui.menu_button("Theme", |ui| {
                            ui.vertical(|ui| {
                                for visual in Visuals::iter() {
                                    if ui.button(visual.to_string()).clicked() {
                                        self.visual = visual;
                                        self.visual.set_visual(&context);
                                    }
                                }
                            })
                        });
                    });
                });
            })
        });

        self.backend.replay().update(&context, &self.backend);

        CentralPanel::default().show(ui, |ui| {
            let layout = &mut self.layout;
            if shortcuts_enabled {
                if context.keybind_pressed(KeybindAction::FocusPanel) {
                    layout.open_selector(&context);
                }
                for (action, direction) in [
                    (KeybindAction::FocusLeft, FocusDirection::Left),
                    (KeybindAction::FocusBelow, FocusDirection::Below),
                    (KeybindAction::FocusAbove, FocusDirection::Above),
                    (KeybindAction::FocusRight, FocusDirection::Right),
                ] {
                    if context.keybind_pressed(action) {
                        layout.focus(direction, &context);
                    }
                }
                if context.keybind_pressed(KeybindAction::FocusTopic) {
                    layout.focus_topic(&context);
                }
                if context.keybind_pressed(KeybindAction::OpenSplit) {
                    layout.open_split(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::OpenTab) {
                    layout.open_tab(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::DuplicateTab) {
                    layout.duplicate_focused(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::CloseTab) {
                    layout.close_focused(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::CloseAll) {
                    layout.reset(&self.backend, &context);
                }
            }
            layout.ui(ui, &self.backend);
        });
        self.layout.dialogs(&context);
        self.backend.replay().dispatch(&context, &self.backend);
    }

    fn save(&mut self, storage: &mut dyn Storage) {
        self.layout.save(storage);
        storage.set_string("namespace", self.backend.namespace());
        self.visual.save(storage);
    }
}
