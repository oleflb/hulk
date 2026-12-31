use crate::selectable_panel_macro::impl_selectable_panel;

impl_selectable_panel!(
    text::TextPanel,
    image::ImagePanel,
    map::MapPanel,
    parameter::ParameterPanel,
    audio::AudioPanel,
    behavior_tree::BehaviorTreePanel,
    plot::PlotPanel,
    timeline::TimelinePanel,
);
