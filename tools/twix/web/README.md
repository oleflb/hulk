# Twix Web preview

The browser runs the desktop `TwixApp` directly against a Zenoh router over
WebSocket. Both targets register the same eight panels: Text, Plot, Image,
Map, Audio, Behavior Tree, Parameter and Timeline. **Set** in Parameter
writes to the selected node, just as on desktop.

It currently needs the patched sibling `zenoh-nostd` checkout described in
the [ROS-Z browser smoke test](../../ros-z-web-smoke/README.md).

From the repository root in the default Nix dev shell (`direnv reload` if
you already had the old shell open, or `nix develop`):

```sh
cd tools/twix/web
trunk serve
```

Open <http://localhost:8080> in a WebGL2 browser. Trunk builds the app and
reloads it on changes. The first build may download `wasm-bindgen`.

Twix opens even without a router. It tries `ws/127.0.0.1:7446` by default.
Enter a Zenoh WebSocket endpoint in **Router** and click **Connect** to
retry or switch routers. You can also bookmark a URL such as
`http://localhost:8080/?router=ws/192.168.1.20:7446`.

## Workspaces and shortcuts

Use **+** to add tabs or workspaces. Right-click a tab and choose **Save as
preset** to reuse a layout. The browser saves the session, namespace, theme
and named presets in local storage for this origin.

Desktop shortcuts are registered, but browsers can intercept some of them.
Outside text fields, use `s` to split, `t` for a new tab, `d` to duplicate,
`w` to close, `g` to focus the topic, and `h`/`j`/`k`/`l` to move focus.
The `twix-ros-z.toml` local storage key accepts the desktop keybinding TOML.

## Optional: test with live data

Start the router and native fixture in separate terminals from the repository root:

```sh
zenohd -l tcp/127.0.0.1:7447 -l ws/127.0.0.1:7446
cargo run --locked -p ros-z --example browser_smoke_talker -- /42
cargo run --locked -p twix --example web_panels
```

Connect to the default router, select namespace `/42`, and enter `telemetry`
in **Topic**. Press Enter or click a completion. Enter `telemetry.label` to
see just `"browser smoke"`. The editor, observation and Text panel are the
same ones used by desktop Twix.

To check persistence, split the workspace and show `telemetry` in one panel
and `telemetry.label` in the other. Click **Connect**, then reload the page.
Both panels should resume with the same sources and an advancing sequence.

Plot `telemetry.sequence` for a live graph. In Parameter select `/42/talker`
and `threshold` to read or edit the fixture's temporary configuration. The
`web_panels` example supplies a moving NV12 image, audio spectra, behavior
tree and field data on the default topics. Select **Field** in Map.

## Replay

Start the native recording server against the same router:

```sh
cargo run --locked -p mcap-replay -- recording.mcap --router tcp/127.0.0.1:7447
```

Select `/replay`, add a Timeline and select a recorded topic in another
panel. The server reads the indexed file; playback and seeking use a cursor
local to the browser. Switch back to `/42` to resume live observations.

## Development

Register a portable panel once in `../src/panels/mod.rs`. Keep native-only
dependencies in the native target section of `../Cargo.toml`. From the
repository root, `cargo check --locked --lib -p twix --target wasm32-unknown-unknown`
checks the shared application without the sibling checkout. The separate
launcher workspace keeps the local transport dependency out of desktop builds.

This is a local preview using plain WebSockets.
