# ROS-Z browser smoke test

This checks [`ros-z-web`](../../crates/ros-z-web/src/lib.rs) against native ROS-Z
without a gateway. The browser discovers the already-running node, subscribes
to a typed topic, and fetches and validates the schema for a second topic to
decode it as JSON without its Rust type. Concurrent `ros-z-debug` observations
check retained history, publisher IDs, sequence numbers, timestamps and
clearing stale samples on publisher removal. It also reads one parameter, checks
that a new read times out after the server disappears, and reconnects with a
fresh discovery graph. It does not run Twix or the native ROS-Z runtime in the
browser.

The path dependencies expect a `zenoh-nostd` checkout next to this repository,
based on [liveliness PR #32](https://github.com/eclipse-zenoh/zenoh-nostd/pull/32)
at `9063f758`, with the local token-ID lookup, runtime key ownership,
subscriber undeclaration, query cancellation, sample metadata and bounded
fragment reassembly patches.

In separate terminals, start a local `zenohd` with WebSocket transport enabled
and the native ROS-Z test fixture (from the repository root):

```sh
zenohd -l tcp/127.0.0.1:7447 -l ws/127.0.0.1:7446
cargo run --locked -p ros-z --example browser_smoke_talker
```

Install the Rust `wasm32-unknown-unknown` target and a `wasm-bindgen` CLI
matching the version in this tool's `Cargo.lock`. Then run from this directory:

```sh
env -u CARGO_ENCODED_RUSTFLAGS RUSTFLAGS='--cfg getrandom_backend="wasm_js"' \
    cargo build --locked --target wasm32-unknown-unknown
wasm-bindgen --target web --out-dir pkg \
    target/wasm32-unknown-unknown/debug/ros-z-web-smoke.wasm
python3 -m http.server --bind 127.0.0.1 8000
```

Open `http://127.0.0.1:8000`. Wait for `READY: Hello ros-z: …` with the
discovered node key, `JSON=…` with the live telemetry, and
`threshold=0.5 (revision 0)`, then stop the native talker. The page should report
`PASS: removed …; parameter query timed out;
reconnected without stale node` with the same key before the 30-second test
timeout.
The browser console logs `Resolved token removal` when the router does not
send a usable key. This uses plain WebSocket and is intended only for a local test.
