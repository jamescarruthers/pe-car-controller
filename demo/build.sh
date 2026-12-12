#!/usr/bin/env bash
# Builds the demo's WebAssembly into www/pkg.
#
# Needs the wasm target and the wasm-bindgen command, once:
#   rustup target add wasm32-unknown-unknown
#   cargo install wasm-bindgen-cli --version 0.2.130 --locked
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release --target wasm32-unknown-unknown
wasm-bindgen --target web --no-typescript --out-dir www/pkg \
  target/wasm32-unknown-unknown/release/pe_car_demo.wasm
echo "Built www/pkg. Serve it with: python3 -m http.server --directory www 8080"
