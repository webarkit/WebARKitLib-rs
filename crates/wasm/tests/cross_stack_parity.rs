/*
 *  cross_stack_parity.rs
 *  WebARKitLib-rs
 *
 *  This file is part of WebARKitLib-rs - WebARKit.
 *
 *  WebARKitLib-rs is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU Lesser General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  WebARKitLib-rs is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public License
 *  along with WebARKitLib-rs.  If not, see <http://www.gnu.org/licenses/>.
 *
 *  As a special exception, the copyright holders of this library give you
 *  permission to link this library with independent modules to produce an
 *  executable, regardless of the license terms of these independent modules, and to
 *  copy and distribute the resulting executable under terms of your choice,
 *  provided that you also meet, for each linked independent module, the terms and
 *  conditions of the license of that module. An independent module is a module
 *  which is neither derived from nor based on this library. If you modify this
 *  library, you may extend this exception to your version of the library, but you
 *  are not obligated to do so. If you do not wish to do so, delete this exception
 *  statement from your version.
 *
 *  Copyright 2026 WebARKit.
 *
 *  Author(s): Walter Perdan @kalwalt https://github.com/kalwalt
 *
 */

//! WASM cross-stack pose parity gate (#215 Goal 6).
//!
//! Runs the jsartoolkitNFT parity fixture (`pinball-demo.jpg`, 2000×1500)
//! through the **WASM build's public binding** — `WasmKpmHandle::new` →
//! `load_ref_data` → `detect` — and compares the resulting 3×4 KPM pose
//! against the jsartoolkitNFT-Node reference sidecar
//! `tools/jsartoolkitnft-bridge/expected-js.json`.
//!
//! The sidecar's `first_match.pose` is **AR2-tracked**, not KPM-only:
//! jsartoolkitNFT's `process()` seeds AR2 with the KPM pose
//! (`detectNFTMarker` → `ar2SetInitTrans`). It then runs
//! `ar2TrackingMod` on the same frame (`getNFTMarker`), and reports a
//! pose only if that tracking succeeds. That difference is the leading
//! (unmeasured) explanation of the residual gap; the missing
//! lens-distortion LUT on the Rust side and Emscripten-vs-native
//! arithmetic in jsartoolkitNFT's C++ are possible, unisolated
//! contributors. See
//! `docs/design/issue-215-wasm-video-nft.md` §5.3.1.
//!
//! The JS AR2 pose and `error` are **one sample of a stochastic
//! process**: C's `ar2SelectTemplate` picks templates past the fourth
//! with `rand()` seeded by `srand(time(NULL))`, and the bridge keeps the
//! first success out of 10 `process()` calls. Rust's template selection
//! has been deterministic since #257. Tolerances are unchanged.
//!
//! It is the WASM counterpart of the native gate
//! `crates/core/tests/cross_stack_parity.rs` and deliberately reuses its
//! metric and tolerances:
//!
//! - **Tier-1**: the matched page id must equal the JS `first_match.id`.
//! - **Element-wise pose drift**: max |Δ| over the nine rotation elements
//!   must be ≤ [`POSE_ROT_TOL`] and over the three translation elements
//!   ≤ [`POSE_TRANS_TOL`] mm. See the native gate for the tolerance
//!   rationale; do not loosen them here independently.
//!
//! Unlike the native gate, a missing sidecar entry, a missing
//! `first_match` or a failed detection is a **failure**, not a skip: this
//! test has a single fixture and must never pass vacuously.
//!
//! What this gate covers that the native one does not: the WASM preprocessing
//! path (`rgba_to_gray` on an RGBA buffer, `scale_param_isotropic` camera
//! scaling) and wasm32 codegen of the whole KPM pipeline. It also needs no
//! C++ toolchain and runs on any host with `wasm-pack` + Node (CI: the
//! `wasm-test` job), whereas the native gate is Linux + `ffi-backend` only. The preprocessing differences between the two gates are
//! documented in `docs/design/issue-215-wasm-video-nft.md` §5.4.
//!
//! ## Running
//!
//! From `crates/wasm`:
//!
//! ```sh
//! wasm-pack test --node --release                       # scalar build (CI)
//! wasm-pack test --node --release -- --test cross_stack_parity -- --nocapture
//!                                                       # also print the diffs
//! RUSTFLAGS="-C target-feature=+simd128" \
//!   wasm-pack test --node --release -- --features simd  # SIMD build (manual)
//! ```
//!
//! `--release` matters: a debug wasm build of the KPM pipeline on a
//! 2000×1500 frame is very slow.
//!
//! ## Fixtures
//!
//! The three assets are baked in from `crates/core/examples/Data/` — the
//! same files the native gate reads and the jsartoolkitNFT bridge fed to
//! jsartoolkitNFT when it generated the sidecar — so the gate cannot drift
//! onto different inputs than the reference. (The browser demo's copies in
//! `crates/wasm/www/assets/` are not used here.) SHA-256 when this test was
//! added:
//!
//! - `camera_para.dat`  `dc0487240de94aafab0f6106c6d9faf79b70f22de0faf3281d341e33edd777ed`
//! - `pinball.fset3`    `fdd9b78552ee4a3c779e22ca5fa2235ec9da348fd75847260217823c12f02cf4`
//! - `pinball-demo.jpg` `dfd28d4142acf6eaf973956a799e8135f3a33a44b20e86bc265a87b38ceb82e9`
//!
//! If the sidecar is regenerated (`npm run regen` in the bridge directory),
//! this test picks up the new reference automatically via `include_str!`.

#![cfg(target_arch = "wasm32")]

use std::collections::BTreeMap;
use std::io::Cursor;

use serde::Deserialize;
use wasm_bindgen_test::*;
use webarkitlib_wasm::WasmKpmHandle;

/// Max |Δ| on any rotation element — same value as the native gate.
const POSE_ROT_TOL: f32 = 0.08;
/// Max |Δ| on any translation element, in millimetres — same value as the
/// native gate.
const POSE_TRANS_TOL: f32 = 10.0;

/// Fixture frame name as keyed in the sidecar's `per_frame` map.
const FRAME_NAME: &str = "pinball-demo.jpg";
/// Expected fixture dimensions (the bridge feeds jsartoolkitNFT 2000×1500).
const FRAME_W: i32 = 2000;
const FRAME_H: i32 = 1500;

// Read from the bridge's input directory (not `www/assets/`) so the gate and
// the sidecar always share one source of truth for the fixture bytes.
const CAMERA_PARA: &[u8] = include_bytes!("../../core/examples/Data/camera_para.dat");
const PINBALL_FSET3: &[u8] = include_bytes!("../../core/examples/Data/pinball.fset3");
const PINBALL_JPEG: &[u8] = include_bytes!("../../core/examples/Data/pinball-demo.jpg");
const JS_SIDECAR: &str = include_str!("../../../tools/jsartoolkitnft-bridge/expected-js.json");

// ─── Sidecar schema (subset read by both parity gates) ─────────────────────

#[derive(Deserialize)]
struct JsSidecar {
    per_frame: BTreeMap<String, JsFrameEntry>,
}

#[derive(Deserialize)]
struct JsFrameEntry {
    first_match: Option<JsFirstMatch>,
}

#[derive(Deserialize)]
struct JsFirstMatch {
    id: i32,
    /// 3×4 pose, flat row-major.
    pose: Vec<f32>,
}

/// Mirror of the object `WasmKpmHandle::detect` returns to JS.
#[derive(Deserialize)]
struct DetectResult {
    pose: Vec<f32>,
    page: i32,
    error: f32,
}

// ─── Helpers ───────────────────────────────────────────────────────────────

/// Decode the fixture JPEG into an RGBA buffer (alpha = 255), as a browser
/// canvas `ImageData` would hold it.
fn decode_fixture_rgba() -> (Vec<u8>, i32, i32) {
    let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(PINBALL_JPEG));
    let rgb = decoder.decode().expect("JPEG decode failed");
    let info = decoder.info().expect("no JPEG info after decode");
    assert_eq!(
        info.pixel_format,
        jpeg_decoder::PixelFormat::RGB24,
        "fixture must decode to RGB24"
    );
    let rgba: Vec<u8> = rgb
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|&[r, g, b]| [r, g, b, 255])
        .collect();
    (rgba, i32::from(info.width), i32::from(info.height))
}

/// Inflate a flat 12-element row-major pose into 3×4.
fn pose_from_flat(label: &str, flat: &[f32]) -> [[f32; 4]; 3] {
    assert_eq!(flat.len(), 12, "{label} pose: expected 12 elements");
    let mut out = [[0.0_f32; 4]; 3];
    for (r, row) in out.iter_mut().enumerate() {
        row.copy_from_slice(&flat[r * 4..r * 4 + 4]);
    }
    out
}

/// Element-wise `(max rotation |Δ|, max translation |Δ|)` between two 3×4
/// poses — the same metric as the native gate's `pose_diff`.
fn pose_diff(a: &[[f32; 4]; 3], b: &[[f32; 4]; 3]) -> (f32, f32) {
    let mut max_rot = 0.0_f32;
    let mut max_trans = 0.0_f32;
    for (ra, rb) in a.iter().zip(b) {
        for (c, (x, y)) in ra.iter().zip(rb).enumerate() {
            let d = (x - y).abs();
            if c < 3 {
                max_rot = max_rot.max(d);
            } else {
                max_trans = max_trans.max(d);
            }
        }
    }
    (max_rot, max_trans)
}

// ─── Test ──────────────────────────────────────────────────────────────────

#[wasm_bindgen_test]
fn wasm_pose_matches_jsartoolkitnft() {
    let sidecar: JsSidecar = serde_json::from_str(JS_SIDECAR).expect("parse expected-js.json");
    let js = sidecar
        .per_frame
        .get(FRAME_NAME)
        .unwrap_or_else(|| panic!("sidecar has no entry for {FRAME_NAME}"))
        .first_match
        .as_ref()
        .unwrap_or_else(|| panic!("sidecar entry for {FRAME_NAME} has no first_match"));
    let js_pose = pose_from_flat("JS", &js.pose);

    let (rgba, w, h) = decode_fixture_rgba();
    assert_eq!((w, h), (FRAME_W, FRAME_H), "fixture dimensions changed");

    let mut handle = WasmKpmHandle::new(CAMERA_PARA, w, h).expect("WasmKpmHandle::new");
    handle.load_ref_data(PINBALL_FSET3).expect("load_ref_data");
    let detected = handle.detect(&rgba).expect("detect");
    assert!(
        !detected.is_null(),
        "{FRAME_NAME}: WASM detect() found no marker (JS matched id {})",
        js.id
    );
    let wasm: DetectResult =
        serde_wasm_bindgen::from_value(detected).expect("deserialize detect() result");
    // `f32::max` ignores NaN, so a non-finite element would otherwise slip
    // through `pose_diff` and pass the gate vacuously.
    assert!(
        wasm.pose.iter().all(|v| v.is_finite()),
        "{FRAME_NAME}: WASM pose has non-finite elements: {:?}",
        wasm.pose
    );
    let wasm_pose = pose_from_flat("WASM", &wasm.pose);

    let (rot, trans) = pose_diff(&wasm_pose, &js_pose);
    let summary = format!(
        "{FRAME_NAME}: page WASM={} JS={}, WASM err={:.4}, \
         max rot diff={rot:.6} (tol {POSE_ROT_TOL}), \
         max trans diff={trans:.4} mm (tol {POSE_TRANS_TOL})",
        wasm.page, js.id, wasm.error
    );
    console_log!("{summary}");
    for (r, (wr, jr)) in wasm_pose.iter().zip(&js_pose).enumerate() {
        console_log!("  row {r}: WASM {wr:?}\n         JS   {jr:?}");
    }

    assert_eq!(wasm.page, js.id, "tier-1 matched id mismatch — {summary}");
    assert!(rot <= POSE_ROT_TOL, "rotation drift — {summary}");
    assert!(trans <= POSE_TRANS_TOL, "translation drift — {summary}");
}
