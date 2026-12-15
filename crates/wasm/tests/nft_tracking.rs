/*
 *  nft_tracking.rs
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

//! Headless wasm-bindgen tests for `WasmNFTHandle::track` input validation
//! and the `NFTTrackingResult.code` field (Qodo review of #256).
//!
//! Run with: `wasm-pack test --node` from `crates/wasm`.

#![cfg(target_arch = "wasm32")]

use wasm_bindgen::JsValue;
use wasm_bindgen_test::*;
use webarkitlib_wasm::WasmNFTHandle;

const CAMERA_PARA: &[u8] = include_bytes!("../www/assets/camera_para.dat");
const PINBALL_ISET: &[u8] = include_bytes!("../www/assets/pinball.iset");
const PINBALL_FSET: &[u8] = include_bytes!("../www/assets/pinball.fset");

const W: i32 = 64;
const H: i32 = 48;

/// Marker 500 mm in front of the camera, facing it.
const POSE: [f32; 12] = [
    1.0, 0.0, 0.0, -50.0, //
    0.0, -1.0, 0.0, 50.0, //
    0.0, 0.0, -1.0, 500.0,
];

fn loaded_handle() -> WasmNFTHandle {
    let mut nft = WasmNFTHandle::new(CAMERA_PARA, W, H).expect("WasmNFTHandle::new");
    nft.load_nft_marker(PINBALL_ISET, PINBALL_FSET)
        .expect("load_nft_marker");
    nft
}

fn field(result: &JsValue, name: &str) -> JsValue {
    js_sys::Reflect::get(result, &JsValue::from_str(name)).expect("result field")
}

fn code(result: &JsValue) -> i32 {
    field(result, "code").as_f64().expect("numeric code") as i32
}

fn black_frame() -> Vec<u8> {
    vec![0u8; (W * H * 4) as usize]
}

#[wasm_bindgen_test]
fn track_without_pose_reports_no_active_pose() {
    let mut nft = loaded_handle();
    let result = nft.track(&black_frame(), W, H).expect("track");
    assert_eq!(code(&result), -2);
    assert_eq!(field(&result, "found").as_bool(), Some(false));
}

#[wasm_bindgen_test]
fn track_rejects_frame_of_wrong_dimensions() {
    let mut nft = loaded_handle();
    nft.set_initial_pose(&POSE).expect("set_initial_pose");
    // Same byte count as a 64x48 frame, but declared 32x96.
    assert!(nft.track(&black_frame(), W / 2, H * 2).is_err());
}

#[wasm_bindgen_test]
fn track_rejects_rgba_buffer_of_wrong_length() {
    let mut nft = loaded_handle();
    nft.set_initial_pose(&POSE).expect("set_initial_pose");
    let short = vec![0u8; (W * H * 4 - 4) as usize];
    assert!(nft.track(&short, W, H).is_err());
}

#[wasm_bindgen_test]
fn failed_track_reports_stage_then_requires_new_pose() {
    let mut nft = loaded_handle();
    nft.set_initial_pose(&POSE).expect("set_initial_pose");

    // A black frame cannot match any template.
    let first = nft.track(&black_frame(), W, H).expect("track");
    assert_eq!(field(&first, "found").as_bool(), Some(false));
    assert_eq!(code(&first), -3, "too few matches, no fit attempted");

    // ar2_tracking reset cont_num: the tracker is not run again.
    let second = nft.track(&black_frame(), W, H).expect("track");
    assert_eq!(code(&second), -2);
}
