/*
 *  ar2_tracking_regression.rs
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

//! AR2 per-frame tracking regression gate (#251).
//!
//! First automated guard on the per-frame NFT tracking path. It reproduces
//! the `simple_nft` flow on `pinball-demo.jpg`: KPM detection, then
//! `set_init_trans`, then **one** `ar2_tracking` call on the same frame.
//!
//! # What is asserted, and why not more
//!
//! Before #251 the first call always returned `Err(-3)` ("fewer than 3
//! templates matched"):
//! - templates sampled a blur level that `convert_image_set` never fills;
//! - the `pos` bookkeeping that `ar2_select_template` reads was never written.
//!
//! This test pins the fix: the first frame must reach the ICP pose solve,
//! with at least 3 matched templates.
//!
//! The call still ends at the ICP error check (`Err(-4)`) for now. The
//! converged error is 4.8–9.9 (median 6.9 over 50 runs), against the
//! default `tracking_thresh` of 2.0, because:
//! - `icp_point_robust` is an unported stub, and C's 0.8/0.6/0.4/0.0
//!   inlier-probability ladder is shortened (#252);
//! - the AR2 parameter values differ from jsartoolkitNFT (#253).
//!
//! #253 turns this into a "succeeds on the FIRST call" assertion, with pose
//! parity against jsartoolkitNFT. Until then `Ok(())` and `Err(-4)` are
//! both accepted, so landing #252 does not need to flip this test.
//!
//! The match count is only a lower bound. Template selection past the
//! fourth template is random (as in C; see #257), so the count varies per
//! run: 7–8 measured over 50 runs.

use std::io::Cursor;
use std::path::Path;
use std::sync::Arc;

use webarkitlib_rs::ar2::{ar2_read_surface_set, ar2_tracking, AR2Handle};
use webarkitlib_rs::icp::{icp_create_handle, icp_delete_handle};
use webarkitlib_rs::kpm::ref_data_set::KPM_CHANGE_PAGE_NO_ALL_PAGES;
use webarkitlib_rs::kpm::types::KpmRefDataSet;
use webarkitlib_rs::kpm::{KpmHandle, RustFreakMatcher};
use webarkitlib_rs::types::{ARParam, ARParamLT, ARPixelFormat};

/// Load `pinball-demo.jpg` as BT.601 luma (same conversion as `simple_nft`).
fn load_luma(path: &Path) -> (Vec<u8>, i32, i32) {
    let bytes = std::fs::read(path).expect("read pinball-demo.jpg");
    let mut decoder = jpeg_decoder::Decoder::new(Cursor::new(&bytes));
    let pixels = decoder.decode().expect("JPEG decode");
    let info = decoder.info().expect("JPEG info");
    // rationale: mirrors simple_nft's BT.601 loop; the lint only exists on
    // Rust >= 1.98, hence the `unknown_lints` guard.
    #[allow(unknown_lints)]
    #[allow(clippy::chunks_exact_to_as_chunks)]
    let luma = pixels
        .chunks_exact(3)
        .map(|rgb| ((rgb[0] as u32 * 77 + rgb[1] as u32 * 150 + rgb[2] as u32 * 29) >> 8) as u8)
        .collect();
    (luma, info.width as i32, info.height as i32)
}

/// Number of templates matched in the last `ar2_tracking` call:
/// `prev_feature` holds them, terminated by `flag == -1`.
fn matched_templates(prev_feature: &[webarkitlib_rs::ar2::AR2TemplateCandidate]) -> usize {
    prev_feature.iter().take_while(|f| f.flag != -1).count()
}

#[test]
fn first_frame_reaches_icp_stage() {
    let data_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/Data");

    // Camera parameters, scaled to the frame size (arParamChangeSize).
    let param_bytes = std::fs::read(data_dir.join("camera_para.dat")).expect("camera_para.dat");
    let mut param = ARParam::load(Cursor::new(&param_bytes)).expect("parse camera_para.dat");
    let (luma, width, height) = load_luma(&data_dir.join("pinball-demo.jpg"));
    let sx = width as f64 / param.xsize as f64;
    let sy = height as f64 / param.ysize as f64;
    for col in 0..4 {
        param.mat[0][col] *= sx;
        param.mat[1][col] *= sy;
    }
    param.xsize = width;
    param.ysize = height;

    // KPM detection → initial pose.
    let mut ref_data = KpmRefDataSet::load(&data_dir.join("pinball.fset3")).expect("pinball.fset3");
    ref_data.change_page_no(KPM_CHANGE_PAGE_NO_ALL_PAGES, 0);
    let backend = RustFreakMatcher::new(width, height).expect("RustFreakMatcher");
    let mut kpm = KpmHandle::new(
        width,
        height,
        Some(Arc::new(ARParamLT::new_basic(param.clone()))),
        Box::new(backend),
    );
    kpm.set_ref_data_set(ref_data).expect("set_ref_data_set");
    kpm.kpm_matching(&luma).expect("kpm_matching");
    let (cam_pose, _page, _kpm_err) = kpm.get_pose().expect("KPM must detect pinball");
    let cam_pose = *cam_pose;

    // AR2 tracking on the same frame — the FIRST call after set_init_trans.
    let mut surface_set = ar2_read_surface_set(data_dir.join("pinball")).expect("surface set");
    surface_set.set_init_trans(&cam_pose);

    let mut ar2 = AR2Handle::new(width, height, ARPixelFormat::MONO);
    ar2.cparam_lt = Box::into_raw(Box::new(ARParamLT::new_basic(param.clone())));
    ar2.icp_handle = icp_create_handle(&param.mat).expect("icp_create_handle");

    let mut trans = cam_pose;
    let mut err = 0.0f32;
    let res = ar2_tracking(&mut ar2, &mut surface_set, &luma, &mut trans, &mut err);
    let matches = matched_templates(&surface_set.prev_feature);

    // AR2Handle has no Drop: release what we handed it.
    icp_delete_handle(&mut ar2.icp_handle).expect("icp_delete_handle");
    // `cparam_lt` came from Box::into_raw above and nothing else owns it.
    // SAFETY: the pointer is valid, unaliased, and freed exactly once here.
    unsafe { drop(Box::from_raw(ar2.cparam_lt)) };
    ar2.cparam_lt = std::ptr::null_mut();

    assert_ne!(
        res,
        Err(-3),
        "first frame must not fail template matching (got {matches} matches)"
    );
    assert!(
        matches >= 3,
        "first frame must match at least 3 templates, got {matches}"
    );
    assert!(
        matches!(res, Ok(()) | Err(-4)),
        "first frame must reach the ICP stage; got {res:?} (err = {err})"
    );
}
