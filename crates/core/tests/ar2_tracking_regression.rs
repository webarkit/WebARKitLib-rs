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
//! This test pins the fix: the first frame must reach the ICP pose solve.
//!
//! Template selection past the fourth template is random in C, seeded with
//! `srand(time(NULL))`. Since #257 the Rust port uses musl's `rand()` with
//! a per-handle seed (default 1), so this run is deterministic: with
//! `AR2Handle::new` defaults and seed 1 it matches **exactly 8** templates
//! and ends with `Err(-4)`, ICP error **7.0830126** (identical in debug and
//! release, with and without `--all-features`, on x86-64 Windows).
//!
//! The call still ends at the ICP error check (`Err(-4)`), against the
//! default `tracking_thresh` of 2.0, because:
//! - `icp_point_robust` is an unported stub, and C's 0.8/0.6/0.4/0.0
//!   inlier-probability ladder is shortened (#252);
//! - the AR2 parameter values differ from jsartoolkitNFT (#253).
//!
//! #253 turns this into a "succeeds on the FIRST call" assertion, with pose
//! parity against jsartoolkitNFT. Until then `Ok(())` and `Err(-4)` are
//! both accepted, so landing #252 does not need to flip this test; the
//! exact match count does not depend on ICP.
//!
//! `seed_sweep_measurement` (ignored) prints the numbers over seeds 1..=50
//! for both the Rust defaults and the jsartoolkitNFT parameter values.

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

/// AR2 parameter set used for a run.
#[derive(Clone, Copy, Debug)]
enum Params {
    /// `AR2Handle::new` defaults (6, 16/16, 10, 0.5, 2.0).
    RustDefaults,
    /// jsartoolkitNFT values (6, 6/6, 16, 0.5, 5.0), see #253.
    Jsartoolkit,
}

/// Camera parameters, frame and KPM initial pose: computed once, shared by
/// every tracking run.
struct Fixture {
    data_dir: std::path::PathBuf,
    param: ARParam,
    luma: Vec<u8>,
    width: i32,
    height: i32,
    cam_pose: [[f32; 4]; 3],
}

/// Outcome of one `ar2_tracking` call.
struct Run {
    res: Result<(), i32>,
    matches: usize,
    err: f32,
}

fn fixture() -> Fixture {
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

    Fixture {
        data_dir,
        param,
        luma,
        width,
        height,
        cam_pose,
    }
}

/// One `ar2_tracking` call on the fixture frame: the FIRST call after
/// `set_init_trans`, with template selection seeded by `seed`.
fn track_first_frame(fx: &Fixture, params: Params, seed: u32) -> Run {
    let mut surface_set = ar2_read_surface_set(fx.data_dir.join("pinball")).expect("surface set");
    surface_set.set_init_trans(&fx.cam_pose);

    let mut ar2 = AR2Handle::new(fx.width, fx.height, ARPixelFormat::MONO);
    if let Params::Jsartoolkit = params {
        ar2.search_size = 6;
        ar2.template_size1 = 6;
        ar2.template_size2 = 6;
        ar2.search_feature_num = 16;
        ar2.sim_thresh = 0.5;
        ar2.tracking_thresh = 5.0;
        // `new` prebuilds 16/16 templates; C builds them at the
        // configured size (#253).
        for t in &mut ar2.templ {
            t.xts1 = 6;
            t.xts2 = 6;
            t.yts1 = 6;
            t.yts2 = 6;
            t.xsize = 13;
            t.ysize = 13;
        }
    }
    ar2.set_select_seed(seed);
    ar2.cparam_lt = Box::into_raw(Box::new(ARParamLT::new_basic(fx.param.clone())));
    ar2.icp_handle = icp_create_handle(&fx.param.mat).expect("icp_create_handle");

    let mut trans = fx.cam_pose;
    let mut err = 0.0f32;
    let res = ar2_tracking(&mut ar2, &mut surface_set, &fx.luma, &mut trans, &mut err);
    let matches = matched_templates(&surface_set.prev_feature);

    // AR2Handle has no Drop: release what we handed it.
    icp_delete_handle(&mut ar2.icp_handle).expect("icp_delete_handle");
    // `cparam_lt` came from Box::into_raw above and nothing else owns it.
    // SAFETY: the pointer is valid, unaliased, and freed exactly once here.
    unsafe { drop(Box::from_raw(ar2.cparam_lt)) };
    ar2.cparam_lt = std::ptr::null_mut();

    Run { res, matches, err }
}

#[test]
fn first_frame_reaches_icp_stage() {
    let fx = fixture();
    let Run { res, matches, err } = track_first_frame(&fx, Params::RustDefaults, 1);
    eprintln!("seed 1, Rust defaults: {res:?}, {matches} matches, err {err}");

    assert_ne!(
        res,
        Err(-3),
        "first frame must not fail template matching (got {matches} matches)"
    );
    assert_eq!(
        matches, 8,
        "seed 1 must match exactly 8 templates (deterministic since #257)"
    );
    assert!(
        matches!(res, Ok(()) | Err(-4)),
        "first frame must reach the ICP stage; got {res:?} (err = {err})"
    );
}

/// Seed sweep behind the #257 numbers (and the #252/#253 baseline).
/// Run with:
/// `cargo test --release -p webarkitlib-rs --test ar2_tracking_regression -- --ignored --nocapture`
#[test]
#[ignore = "measurement, not a gate: prints the seed sweep"]
fn seed_sweep_measurement() {
    let fx = fixture();
    for params in [Params::RustDefaults, Params::Jsartoolkit] {
        let runs: Vec<(u32, Run)> = (1..=50)
            .map(|seed| (seed, track_first_frame(&fx, params, seed)))
            .collect();
        for (seed, r) in &runs {
            eprintln!(
                "{params:?} seed {seed:2}: {:?} matches {:2} err {:.4}",
                r.res, r.matches, r.err
            );
        }
        let ok = runs.iter().filter(|(_, r)| r.res.is_ok()).count();
        let mut m: Vec<usize> = runs.iter().map(|(_, r)| r.matches).collect();
        m.sort_unstable();
        let mut e: Vec<f32> = runs.iter().map(|(_, r)| r.err).collect();
        e.sort_by(f32::total_cmp);
        let median = (e[24] + e[25]) / 2.0;
        eprintln!(
            "{params:?} seeds 1..=50: {ok}/50 Ok, matches {}..={}, err min {:.4} median {:.4} max {:.4}",
            m[0], m[49], e[0], median, e[49]
        );
    }
}
