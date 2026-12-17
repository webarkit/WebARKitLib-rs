/*
 *  ar2.rs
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

//! AR2 Robust Tracking Module
//! Ported and idiomatic Rust implementation of ARToolKit's AR2 NFT tracking logic.
//!
//! Focus: 2D region tracking and feature matching for robust pose estimation.

use crate::ar2::select_rng::{random_pick_index, AR2SelectRng};
use crate::ar2::surface::AR2SurfaceSet;
use crate::icp::ICPHandleT;
use crate::types::{ARParamLT, ARPixelFormat, ARdouble};
use crate::{arlog_d, arlog_e};

/// Tracking mode: full 6-DoF pose estimation.
pub const AR2_TRACKING_6DOF: i32 = 1;
/// Tracking mode: homography (planar) estimation only.
pub const AR2_TRACKING_HOMOGRAPHY: i32 = 2;

/// Maximum number of features searched per frame.
pub const AR2_SEARCH_FEATURE_MAX: usize = 500;
/// Maximum number of template candidates considered per frame.
pub const AR2_TRACKING_CANDIDATE_MAX: usize = 1000;
/// Maximum number of trackable surfaces per marker.
pub const AR2_TRACKING_SURFACE_MAX: usize = 10;
/// Maximum worker threads for tracking.
pub const AR2_THREAD_MAX: usize = 8; // Adjust as needed for Rust safety/concurrency
/// Maximum number of pre-blurred image levels retained.
pub const AR2_BLUR_IMAGE_MAX: usize = 5;
/// Template sampling stride in screen pixels (C `AR2_TEMP_SCALE`).
pub const AR2_TEMP_SCALE: i32 = 2;
/// Minimum per-pixel standard deviation a template must have to be tracked
/// (C `AR2_DEFAULT_TRACKING_SD_THRESH`).
pub const AR2_DEFAULT_TRACKING_SD_THRESH: f32 = 5.0;
/// [`ar2_tracking`] error: the frame buffer holds fewer than
/// `xsize * ysize` bytes (Rust-only; C trusts the caller's buffer).
pub const AR2_TRACKING_ERR_FRAME_TOO_SMALL: i32 = -6;
/// Sentinel value marking an out-of-bounds / invalid template pixel.
pub const AR2_TEMPLATE_NULL_PIXEL: u16 = 0xFFFF;

/// A candidate feature template selected for tracking in the current frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AR2TemplateCandidate {
    /// Index of the surface this candidate belongs to.
    pub snum: i32,
    /// Pyramid level (resolution) at which it was selected.
    pub level: i32,
    /// Index of the feature within its feature-point list.
    pub num: i32,
    /// State flag: `-1` end of list, `0` valid, `1` selected.
    pub flag: i32,
    /// Screen x coordinate (pixels).
    pub sx: f32,
    /// Screen y coordinate (pixels).
    pub sy: f32,
}

impl Default for AR2TemplateCandidate {
    fn default() -> Self {
        Self {
            snum: 0,
            level: 0,
            num: 0,
            flag: -1,
            sx: 0.0,
            sy: 0.0,
        }
    }
}

/// One resolution level of an NFT image pyramid, with pre-blurred variants.
#[derive(Debug, Default, Clone)]
pub struct AR2Image {
    /// Grayscale copies of the image, one per blur level. Level 0 is the
    /// unblurred image and is the only level tracking reads (C build with
    /// `AR2_CAPABLE_ADAPTIVE_TEMPLATE == 0`); higher levels may be `None`.
    pub img_bw_blur: Vec<Option<Vec<u8>>>,
    /// Image width in pixels.
    pub xsize: i32,
    /// Image height in pixels.
    pub ysize: i32,
    /// Resolution of this level in dots per inch.
    pub dpi: f32,
}

/// A multi-resolution image pyramid (the parsed `.iset`).
#[derive(Debug, Default, Clone)]
pub struct AR2ImageSet {
    /// Levels from highest to lowest resolution.
    pub scale: Vec<AR2Image>,
}

/// A single tracking feature: its pixel position, marker-space position, and
/// self-similarity score.
#[derive(Debug, Default, Clone)]
pub struct AR2FeatureCoord {
    /// Feature x position in image pixels.
    pub x: i32,
    /// Feature y position in image pixels.
    pub y: i32,
    /// Feature x position in marker coordinates (millimetres).
    pub mx: f32,
    /// Feature y position in marker coordinates (millimetres).
    pub my: f32,
    /// Maximum self-similarity of the feature template (lower = more distinctive).
    pub max_sim: f32,
}

/// The features detected at one pyramid scale, with the DPI range they cover.
#[derive(Debug, Default, Clone)]
pub struct AR2FeaturePoints {
    /// Feature coordinates at this scale.
    pub coord: Vec<AR2FeatureCoord>,
    /// Pyramid scale index.
    pub scale: i32,
    /// Upper DPI bound this scale is valid for.
    pub maxdpi: f32,
    /// Lower DPI bound this scale is valid for.
    pub mindpi: f32,
}

/// The full tracking feature set (the parsed `.fset`), one entry per scale.
#[derive(Debug, Default, Clone)]
pub struct AR2FeatureSet {
    /// Feature points grouped by scale.
    pub list: Vec<AR2FeaturePoints>,
}

/// A zero-mean template patch used for normalized-cross-correlation matching.
#[derive(Debug, Default, Clone)]
pub struct AR2Template {
    /// Left extent of the patch from its centre (pixels).
    pub xts1: i32,
    /// Right extent of the patch from its centre (pixels).
    pub xts2: i32,
    /// Top extent of the patch from its centre (pixels).
    pub yts1: i32,
    /// Bottom extent of the patch from its centre (pixels).
    pub yts2: i32,
    /// Patch width in pixels.
    pub xsize: i32,
    /// Patch height in pixels.
    pub ysize: i32,
    /// Zero-mean pixel values (`AR2_TEMPLATE_NULL_PIXEL` marks invalid pixels).
    pub img1: Vec<u16>,
    /// Precomputed vector length (√Σv²) for correlation normalization.
    pub vlen: i32,
    /// Sum of pixel values.
    pub sum: i32,
    /// Number of valid (non-null) pixels in the patch.
    pub valid_num: usize,
}

/// The AR2 tracking handle: configuration plus per-frame working buffers for
/// template-matching pose refinement.
pub struct AR2Handle {
    /// Tracking mode ([`AR2_TRACKING_6DOF`] or [`AR2_TRACKING_HOMOGRAPHY`]).
    pub tracking_mode: i32,
    /// Frame width in pixels.
    pub xsize: i32,
    /// Frame height in pixels.
    pub ysize: i32,
    /// Camera parameter lookup table (raw pointer, C-API compatible).
    pub cparam_lt: *mut ARParamLT,
    /// ICP handle used for the 6-DoF pose solve.
    pub icp_handle: *mut ICPHandleT,
    /// Pixel format of incoming frames.
    pub pix_format: ARPixelFormat,

    /// Blur method selector.
    pub blur_method: i32,
    /// Blur level for adaptive templates. **Unused in this build:** like C
    /// compiled with `AR2_CAPABLE_ADAPTIVE_TEMPLATE == 0`, templates are
    /// always sampled from the unblurred image (#251). Kept for API
    /// compatibility.
    pub blur_level: i32,
    /// Half-size of the search window (pixels).
    pub search_size: i32,
    /// Inner template half-size (pixels).
    pub template_size1: i32,
    /// Outer template half-size (pixels).
    pub template_size2: i32,
    /// Number of features to search per frame.
    pub search_feature_num: i32,
    /// Similarity threshold for accepting a template match.
    pub sim_thresh: f32,
    /// Overall tracking-confidence threshold.
    pub tracking_thresh: f32,

    /// Current-frame per-surface pose estimates (3×4).
    pub wtrans1: Vec<[[f32; 4]; 3]>,
    /// One-frame-ago per-surface poses.
    pub wtrans2: Vec<[[f32; 4]; 3]>,
    /// Two-frames-ago per-surface poses.
    pub wtrans3: Vec<[[f32; 4]; 3]>,

    /// Scratch screen positions.
    pub pos: Vec<[f32; 2]>,
    /// Matched 2D screen positions for the pose solve.
    pub pos2d: Vec<[f32; 2]>,
    /// Corresponding 3D marker positions for the pose solve.
    pub pos3d: Vec<[f32; 3]>,

    /// Primary candidate feature list.
    pub candidate: Vec<AR2TemplateCandidate>,
    /// Secondary candidate feature list.
    pub candidate2: Vec<AR2TemplateCandidate>,
    /// Features actually used in this frame's solve.
    pub used_feature: Vec<AR2TemplateCandidate>,

    /// Cached templates for sequential (frame-to-frame) tracking.
    pub templ: Vec<AR2Template>,
    /// Working match-filtered image buffer.
    pub mf_image: Vec<u8>,

    /// Number of worker threads in use.
    pub thread_num: i32,

    /// Random source for template selection past the fourth template
    /// (default seed 1). Deterministic and per handle, unlike C's
    /// time-seeded process-wide `rand()`; see [`crate::ar2::select_rng`].
    pub select_rng: AR2SelectRng,
}

impl AR2Handle {
    /// Create a new AR2 tracking handle for a frame of the given size and pixel format.
    pub fn new(xsize: i32, ysize: i32, pix_format: ARPixelFormat) -> Self {
        Self {
            tracking_mode: AR2_TRACKING_6DOF,
            xsize,
            ysize,
            cparam_lt: std::ptr::null_mut(),
            icp_handle: std::ptr::null_mut(),
            pix_format,
            blur_method: 0,
            blur_level: 1,
            search_size: 6,
            template_size1: 16,
            template_size2: 16,
            search_feature_num: 10,
            sim_thresh: 0.5,
            tracking_thresh: 2.0,

            wtrans1: vec![[[0.0; 4]; 3]; AR2_TRACKING_SURFACE_MAX],
            wtrans2: vec![[[0.0; 4]; 3]; AR2_TRACKING_SURFACE_MAX],
            wtrans3: vec![[[0.0; 4]; 3]; AR2_TRACKING_SURFACE_MAX],

            pos: vec![[0.0; 2]; AR2_SEARCH_FEATURE_MAX + AR2_THREAD_MAX],
            pos2d: vec![[0.0; 2]; AR2_SEARCH_FEATURE_MAX],
            pos3d: vec![[0.0; 3]; AR2_SEARCH_FEATURE_MAX],

            candidate: vec![AR2TemplateCandidate::default(); AR2_TRACKING_CANDIDATE_MAX + 1],
            candidate2: vec![AR2TemplateCandidate::default(); AR2_TRACKING_CANDIDATE_MAX + 1],
            used_feature: vec![AR2TemplateCandidate::default(); AR2_SEARCH_FEATURE_MAX],

            templ: vec![
                AR2Template {
                    xts1: 16,
                    xts2: 16,
                    yts1: 16,
                    yts2: 16,
                    xsize: 33,
                    ysize: 33,
                    ..Default::default()
                };
                AR2_THREAD_MAX
            ],
            mf_image: vec![0; (xsize * ysize) as usize],

            thread_num: 1,

            select_rng: AR2SelectRng::default(),
        }
    }

    /// Set the seed of the template-selection random source. The next
    /// random pick restarts the sequence from `seed`.
    ///
    /// C equivalent: `srand(seed)` before `ar2Tracking` (C itself reseeds
    /// with `srand(time(NULL))`).
    pub fn set_select_seed(&mut self, seed: u32) {
        self.select_rng.set_seed(seed);
    }
}

/// Project a marker-space coordinate to screen (image) coordinates using a 6-DoF pose.
pub fn marker_coord_to_screen_coord(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    mx: f32,
    my: f32,
) -> Result<(f32, f32), &'static str> {
    let (ix, iy) = if let Some(lt) = cparam_lt {
        let mut wtrans = [[0.0f32; 4]; 3];
        crate::math::mat_mul_dff(&lt.param.mat, trans, &mut wtrans);

        let hx = wtrans[0][0] * mx + wtrans[0][1] * my + wtrans[0][3];
        let hy = wtrans[1][0] * mx + wtrans[1][1] * my + wtrans[1][3];
        let h = wtrans[2][0] * mx + wtrans[2][1] * my + wtrans[2][3];
        (hx / h, hy / h)
    } else {
        let hx = trans[0][0] * mx + trans[0][1] * my + trans[0][3];
        let hy = trans[1][0] * mx + trans[1][1] * my + trans[1][3];
        let h = trans[2][0] * mx + trans[2][1] * my + trans[2][3];
        return Ok((hx / h, hy / h));
    };

    if let Some(lt) = cparam_lt {
        let (sx, sy) = lt.param_ltf.ideal2observ(ix, iy)?;
        Ok((sx, sy))
    } else {
        Ok((ix, iy))
    }
}

/// Project a marker-space coordinate to screen coordinates using a homography.
pub fn marker_coord_to_screen_coord2(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    mx: f32,
    my: f32,
) -> Result<(f32, f32), &'static str> {
    let (sx, sy) = marker_coord_to_screen_coord(cparam_lt, trans, mx, my)?;

    if let Some(lt) = cparam_lt {
        let (ix1, iy1) = lt.param_ltf.observ2ideal(sx, sy)?;
        // Original C code does it for verification but we might just return it
        // if( (ix-ix1)*(ix-ix1) + (iy-iy1)*(iy-iy1) > 1.0F ) return -1;
        // In Rust we trust the LT for now or re-project?
        // Let's stick to the C logic if ix, iy are needed
        let (ix, iy) = {
            let mut wtrans = [[0.0f32; 4]; 3];
            crate::math::mat_mul_dff(&lt.param.mat, trans, &mut wtrans);
            let hx = wtrans[0][0] * mx + wtrans[0][1] * my + wtrans[0][3];
            let hy = wtrans[1][0] * mx + wtrans[1][1] * my + wtrans[1][3];
            let h = wtrans[2][0] * mx + wtrans[2][1] * my + wtrans[2][3];
            (hx / h, hy / h)
        };
        if (ix - ix1).powi(2) + (iy - iy1).powi(2) > 1.0 {
            return Err("Reprojection error too high");
        }
    }

    Ok((sx, sy))
}

/// Back-project a screen coordinate onto the marker plane using a pose.
pub fn ar2_screen_coord_2_marker_coord(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    sx: f32,
    sy: f32,
) -> Result<(f32, f32), &'static str> {
    if let Some(lt) = cparam_lt {
        let (ix, iy) = lt.param_ltf.observ2ideal(sx, sy)?;
        let mut wtrans = [[0.0f32; 4]; 3];
        crate::math::mat_mul_dff(&lt.param.mat, trans, &mut wtrans);

        let c11 = wtrans[2][0] * ix - wtrans[0][0];
        let c12 = wtrans[2][1] * ix - wtrans[0][1];
        let c21 = wtrans[2][0] * iy - wtrans[1][0];
        let c22 = wtrans[2][1] * iy - wtrans[1][1];
        let b1 = wtrans[0][3] - wtrans[2][3] * ix;
        let b2 = wtrans[1][3] - wtrans[2][3] * iy;

        let m = c11 * c22 - c12 * c21;
        if m.abs() < 1e-10 {
            return Err("Singular matrix in coord conversion");
        }

        let mx = (b1 * c22 - b2 * c12) / m;
        let my = (c11 * b2 - c21 * b1) / m;
        Ok((mx, my))
    } else {
        let c11 = trans[2][0] * sx - trans[0][0];
        let c12 = trans[2][1] * sx - trans[0][1];
        let c21 = trans[2][0] * sy - trans[1][0];
        let c22 = trans[2][1] * sy - trans[1][1];
        let b1 = trans[0][3] - trans[2][3] * sx;
        let b2 = trans[1][3] - trans[2][3] * sy;

        let m = c11 * c22 - c12 * c21;
        if m.abs() < 1e-10 {
            return Err("Singular matrix in coord conversion");
        }

        let mx = (b1 * c22 - b2 * c12) / m;
        let my = (c11 * b2 - c21 * b1) / m;
        Ok((mx, my))
    }
}

/// Map a marker coordinate to distorted image pixel coordinates.
pub fn ar2_marker_coord_2_image_coord(
    _xsize: i32,
    ysize: i32,
    dpi: f32,
    mx: f32,
    my: f32,
) -> (f32, f32) {
    let iix = mx * dpi / 25.4;
    let iiy = (ysize as f32) - my * dpi / 25.4;
    (iix, iiy)
}

/// Sample the grayscale marker image at the screen location `(sx, sy)`.
///
/// C equivalent: `ar2GetImageValue` as built with
/// `AR2_CAPABLE_ADAPTIVE_TEMPLATE == 0`. That build reads the unblurred
/// `imgBW` and has no blur levels, so `_blur_level` is accepted only to keep
/// the public signature and is ignored. The unblurred image is level 0 of
/// `img_bw_blur`, the only level `convert_image_set` fills (#251).
pub fn ar2_get_image_value(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    image: &AR2Image,
    sx: f32,
    sy: f32,
    _blur_level: i32,
) -> Result<u8, &'static str> {
    let (mx, my) = ar2_screen_coord_2_marker_coord(cparam_lt, trans, sx, sy)?;
    let (iix, iiy) = ar2_marker_coord_2_image_coord(image.xsize, image.ysize, image.dpi, mx, my);

    let ix = (iix + 0.5) as i32;
    let iy = (iiy + 0.5) as i32;

    if ix < 0 || ix >= image.xsize || iy < 0 || iy >= image.ysize {
        return Err("Coord out of image bounds");
    }

    match image.img_bw_blur.first() {
        Some(Some(img_bw)) => Ok(img_bw[(iy * image.xsize + ix) as usize]),
        _ => {
            // Trace level: loop callers (`ar2_set_template_sub`) check for
            // level 0 once up front and log the misconfiguration there.
            arlog_d!("ar2_get_image_value: image has no unblurred (level 0) data");
            Err("Unblurred image not available")
        }
    }
}

/// Build a template patch around a feature for correlation matching.
///
/// C equivalent: `ar2SetTemplateSub`. `blur_level` is unused in this build
/// (adaptive templates off, see [`ar2_get_image_value`]).
pub fn ar2_set_template_sub(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    image_set: &AR2ImageSet,
    feature_points: &AR2FeaturePoints,
    num: usize,
    blur_level: i32,
    templ: &mut AR2Template,
) -> Result<(), &'static str> {
    let mx = feature_points.coord[num].mx;
    let my = feature_points.coord[num].my;

    let (sx, sy) = marker_coord_to_screen_coord(cparam_lt, trans, mx, my)?;
    let ix = (sx + 0.5) as i32;
    let iy = (sy + 0.5) as i32;

    let mut sum: i64 = 0;
    let mut sum2: i64 = 0;
    let mut k = 0;

    templ.img1.clear();

    let image = &image_set.scale[feature_points.scale as usize];
    // Check once, before sampling: the per-pixel sampler would otherwise fail
    // (and log) for every one of the template's pixels.
    if !matches!(image.img_bw_blur.first(), Some(Some(_))) {
        arlog_e!(
            "ar2_set_template_sub: image scale {} has no unblurred (level 0) data",
            feature_points.scale
        );
        return Err("Unblurred image not available");
    }

    for j in -templ.yts1..=templ.yts2 {
        let iy2 = iy + j * AR2_TEMP_SCALE;
        for i in -templ.xts1..=templ.xts2 {
            let ix2 = ix + i * AR2_TEMP_SCALE;

            let res = if let Some(lt) = cparam_lt {
                match lt.param_ltf.observ2ideal(ix2 as f32, iy2 as f32) {
                    Ok((isx, isy)) => {
                        ar2_get_image_value(cparam_lt, trans, image, isx, isy, blur_level)
                    }
                    Err(_) => Err("Ideal error"),
                }
            } else {
                ar2_get_image_value(cparam_lt, trans, image, ix2 as f32, iy2 as f32, blur_level)
            };

            match res {
                Ok(pixel) => {
                    templ.img1.push(pixel as u16);
                    sum += pixel as i64;
                    sum2 += (pixel as i64) * (pixel as i64);
                    k += 1;
                }
                Err(_) => {
                    templ.img1.push(AR2_TEMPLATE_NULL_PIXEL);
                }
            }
        }
    }

    if k == 0 {
        return Err("No valid pixels in template");
    }

    // C: template.c `ar2SetTemplateSub`, `vlen = sum2 - sum*sum/k`, in i64
    // (#255): `sum * sum` overflows i32 for 11/11 and 16/16 templates
    // (a 33x33 patch sums to ~2.8e5) but not for jsartoolkitNFT's 6/6,
    // where this is bit-identical to C. `sum` itself always fits in i32.
    let vlen = (sum2 - sum * sum / k as i64) as f32;
    templ.vlen = vlen.sqrt() as i32;
    templ.sum = sum as i32;
    templ.valid_num = k;

    Ok(())
}

/// Return the effective tracking resolution (DPI) for the current 6-DoF pose.
pub fn get_resolution(
    cparam_lt: Option<&ARParamLT>,
    trans: &[[f32; 4]; 3],
    pos: [f32; 2],
) -> Result<[f32; 2], &'static str> {
    let cparam = cparam_lt.map(|lt| &lt.param);
    get_resolution2(cparam, trans, pos)
}

/// Return the effective tracking resolution (DPI) for a homography pose.
pub fn get_resolution2(
    cparam: Option<&crate::types::ARParam>,
    trans: &[[f32; 4]; 3],
    pos: [f32; 2],
) -> Result<[f32; 2], &'static str> {
    let mut mat = [[0.0f32; 4]; 3];
    let (x0, y0, x1, y1, x2, y2);

    if let Some(cp) = cparam {
        crate::math::mat_mul_dff(&cp.mat, trans, &mut mat);

        let project = |px, py| {
            let hx = mat[0][0] * px + mat[0][1] * py + mat[0][3];
            let hy = mat[1][0] * px + mat[1][1] * py + mat[1][3];
            let h = mat[2][0] * px + mat[2][1] * py + mat[2][3];
            (hx / h, hy / h)
        };

        let (p0x, p0y) = project(pos[0], pos[1]);
        x0 = p0x;
        y0 = p0y;
        let (p1x, p1y) = project(pos[0] + 10.0, pos[1]);
        x1 = p1x;
        y1 = p1y;
        let (p2x, p2y) = project(pos[0], pos[1] + 10.0);
        x2 = p2x;
        y2 = p2y;
    } else {
        let project = |px, py| {
            let hx = trans[0][0] * px + trans[0][1] * py + trans[0][3];
            let hy = trans[1][0] * px + trans[1][1] * py + trans[1][3];
            let h = trans[2][0] * px + trans[2][1] * py + trans[2][3];
            (hx / h, hy / h)
        };

        let (p0x, p0y) = project(pos[0], pos[1]);
        x0 = p0x;
        y0 = p0y;
        let (p1x, p1y) = project(pos[0] + 10.0, pos[1]);
        x1 = p1x;
        y1 = p1y;
        let (p2x, p2y) = project(pos[0], pos[1] + 10.0);
        x2 = p2x;
        y2 = p2y;
    }

    let d1 = (x1 - x0).powi(2) + (y1 - y0).powi(2);
    let d2 = (x2 - x0).powi(2) + (y2 - y0).powi(2);

    let mut dpi = [0.0; 2];
    if d1 < d2 {
        dpi[0] = d2.sqrt() * 2.54;
        dpi[1] = d1.sqrt() * 2.54;
    } else {
        dpi[0] = d1.sqrt() * 2.54;
        dpi[1] = d2.sqrt() * 2.54;
    }

    Ok(dpi)
}

/// Select the feature points currently visible under the given 6-DoF pose.
pub fn extract_visible_features(
    cparam_lt: &ARParamLT,
    wtrans1: &[[[f32; 4]; 3]],
    surface_set: &AR2SurfaceSet,
    candidate: &mut [AR2TemplateCandidate],
    candidate2: &mut [AR2TemplateCandidate],
) -> Result<(), &'static str> {
    let xsize = cparam_lt.param.xsize;
    let ysize = cparam_lt.param.ysize;

    let mut l = 0;
    let mut l2 = 0;

    for (i, surface) in surface_set.surface.iter().enumerate() {
        let feature_set = match &surface.feature_set {
            Some(fs) => fs,
            None => continue,
        };

        let trans2 = &wtrans1[i];

        for (j, feature_points) in feature_set.list.iter().enumerate() {
            for (k, coord) in feature_points.coord.iter().enumerate() {
                let (sx, sy) = match marker_coord_to_screen_coord2(
                    Some(cparam_lt),
                    trans2,
                    coord.mx,
                    coord.my,
                ) {
                    Ok(res) => res,
                    Err(_) => continue,
                };

                if sx < 0.0 || sx >= xsize as f32 || sy < 0.0 || sy >= ysize as f32 {
                    continue;
                }

                // Normal vector check (backface culling)
                let vdir0 = trans2[0][0] * coord.mx + trans2[0][1] * coord.my + trans2[0][3];
                let vdir1 = trans2[1][0] * coord.mx + trans2[1][1] * coord.my + trans2[1][3];
                let vdir2 = trans2[2][0] * coord.mx + trans2[2][1] * coord.my + trans2[2][3];
                let vlen = (vdir0 * vdir0 + vdir1 * vdir1 + vdir2 * vdir2).sqrt();
                let vd0 = vdir0 / vlen;
                let vd1 = vdir1 / vlen;
                let vd2 = vdir2 / vlen;

                if vd0 * trans2[0][2] + vd1 * trans2[1][2] + vd2 * trans2[2][2] > -0.1 {
                    continue;
                }

                let w = get_resolution(Some(cparam_lt), trans2, [coord.mx, coord.my])?;

                if w[1] <= feature_points.maxdpi && w[1] >= feature_points.mindpi {
                    if l >= AR2_TRACKING_CANDIDATE_MAX {
                        arlog_e!(
                            "### Feature candidates for tracking are overflow (max={}).",
                            AR2_TRACKING_CANDIDATE_MAX
                        );
                        candidate[l].flag = -1;
                        return Err("Feature candidates overflow");
                    }
                    candidate[l] = AR2TemplateCandidate {
                        snum: i as i32,
                        level: j as i32,
                        num: k as i32,
                        sx,
                        sy,
                        flag: 0,
                    };
                    l += 1;
                } else if w[1] <= feature_points.maxdpi * 2.0
                    && w[1] >= feature_points.mindpi / 2.0
                    && l2 < AR2_TRACKING_CANDIDATE_MAX
                {
                    candidate2[l2] = AR2TemplateCandidate {
                        snum: i as i32,
                        level: j as i32,
                        num: k as i32,
                        sx,
                        sy,
                        flag: 0,
                    };
                    l2 += 1;
                }
            }
        }
    }
    candidate[l].flag = -1;
    candidate2[l2].flag = -1;

    Ok(())
}

/// Select the feature points currently visible under a homography pose.
pub fn extract_visible_features_homography(
    xsize: i32,
    ysize: i32,
    wtrans1: &[[[f32; 4]; 3]],
    surface_set: &AR2SurfaceSet,
    candidate: &mut [AR2TemplateCandidate],
    candidate2: &mut [AR2TemplateCandidate],
) -> Result<(), &'static str> {
    let mut l = 0;
    let mut l2 = 0;

    for (i, surface) in surface_set.surface.iter().enumerate() {
        let feature_set = match &surface.feature_set {
            Some(fs) => fs,
            None => continue,
        };

        let trans2 = &wtrans1[i];

        for (j, feature_points) in feature_set.list.iter().enumerate() {
            for (k, coord) in feature_points.coord.iter().enumerate() {
                let (sx, sy) = match marker_coord_to_screen_coord2(None, trans2, coord.mx, coord.my)
                {
                    Ok(res) => res,
                    Err(_) => continue,
                };

                if sx < 0.0 || sx >= xsize as f32 || sy < 0.0 || sy >= ysize as f32 {
                    continue;
                }

                let w = get_resolution(None, trans2, [coord.mx, coord.my])?;

                if w[1] <= feature_points.maxdpi && w[1] >= feature_points.mindpi {
                    if l >= AR2_TRACKING_CANDIDATE_MAX {
                        arlog_e!(
                            "### Feature candidates for tracking are overflow (max={}).",
                            AR2_TRACKING_CANDIDATE_MAX
                        );
                        candidate[l].flag = -1;
                        return Err("Feature candidates overflow");
                    }
                    candidate[l] = AR2TemplateCandidate {
                        snum: i as i32,
                        level: j as i32,
                        num: k as i32,
                        sx,
                        sy,
                        flag: 0,
                    };
                    l += 1;
                } else if w[1] <= feature_points.maxdpi * 2.0
                    && w[1] >= feature_points.mindpi / 2.0
                    && l2 < AR2_TRACKING_CANDIDATE_MAX
                {
                    candidate2[l2] = AR2TemplateCandidate {
                        snum: i as i32,
                        level: j as i32,
                        num: k as i32,
                        sx,
                        sy,
                        flag: 0,
                    };
                    l2 += 1;
                }
            }
        }
    }
    candidate[l].flag = -1;
    candidate2[l2].flag = -1;

    Ok(())
}

/// Choose the best template candidates to track in the current frame.
pub fn ar2_select_template(
    candidate: &mut [AR2TemplateCandidate],
    prev_feature: &mut [AR2TemplateCandidate],
    num: i32,
    pos: &mut [[f32; 2]; 4],
    xsize: i32,
    ysize: i32,
    rng: &mut AR2SelectRng,
) -> i32 {
    if num < 0 {
        return -1;
    }

    if num == 0 {
        let mut dmax = 0.0;
        let mut j = -1;
        for (i, cand) in candidate.iter().enumerate() {
            if cand.flag == -1 {
                break;
            }
            if cand.flag != 0 {
                continue;
            }
            if cand.sx < (xsize / 8) as f32
                || cand.sx > (xsize * 7 / 8) as f32
                || cand.sy < (ysize / 8) as f32
                || cand.sy > (ysize * 7 / 8) as f32
            {
                continue;
            }

            let d = (cand.sx - (xsize / 2) as f32).powi(2) + (cand.sy - (ysize / 2) as f32).powi(2);
            if d > dmax {
                dmax = d;
                j = i as i32;
            }
        }

        if j != -1 {
            candidate[j as usize].flag = 1;
        }
        j
    } else if num == 1 {
        let mut dmax = 0.0;
        let mut j = -1;
        for (i, cand) in candidate.iter().enumerate() {
            if cand.flag == -1 {
                break;
            }
            if cand.flag != 0 {
                continue;
            }
            if cand.sx < (xsize / 8) as f32
                || cand.sx > (xsize * 7 / 8) as f32
                || cand.sy < (ysize / 8) as f32
                || cand.sy > (ysize * 7 / 8) as f32
            {
                continue;
            }

            let d = (cand.sx - pos[0][0]).powi(2) + (cand.sy - pos[0][1]).powi(2);
            if d > dmax {
                dmax = d;
                j = i as i32;
            }
        }

        if j != -1 {
            candidate[j as usize].flag = 1;
        }
        j
    } else if num == 2 {
        let mut dmax = 0.0;
        let mut j = -1;
        for (i, cand) in candidate.iter().enumerate() {
            if cand.flag == -1 {
                break;
            }
            if cand.flag != 0 {
                continue;
            }
            if cand.sx < (xsize / 8) as f32
                || cand.sx > (xsize * 7 / 8) as f32
                || cand.sy < (ysize / 8) as f32
                || cand.sy > (ysize * 7 / 8) as f32
            {
                continue;
            }

            let d = (cand.sx - pos[0][0]) * (pos[1][1] - pos[0][1])
                - (cand.sy - pos[0][1]) * (pos[1][0] - pos[0][0]);
            let d_sq = d * d;
            if d_sq > dmax {
                dmax = d_sq;
                j = i as i32;
            }
        }

        if j != -1 {
            candidate[j as usize].flag = 1;
        }
        j
    } else if num == 3 {
        let (mut p2sinf, mut p2cosf) = (0.0, 0.0);
        let (mut p3sinf, mut p3cosf) = (0.0, 0.0);
        let (mut p4sinf, mut p4cosf) = (0.0, 0.0);

        if get_vector_angle(pos[0], pos[1], &mut p2sinf, &mut p2cosf).is_err() {
            return -1;
        }
        if get_vector_angle(pos[0], pos[2], &mut p3sinf, &mut p3cosf).is_err() {
            return -1;
        }

        let mut j = -1;
        let mut smax = 0.0;
        for (i, cand) in candidate.iter().enumerate() {
            if cand.flag == -1 {
                break;
            }
            if cand.flag != 0 {
                continue;
            }
            if cand.sx < (xsize / 8) as f32
                || cand.sx > (xsize * 7 / 8) as f32
                || cand.sy < (ysize / 8) as f32
                || cand.sy > (ysize * 7 / 8) as f32
            {
                continue;
            }

            pos[3][0] = cand.sx;
            pos[3][1] = cand.sy;
            if get_vector_angle(pos[0], pos[3], &mut p4sinf, &mut p4cosf).is_err() {
                continue;
            }

            let q1: usize;
            let r1: usize;
            let r2: usize;

            if (p3sinf * p2cosf - p3cosf * p2sinf >= 0.0)
                && (p4sinf * p2cosf - p4cosf * p2sinf >= 0.0)
            {
                if p4sinf * p3cosf - p4cosf * p3sinf >= 0.0 {
                    q1 = 1;
                    r1 = 2;
                    r2 = 3;
                } else {
                    q1 = 1;
                    r1 = 3;
                    r2 = 2;
                }
            } else if (p4sinf * p3cosf - p4cosf * p3sinf >= 0.0)
                && (p2sinf * p3cosf - p2cosf * p3sinf >= 0.0)
            {
                if p4sinf * p2cosf - p4cosf * p2sinf >= 0.0 {
                    q1 = 2;
                    r1 = 1;
                    r2 = 3;
                } else {
                    q1 = 2;
                    r1 = 3;
                    r2 = 1;
                }
            } else if (p2sinf * p4cosf - p2cosf * p4sinf >= 0.0)
                && (p3sinf * p4cosf - p3cosf * p4sinf >= 0.0)
            {
                if p3sinf * p2cosf - p3cosf * p2sinf >= 0.0 {
                    q1 = 3;
                    r1 = 1;
                    r2 = 2;
                } else {
                    q1 = 3;
                    r1 = 2;
                    r2 = 1;
                }
            } else {
                continue;
            }

            let s = get_region_area(pos, q1, r1, r2);
            if s > smax {
                smax = s;
                j = i as i32;
            }
        }

        if j != -1 {
            candidate[j as usize].flag = 1;
        }
        j
    } else {
        // Find previous feature if still valid
        for p_cand in prev_feature.iter_mut() {
            if p_cand.flag == -1 {
                break;
            }
            if p_cand.flag != 0 {
                continue;
            }
            p_cand.flag = 1;

            for (i, cand) in candidate.iter_mut().enumerate() {
                if cand.flag == -1 {
                    break;
                }
                if cand.flag == 0
                    && p_cand.snum == cand.snum
                    && p_cand.level == cand.level
                    && p_cand.num == cand.num
                {
                    cand.flag = 1;
                    return i as i32;
                }
            }
        }

        // Previous features exhausted: mark the list empty for later calls.
        if let Some(first) = prev_feature.first_mut() {
            first.flag = -1;
        }

        // Random pick among the still-available candidates.
        rng.tick();
        let available = candidate
            .iter()
            .take_while(|c| c.flag != -1)
            .filter(|c| c.flag == 0)
            .count() as i32;
        if available == 0 {
            return -1;
        }
        let k = random_pick_index(available, rng.next_rand());
        select_kth_available(candidate, k)
    }
}

/// Flag and return the index of the `k`-th (0-based) candidate with
/// `flag == 0`, in list order, stopping at the `flag == -1` terminator.
///
/// Returns -1 without flagging anything when there is no `k`-th available
/// candidate, as C does. With the double index formula of
/// [`random_pick_index`](crate::ar2::select_rng::random_pick_index),
/// `k <= j - 1` always, so this branch is unreachable from
/// `ar2_select_template`; it is kept as a defensive path (the old float
/// formula could give `k == j`). If it were hit, `ar2_tracking` would
/// retry `candidate2` and otherwise stop selecting templates for that
/// frame, as in C.
///
/// C equivalent: the final loop of `ar2SelectTemplate`.
fn select_kth_available(candidate: &mut [AR2TemplateCandidate], k: i32) -> i32 {
    let found = candidate
        .iter()
        .take_while(|c| c.flag != -1)
        .enumerate()
        .filter(|(_, c)| c.flag == 0)
        .nth(usize::try_from(k).unwrap_or(usize::MAX))
        .map(|(i, _)| i);
    match found {
        Some(i) => {
            candidate[i].flag = 1;
            i as i32
        }
        None => -1,
    }
}

/// Return the angle in radians of a 2D vector.
pub fn get_vector_angle(
    p1: [f32; 2],
    p2: [f32; 2],
    psinf: &mut f32,
    pcosf: &mut f32,
) -> Result<(), &'static str> {
    let l = ((p2[0] - p1[0]).powi(2) + (p2[1] - p1[1]).powi(2)).sqrt();
    if l == 0.0 {
        return Err("Zero length vector");
    }
    *psinf = (p2[1] - p1[1]) / l;
    *pcosf = (p2[0] - p1[0]) / l;
    Ok(())
}

/// Compute the area of a quadrilateral as the sum of two triangles from its
/// corner points.
pub fn get_region_area(pos: &[[f32; 2]; 4], q1: usize, r1: usize, r2: usize) -> f32 {
    get_triangle_area(pos[0], pos[q1], pos[r1]) + get_triangle_area(pos[0], pos[r1], pos[r2])
}

/// Compute the area of a triangle from its three vertices.
pub fn get_triangle_area(p1: [f32; 2], p2: [f32; 2], p3: [f32; 2]) -> f32 {
    let x1 = p2[0] - p1[0];
    let y1 = p2[1] - p1[1];
    let x2 = p3[0] - p1[0];
    let y2 = p3[1] - p1[1];
    ((x1 * y2 - x2 * y1) / 2.0).abs()
}

/// Compute the predicted search location of a feature in the current frame.
pub fn ar2_get_search_point(
    cparam_lt: Option<&ARParamLT>,
    trans1: Option<&[[f32; 4]; 3]>,
    trans2: Option<&[[f32; 4]; 3]>,
    trans3: Option<&[[f32; 4]; 3]>,
    feature: &AR2FeatureCoord,
    search: &mut [[i32; 2]; 3],
) {
    let mx = feature.mx;
    let my = feature.my;

    let ox1 = if let Some(t1) = trans1 {
        match marker_coord_to_screen_coord(cparam_lt, t1, mx, my) {
            Ok((x, y)) => {
                search[0][0] = x as i32;
                search[0][1] = y as i32;
                Some((x, y))
            }
            Err(_) => None,
        }
    } else {
        None
    };

    if ox1.is_none() {
        search[0][0] = -1;
        search[0][1] = -1;
        search[1][0] = -1;
        search[1][1] = -1;
        search[2][0] = -1;
        search[2][1] = -1;
        return;
    }
    let (ox1x, ox1y) = ox1.unwrap();

    let ox2 = if let Some(t2) = trans2 {
        match marker_coord_to_screen_coord(cparam_lt, t2, mx, my) {
            Ok((x, y)) => {
                search[1][0] = (2.0 * ox1x - x) as i32;
                search[1][1] = (2.0 * ox1y - y) as i32;
                Some((x, y))
            }
            Err(_) => None,
        }
    } else {
        None
    };

    if ox2.is_none() {
        search[1][0] = -1;
        search[1][1] = -1;
        search[2][0] = -1;
        search[2][1] = -1;
        return;
    }
    let (ox2x, ox2y) = ox2.unwrap();

    if let Some(t3) = trans3 {
        match marker_coord_to_screen_coord(cparam_lt, t3, mx, my) {
            Ok((x, y)) => {
                search[2][0] = (3.0 * ox1x - 3.0 * ox2x + x) as i32;
                search[2][1] = (3.0 * ox1y - 3.0 * ox2y + y) as i32;
            }
            Err(_) => {
                search[2][0] = -1;
                search[2][1] = -1;
            }
        }
    } else {
        search[2][0] = -1;
        search[2][1] = -1;
    }
}

/// Result of matching one feature template in 2D: the similarity score and
/// the matched screen / marker positions.
pub struct AR2Tracking2DResult {
    /// Normalized-cross-correlation similarity of the best match.
    pub sim: f32,
    /// Matched position in screen (image) coordinates.
    pub pos2d: [f32; 2],
    /// Corresponding position in 3D marker coordinates.
    pub pos3d: [f32; 3],
}

// rationale: public C-faithful API — mirrors the flat ARToolKit signature
// (ar2Tracking internals); struct-grouping is a breaking change deferred to
// a pre-1.0 API pass (#83, docs/design/issue-83-too-many-args-audit.md).
#[allow(clippy::too_many_arguments)]
/// Match one feature template within its search window — the core 2D tracking step.
///
/// `blur_level` is unused in this build (adaptive templates off, see
/// [`ar2_get_image_value`]).
pub fn ar2_tracking_2d_sub(
    cparam_lt: Option<&ARParamLT>,
    pix_format: ARPixelFormat,
    xsize: i32,
    ysize: i32,
    blur_level: i32,
    search_size: i32,
    wtrans1: &[[f32; 4]; 3],
    wtrans2: Option<&[[f32; 4]; 3]>,
    wtrans3: Option<&[[f32; 4]; 3]>,
    surface_set: &AR2SurfaceSet,
    candidate: &AR2TemplateCandidate,
    data_ptr: &[u8],
    mf_image: &mut [u8],
    templ: &mut AR2Template,
) -> Result<AR2Tracking2DResult, &'static str> {
    let snum = candidate.snum as usize;
    let level = candidate.level as usize;
    let fnum = candidate.num as usize;

    let surface = &surface_set.surface[snum];
    let feature_set = surface.feature_set.as_ref().ok_or("No feature set")?;
    let feature_points = &feature_set.list[level];

    ar2_set_template_sub(
        cparam_lt,
        wtrans1,
        &surface.image_set.as_ref().ok_or("No image set")?.clone(),
        feature_points,
        fnum,
        blur_level,
        templ,
    )?;

    // `xsize * ysize` equals C's `(xts1 + xts2 + 1) * (yts1 + yts2 + 1)`.
    if ((templ.vlen * templ.vlen) as f32)
        < ((templ.xsize * templ.ysize) as f32
            * AR2_DEFAULT_TRACKING_SD_THRESH
            * AR2_DEFAULT_TRACKING_SD_THRESH)
    {
        arlog_d!("ar2_tracking_2d_sub: template rejected, low variance");
        return Err("Low variance template");
    }

    let mut search = [[0i32; 2]; 3];
    let feature_coord = &feature_points.coord[fnum];

    if surface_set.cont_num == 1 {
        ar2_get_search_point(
            cparam_lt,
            Some(wtrans1),
            None,
            None,
            feature_coord,
            &mut search,
        );
    } else if surface_set.cont_num == 2 {
        ar2_get_search_point(
            cparam_lt,
            Some(wtrans1),
            wtrans2,
            None,
            feature_coord,
            &mut search,
        );
    } else {
        ar2_get_search_point(
            cparam_lt,
            Some(wtrans1),
            wtrans2,
            wtrans3,
            feature_coord,
            &mut search,
        );
    }

    let mut bx = 0;
    let mut by = 0;
    let mut sim = 0.0;

    ar2_get_best_matching(
        data_ptr,
        mf_image,
        xsize,
        ysize,
        pix_format,
        templ,
        search_size,
        search_size,
        search,
        &mut bx,
        &mut by,
        &mut sim,
    )?;

    let mut result = AR2Tracking2DResult {
        sim,
        pos2d: [bx as f32, by as f32],
        pos3d: [0.0; 3],
    };

    result.pos3d[0] = surface.trans[0][0] * feature_coord.mx
        + surface.trans[0][1] * feature_coord.my
        + surface.trans[0][3];
    result.pos3d[1] = surface.trans[1][0] * feature_coord.mx
        + surface.trans[1][1] * feature_coord.my
        + surface.trans[1][3];
    result.pos3d[2] = surface.trans[2][0] * feature_coord.mx
        + surface.trans[2][1] * feature_coord.my
        + surface.trans[2][3];

    Ok(result)
}

/// Run one frame of AR2 template tracking, refining the pose from previous frames.
///
/// C equivalent: `ar2Tracking`. `data_ptr` must hold at least
/// `xsize * ysize` luma bytes.
///
/// # Errors
///
/// - [`AR2_TRACKING_ERR_FRAME_TOO_SMALL`] (`-6`): `data_ptr` is shorter than
///   `xsize * ysize`; nothing else is touched.
/// - `-2`: no active pose (`cont_num <= 0`); call
///   [`AR2SurfaceSet::set_init_trans`] first. Nothing else is touched.
/// - `-1`: missing camera/ICP handle, or feature extraction failed.
/// - `-3`: fewer than 3 templates matched; no pose fit was attempted.
/// - `-4`: the pose fit ran, but its error stayed above `tracking_thresh`.
/// - `-5`: homography tracking mode (not implemented).
///
/// `-3` and `-4` reset `cont_num` to 0, so a new initial pose (e.g. from KPM)
/// is needed before the next call.
pub fn ar2_tracking(
    handle: &mut AR2Handle,
    surface_set: &mut AR2SurfaceSet,
    data_ptr: &[u8],
    trans: &mut [[f32; 4]; 3],
    err: &mut f32,
) -> Result<(), i32> {
    let needed = usize::try_from(handle.xsize)
        .ok()
        .zip(usize::try_from(handle.ysize).ok())
        .and_then(|(w, h)| w.checked_mul(h));
    match needed {
        Some(n) if data_ptr.len() >= n => {}
        _ => {
            arlog_e!(
                "ar2_tracking() error: frame has {} bytes, need {}x{}",
                data_ptr.len(),
                handle.xsize,
                handle.ysize
            );
            return Err(AR2_TRACKING_ERR_FRAME_TOO_SMALL);
        }
    }

    if surface_set.cont_num <= 0 {
        arlog_d!("ar2_tracking() error: set_init_trans() must be called first.");
        return Err(-2);
    }

    *err = 0.0;

    for i in 0..surface_set.surface.len() {
        crate::math::mat_mul_fff(
            &surface_set.trans1,
            &surface_set.surface[i].trans,
            &mut handle.wtrans1[i],
        );
        if surface_set.cont_num > 1 {
            crate::math::mat_mul_fff(
                &surface_set.trans2,
                &surface_set.surface[i].trans,
                &mut handle.wtrans2[i],
            );
        }
        if surface_set.cont_num > 2 {
            crate::math::mat_mul_fff(
                &surface_set.trans3,
                &surface_set.surface[i].trans,
                &mut handle.wtrans3[i],
            );
        }
    }

    let cparam_lt = unsafe { handle.cparam_lt.as_ref() }.ok_or(-1)?;

    if handle.tracking_mode == AR2_TRACKING_6DOF {
        extract_visible_features(
            cparam_lt,
            &handle.wtrans1,
            surface_set,
            &mut handle.candidate,
            &mut handle.candidate2,
        )
        .map_err(|_| -1)?;
    } else {
        extract_visible_features_homography(
            handle.xsize,
            handle.ysize,
            &handle.wtrans1,
            surface_set,
            &mut handle.candidate,
            &mut handle.candidate2,
        )
        .map_err(|_| -1)?;
    }

    let mut candidate_ptr_idx = 0; // 0 for candidate, 1 for candidate2
    let mut i = 0;
    let mut num = 0;
    // Screen positions of the templates selected so far. `ar2_select_template`
    // reads `pos[0..num]` to spread the next pick (num <= 3 only), so it must
    // persist across iterations. C: `ar2Handle->pos` in tracking.c (#251).
    let mut pos = [[0.0f32; 2]; 4];

    // Sequential tracking loop
    while i < handle.search_feature_num {
        let mut k = ar2_select_template(
            if candidate_ptr_idx == 0 {
                &mut handle.candidate
            } else {
                &mut handle.candidate2
            },
            &mut surface_set.prev_feature,
            num,
            &mut pos,
            handle.xsize,
            handle.ysize,
            &mut handle.select_rng,
        );

        if k < 0 {
            if candidate_ptr_idx == 0 {
                candidate_ptr_idx = 1;
                k = ar2_select_template(
                    &mut handle.candidate2,
                    &mut surface_set.prev_feature,
                    num,
                    &mut pos,
                    handle.xsize,
                    handle.ysize,
                    &mut handle.select_rng,
                );
                if k < 0 {
                    break;
                }
            } else {
                break;
            }
        }

        let cand = if candidate_ptr_idx == 0 {
            &handle.candidate[k as usize]
        } else {
            &handle.candidate2[k as usize]
        };

        // C writes `pos[num2]` on select and `pos[num]` on a successful match.
        // With a single tracking thread both refer to the same slot and value,
        // so one write on select is equivalent. Slots >= 4 are never read.
        if (num as usize) < pos.len() {
            pos[num as usize] = [cand.sx, cand.sy];
        }

        let cparam_lt = unsafe { handle.cparam_lt.as_ref() };
        let snum = cand.snum as usize;

        if let Ok(res) = ar2_tracking_2d_sub(
            cparam_lt,
            handle.pix_format,
            handle.xsize,
            handle.ysize,
            handle.blur_level,
            handle.search_size,
            &handle.wtrans1[snum],
            Some(&handle.wtrans2[snum]),
            Some(&handle.wtrans3[snum]),
            surface_set,
            cand,
            data_ptr,
            &mut handle.mf_image,
            &mut handle.templ[0], // Using index 0 for sequential
        ) {
            if res.sim > handle.sim_thresh {
                if handle.tracking_mode == AR2_TRACKING_6DOF {
                    let (ix, iy) = cparam_lt
                        .unwrap()
                        .param_ltf
                        .observ2ideal(res.pos2d[0], res.pos2d[1])
                        .map_err(|_| -1)?;
                    handle.pos2d[num as usize][0] = ix;
                    handle.pos2d[num as usize][1] = iy;
                } else {
                    handle.pos2d[num as usize][0] = res.pos2d[0];
                    handle.pos2d[num as usize][1] = res.pos2d[1];
                }
                handle.pos3d[num as usize][0] = res.pos3d[0];
                handle.pos3d[num as usize][1] = res.pos3d[1];
                handle.pos3d[num as usize][2] = res.pos3d[2];

                handle.used_feature[num as usize].snum = cand.snum;
                handle.used_feature[num as usize].level = cand.level;
                handle.used_feature[num as usize].num = cand.num;
                handle.used_feature[num as usize].flag = 0;

                num += 1;
            }
        }
        i += 1;
    }

    for idx in 0..num {
        surface_set.prev_feature[idx as usize] = handle.used_feature[idx as usize];
    }
    surface_set.prev_feature[num as usize].flag = -1;

    if num < 3 {
        surface_set.cont_num = 0;
        return Err(-3);
    }

    if handle.tracking_mode == AR2_TRACKING_6DOF {
        unsafe {
            let icp_handle = handle.icp_handle.as_mut().ok_or(-1)?;
            *err = ar2_get_trans_mat(
                icp_handle,
                surface_set.trans1,
                &handle.pos2d,
                &handle.pos3d,
                num as usize,
                trans,
                false,
            );
            if *err > handle.tracking_thresh {
                crate::icp::icp_set_inlier_probability(icp_handle, 0.8);
                *err = ar2_get_trans_mat(
                    icp_handle,
                    *trans,
                    &handle.pos2d,
                    &handle.pos3d,
                    num as usize,
                    trans,
                    true,
                );
                if *err > handle.tracking_thresh {
                    crate::icp::icp_set_inlier_probability(icp_handle, 0.0);
                    *err = ar2_get_trans_mat(
                        icp_handle,
                        *trans,
                        &handle.pos2d,
                        &handle.pos3d,
                        num as usize,
                        trans,
                        true,
                    );
                    if *err > handle.tracking_thresh {
                        surface_set.cont_num = 0;
                        return Err(-4);
                    }
                }
            }
        }
    } else {
        // Homography pose refinement (simplified or robust)
        // For now, return error if not implemented, or implement a basic version
        return Err(-5); // Homography refinement placeholder
    }

    surface_set.cont_num += 1;
    surface_set.trans3 = surface_set.trans2;
    surface_set.trans2 = surface_set.trans1;
    surface_set.trans1 = *trans;

    Ok(())
}

/// Estimate the 3×4 pose from matched 2D–3D correspondences via ICP.
pub fn ar2_get_trans_mat(
    icp_handle: &mut ICPHandleT,
    init_conv: [[f32; 4]; 3],
    pos2d: &[[f32; 2]],
    pos3d: &[[f32; 3]],
    num: usize,
    conv: &mut [[f32; 4]; 3],
    robust_mode: bool,
) -> f32 {
    use crate::icp::{ICP2DCoordT, ICP3DCoordT, ICPDataT};

    let mut dx = 0.0;
    let mut dy = 0.0;
    let mut dz = 0.0;
    for p in &pos3d[..num] {
        dx += p[0];
        dy += p[1];
        dz += p[2];
    }
    dx /= num as f32;
    dy /= num as f32;
    dz /= num as f32;

    let mut data_2d = vec![ICP2DCoordT::default(); num];
    let mut data_3d = vec![ICP3DCoordT::default(); num];

    for i in 0..num {
        data_2d[i].x = pos2d[i][0] as ARdouble;
        data_2d[i].y = pos2d[i][1] as ARdouble;
        data_3d[i].x = (pos3d[i][0] - dx) as ARdouble;
        data_3d[i].y = (pos3d[i][1] - dy) as ARdouble;
        data_3d[i].z = (pos3d[i][2] - dz) as ARdouble;
    }

    let data = ICPDataT {
        screen_coord: data_2d,
        world_coord: data_3d,
    };

    let mut init_mat = [[0.0 as ARdouble; 4]; 3];
    for j in 0..3 {
        for i in 0..3 {
            init_mat[j][i] = init_conv[j][i] as ARdouble;
        }
    }
    init_mat[0][3] =
        (init_conv[0][0] * dx + init_conv[0][1] * dy + init_conv[0][2] * dz + init_conv[0][3])
            as ARdouble;
    init_mat[1][3] =
        (init_conv[1][0] * dx + init_conv[1][1] * dy + init_conv[1][2] * dz + init_conv[1][3])
            as ARdouble;
    init_mat[2][3] =
        (init_conv[2][0] * dx + init_conv[2][1] * dy + init_conv[2][2] * dz + init_conv[2][3])
            as ARdouble;

    let mut mat = [[0.0 as ARdouble; 4]; 3];
    let mut err = 0.0;

    if !robust_mode {
        crate::icp::icp_point(icp_handle, &data, &init_mat, &mut mat)
            .map(|e| err = e as f32)
            .ok();
    } else {
        crate::icp::icp_point_robust(icp_handle, &data, &init_mat, &mut mat)
            .map(|e| err = e as f32)
            .ok();
    }

    for j in 0..3 {
        for i in 0..3 {
            conv[j][i] = mat[j][i] as f32;
        }
    }
    conv[0][3] = (mat[0][3]
        - mat[0][0] * dx as ARdouble
        - mat[0][1] * dy as ARdouble
        - mat[0][2] * dz as ARdouble) as f32;
    conv[1][3] = (mat[1][3]
        - mat[1][0] * dx as ARdouble
        - mat[1][1] * dy as ARdouble
        - mat[1][2] * dz as ARdouble) as f32;
    conv[2][3] = (mat[2][3]
        - mat[2][0] * dx as ARdouble
        - mat[2][1] * dy as ARdouble
        - mat[2][2] * dz as ARdouble) as f32;

    err
}

/// Number of best matches to keep when ranking candidates.
pub const KEEP_NUM: usize = 3;
/// Stride between sampled search points during coarse matching.
pub const SKIP_INTERVAL: i32 = 3;

// rationale: public C-faithful API — mirrors the flat ARToolKit signature
// (ar2GetBestMatching); struct-grouping is a breaking change deferred to a
// pre-1.0 API pass (#83, docs/design/issue-83-too-many-args-audit.md).
#[allow(clippy::too_many_arguments)]
/// Find the best template match for a feature by scanning its search window.
pub fn ar2_get_best_matching(
    img: &[u8],
    mf_image: &mut [u8],
    xsize: i32,
    ysize: i32,
    pix_format: ARPixelFormat,
    mtemp: &AR2Template,
    rx: i32,
    ry: i32,
    search: [[i32; 2]; 3],
    bx: &mut i32,
    by: &mut i32,
    val: &mut f32,
) -> Result<(), &'static str> {
    // Initialise mf_image for search areas
    for s in &search {
        if s[0] < 0 {
            break;
        }

        let px = (s[0] / (SKIP_INTERVAL + 1)) * (SKIP_INTERVAL + 1) + (SKIP_INTERVAL + 1) / 2;
        let py = (s[1] / (SKIP_INTERVAL + 1)) * (SKIP_INTERVAL + 1) + (SKIP_INTERVAL + 1) / 2;

        let sx = (px - rx).max(0);
        let ex = (px + rx).min(xsize - 1);
        let sy = (py - ry).max(0);
        let ey = (py + ry).min(ysize - 1);

        for j in sy..=ey {
            for i in sx..=ex {
                mf_image[(j * xsize + i) as usize] = 0;
            }
        }
    }

    let mut keep_num = 0;
    let mut cx = [0; KEEP_NUM];
    let mut cy = [0; KEEP_NUM];
    let mut cval = [0; KEEP_NUM];
    let mut ret = true;

    for s in &search {
        if s[0] < 0 {
            if ret {
                return Err("No valid search point");
            }
            break;
        }

        let px = (s[0] / (SKIP_INTERVAL + 1)) * (SKIP_INTERVAL + 1) + (SKIP_INTERVAL + 1) / 2;
        let py = (s[1] / (SKIP_INTERVAL + 1)) * (SKIP_INTERVAL + 1) + (SKIP_INTERVAL + 1) / 2;

        for j in (py - ry..=py + ry).step_by((SKIP_INTERVAL + 1) as usize) {
            if j - mtemp.yts1 * AR2_TEMP_SCALE < 0 {
                continue;
            }
            if j + mtemp.yts2 * AR2_TEMP_SCALE >= ysize {
                break;
            }

            for i in (px - rx..=px + rx).step_by((SKIP_INTERVAL + 1) as usize) {
                if i - mtemp.xts1 * AR2_TEMP_SCALE < 0 {
                    continue;
                }
                if i + mtemp.xts2 * AR2_TEMP_SCALE >= xsize {
                    break;
                }

                if mf_image[(j * xsize + i) as usize] != 0 {
                    continue;
                }
                mf_image[(j * xsize + i) as usize] = 1;

                let mut wval = 0;
                if ar2_get_best_matching_sub_fine(
                    img, xsize, ysize, pix_format, mtemp, i, j, &mut wval,
                )
                .is_ok()
                {
                    ret = false;
                    update_candidate(i, j, wval, &mut keep_num, &mut cx, &mut cy, &mut cval);
                }
            }
        }
    }

    let mut wval2 = 0;
    let mut final_ret = Err("No match found");

    // Simplified third pass (ignoring optimized SAT for now to keep it clear, can be optimized later)
    for l in 0..keep_num {
        for j in cy[l] - SKIP_INTERVAL..=cy[l] + SKIP_INTERVAL {
            if j - mtemp.yts1 * AR2_TEMP_SCALE < 0 {
                continue;
            }
            if j + mtemp.yts2 * AR2_TEMP_SCALE >= ysize {
                break;
            }

            for i in cx[l] - SKIP_INTERVAL..=cx[l] + SKIP_INTERVAL {
                if i - mtemp.xts1 * AR2_TEMP_SCALE < 0 {
                    continue;
                }
                if i + mtemp.xts2 * AR2_TEMP_SCALE >= xsize {
                    break;
                }

                let mut wval = 0;
                if ar2_get_best_matching_sub_fine(
                    img, xsize, ysize, pix_format, mtemp, i, j, &mut wval,
                )
                .is_ok()
                    && wval > wval2
                {
                    *bx = i;
                    *by = j;
                    wval2 = wval;
                    *val = wval as f32 / 10000.0;
                    final_ret = Ok(());
                }
            }
        }
    }

    final_ret
}

// rationale: public C-faithful API — mirrors the flat ARToolKit signature
// (ar2GetBestMatchingSubFine); struct-grouping is a breaking change deferred
// to a pre-1.0 API pass (#83, docs/design/issue-83-too-many-args-audit.md).
#[allow(clippy::too_many_arguments)]
/// Sub-pixel refinement of the best template match around an integer peak.
pub fn ar2_get_best_matching_sub_fine(
    img: &[u8],
    xsize: i32,
    _ysize: i32,
    pix_format: ARPixelFormat,
    mtemp: &AR2Template,
    sx: i32,
    sy: i32,
    val: &mut i32,
) -> Result<(), &'static str> {
    // i64 accumulators (#255): for jsartoolkitNFT-sized templates
    // (6/6 → 13x13) no i32 intermediate overflows, so this is bit-identical
    // to C there; for larger templates (11/11, 16/16) C's `int` products
    // overflow and score garbage, which i64 avoids.
    let mut sum1: i64 = 0;
    let mut sum2: i64 = 0;
    let mut sum3: i64 = 0;

    let mut p1_idx = 0;

    match pix_format {
        ARPixelFormat::MONO
        | ARPixelFormat::NV21
        | ARPixelFormat::FourTwoZeroV
        | ARPixelFormat::FourTwoZeroF => {
            let ssx = -mtemp.xts1;
            let eex = mtemp.xts2;
            let ssy = -mtemp.yts1;
            let eey = mtemp.yts2;

            for j in ssy..=eey {
                let row_start = (sy + j * AR2_TEMP_SCALE) * xsize + sx + ssx * AR2_TEMP_SCALE;
                for _i in ssx..=eex {
                    let pixel_val = img
                        [row_start as usize + (_i - ssx) as usize * AR2_TEMP_SCALE as usize]
                        as i64;
                    let template_val = mtemp.img1[p1_idx];
                    if template_val != AR2_TEMPLATE_NULL_PIXEL {
                        sum1 += pixel_val;
                        sum2 += pixel_val * pixel_val;
                        sum3 += pixel_val * template_val as i64;
                    }
                    p1_idx += 1;
                }
            }
        }
        _ => {
            // Placeholder for other pixel formats (RGB, etc.)
            // We can add them later as needed. Mono is the usual target for NFT.
            return Err("Unsupported pixel format for matching");
        }
    }

    // C: matching.c `ar2GetBestMatchingSubFine`. Same evaluation order and
    // integer truncation, in i64 (#255).
    let n = mtemp.valid_num as i64;
    if n == 0 {
        *val = 0;
        return Ok(());
    }
    let sum3 = sum3 - sum1 * mtemp.sum as i64 / n;
    let vlen = sum2 - sum1 * sum1 / n;
    // Guard both divisors. C only checks `vlen == 0`; with i64 a negative
    // `vlen` cannot occur (Cauchy-Schwarz), but a zero/negative template
    // `vlen` or a sub-1 `sqrt` would divide by zero.
    let cand_len = if vlen > 0 {
        (vlen as f32).sqrt() as i64
    } else {
        0
    };
    *val = if cand_len <= 0 || mtemp.vlen <= 0 {
        0
    } else {
        (sum3 * 100 / mtemp.vlen as i64 * 100 / cand_len) as i32
    };

    Ok(())
}

fn update_candidate(
    x: i32,
    y: i32,
    wval: i32,
    keep_num: &mut usize,
    cx: &mut [i32; KEEP_NUM],
    cy: &mut [i32; KEEP_NUM],
    cval: &mut [i32; KEEP_NUM],
) {
    if *keep_num == 0 {
        cx[0] = x;
        cy[0] = y;
        cval[0] = wval;
        *keep_num = 1;
        return;
    }

    let insert_idx = cval[..*keep_num]
        .iter()
        .position(|&v| v < wval)
        .unwrap_or(*keep_num);

    if insert_idx == *keep_num {
        if insert_idx < KEEP_NUM {
            cx[insert_idx] = x;
            cy[insert_idx] = y;
            cval[insert_idx] = wval;
            *keep_num += 1;
        }
        return;
    }

    let m = if *keep_num == KEEP_NUM {
        KEEP_NUM - 1
    } else {
        *keep_num
    };
    if *keep_num < KEEP_NUM {
        *keep_num += 1;
    }

    for n in (insert_idx + 1..=m).rev() {
        cx[n] = cx[n - 1];
        cy[n] = cy[n - 1];
        cval[n] = cval[n - 1];
    }
    cx[insert_idx] = x;
    cy[insert_idx] = y;
    cval[insert_idx] = wval;
}

#[cfg(test)]
mod tests {
    //! Layer-2 unit tests for the pure AR2 tracking helpers (#251).
    //!
    //! Expected values are derived by hand from the projection formulas,
    //! not captured from the current output.

    use super::*;
    use crate::types::ARParam;

    /// Marker plane at z = 100 with identity rotation.
    const TRANS_Z100: [[f32; 4]; 3] = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 100.0],
    ];

    /// Pinhole camera f = 100, principal point (50, 40), 200x200 identity LT.
    fn test_param_lt() -> ARParamLT {
        ARParamLT::new_basic(ARParam {
            xsize: 200,
            ysize: 200,
            mat: [
                [100.0, 0.0, 50.0, 0.0],
                [0.0, 100.0, 40.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
            ..Default::default()
        })
    }

    fn assert_close(a: f32, b: f32, eps: f32) {
        assert!((a - b).abs() <= eps, "{a} != {b} (eps {eps})");
    }

    #[test]
    fn get_vector_angle_returns_sin_and_cos() {
        let (mut s, mut c) = (0.0, 0.0);
        get_vector_angle([0.0, 0.0], [3.0, 4.0], &mut s, &mut c).unwrap();
        assert_close(s, 0.8, 1e-6);
        assert_close(c, 0.6, 1e-6);
    }

    #[test]
    fn get_vector_angle_rejects_coincident_points() {
        let (mut s, mut c) = (0.0, 0.0);
        assert!(get_vector_angle([2.0, 2.0], [2.0, 2.0], &mut s, &mut c).is_err());
    }

    #[test]
    fn get_triangle_area_is_unsigned() {
        assert_close(
            get_triangle_area([0.0, 0.0], [4.0, 0.0], [0.0, 3.0]),
            6.0,
            1e-6,
        );
        assert_close(
            get_triangle_area([0.0, 0.0], [0.0, 3.0], [4.0, 0.0]),
            6.0,
            1e-6,
        );
    }

    #[test]
    fn get_triangle_area_of_collinear_points_is_zero() {
        assert_close(
            get_triangle_area([0.0, 0.0], [1.0, 1.0], [2.0, 2.0]),
            0.0,
            1e-6,
        );
    }

    #[test]
    fn get_region_area_of_unit_square_is_one() {
        let pos = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        assert_close(get_region_area(&pos, 1, 2, 3), 1.0, 1e-6);
    }

    #[test]
    fn marker_coord_to_screen_coord_without_lt_is_perspective_divide() {
        let (sx, sy) = marker_coord_to_screen_coord(None, &TRANS_Z100, 50.0, 20.0).unwrap();
        assert_close(sx, 0.5, 1e-6);
        assert_close(sy, 0.2, 1e-6);
    }

    #[test]
    fn marker_coord_to_screen_coord_with_lt_applies_camera_matrix() {
        let lt = test_param_lt();
        let (sx, sy) = marker_coord_to_screen_coord(Some(&lt), &TRANS_Z100, 50.0, 20.0).unwrap();
        assert_close(sx, 100.0, 1e-3);
        assert_close(sy, 60.0, 1e-3);
    }

    #[test]
    fn marker_coord_to_screen_coord2_matches_coord1_with_identity_tables() {
        let lt = test_param_lt();
        for cparam in [None, Some(&lt)] {
            let a = marker_coord_to_screen_coord(cparam, &TRANS_Z100, 50.0, 20.0).unwrap();
            let b = marker_coord_to_screen_coord2(cparam, &TRANS_Z100, 50.0, 20.0).unwrap();
            assert_close(a.0, b.0, 1e-6);
            assert_close(a.1, b.1, 1e-6);
        }
    }

    #[test]
    fn screen_to_marker_inverts_projection_without_lt() {
        let (mx, my) = ar2_screen_coord_2_marker_coord(None, &TRANS_Z100, 0.5, 0.2).unwrap();
        assert_close(mx, 50.0, 1e-4);
        assert_close(my, 20.0, 1e-4);
    }

    #[test]
    fn screen_to_marker_inverts_projection_with_lt() {
        let lt = test_param_lt();
        let (mx, my) =
            ar2_screen_coord_2_marker_coord(Some(&lt), &TRANS_Z100, 100.0, 60.0).unwrap();
        assert_close(mx, 50.0, 1e-3);
        assert_close(my, 20.0, 1e-3);
    }

    #[test]
    fn screen_to_marker_rejects_degenerate_pose() {
        let zero = [[0.0f32; 4]; 3];
        assert!(ar2_screen_coord_2_marker_coord(None, &zero, 1.0, 1.0).is_err());
    }

    #[test]
    fn get_resolution2_without_param_measures_projected_step() {
        // A 10 mm step at z = 100 projects to 0.1 in both axes → 0.1·2.54.
        let dpi = get_resolution2(None, &TRANS_Z100, [0.0, 0.0]).unwrap();
        assert_close(dpi[0], 0.254, 1e-5);
        assert_close(dpi[1], 0.254, 1e-5);
    }

    #[test]
    fn get_resolution_delegates_to_get_resolution2() {
        let lt = test_param_lt();
        let a = get_resolution(Some(&lt), &TRANS_Z100, [5.0, 7.0]).unwrap();
        let b = get_resolution2(Some(&lt.param), &TRANS_Z100, [5.0, 7.0]).unwrap();
        // Same computation, but not bit-equal under Miri, which deliberately
        // perturbs float results; compare with a tolerance.
        assert_close(a[0], b[0], 1e-4);
        assert_close(a[1], b[1], 1e-4);
        // f = 100 → a 10 mm step at z = 100 is 10 px → 25.4.
        assert_close(a[0], 25.4, 1e-3);
        assert_close(a[1], 25.4, 1e-3);
    }

    #[test]
    fn ar2_tracking_requires_set_init_trans_first() {
        let mut handle = AR2Handle::new(64, 48, ARPixelFormat::MONO);
        let mut surface_set = AR2SurfaceSet::default();
        let mut trans = [[0.0f32; 4]; 3];
        let mut err = 123.0f32;
        let frame = vec![0u8; 64 * 48];
        let res = ar2_tracking(&mut handle, &mut surface_set, &frame, &mut trans, &mut err);
        assert_eq!(res, Err(-2));
        assert_eq!(err, 123.0, "err must be untouched on the early return");
    }

    // --- Qodo review of #256: NCC arithmetic, image-data check, frame size ---

    /// Half-size 16 → a 33x33 template, the Rust default. Its pixel sums
    /// overflow i32 when squared, which is the case the i64 math must handle.
    const TS: i32 = 16;
    const IMG: i32 = 80;
    const CENTER: i32 = 40;

    /// Bright two-level texture (128 / 228): sum ~1.9e5, so sum^2 ~3.8e10
    /// is far above i32::MAX.
    fn texture(i: i32, j: i32) -> u8 {
        if (i * 7 + j * 3).rem_euclid(5) < 2 {
            228
        } else {
            128
        }
    }

    /// The template `ar2_set_template_sub` would build from `texture`.
    fn textured_template() -> AR2Template {
        let mut img1 = Vec::new();
        let (mut sum, mut sum2) = (0i64, 0i64);
        for j in -TS..=TS {
            for i in -TS..=TS {
                let v = texture(i, j) as i64;
                img1.push(v as u16);
                sum += v;
                sum2 += v * v;
            }
        }
        let n = img1.len() as i64;
        AR2Template {
            xts1: TS,
            xts2: TS,
            yts1: TS,
            yts2: TS,
            xsize: 2 * TS + 1,
            ysize: 2 * TS + 1,
            vlen: ((sum2 - sum * sum / n) as f32).sqrt() as i32,
            sum: sum as i32,
            valid_num: n as usize,
            img1,
        }
    }

    /// An IMG x IMG frame whose samples at the template stride reproduce
    /// `texture` around (CENTER, CENTER); every other pixel is `fill`.
    fn frame_with_texture(fill: u8, textured: bool) -> Vec<u8> {
        let mut img = vec![fill; (IMG * IMG) as usize];
        if textured {
            for j in -TS..=TS {
                for i in -TS..=TS {
                    let x = CENTER + i * AR2_TEMP_SCALE;
                    let y = CENTER + j * AR2_TEMP_SCALE;
                    img[(y * IMG + x) as usize] = texture(i, j);
                }
            }
        }
        img
    }

    fn sub_fine_score(img: &[u8]) -> i32 {
        let mut val = -1;
        ar2_get_best_matching_sub_fine(
            img,
            IMG,
            IMG,
            ARPixelFormat::MONO,
            &textured_template(),
            CENTER,
            CENTER,
            &mut val,
        )
        .expect("MONO matching must succeed");
        val
    }

    #[test]
    fn ncc_of_constant_patch_is_zero_not_garbage() {
        // A flat patch has zero variance: the score must be exactly 0, with no
        // overflow-driven garbage and no divide-by-zero panic.
        assert_eq!(sub_fine_score(&frame_with_texture(64, false)), 0);
        assert_eq!(sub_fine_score(&frame_with_texture(255, false)), 0);
    }

    #[test]
    fn ncc_of_identical_bright_texture_is_near_one() {
        let val = sub_fine_score(&frame_with_texture(0, true));
        // NCC is scaled by 10000. Integer truncation of the template vlen can
        // push it marginally above 10000; it must never be wildly off.
        assert!((9_900..=10_100).contains(&val), "NCC x 10000 = {val}");
    }

    #[test]
    fn ncc_guards_degenerate_template_vlen() {
        let mut templ = textured_template();
        templ.vlen = 0;
        let mut val = -1;
        ar2_get_best_matching_sub_fine(
            &frame_with_texture(0, true),
            IMG,
            IMG,
            ARPixelFormat::MONO,
            &templ,
            CENTER,
            CENTER,
            &mut val,
        )
        .unwrap();
        assert_eq!(val, 0);
    }

    /// One textured feature at marker (CENTER, CENTER) mm. With dpi 25.4 and
    /// this pose, screen pixels coincide with marker-image pixels.
    fn template_fixture(level0: bool) -> (AR2ImageSet, AR2FeaturePoints, [[f32; 4]; 3]) {
        let image = AR2Image {
            img_bw_blur: vec![level0.then(|| frame_with_texture(0, true)), None],
            xsize: IMG,
            ysize: IMG,
            dpi: 25.4,
        };
        let features = AR2FeaturePoints {
            coord: vec![AR2FeatureCoord {
                mx: CENTER as f32,
                my: (IMG - CENTER) as f32,
                ..Default::default()
            }],
            scale: 0,
            maxdpi: 100.0,
            mindpi: 0.0,
        };
        let trans = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, IMG as f32],
            [0.0, 0.0, 0.0, 1.0],
        ];
        (AR2ImageSet { scale: vec![image] }, features, trans)
    }

    fn empty_template() -> AR2Template {
        AR2Template {
            xts1: TS,
            xts2: TS,
            yts1: TS,
            yts2: TS,
            xsize: 2 * TS + 1,
            ysize: 2 * TS + 1,
            ..Default::default()
        }
    }

    #[test]
    fn set_template_sub_without_level0_fails_before_sampling() {
        let (image_set, features, trans) = template_fixture(false);
        let mut templ = empty_template();
        let res = ar2_set_template_sub(None, &trans, &image_set, &features, 0, 1, &mut templ);
        assert_eq!(res, Err("Unblurred image not available"));
        assert!(templ.img1.is_empty(), "no per-pixel sampling may run");
    }

    #[test]
    fn set_template_sub_samples_every_pixel_with_exact_vlen() {
        let (image_set, features, trans) = template_fixture(true);
        let mut templ = empty_template();
        ar2_set_template_sub(None, &trans, &image_set, &features, 0, 1, &mut templ).unwrap();

        let expected = textured_template();
        assert_eq!(templ.img1, expected.img1);
        assert_eq!(templ.valid_num, 33 * 33);
        assert_eq!(templ.sum, expected.sum);
        // vlen computed in i64: sum^2 overflows i32 for this texture.
        assert_eq!(templ.vlen, expected.vlen);
        assert!(templ.vlen > 0);
    }

    #[test]
    fn ar2_tracking_rejects_short_frame_instead_of_panicking() {
        let mut handle = AR2Handle::new(64, 48, ARPixelFormat::MONO);
        let mut surface_set = AR2SurfaceSet::default();
        surface_set.set_init_trans(&TRANS_Z100);
        let mut trans = TRANS_Z100;
        let mut err = 0.0f32;
        let short = vec![0u8; 64 * 48 - 1];
        let res = ar2_tracking(&mut handle, &mut surface_set, &short, &mut trans, &mut err);
        assert_eq!(res, Err(AR2_TRACKING_ERR_FRAME_TOO_SMALL));
    }

    #[test]
    fn extract_visible_features_reports_candidate_overflow() {
        let lt = test_param_lt();
        let features = AR2FeaturePoints {
            coord: vec![AR2FeatureCoord::default(); AR2_TRACKING_CANDIDATE_MAX + 1],
            scale: 0,
            maxdpi: 1.0e9,
            mindpi: 0.0,
        };
        let surface_set = AR2SurfaceSet {
            surface: vec![crate::ar2::surface::AR2Surface {
                feature_set: Some(AR2FeatureSet {
                    list: vec![features],
                }),
                ..Default::default()
            }],
            ..Default::default()
        };
        // Camera looking at the marker front-on: the backface dot product is -1.
        let wtrans1 = [[
            [1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0, 100.0],
        ]];
        let mut candidate = vec![AR2TemplateCandidate::default(); AR2_TRACKING_CANDIDATE_MAX + 1];
        let mut candidate2 = candidate.clone();

        let res =
            extract_visible_features(&lt, &wtrans1, &surface_set, &mut candidate, &mut candidate2);

        assert_eq!(res, Err("Feature candidates overflow"));
        assert_eq!(candidate[AR2_TRACKING_CANDIDATE_MAX].flag, -1);
        assert_eq!(candidate[AR2_TRACKING_CANDIDATE_MAX - 1].flag, 0);
    }
    // ---- ar2_select_template random branch (#257) ----

    /// Candidate list with the given flags (each `num` = its index),
    /// followed by the `flag == -1` terminator.
    fn cands(flags: &[i32]) -> Vec<AR2TemplateCandidate> {
        let mut v: Vec<AR2TemplateCandidate> = flags
            .iter()
            .enumerate()
            .map(|(i, &flag)| AR2TemplateCandidate {
                num: i as i32,
                flag,
                ..Default::default()
            })
            .collect();
        v.push(AR2TemplateCandidate {
            flag: -1,
            ..Default::default()
        });
        v
    }

    /// Empty previous-feature list (terminator only).
    fn no_prev() -> Vec<AR2TemplateCandidate> {
        cands(&[])
    }

    fn select_random(
        candidate: &mut [AR2TemplateCandidate],
        prev: &mut [AR2TemplateCandidate],
        rng: &mut AR2SelectRng,
    ) -> i32 {
        let mut pos = [[0.0f32; 2]; 4];
        ar2_select_template(candidate, prev, 4, &mut pos, 640, 480, rng)
    }

    #[test]
    fn select_random_is_deterministic_for_seed() {
        let run = || {
            let mut rng = AR2SelectRng::default();
            let mut candidate = cands(&[0; 20]);
            let mut prev = no_prev();
            (0..6)
                .map(|_| select_random(&mut candidate, &mut prev, &mut rng))
                .collect::<Vec<_>>()
        };
        let first = run();
        assert_eq!(first, run());
        // Seed 1: the first rand() is 0, so the first pick is index 0.
        assert_eq!(first[0], 0);
        let mut sorted = first.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), 6, "picks must be distinct: {first:?}");
    }

    #[test]
    fn select_random_picks_kth_available_in_list_order() {
        // Available: indices 1, 3, 4 (j = 3). Seed 0: first rand() is
        // 2049033599, k = (int)(3.0f * 2049033599.0f / 2^31) = 2, so the
        // third available candidate (index 4) is picked.
        let mut rng = AR2SelectRng::new(0);
        let mut candidate = cands(&[1, 0, 1, 0, 0]);
        let mut prev = no_prev();
        assert_eq!(select_random(&mut candidate, &mut prev, &mut rng), 4);
        assert_eq!(candidate[4].flag, 1);
        assert_eq!(candidate[1].flag, 0);
        assert_eq!(candidate[3].flag, 0);
    }

    /// Defensive path: with no k-th available candidate nothing is
    /// flagged and -1 is returned, as in C. `random_pick_index` (double
    /// formula) never yields k == j, so `ar2_select_template` cannot reach
    /// this; only the old float formula could.
    #[test]
    fn select_kth_available_without_kth_returns_minus_one() {
        let mut candidate = cands(&[0, 1, 0, 0, 0, 0]);
        let before = candidate.clone();
        assert_eq!(select_kth_available(&mut candidate, 5), -1);
        assert_eq!(candidate, before);
        assert_eq!(select_kth_available(&mut candidate, 4), 5);
    }

    #[test]
    fn select_random_returns_minus_one_without_consuming_rand_when_none_available() {
        let mut rng = AR2SelectRng::new(0);
        let mut prev = no_prev();
        let mut empty = cands(&[1, 1]);
        assert_eq!(select_random(&mut empty, &mut prev, &mut rng), -1);
        // The next pick still sees the first rand() after srand(0).
        let mut candidate = cands(&[1, 0, 1, 0, 0]);
        assert_eq!(select_random(&mut candidate, &mut prev, &mut rng), 4);
    }

    /// C: `s++` runs before `if( j == 0 ) return -1;`, so a random-branch
    /// entry with nothing available still advances the reseed counter by
    /// one (this keeps the 128-pick reseed phase) while flagging nothing.
    #[test]
    fn select_random_with_none_available_advances_counter_only() {
        let mut rng = AR2SelectRng::new(0);
        let mut prev = no_prev();
        let mut all_used = cands(&[1, 1, 1]);
        let before = all_used.clone();
        assert_eq!(select_random(&mut all_used, &mut prev, &mut rng), -1);
        assert_eq!(all_used, before, "nothing may be flagged");

        // Only the -1 terminator: same outcome, one more tick.
        let mut terminator_only = cands(&[]);
        assert_eq!(select_random(&mut terminator_only, &mut prev, &mut rng), -1);

        let mut expected = AR2SelectRng::new(0);
        expected.tick();
        expected.tick();
        assert_eq!(rng, expected, "two ticks, no rand() consumed");
    }

    /// With no visible features both candidate lists are empty: the first
    /// pick fails, `ar2_tracking` retries `candidate2` (C: `candidatePtr =
    /// candidate2`), that fails too, and tracking stops with -3.
    #[test]
    fn ar2_tracking_retries_candidate2_then_stops_when_both_empty() {
        let mut lt = test_param_lt();
        let mut handle = AR2Handle::new(200, 200, ARPixelFormat::MONO);
        handle.cparam_lt = &mut lt;
        let mut surface_set = AR2SurfaceSet::default();
        surface_set.set_init_trans(&TRANS_Z100);
        let mut trans = [[0.0f32; 4]; 3];
        let mut err = 0.0f32;
        let frame = vec![0u8; 200 * 200];

        let res = ar2_tracking(&mut handle, &mut surface_set, &frame, &mut trans, &mut err);

        assert_eq!(res, Err(-3));
        assert_eq!(surface_set.cont_num, 0);
        assert_eq!(surface_set.prev_feature[0].flag, -1);
    }

    #[test]
    fn prev_feature_exhaustion_sets_terminator() {
        let mut rng = AR2SelectRng::default();
        let mut candidate = cands(&[0, 0]);
        // One previous feature with no matching candidate.
        let mut prev = cands(&[0]);
        prev[0].snum = 9;
        assert!(select_random(&mut candidate, &mut prev, &mut rng) >= 0);
        assert_eq!(prev[0].flag, -1);
    }

    #[test]
    fn prev_feature_match_does_not_touch_rng() {
        let mut rng = AR2SelectRng::new(7);
        let fresh = rng.clone();
        let mut candidate = cands(&[0, 0, 0]);
        let mut prev = cands(&[0]);
        prev[0].num = 2;
        assert_eq!(select_random(&mut candidate, &mut prev, &mut rng), 2);
        assert_eq!(rng, fresh);
    }

    #[test]
    fn handle_select_seed_defaults_to_one_and_is_settable() {
        let mut handle = AR2Handle::new(64, 48, ARPixelFormat::MONO);
        assert_eq!(handle.select_rng.seed(), 1);
        handle.set_select_seed(5);
        assert_eq!(handle.select_rng.seed(), 5);
        assert_eq!(handle.select_rng, AR2SelectRng::new(5));
    }
}
