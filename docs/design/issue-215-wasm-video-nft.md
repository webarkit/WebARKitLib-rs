# Issue #215 Design Doc — WASM WebWorker Live Video NFT Pipeline & Camera Intrinsics Alignment

**Status**: Implemented & Approved  
**Branch**: `feat/wasm-video-nft-215`  
**Parent Issue**: [#215](https://github.com/webarkit/WebARKitLib-rs/issues/215)  
**Author**: Walter Perdan ([@kalwalt](https://github.com/kalwalt))  
**Date**: 2026-08-23  

---

## 1. Problem Statement & Objectives

Goal 5 of Issue [#215](https://github.com/webarkit/WebARKitLib-rs/issues/215) targets creating a full real-time Natural Feature Tracking (NFT) WebAssembly demonstration (`simple_video_nft_example.html`) that tracks target markers in live camera video streams.

### Key Objectives & User Feedback Addressed:
1. **Performance**: Heavy WASM keypoint feature matching (KPM FREAK) and AR2 template tracking must run on a background thread to prevent UI freezing and maintain **60+ FPS main-thread UI rendering**.
2. **2D Bounding Quad & Pose Alignment**: Fix target corner ordering and 3D coordinate space origin projection ($p0 = (0,0,0)$ at Bottom-Left, $p1 = (W_{\text{mm}},0,0)$ at Bottom-Right).
3. **Camera Intrinsics API**: Expose native WASM camera intrinsics (`[fx, fy, cx, cy]`) and $4 \times 4$ OpenGL projection matrix matching `jsartoolkitNFT`'s `threejs_worker.js`.
4. **Static Image vs. Live Webcam FOV Lens Compensation**: Account for field-of-view differences between static calibration files (`camera_para.dat` narrow ~55° FOV) and physical live webcams (~61°–72° FOV).

---

## 2. Architecture & Implementation

### 2.1 Dedicated WebWorker Pipeline (`crates/wasm/www/nft.worker.js`)
- Dynamically imports `webarkitlib_wasm.js` inside a background ES module WebWorker.
- Manages state machine: `SEARCHING` (throttled KPM detection) $\leftrightarrow$ `TRACKING` (per-frame AR2 template tracking).
- Transfers RGBA pixel buffers using zero-copy `ArrayBuffer` transferables (`postMessage(msg, [buffer])`), eliminating main-thread serialization overhead.

### 2.2 WASM Projection Matrix & Camera Intrinsics API (`crates/wasm/src/lib.rs`)
Added `#[wasm_bindgen]` export methods to `WasmNFTHandle` and `WasmKpmHandle`:
- `get_camera_intrinsics() -> Result<Box<[f32]>, JsValue>`: Returns `[fx, fy, cx, cy]` directly from `camera_para.dat`.
- `get_projection_matrix(near: f32, far: f32) -> Result<Box<[f32]>, JsValue>`: Computes the column-major $4 \times 4$ OpenGL camera projection matrix (16 floats) matching `arglCameraFrustumRH` (`lib/SRC/AR/paramGL.c`).

Both are thin wrappers over the free functions `intrinsics_from` / `projection_from`, so the
math lives in exactly one place and is shared by `WasmNFTHandle` and `WasmKpmHandle`. Both
return `Err` rather than a zero-filled buffer when no camera parameters are loaded, and
`get_projection_matrix` additionally rejects any frustum that is not `0 < near < far` — the
old form emitted `inf`/`NaN` straight into the render path when `far == near`.

```rust
fn projection_from(param: &ARParam, near: f32, far: f32) -> Result<Box<[f32]>, String> {
    // ... validation of near/far and frame size ...
    let w = (param.xsize - 1) as f32;
    let h = (param.ysize - 1) as f32;
    let mut proj = vec![0.0f32; 16];
    proj[0] = 2.0 * fx / w;
    proj[4] = 2.0 * skew / w;
    proj[5] = 2.0 * fy / h;
    proj[8] = 1.0 - (2.0 * cx / w);   // negated w.r.t. the naive OpenCV -> GL form
    proj[9] = (2.0 * cy / h) - 1.0;
    proj[10] = -(far + near) / (far - near);
    proj[11] = -1.0;
    proj[14] = -(2.0 * far * near) / (far - near);
    Ok(proj.into_boxed_slice())
}
```

**Sign conventions** follow `arglCameraFrustumRH` exactly:

- The C code flips the image y-axis (`icpara[1][i] = (h-1)*icpara[2][i] - icpara[1][i]`) and
  then negates the row. For the focal term the two negations cancel, so `m[5]` is
  $+2 f_y / (h-1)$; for the centre term they cancel too, giving $m[9] = 2 c_y / (h-1) - 1$.
- `m[8]` is $1 - 2 c_x / (w-1)$, i.e. **negated** relative to the naive form. This is invisible
  for a centred principal point and only shows up once $c_x$ is off-centre — see the
  `projection_x_shift_is_negated_relative_to_y` unit test, which is the only configuration that
  distinguishes the two conventions.
- Denominators are $w-1$ / $h-1$, not $w$ / $h$, matching the C.
- The `arParamDecompMat` step is skipped: `ARParam::load` yields a matrix whose extrinsic part
  is the identity, so `icpara == mat` and the trailing `q * trans` multiply reduces to `q`.

### 2.2.1 Isotropic Camera Parameter Scaling (`scale_param_isotropic`)

`arParamChangeSize` scales rows 0 and 1 anamorphically by $(s_x, s_y)$. That breaks
$f_x = f_y$ the moment the requested frame aspect differs from the calibration aspect
(a 16:9 webcam stream against a 4:3 `camera_para.dat`), so the focal lengths are instead
scaled **isotropically** by the height ratio.

This assumes the wider frame is a horizontal **field-of-view extension** of the calibration,
not a vertical crop — the extra width adds scene rather than stretching it. The principal
point is therefore carried across proportionally in each axis independently.

Column 3 (the translation terms) is scaled along with the rest of its row, as
`arParamChangeSize` does for `col in 0..4`: those terms are non-zero whenever the calibration
encodes a camera offset, and silently dropping them skews every pose.

### 2.3 Camera Field-of-View (FOV) Lens Calculation (`simple_video_nft_example.html`)
To bridge the gap between static test images (captured on narrow calibrated lenses) and live webcams:
- **Pinhole Camera FOV Formula**:
  $$f_x = \frac{W}{2 \cdot \tan\left(\frac{\theta_{\text{FOV}}}{2}\right)}$$
- **Camera Lens Preset Selector**:
  - `Auto / Standard Webcam (~61° FOV)`: $f_x = \text{canvasWidth} / (2 \cdot \tan(30.5^\circ)) \approx 543 \text{ px}$ (Matches physical USB / laptop webcams).
  - `Laptop Wide Angle (~72° FOV)`: $f_x = \text{canvasWidth} / (2 \cdot \tan(36^\circ)) \approx 440 \text{ px}$.
  - `Calibrated File (camera_para.dat ~55° FOV)`: Uses exact $f_x = 609.4$ from `camera_para.dat` (Matches `pinball-demo.jpg` static test image 100%).

### 2.4 Webcam Resolution Presets & Soft Constraints
To support modern 16:9 webcam streams with smooth cross-device fallback:
- **Resolution Selector**:
  - `1280x720` — **1280×720 (HD 16:9, Default)**: Modern high-definition standard.
  - `1920x1080` — **1920×1080 (FHD 16:9)**: Full HD widescreen.
  - `640x480` — **640×480 (VGA 4:3)**: Classic legacy aspect ratio.
  - `640x360` — **640×360 (SD 16:9)**: Low-bandwidth mobile widescreen.
  - `auto` — **Auto / Native Default**: Browser-negotiated default resolution.
- **`getUserMedia` Soft Constraints**: Employs `{ width: { ideal: W }, height: { ideal: H } }` so the browser gracefully falls back to the nearest supported mode on constrained hardware without throwing exceptions.
- **Dynamic Form Management**: Automatically disables resolution settings when "Static Test Image" is active or while pipeline tracking is in progress.

## 3. The "Right Edge Overshoot" Root Cause, Mathematics & Verification

During testing of the live video NFT example, we investigated a subtle visual divergence: while the 3D bounding box superimposed with 100% precision in "Static Test Image" mode (`pinball-demo.jpg`), in "Live Camera" mode tracking a printed sheet of paper, the green bounding quad's right edge overshot past the right boundary of the physical paper.

### 3.1 Digital Marker Dimensions & DPI Mathematics
When an NFT dataset (`.iset`, `.fset`, `.fset3`) is generated from a source image, ARToolKit stores the base scale resolution and the target DPI:
- **Base Digital Resolution**: $893 \times 1117\text{ px}$
- **Target DPI**: $120\text{ DPI}$

From these values, the physical world metric dimensions in 3D space ($Z = 0$ marker plane) are derived:
$$W_{\text{mm}} = \frac{893\text{ px}}{120\text{ DPI}} \times 25.4\text{ mm/inch} = \mathbf{189.02\text{ mm}}$$
$$H_{\text{mm}} = \frac{1117\text{ px}}{120\text{ DPI}} \times 25.4\text{ mm/inch} = \mathbf{236.43\text{ mm}}$$

The inherent digital aspect ratio is:
$$\text{Aspect Ratio}_{\text{digital}} = \frac{893}{1117} = \mathbf{0.7995} \approx 0.80\text{ (4:5 ratio)}$$

### 3.2 The Paper Printout Distortion (A4 Aspect Ratio Trap)
Standard ISO 216 **A4 Paper** ($210\text{ mm} \times 297\text{ mm}$) has a geometric aspect ratio of:
$$\text{Aspect Ratio}_{\text{A4}} = \frac{210}{297} = \frac{1}{\sqrt{2}} \approx \mathbf{0.7071}$$

| Medium | Aspect Ratio ($W : H$) | Geometric Characteristics |
| :--- | :--- | :--- |
| **Digital Marker (`pinball`)** | **$0.7995$** ($\sim 4:5$) | Wider proportion |
| **Physical A4 Paper** | **$0.7071$** ($\sim 1:\sqrt{2}$) | Taller, narrower proportion |

When printing an image using standard operating system print dialogs (Windows Photo Viewer, macOS Preview, mobile print managers):
- The default option **"Fit picture to frame" / "Fit to Page"** scales the image to match the full height of the printable page area ($297\text{ mm}$).
- To accommodate margins without manual clipping, the printer driver compresses (squishes) the horizontal axis non-uniformly by $\approx 12\% - 15\%$.
- The physical printed image on the paper ends up measuring only $\sim 165\text{ mm}$ wide instead of the true $189.02\text{ mm}$ expected by the digital dataset.

### 3.3 Computer Vision Pipeline Reaction
1. **Feature Matching**: ARToolKit's KPM (FREAK descriptors) and AR2 template trackers match local gradient patterns (bumpers, flippers, letters) invariant to scale and slight affine deformation.
2. **Pose Estimation**: The PnP pose estimator aligns the coordinate origin $(0,0,0)$ with the bottom-left visual features of the marker ($X=0, Y=0$).
3. **Corner Projection**: The 3D bounding box projects the four physical corners:
   $$P_0 = (0, 0, 0), \quad P_1 = (189.02, 0, 0), \quad P_2 = (189.02, 236.43, 0), \quad P_3 = (0, 236.43, 0)$$
4. **The Overshoot**: Because the physical paper on the desk was compressed to $\sim 165\text{ mm}$, the projected right corners ($P_1, P_2$) land at the mathematically correct digital coordinate ($189.02\text{ mm}$), visually extending $\approx 24\text{ mm}$ past the right edge of the physical paper.

### 3.4 Empirical Proof: Smartphone Display Test
To definitively verify the hypothesis:
- The user displayed `pinball.jpg` directly on a smartphone screen (which displays pixels with a strict $1:1$ square aspect ratio and zero printer driver compression).
- When tracked by the live webcam, the green 3D bounding box aligned **with 100% pixel-perfect superimposition across all four borders**.
- This confirmed that the 3D-to-2D projection math, camera intrinsics ($[f_x, f_y, c_x, c_y]$), and WASM pose matrix $[R \mid t]$ are completely accurate.

### 3.5 Why JSARToolKitNFT Never Exposed This
In the upstream `jsartoolkitNFT` reference implementation (`examples/threejs_worker.js`):
- The visualization renders only a **single 3D sphere placed at the center coordinate**:
  $$X_{\text{sphere}} = \frac{W_{\text{mm}}}{2}, \quad Y_{\text{sphere}} = \frac{H_{\text{mm}}}{2}$$
- When a marker is squished horizontally on paper, the physical center remains at the geometric midpoint, completely masking the horizontal compression.
- `WebARKitLib.rs` is the first implementation to project the full outer perimeter bounding quad ($P_0 \to P_1 \to P_2 \to P_3$), exposing the physical printout distortion.

### 3.6 Production Architecture ($320 \times 240$ Downscaled Pipeline)
- **High-Performance 4:3 Padded Downscaling**: Downscaling video frames to max 320px (`pscale = 320 / max(vw, vh*4/3)`) and padding to 4:3 ensures WASM KPM keypoint detection and AR2 template tracking run in ~3.8 ms per frame (~22–30+ Worker FPS) while the UI maintains **134+ FPS**.
- **Coordinate Projection Inversion**: Reverse transformation `(uProc - ox) / pscale` accurately maps 3D projections from the padded processing buffer back to native canvas coordinates.
- **Clean API**: No manual slider hacks; physical marker dimensions ($W_{\text{mm}}$, $H_{\text{mm}}$) are used directly.
- **Visual Diagnostics**: Retained the magenta center tracking dot and 3D coordinate axes at $(0,0,0)$ to provide visual parity with `jsartoolkitNFT`.

---

## 4. Verification & Results

- **Unit Tests**: All **432 unit tests** in `webarkitlib-rs` passed cleanly.
- **WASM Builds**: Both `dist-std` (Scalar) and `dist-simd` (SIMD) packages built with `wasm-pack`.
- **UI Performance**: Main thread UI rendering runs at **135+ FPS**, while WASM tracking executes in the WebWorker background thread.
- **Git Commit**: Committed on branch `feat/wasm-video-nft-215` as commit `6249269`.

---

## 5. Goal 6 — Cross-Stack Pose Parity (WASM ↔ jsartoolkitNFT)

### 5.1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Put the WASM build in the cross-stack parity loop — run `pinball-demo.jpg` through `WasmKpmHandle::detect()` and gate its pose against the jsartoolkitNFT sidecar with the native gate's metric and tolerances.

**Architecture:** A `wasm-bindgen-test` integration test in `crates/wasm/tests/` bakes the fixture and sidecar into the test binary, decodes the JPEG in-wasm, calls the public JS-facing binding, deserializes its `JsValue` result, and applies the same tier-1 + element-wise pose check as `crates/core/tests/cross_stack_parity.rs`. A new `wasm-test` CI job runs it under Node. Preprocessing differences vs the native gate are investigated with throw-away scratch code and documented here (§5.4), not fixed.

**Tech Stack:** `wasm-bindgen-test` 0.3, `wasm-pack test --node --release`, `jpeg-decoder` 0.3, `serde_json` 1, `serde-wasm-bindgen` 0.6.

**Spec:** this section (design approved in session, 2026-12-14) + issue #215 Goal 6.

#### Global Constraints

- Tolerances are copied verbatim and never loosened: `POSE_ROT_TOL = 0.08`, `POSE_TRANS_TOL = 10.0` (mm).
- Fixture: `pinball-demo.jpg`, 2000×1500; `camera_para.dat` + `pinball.fset3` from `crates/wasm/www/assets/` (SHA-256 identical to `crates/core/examples/Data/`) — later switched to `crates/core/examples/Data/` after review (§5.2).
- No production-code changes (`rgba_to_gray`, `scale_param_isotropic`, detection/tracking untouched); no `expected-js.json` regen; no CHANGELOG edit.
- New files carry the LGPL-3.0 header from `.claude/HEADER.txt`.
- CI (D1): separate `wasm-test` job, parallel to `wasm-build`, same `actions/checkout` / `dtolnay/rust-toolchain` versions as `wasm-build`, `Swatinem/rust-cache` keyed for wasm32, `timeout-minutes: 20`, `wasm-pack test --node --release` from `crates/wasm`.
- D2: scalar build in CI; SIMD (`RUSTFLAGS=-C target-feature=+simd128`, `--features simd`) measured once manually and documented. D3: no WASM↔native-Rust assertion.
- STOP rule: if scalar WASM exceeds tolerance or is non-deterministic, or a preprocessing difference changes the matched id / eats the tolerance margin, stop and report before CI/docs/"Closes".

#### Review Focus

1. Sidecar entry missing or `first_match: null` → the test must **fail**, not skip (the native gate skips; the wasm gate must not pass vacuously).
2. `detect()` returning `null` (no match) → fail with a message naming the fixture.
3. JPEG decoded in a format other than RGB24 → fail loudly instead of building a garbage RGBA buffer.
4. Decoded size ≠ 2000×1500 (fixture swapped) → fail before detection.
5. A gate with no teeth → red phase must show a deliberate perturbation failing.

#### Task 1: WASM parity test

**Files:**
- Create: `crates/wasm/tests/cross_stack_parity.rs`
- Modify: `crates/wasm/Cargo.toml` (`[dev-dependencies]`: `jpeg-decoder = "0.3"`, `serde_json = "1"`)

**Interfaces:**
- Consumes: `WasmKpmHandle::new(&[u8], i32, i32)`, `load_ref_data(&[u8])`, `detect(&[u8]) -> Result<JsValue, JsValue>` returning `{ pose: [f32; 12], page: i32, error: f32 }` or `null`.
- Produces: `#[wasm_bindgen_test] fn wasm_pose_matches_jsartoolkitnft()`; test-local `pose_diff(&[[f32;4];3], &[[f32;4];3]) -> (f32, f32)` identical to the native one.

- [ ] **Step 1:** Write the test (`#![cfg(target_arch = "wasm32")]`): `include_bytes!` the three assets, `include_str!("../../../tools/jsartoolkitnft-bridge/expected-js.json")`, decode JPEG and `assert_eq!(info.pixel_format, PixelFormat::RGB24)` and dims `(2000, 1500)`, expand to RGBA (alpha 255), run new→load_ref_data→detect, `serde_wasm_bindgen::from_value` into a local `#[derive(Deserialize)] struct DetectResult { pose: Vec<f32>, page: i32, error: f32 }`, assert `page == js.first_match.id`, assert rot diff ≤ 0.08 and trans diff ≤ 10.0 with measured values in the messages, `console_log!` the diffs.
- [ ] **Step 2 (red):** temporarily set the comparison tolerance to `0.0` → run `wasm-pack test --node --release -- --test cross_stack_parity -- --nocapture` (cargo-build args after the first `--`, test-runner args after the second) → Expected: FAIL with the measured diffs printed. Revert.
- [ ] **Step 3 (green):** run `wasm-pack test --node --release` → Expected: 3 tests pass (2 in `kpm_detection`, 1 new). Run the new test 3× → identical diffs.
- [ ] **Step 4:** native checks: `cargo fmt --all -- --check`, `cargo clippy --all-targets --all-features -- --deny warnings` (with `LIBCLANG_PATH="C:\Program Files\LLVM\bin"`).
- [ ] **Step 5:** commit `test(wasm): cross-stack pose parity gate vs jsartoolkitNFT (#215)`.

#### Task 2: Preprocessing investigation (scratch only, results → §5.4)

- [ ] **Step 1:** Gray: on the decoded fixture compute max/mean |Δluma| for native-int `(77,150,29)>>8` vs scalar-float vs SIMD-int `(77,151,28)>>8`.
- [ ] **Step 2:** Pose impact: run native `KpmHandle` + `RustFreakMatcher` with each luma (camera scaled with `scale_param_isotropic`-equivalent math) and diff each pose against JS.
- [ ] **Step 3:** Camera: confirm `camera_para.dat` is 640×480, and that per-row sx/sy scaling and `scale_param_isotropic` produce bit-identical `mat` for 2000×1500; note whether `dist_factor` is rescaled by either.
- [ ] **Step 4:** SIMD run: `RUSTFLAGS="-C target-feature=+simd128" wasm-pack test --node --release -- --features simd` → record diffs.
- [ ] **Step 5:** Apply the STOP rule; otherwise continue.

#### Task 3: CI + docs

**Files:** Modify `.github/workflows/ci.yml`, this doc (§5.2–5.5), `tools/jsartoolkitnft-bridge/README.md`, `README.md` (roadmap #215 line).

- [ ] **Step 1:** Add the `wasm-test` job per Global Constraints.
- [ ] **Step 2:** Write §5.2 method, §5.3 results (scalar + SIMD), §5.4 findings, §5.5 how to run; bridge README "second consumer" note; README roadmap #215 → done.
- [ ] **Step 3:** CLAUDE.md §5 checks + `wasm-pack test --node --release` green; commit `chore(ci): …` and `doc(wasm): …`.
- [ ] **Step 4:** Code review, push, PR into `dev` titled `test(wasm): cross-stack pose parity gate vs jsartoolkitNFT (#215 Goal 6)`, body "Closes #215", Goal 5 commits 9653dfb, 4c94cf5, afa23f7, follow-up proposal (in-browser side-by-side page).

### 5.2 Method

`crates/wasm/tests/cross_stack_parity.rs` is a `wasm-bindgen-test` that runs under Node (`wasm-pack test --node --release`):

1. **Inputs** — `camera_para.dat`, `pinball.fset3` and `pinball-demo.jpg` are baked in with `include_bytes!` from `crates/core/examples/Data/` — the same files the native gate reads and the jsartoolkitNFT bridge fed to jsartoolkitNFT — so the gate and its reference always share one copy of the inputs (the browser demo's byte-identical copies in `crates/wasm/www/assets/` are not used by the test). The sidecar `tools/jsartoolkitnft-bridge/expected-js.json` is baked in with `include_str!`, so a regenerated sidecar is picked up automatically.
2. **Frame** — the JPEG is decoded in-wasm with `jpeg-decoder` 0.3 (the crate/version core already uses); the test asserts RGB24 and 2000×1500, then expands to RGBA with α = 255, i.e. what a canvas `ImageData` would hold.
3. **Pipeline** — only the public JS-facing binding is used: `WasmKpmHandle::new(camera, 2000, 1500)` → `load_ref_data(fset3)` → `detect(rgba)`. The returned `JsValue` is read back with `serde_wasm_bindgen::from_value` into a mirror of `{ pose, page, error }`. This exercises the same preprocessing functions (`rgba_to_gray`, `scale_param_isotropic`) and wasm32 codegen a browser consumer gets — with two caveats: the frame comes from `jpeg-decoder`, not the browser's image decoder (§5.4 c), and CI runs only the scalar build while the npm package also ships the SIMD build (measured manually, §5.3).
4. **Metric** — identical to the native gate (`crates/core/tests/cross_stack_parity.rs`): tier-1 matched page id must equal the JS `first_match.id`; then element-wise max |Δ| over the nine rotation elements and, separately, the three translation elements. The two poses compared are not the same kind: the Rust side is a **KPM-only** pose, the JS `first_match.pose` is **AR2-tracked** (§5.3.1).
5. **Tolerances** — the native gate's, unchanged: `POSE_ROT_TOL = 0.08`, `POSE_TRANS_TOL = 10.0` mm. They are sized empirically to cover the observed Rust/C++-vs-JS gap (inter-stack BHC envelope plus the KPM-vs-AR2-tracked reference difference and the other contributors in §5.3.1); their rationale lives with the native constants, and the WASM gate does not get its own envelope.
6. **No vacuous pass** — unlike the native gate (which skips a frame without `first_match`), a missing sidecar entry, a missing `first_match`, a `null` detection or a non-finite pose element (NaN/∞ would otherwise slip through the `max`-based metric) fails the test.

### 5.3 Results

Fixture `pinball-demo.jpg`, reference `@webarkit/jsartoolkit-nft@1.10.0` (JS `first_match.error` 0.7387, an AR2 tracking error — not comparable with the KPM error column below). Each build was run ≥ 2× with bit-identical output.

| Build | page (JS = 0) | KPM error | max rot Δ vs JS (tol 0.08) | max trans Δ vs JS (tol 10 mm) |
|---|---|---|---|---|
| WASM scalar (CI) | 0 | 3.6187 | **0.022938** | **5.9234 mm** |
| WASM SIMD (`+simd128`, `--features simd`) | 0 | 3.6190 | 0.022936 | 5.9225 mm |

Headroom: rotation uses ~29 % of its tolerance, translation ~59 %. The worst rotation element is `pose[2][1]` (WASM 0.36364 vs JS 0.34070, Δ 0.022938); the worst translation element is `t_z` (589.99 vs 584.07 mm, ~1 %). For context, the native gate's docs record ~0.058 worst-case rotation drift for native C++ vs this same JS reference — the WASM build sits well inside the envelope that gate already accepts.

Red phase: with both tolerances temporarily set to 0 the test failed on the rotation assert with the numbers above, confirming the gate has teeth.

#### 5.3.1 Why a residual gap exists: KPM pose vs AR2-tracked pose

The gate compares two different kinds of pose. The Rust side (`WasmKpmHandle::detect` here, `kpm_matching` in the native gate) stops after KPM. The JS reference goes one step further. Verified in the `@webarkit/jsartoolkit-nft@1.10.0` sources (`src/ARControllerNFT_node.ts` and `emscripten/ARToolKitJS.cpp` at tag `1.10.0`):

1. `ARControllerNFT.process()` calls `detectNFTMarker()`: `kpmMatching` → `kpmGetResult` → for a valid result, `ar2SetInitTrans(surfaceSet[page], kpmResult.camPose)`.
2. In the same `process()` call it calls `getNFTMarker(i)`, i.e. `getNFTMarkerInfo`, which runs `ar2TrackingMod` on the **same frame** and returns its refined `trans` as `pose`. `withFiltering` defaults to `false`, so the pose is not low-pass filtered.
3. If tracking fails, `detectedPage` resets to −2 and `found = 0`. The `getNFTMarker` event is dispatched only `if (nftMarkerInfo.found)`.

So the sidecar's `first_match` (`found = 1`, `error = 0.7387`) is the **AR2-tracked pose** after one tracking pass seeded by KPM, and its `error` is AR2's template-matching error. **This is the leading explanation of the residual gap** (a hypothesis, not yet measured): AR2 refines the KPM pose against the image templates, so even a bit-identical KPM stage would not reproduce the JS pose.

**The JS AR2 pose and error are one sample of a stochastic process.** Past the fourth template, C's `ar2SelectTemplate` picks templates at random with `rand()`, seeded by `srand(time(NULL))` (and reseeded every 128 picks); jsartoolkitNFT inherits that through Emscripten. The bridge also keeps the **first success** out of `PROCESS_ITERATIONS` = 10 `process()` calls on the static frame (`tools/jsartoolkitnft-bridge/run.js`). Re-running the bridge can therefore give a different `first_match` pose and `error`. The Rust port has been deterministic since #257 (musl `rand()`, per-handle seed, default 1), but it cannot reproduce the JS sample unless the JS side is run with a known seed too. The tolerances below are unchanged.

**Other contributors — not isolated.**

- **Lens distortion.** Neither Rust gate undistorts: both build `ARParamLT::new_basic` (identity observed↔ideal LUT) and do not rescale `dist_factor`. jsartoolkitNFT builds a real distortion LUT (`arParamLTCreate`), which affects both its KPM keypoints and AR2's template projection (§5.4).
- **Emscripten-vs-native arithmetic in jsartoolkitNFT's C++.** Possible, but not measured here. The ~10⁻⁵ native↔WASM delta in §5.4 (a) compares *Rust* native with *Rust* wasm32; it says nothing about jsartoolkitNFT's C++ compiled by Emscripten vs native C++, so it neither confirms nor rules this out.

None of this split has been measured. Rust's own `ar2_tracking` gives no AR2 pose to compare on this frame yet. Since #256 the first frame does reach the ICP pose solve (8 matched templates at the default seed, #257), but it returns `Err(-4)`: the converged ICP error (7.08) is above `tracking_thresh` (2.0). The robust-ICP port (#252) and the AR2 parameter alignment with jsartoolkitNFT (#253) are what should turn that into a pose to compare. The tolerances (`POSE_ROT_TOL` 0.08, `POSE_TRANS_TOL` 10 mm) are unchanged; they are sized empirically and cover the combined gap without attributing it to any single cause.

**Follow-up that would quantify it:** capture jsartoolkitNFT's raw KPM pose and its first AR2-tracked pose on the same frame and compare the Rust pose against both. The JS API does not expose the KPM pose (`detectNFTMarker` returns only the result count), so this needs an extra export or an instrumented jsartoolkitNFT build. It belongs with the AR2 parity work in #253.

### 5.4 Findings — preprocessing differences vs the native gate

Measured with throw-away scratch code (native `KpmHandle` + `RustFreakMatcher`, release build, Windows x86-64; not committed). None changes the matched id or meaningfully eats the tolerance margin, so no production code was changed.

**(a) Gray conversion — three formulas, all within 1 grey level.**

| Path | Formula |
|---|---|
| Native gate | integer `(77R + 150G + 29B) >> 8` (truncating) |
| WASM scalar (`rgba_to_gray_scalar`) | float `0.2989R + 0.5870G + 0.1140B + 0.5` |
| WASM SIMD (`rgba_to_gray_simd_wasm`, `simd-image` + simd128) | integer `(77R + 151G + 28B + 128) >> 8` (rounding) |

On the fixture, max |Δluma| = 1 for every pair; native-int vs float differ on 36.0 % of pixels, float vs SIMD-rounded on 9.1 % (verified: the SIMD build's output equals the rounded formula on 100 % of pixels). Pose impact, native pipeline, same camera:

| Luma fed to native Rust KPM | page | KPM error | rot Δ vs JS | trans Δ vs JS |
|---|---|---|---|---|
| native-gate int `(77,150,29)>>8` | 0 | 5.0903 | 0.025497 | 5.7585 mm |
| WASM-scalar float | 0 | 3.6191 | 0.022936 | 5.9229 mm |
| sensitivity probe: truncating `(77,151,28)>>8` | 0 | 5.0842 | 0.025469 | 5.7568 mm |

Switching int ↔ float moves the pose by ≤ 0.0143 (rot) / 0.27 mm (trans) — a 1-grey-level change on a third of the pixels reshuffles a few FREAK keypoints, nothing more. It changes the KPM reprojection error noticeably (5.09 vs 3.62) but not the gate outcome. **Native Rust fed the same float luma as WASM agrees with the WASM scalar pose to 1.8 × 10⁻⁵ (rot) / 0.0005 mm (trans)**: the wasm32 codegen of the KPM pipeline is effectively native-equivalent.

**(b) Camera parameters — bit-identical for this fixture.** `camera_para.dat` is 640×480. The native gate scales row 0 by `sx = 2000/640` and row 1 by `sy = 1500/480`; `scale_param_isotropic` scales focal/skew by `h/ysize` and principal point/translation by per-axis ratios. Both ratios are exactly 3.125 in f64, so all eight scaled `mat` entries are bit-identical (checked with `to_bits()`). The paths diverge only for frames whose aspect differs from the calibration's 4:3 (e.g. 16:9 webcams), which is precisely the case `scale_param_isotropic` exists for (§2.2.1).

**Shared by both Rust gates (not a WASM-vs-native difference):** neither path rescales `dist_factor`, and both build `ARParamLT::new_basic` (identity observed↔ideal lookup table), so KPM keypoints are not undistorted. jsartoolkitNFT builds a real distortion LUT (`arParamLTCreate`) from the rescaled parameters. This is a possible contributor to the residual Rust/C++-vs-JS gap — the leading hypothesis is that the JS reference is AR2-tracked (§5.3.1); neither is isolated — and a candidate follow-up, out of scope here.

**(c) JPEG decode differs per build.** `jpeg-decoder` has per-architecture IDCT/colour paths: the decoded RGB bytes differ between native x86-64, wasm32 scalar and wasm32 simd128 (different FNV hashes). The end-to-end numbers in §5.3 already include this; combined with codegen it accounts for the 1.8 × 10⁻⁵ native↔WASM delta above. The JS reference itself was decoded by `sharp` (libjpeg-turbo), a fourth decoder.

### 5.5 How to run locally

From `crates/wasm` (needs `wasm-pack` and the `wasm32-unknown-unknown` target; no C++ toolchain or submodule needed):

```sh
# scalar build — what CI runs (job `wasm-test`)
wasm-pack test --node --release

# print the measured diffs
wasm-pack test --node --release -- --test cross_stack_parity -- --nocapture

# SIMD build (manual; not in CI)
RUSTFLAGS="-C target-feature=+simd128" \
  wasm-pack test --node --release -- --features simd --test cross_stack_parity -- --nocapture
```

Arguments after the first `--` go to `cargo build`; arguments after the second `--` go to the wasm-bindgen test runner. If the test fails after a sidecar regeneration, compare against the native gate first — both consume the same `expected-js.json`.
