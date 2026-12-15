/*
 * run.js
 * WebARKitLib-rs — jsartoolkitNFT-Node cross-stack parity bridge
 *
 * Refs: jsartoolkitNFT#584 Track 2, WebARKitLib-rs#170, #166 Track B.
 *
 * Drives the Node entry point of @webarkit/jsartoolkit-nft over the
 * same fixtures used by the Rust corner-error gate, captures the
 * marker IDs + transformation matrices it reports, and writes a
 * paste-friendly `expected-js.json` sidecar.
 *
 * The Rust integration test `crates/core/tests/cross_stack_parity.rs`
 * consumes this sidecar and compares it against what `RustFreakMatcher`
 * + `CppFreakMatcher` produce on the same frames.
 *
 * Workflow:
 *   1. `npm install` inside this directory.
 *   2. `npm run regen` (or `node run.js`).
 *   3. Inspect `expected-js.json`. Commit it together with any
 *      Rust-side changes that depend on it.
 *
 * Run from this directory; the script changes cwd to
 * `crates/core/examples/Data/` so jsartoolkitNFT-Node's Emscripten
 * NODEFS sees the marker assets at the relative paths it expects
 * (`camera_para.dat`, `pinball.fset3`, `pinball.fset`, `pinball.iset`).
 */

'use strict';

const path = require('path');
const fs = require('fs');
const sharp = require('sharp');
const jsartoolkitNFT = require('@webarkit/jsartoolkit-nft/node');

const SCRIPT_DIR = __dirname;
const REPO_ROOT = path.resolve(SCRIPT_DIR, '..', '..');
const DATA_DIR = path.join(
    REPO_ROOT, 'crates', 'core', 'examples', 'Data'
);

// Fixtures to drive. Add more here as they are added to the corner-error
// gate; the Rust test discovers them by matching against this list's
// `name` field.
//
// Width / height are the post-resize dimensions used by the Rust gate
// (camera_para.dat is rescaled to match in both stacks).
const FIXTURES = [
    { name: 'pinball-demo.jpg', width: 2000, height: 1500 },
    // Additional fixtures (e.g. screen-capture seq* shots) can be added
    // here when they're known to be cleanly matched by jsartoolkitNFT.
];

const MARKER_BASE = 'pinball';  // ↔ pinball.{fset, fset3, iset}
const CAMERA_FILE = 'camera_para.dat';
// Number of process() calls on the (static) frame. The pose recorded
// is the FIRST `getNFTMarker` event, which fires on the first call
// that succeeds. NOTE: that pose is AR2-TRACKED, not the raw KPM pose.
// In @webarkit/jsartoolkit-nft@1.10.0 one process() call runs
// detectNFTMarker() (kpmMatching → kpmGetResult → ar2SetInitTrans with
// the KPM camPose) and then getNFTMarker(i), which runs ar2TrackingMod
// on the SAME frame and returns its refined `trans` (filtering is off
// by default). getNFTMarker fires only if that tracking succeeds
// (`found = 1`), and `error` is the AR2 tracking error. The Rust gates
// compare their KPM-only pose against it; see
// docs/design/issue-215-wasm-video-nft.md §5.3.1.
const PROCESS_ITERATIONS = 10;

function nowIso() {
    return new Date().toISOString();
}

/**
 * Run one fixture through jsartoolkitNFT-Node, return the matched
 * marker ID + transformation matrix (as observed via getNFTMarker).
 */
async function processFixture(fixture) {
    const arControllerNFT = await new jsartoolkitNFT.ARControllerNFT(
        fixture.width, fixture.height, '/' + CAMERA_FILE);
    const ar = await arControllerNFT._initialize();

    const rgbaBuf = await sharp(fixture.name)
        .ensureAlpha()
        .raw()
        .toBuffer();
    const imageData = new Uint8Array(rgbaBuf.buffer);

    // Record the FIRST getNFTMarker event: KPM detection followed by
    // AR2 tracking on the same frame (see PROCESS_ITERATIONS above).
    // This AR2-tracked pose is what the Rust gates compare against.
    let firstMarker = null;
    ar.on('getNFTMarker', (e) => {
        if (firstMarker === null) {
            firstMarker = JSON.parse(JSON.stringify(e.data.marker));
        }
    });

    return new Promise((resolve, reject) => {
        ar.loadNFTMarker(MARKER_BASE, (id) => {
            try {
                ar.trackNFTMarkerId(id);
                const nftData = ar.getNFTData(ar.id, 0);
                const cameraMatrix = ar.getCameraMatrix();
                for (let i = 0; i < PROCESS_ITERATIONS; i++) {
                    ar.process(imageData);
                }
                // Give event listeners a tick to flush.
                setTimeout(() => {
                    resolve({
                        loaded_marker_id: id,
                        nft_data: nftData,
                        camera_matrix: Array.from(cameraMatrix),
                        first_match: firstMarker,
                    });
                }, 50);
            } catch (e) {
                reject(e);
            }
        });
    });
}

async function main() {
    // Ensure the Emscripten NODEFS sees the marker assets at the
    // expected relative paths.
    process.chdir(DATA_DIR);
    console.error(`[bridge] cwd = ${process.cwd()}`);

    const pkgVersion = require(
        '@webarkit/jsartoolkit-nft/package.json'
    ).version;
    console.error(
        `[bridge] using @webarkit/jsartoolkit-nft@${pkgVersion}`
    );

    const results = {};
    for (const fixture of FIXTURES) {
        console.error(`[bridge] processing ${fixture.name}...`);
        try {
            results[fixture.name] = await processFixture(fixture);
        } catch (e) {
            console.error(
                `[bridge] ERROR on ${fixture.name}: ${e.message || e}`
            );
            results[fixture.name] = { error: String(e) };
        }
    }

    const sidecar = {
        schema: 1,
        generated_with:
            `@webarkit/jsartoolkit-nft@${pkgVersion} via ` +
            `tools/jsartoolkitnft-bridge/run.js`,
        generated_at: nowIso(),
        notes:
            'JS-stack reference output for the cross-stack parity ' +
            'gate. As of jsartoolkitNFT@1.10.0 the WASM ships the ' +
            'post-WebARKitLib#39 (std::map) matcher: tier-1 (matched_id) ' +
            'agrees across JS / native-C++ / Rust. first_match.pose is ' +
            'the AR2-tracked pose (KPM + ar2SetInitTrans, then ' +
            'ar2TrackingMod on the same frame), while the Rust gates ' +
            'compare a KPM-only pose against it. That is the leading ' +
            '(unmeasured) explanation of the ~0.02-0.06 rotation-element ' +
            'gap; no lens-distortion LUT on the Rust side and ' +
            'Emscripten-vs-native C++ arithmetic are possible, ' +
            'unisolated contributors. Regenerate this ' +
            'sidecar whenever the @webarkit/jsartoolkit-nft dependency ' +
            'in package.json is bumped.',
        per_frame: results,
    };

    const outPath = path.join(SCRIPT_DIR, 'expected-js.json');
    fs.writeFileSync(outPath, JSON.stringify(sidecar, null, 2) + '\n');
    console.error(`[bridge] wrote ${outPath}`);
}

main().catch((e) => {
    console.error('[bridge] FATAL:', e);
    process.exit(1);
});
