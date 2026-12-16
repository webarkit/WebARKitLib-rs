# AR2 deterministic template selection (#257) — design

## Intent

`ar2_select_template` falls back to an OS-seeded `rand::rng()` once the
four geometric picks are done, so the per-frame tracking result (match
count, ICP error, success vs `Err(-4)`) changes from run to run on the
same input. #252 and #253 need deterministic numbers to measure against.

## Goals

- Replace the OS RNG with musl's `rand()` LCG (the generator Emscripten,
  and so jsartoolkitNFT, uses), held per `AR2Handle`, default seed 1,
  settable with `set_select_seed(u32)` (srand semantics: `state = s - 1`
  computed in 32 bits as in musl, so `srand(0)` gives `0xFFFF_FFFF`).
- Replicate C's selection exactly:
  `k = (int)((double)j * rand() / ((double)RAND_MAX + 1.0))` in f64, then
  the k-th still-unflagged candidate in list order. This is the formula
  of upstream WebARKitLib since b4ed3d9 (the commit jsartoolkitNFT pins)
  and of master 22b1a39. With it `k <= j - 1` always, so a k-th candidate
  always exists; the "no k-th candidate → -1, nothing flagged" path is
  kept as a defensive branch, documented as unreachable.
  - Revised 2026-12-16 (review on #258): the first version used the
    float formula `(float)j * rand() / (RAND_MAX + 1.0F)` from this
    repo's WebARKitLib submodule pin 2c9f630. That formula rounds to f32
    and can give k == j for rand() near RAND_MAX (e.g. j = 5,
    rand() = 2147483584); upstream moved to double by b4ed3d9, and the
    port follows upstream and the JS parity target. Bumping the
    submodule pin is a separate follow-up.
- Mirror `prevFeature[0].flag = -1` once the previous-feature list is
  exhausted.
- `ar2_tracking_regression` becomes deterministic with an exact match
  count; re-measure Rust defaults and jsartoolkitNFT values at the
  default seed and over seeds 1..=50.
- `rand` and `imageproc` move to `[dev-dependencies]` (separate commit).
- The four doc updates listed in #257.

## Non-goals

- Any other change to tracking behaviour; ICP stays as is (#252).
- Bit-identical sequences with jsartoolkitNFT (JS seeds from `time()`).

## Decisions (agreed 2026-12-15; naming and doc location adjusted 2026-12-16)

- **D1 — reseed every 128 picks, C-faithful.** The handle keeps C's
  counter `s`; when `s == 0` before a pick, reseed with the stored seed,
  then `s++`, wrapping at 128. Within one wall-clock second this is
  exactly what C does. The counter advances even when the pick returns
  -1 (no available candidates), as in C.
  - Alternative rejected: one continuous sequence. Simpler, but it
    drifts from C on long videos for no benefit. Neither option changes
    any single-frame measurement: at most 6 (defaults) or 12 (JS values)
    random picks happen per frame, far below 128.
- **D2 — state per `AR2Handle`.** C's counter and RNG are process-wide
  statics; per-handle state is a deliberate, documented divergence, safe
  with several handles and in wasm.
- **D3 — `imageproc` to dev-dependencies in this PR**, own commit. It is
  only used by examples; with `rand` gone from normal deps nothing needs
  it for wasm32.

## Shape

- `crates/core/src/ar2/select_rng.rs` (new): `MuslRand` (`u64` state,
  `srand`, `rand`), `RAND_MAX`, and `AR2SelectRng { seed, rng: MuslRand,
  counter }` with `tick()` (applies the reseed rule, once per random-branch
  entry) and `next_rand()`.
- `AR2Handle` gains `select_rng: AR2SelectRng` (default seed 1) and
  `set_select_seed(u32)` (resets the counter, so the next pick reseeds).
- `ar2_select_template` gains `rng: &mut AR2SelectRng` (public signature
  change, one internal caller). The index computation is a pure helper
  `random_pick_index(j: i32, r: i32) -> i32` so its bounds are
  unit-testable with a forced `rand()` value. A -1 from the random branch
  makes `ar2_tracking` stop selecting templates for that frame (after the
  `candidate2` retry), exactly as in C.
- `select_rng.rs` carries the LGPL header and `/// C equivalent:` notes:
  musl `srand`/`rand`; the function-static counter `s` and
  `srand(time(NULL))` in `ar2SelectTemplate`.

## Testing

- LCG reference values after `srand(1)` and `srand(0)` (from the upstream
  musl formula, including its 32-bit `s-1`), cross-checked against an
  Emscripten 4.0.19 build together with the double index formula.
- Determinism for a fixed seed; different seeds can diverge.
- k-th-available mapping in list order, skipping flagged candidates.
- Index bounds: j = 5, rand() = 429496729 → k = 0 (the float formula
  gave 1); rand() = RAND_MAX → k = j - 1 for j in {1, 5, 16}.
- Defensive path: no k-th available candidate → -1, nothing flagged.
- Reseed: pick 129 uses the same `rand()` value as pick 1.
- prevFeature exhaustion sets `prev_feature[0].flag = -1`.

## Left to the builder

Exact names, doc wording, where the measurement harness lives (a test or
example run locally, not committed unless useful).
