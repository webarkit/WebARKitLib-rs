/*
 *  select_rng.rs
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

//! Deterministic random source for AR2 template selection (#257).
//!
//! Once `ar2_select_template` has made its four geometric picks and no
//! previous-frame feature is left, C picks the next template at random
//! (`lib/SRC/AR2/selectTemplate.c`, final `else` branch of
//! `ar2SelectTemplate`). This module reproduces that branch's randomness:
//!
//! - [`MuslRand`] is musl's `srand`/`rand` LCG, the generator Emscripten,
//!   and therefore jsartoolkitNFT, links against.
//! - [`AR2SelectRng`] adds C's function-static counter: the generator is
//!   reseeded on the first random pick and again every 128 picks.
//! - [`random_pick_index`] is C's index formula, in double precision as
//!   in upstream WebARKitLib (see its docs for the older float variant).
//!
//! # Divergences from C (deliberate)
//!
//! - C reseeds with `srand(time(NULL))`, so its picks change every second.
//!   Here the reseed uses a stored seed (default 1, set with
//!   [`AR2SelectRng::set_seed`]), which makes tracking reproducible.
//!   Within one wall-clock second C behaves exactly like this: the same
//!   sequence restarts every 128 picks.
//! - C's counter and generator are process-wide statics. Here each
//!   `AR2Handle` owns its own [`AR2SelectRng`], so several handles (or
//!   wasm instances) do not disturb each other.

/// Largest value returned by [`MuslRand::rand`].
///
/// C equivalent: `RAND_MAX` (`0x7fffffff` in musl and Emscripten).
pub const RAND_MAX: i32 = 0x7fff_ffff;

/// Number of random picks between two reseeds.
///
/// C equivalent: `if( s == 128 ) s = 0;` in `ar2SelectTemplate`.
const RESEED_PERIOD: u32 = 128;

/// Default seed of [`AR2SelectRng`].
///
/// With musl, `srand(1)` leaves the state at 0, the same state as a C
/// program that never calls `srand`.
pub const AR2_SELECT_DEFAULT_SEED: u32 = 1;

/// musl's linear congruential `rand()` generator.
///
/// C equivalent: musl `src/prng/rand.c` (identical in Emscripten):
///
/// ```c
/// static uint64_t seed;
/// void srand(unsigned s) { seed = s-1; }
/// int rand(void) { seed = 6364136223846793005ULL*seed + 1; return seed>>33; }
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MuslRand {
    state: u64,
}

impl MuslRand {
    /// Create a generator seeded with `seed`.
    ///
    /// C equivalent: `srand(seed)`.
    #[must_use]
    pub fn new(seed: u32) -> Self {
        let mut r = Self { state: 0 };
        r.srand(seed);
        r
    }

    /// Reseed the generator.
    ///
    /// C equivalent: musl `srand`.
    pub fn srand(&mut self, seed: u32) {
        // `s-1` is computed on `unsigned` (32 bits) before widening, so
        // srand(0) gives 0x0000_0000_FFFF_FFFF, not u64::MAX.
        self.state = u64::from(seed.wrapping_sub(1));
    }

    /// Next value in `0..=RAND_MAX`.
    ///
    /// C equivalent: musl `rand`.
    pub fn rand(&mut self) -> i32 {
        self.state = self
            .state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        // The top 31 bits always fit in i32.
        (self.state >> 33) as i32
    }
}

/// Per-handle random source for `ar2_select_template`'s random branch.
///
/// C equivalent: the function-static counter `s` plus the process-wide
/// `srand`/`rand` state used by `ar2SelectTemplate`. See the module docs
/// for how this deliberately diverges from C.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AR2SelectRng {
    seed: u32,
    rng: MuslRand,
    counter: u32,
}

impl Default for AR2SelectRng {
    fn default() -> Self {
        Self::new(AR2_SELECT_DEFAULT_SEED)
    }
}

impl AR2SelectRng {
    /// Create a selection RNG that reseeds with `seed`.
    #[must_use]
    pub fn new(seed: u32) -> Self {
        Self {
            seed,
            rng: MuslRand::new(seed),
            counter: 0,
        }
    }

    /// Change the seed. The next random pick reseeds with it, so the
    /// sequence restarts from `seed` immediately.
    ///
    /// C equivalent: `srand(seed)`, here applied by the reseed rule.
    pub fn set_seed(&mut self, seed: u32) {
        self.seed = seed;
        self.rng.srand(seed);
        self.counter = 0;
    }

    /// The stored seed.
    #[must_use]
    pub fn seed(&self) -> u32 {
        self.seed
    }

    /// Advance C's pick counter, reseeding when it is at zero. Call once
    /// per entry into the random branch, **before** checking whether any
    /// candidate is available (C counts those calls too).
    ///
    /// C equivalent:
    /// ```c
    /// if( s == 0 ) srand((unsigned int)time(NULL));
    /// s++;
    /// if( s == 128 ) s = 0;
    /// ```
    pub fn tick(&mut self) {
        if self.counter == 0 {
            self.rng.srand(self.seed);
        }
        self.counter += 1;
        if self.counter == RESEED_PERIOD {
            self.counter = 0;
        }
    }

    /// Next `rand()` value. Call [`tick`](Self::tick) first, once per
    /// random pick, so the reseed rule applies.
    pub fn next_rand(&mut self) -> i32 {
        self.rng.rand()
    }
}

/// Index `k` of the available candidate to pick, out of `j` available,
/// given one `rand()` value `r`.
///
/// C equivalent (WebARKitLib b4ed3d9 and later, the version jsartoolkitNFT
/// builds):
/// `k = (int)((double)j * rand() / ((double)RAND_MAX + 1.0));`
///
/// `j * r` is exact in f64 (both are below 2^31, so the product is below
/// 2^53) and the divisor is exactly 2^31, so `k = floor(j * r / 2^31)`,
/// which is at most `j - 1` for every `r` in `0..=RAND_MAX`. A `k`-th
/// available candidate therefore always exists.
///
/// The older float formula, `(float)j * rand() / (RAND_MAX + 1.0F)`
/// (still in this repo's WebARKitLib submodule pin 2c9f630), rounded `r`
/// to f32 first and could give `k == j` for `r` near `RAND_MAX`. Upstream
/// moved to double by b4ed3d9; this port follows upstream.
#[must_use]
pub fn random_pick_index(j: i32, r: i32) -> i32 {
    // (double)RAND_MAX + 1.0 == 2^31, exact in f64.
    let divisor = f64::from(RAND_MAX) + 1.0;
    (f64::from(j) * f64::from(r) / divisor) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    // Reference values cross-checked against a real Emscripten 4.0.19
    // build (musl libc): a C program printing `rand()` after `srand(s)`
    // and C's double index formula, run under Node.
    #[test]
    fn musl_srand1_reference() {
        let mut r = MuslRand::new(1);
        let got: Vec<i32> = (0..5).map(|_| r.rand()).collect();
        assert_eq!(
            got,
            [0, 740_882_966, 1_616_430_695, 1_708_849_955, 1_669_437_588]
        );
    }

    #[test]
    fn musl_srand0_reference() {
        let mut r = MuslRand::new(0);
        let got: Vec<i32> = (0..5).map(|_| r.rand()).collect();
        assert_eq!(
            got,
            [
                2_049_033_599,
                2_025_915_578,
                1_407_788_582,
                829_275_321,
                1_509_453_734
            ]
        );
    }

    /// musl's `seed = s-1` wraps in 32 bits, then widens to u64.
    #[test]
    fn musl_srand0_wraps_in_32_bits() {
        assert_eq!(MuslRand::new(0).state, 0xFFFF_FFFF);
        assert_eq!(MuslRand::new(1).state, 0);
    }

    #[test]
    fn musl_srand42_reference() {
        let mut r = MuslRand::new(42);
        let got: Vec<i32> = (0..5).map(|_| r.rand()).collect();
        assert_eq!(
            got,
            [
                311_430_560,
                131_117_839,
                1_110_653_038,
                92_942_940,
                1_421_832_848
            ]
        );
    }

    #[test]
    fn musl_srand_restarts_sequence() {
        let mut r = MuslRand::new(7);
        let first: Vec<i32> = (0..3).map(|_| r.rand()).collect();
        r.srand(7);
        let again: Vec<i32> = (0..3).map(|_| r.rand()).collect();
        assert_eq!(first, again);
    }

    #[test]
    fn random_pick_index_uses_f64_arithmetic() {
        assert_eq!(random_pick_index(5, 0), 0);
        assert_eq!(random_pick_index(3, 1 << 30), 1);
        // 5 * 429496729 = 2147483645 < 2^31, so k = 0. The old float
        // formula rounded the product up to 2^31 and gave k = 1.
        assert_eq!(random_pick_index(5, 429_496_729), 0);
        assert_eq!(random_pick_index(5, 2_147_483_583), 4);
        assert_eq!(random_pick_index(5, 2_147_483_584), 4);
    }

    /// With the double formula `k` never reaches `j`: even `rand() ==
    /// RAND_MAX` picks the last available candidate.
    #[test]
    fn random_pick_index_never_reaches_j() {
        for j in [1, 5, 16] {
            assert_eq!(random_pick_index(j, RAND_MAX), j - 1, "j = {j}");
        }
    }

    #[test]
    fn select_rng_defaults_to_seed_one() {
        let mut s = AR2SelectRng::default();
        assert_eq!(s.seed(), 1);
        s.tick();
        assert_eq!(s.next_rand(), 0);
    }

    #[test]
    fn select_rng_reseeds_every_128_ticks() {
        let mut s = AR2SelectRng::new(42);
        let mut picks = Vec::new();
        for _ in 0..(2 * RESEED_PERIOD + 1) {
            s.tick();
            picks.push(s.next_rand());
        }
        assert_eq!(picks[128], picks[0]);
        assert_eq!(picks[256], picks[0]);
        assert_ne!(picks[1], picks[0]);
    }

    /// A tick without a rand() (no candidate available, `j == 0`) still
    /// advances C's counter, so the reseed comes after 128 ticks, not 128
    /// rand() calls.
    #[test]
    fn select_rng_counts_ticks_without_rand() {
        let mut s = AR2SelectRng::new(3);
        s.tick();
        let first = s.next_rand();
        s.tick(); // j == 0: counter advances, rand() is not called
        for _ in 2..RESEED_PERIOD {
            s.tick();
            let _ = s.next_rand();
        }
        s.tick(); // tick 129: reseed
        assert_eq!(s.next_rand(), first);
    }

    #[test]
    fn set_seed_takes_effect_on_next_pick() {
        let mut s = AR2SelectRng::new(1);
        s.tick();
        let _ = s.next_rand();
        s.tick();
        let _ = s.next_rand();
        s.set_seed(0);
        assert_eq!(s.seed(), 0);
        s.tick();
        assert_eq!(s.next_rand(), 2_049_033_599);
    }
}
