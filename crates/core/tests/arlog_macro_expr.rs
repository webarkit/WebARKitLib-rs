/*
 *  arlog_macro_expr.rs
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

//! Regression test: the exported `arlog_*` macros must be usable in
//! **expression position** from another crate (e.g. as a `match` arm).
//!
//! rustc 1.100's `semicolon_in_expressions_from_non_local_macros` lint
//! (future-incompatible, rust-lang/rust#79813) rejects a macro whose body
//! ends in `;` when it is used as an expression outside its defining crate.
//! It broke `examples/simple_nft_dual.rs` under the strict clippy gate
//! (#248). An integration test is a separate crate, so the lint applies
//! here; denying it turns any regression into a compile error.

#![deny(semicolon_in_expressions_from_non_local_macros)]

use webarkitlib_rs::{arlog_d, arlog_e, arlog_i, arlog_perror, arlog_rel, arlog_w};

#[test]
fn arlog_macros_are_expressions() {
    for v in [Some(1), None] {
        match v {
            Some(1) => arlog_d!("debug {}", 1),
            Some(_) => arlog_i!("info"),
            None => arlog_w!("warn"),
        }
        let r: Result<(), &str> = if v.is_some() { Ok(()) } else { Err("e") };
        match r {
            Ok(()) => arlog_rel!("rel"),
            Err(e) => arlog_e!("error {e}"),
        }
    }
    let unit: () = arlog_perror!("prefix");
    let unit2: () = arlog_perror!();
    assert_eq!((unit, unit2), ((), ()));
}
