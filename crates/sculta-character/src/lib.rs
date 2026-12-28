//! Opt-in helpers for characters: a skeleton that poses a body at modelling time.
//!
//! None of this is part of the default build. Scripts reach it when `sculta-lang` is compiled with
//! the `characters` feature (`cargo build --release -p sculta-cli --features characters`).
//!
//! - [`Rig`]: named bones with parents, joint rotations and a two-bone reach solver.
//! - [`skin`]: bends a watertight body along a posed [`Rig`].
//!
//! Poses are static. There is no animation and no skinned export.

mod relax;
pub mod rig;
pub mod rotation;
pub mod skin;

pub use rig::{Bone, Reach, Rig};
pub use rotation::Rotation;
