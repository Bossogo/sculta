//! Opt-in helpers for characters: a skeleton that poses a body at modelling time.
//!
//! None of this is part of the default build. Scripts reach it when `sculta-lang` is compiled with
//! the `characters` feature (`cargo build --release -p sculta-cli --features characters`).
//!
//! - [`Rig`]: named bones with parents, joint rotations and a two-bone reach solver.
//! - [`skin`]: bends a watertight body along a posed [`Rig`].
//! - [`hair()`]: locks of hair that follow a few guide curves over a scalp.
//! - [`cloth`]: creases around a bent limb, and hanging panels such as a coat or a skirt.
//!
//! Poses are static. There is no animation and no skinned export, and cloth is not simulated.

pub mod cloth;
mod curve;
pub mod hair;
mod relax;
pub mod rig;
pub mod rotation;
pub mod skin;

pub use hair::{hair, Hair};
pub use rig::{Bone, Reach, Rig};
pub use rotation::Rotation;
