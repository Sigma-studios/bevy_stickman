//! A procedurally animated stickman for Bevy.
//!
//! Extracted from `stickman_test` and ported from Bevy 0.17 / avian 0.4 to 0.19 / 0.7.
//!
//! The IK is [`two_bone`], vendored rather than depended on: every call site in the rig is a
//! two-bone chain, which has a closed form, and the crate that used to provide it is abandoned
//! behind an unpinned git dependency.

pub mod gait;
pub mod ik;
pub mod material;
pub mod rig;
pub mod two_bone;
pub mod view;

pub mod prelude {
    pub use crate::gait::{Gait, GaitPlugin, GaitVelocity, Stepping, lean, stride, swing};
    pub use crate::ik::{IkChain, IkPlugin, IkResult};
    pub use crate::material::{Stickman, StickmanMaterial, StickmanMaterialPlugin};
    pub use crate::rig::{
        FootBones, FootTarget, HIP_DROP, HandBones, Humanoid, Legs, RigPlugin, RigReady, TorsoBone,
        find_bone,
    };
    pub use crate::two_bone::{self, Reach, Solution};
    pub use crate::view::StickmanViewPlugin;
}
