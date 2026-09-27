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
pub mod pose;
pub mod rig;
pub mod two_bone;
pub mod view;

use bevy::app::{PluginGroup, PluginGroupBuilder};

/// Everything a stickman needs: the material, the rig, the IK, the gait and the poses.
pub struct StickmanPlugins;

impl PluginGroup for StickmanPlugins {
    fn build(self) -> PluginGroupBuilder {
        PluginGroupBuilder::start::<Self>()
            .add(material::StickmanMaterialPlugin)
            .add(rig::RigPlugin)
            .add(ik::IkPlugin)
            .add(gait::GaitPlugin)
            .add(pose::PosePlugin)
    }
}

pub mod prelude {
    pub use crate::StickmanPlugins;
    pub use crate::gait::{
        Gait, GaitPlugin, GaitVelocity, Ground, Grounded, Running, Stepping, lean, stride, swing,
    };
    pub use crate::ik::{Aim, IkChain, IkPlugin, IkResult, IkSystems};
    pub use crate::material::{Stickman, StickmanColor, StickmanMaterial, StickmanMaterialPlugin};
    pub use crate::pose::{Easing, LimbPose, PosePlugin, PoseTrack, StickmanPose};
    pub use crate::rig::{
        FootBones, FootTarget, HAND_REST, HIP_DROP, HandBones, Humanoid, Legs, LimbTargets,
        RigPlugin, RigReady, TorsoBone, find_bone,
    };
    pub use crate::two_bone::{self, Reach, Solution};
    pub use crate::view::StickmanViewPlugin;
}
