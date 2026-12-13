//! A procedurally animated stickman for Bevy.
//!
//! Extracted from `stickman_test` and ported from Bevy 0.17 / avian 0.4 to 0.19 / 0.7, then to
//! 0.20 / 0.8.
//!
//! # Features
//!
//! - `avian` *(default)*: [`gait::Ground::Raycast`], the ground found by avian rays.
//! - `gltf` *(default)*: the shipped model — a rig wired up from a loaded `stickman.glb`, drawn in
//!   [`material::StickmanMaterial`].
//! - `view` *(default)*: [`view::StickmanViewPlugin`], and [`Visibility`](bevy::prelude::Visibility)
//!   on bones built from a [`rig::SkeletonSpec`] so meshes can hang off them.
//!
//! With none of them the crate depends on nothing of bevy's beyond the ECS, transforms and
//! logging: a rig is built from a [`rig::SkeletonSpec`] in code, and its feet stand on a
//! [`gait::Ground::Plane`] or whatever the game's own [`gait::GroundCallback`] traces.
//!
//! The IK is [`two_bone`], vendored rather than depended on: every call site in the rig is a
//! two-bone chain, which has a closed form, and the crate that used to provide it is abandoned
//! behind an unpinned git dependency.

pub mod gait;
pub mod ik;
#[cfg(feature = "gltf")]
pub mod material;
pub mod pose;
pub mod rig;
pub mod two_bone;
#[cfg(feature = "view")]
pub mod view;

use bevy::app::{PluginGroup, PluginGroupBuilder};

/// Everything a stickman needs: the material (with `gltf`), the rig, the IK, the gait and the
/// poses.
pub struct StickmanPlugins;

impl PluginGroup for StickmanPlugins {
    fn build(self) -> PluginGroupBuilder {
        let group = PluginGroupBuilder::start::<Self>();
        #[cfg(feature = "gltf")]
        let group = group.add(material::StickmanMaterialPlugin);
        group
            .add(rig::RigPlugin)
            .add(ik::IkPlugin)
            .add(gait::GaitPlugin)
            .add(pose::PosePlugin)
    }
}

pub mod prelude {
    pub use crate::StickmanPlugins;
    pub use crate::gait::{
        Gait, GaitPlugin, GaitVelocity, Ground, GroundCallback, Grounded, Running, Stepping, lean,
        stride, swing,
    };
    pub use crate::ik::{Aim, IkChain, IkPlugin, IkResult, IkSystems};
    #[cfg(feature = "gltf")]
    pub use crate::material::{Stickman, StickmanColor, StickmanMaterial, StickmanMaterialPlugin};
    pub use crate::pose::{Easing, LimbPose, PosePlugin, PoseSystems, PoseTrack, StickmanPose};
    pub use crate::rig::{
        BoneSpec, BuiltSkeleton, FootBones, FootTarget, HAND_REST, HIP_DROP, HandBones, Humanoid,
        Legs, LimbTargets, RigPlugin, RigReady, SkeletonSpec, TorsoBone, bone_facing, find_bone,
    };
    pub use crate::two_bone::{self, Reach, Solution};
    #[cfg(feature = "view")]
    pub use crate::view::StickmanViewPlugin;
}
