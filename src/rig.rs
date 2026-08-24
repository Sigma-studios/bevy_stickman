//! Finding the bones in a loaded glTF, and telling the rest of the app when they are there.
//!
//! # Why `RigReady` exists
//!
//! A glTF scene is spawned asynchronously: the entity exists immediately, its skeleton does not.
//! Everything that wants a bone — attaching a prop to a hand, hanging an IK chain off an ankle —
//! has to wait for `WorldInstanceReady`, and anything that forgets silently does nothing. Rather
//! than make every consumer observe that event and re-walk the hierarchy by name, the rig is walked
//! **once** here and the results are put on the root as [`RigReady`] and [`HandBones`].
//!
//! Name lookups are the fragile part of driving an imported skeleton — a bone renamed in Blender
//! turns into a system that quietly stops running. They happen once, at setup, where a missing bone
//! is one loud warning naming the bone it wanted.

use bevy::prelude::*;
use bevy::world_serialization::WorldInstanceReady;

use crate::ik::IkChain;

/// Ask for a humanoid rig to be wired up when its scene finishes loading.
///
/// Bone names are the glTF's, without the `.L`/`.R` suffix — both sides are found from one name.
#[derive(Component, Clone, Debug)]
pub struct Humanoid {
    pub foot_bone: String,
    pub hand_bone: String,
    pub torso_bone: String,
    pub knee_bone: String,
    /// Half the distance between the feet at rest, in metres.
    pub feet_spacing: f32,
}

impl Default for Humanoid {
    fn default() -> Self {
        Self {
            // Capitalised, because that is what the Blender rig exports. Getting these wrong is
            // the single most likely way to break a rig, which is why `wire_up_rig` warns by name
            // rather than failing quietly.
            foot_bone: "Foot".into(),
            hand_bone: "Hand".into(),
            torso_bone: "Torso".into(),
            knee_bone: "Knee".into(),
            feet_spacing: 0.2,
        }
    }
}

/// Put on the rig root once every bone has been found and the IK is hooked up.
///
/// **Wait for this, not for `WorldInstanceReady`.** The scene being ready means the entities exist;
/// this means the bones have been located and are safe to reference.
#[derive(Component, Clone, Copy, Debug)]
pub struct RigReady;

/// The hand bones, so a sock — or anything else — can be parented to one without a name lookup.
///
/// The whole reason this is a component rather than a lookup helper: by Phase 5 the game holds up
/// to two socks per player and re-walking the skeleton by string every time one is picked up is
/// both slow and a silent failure waiting for someone to rename a bone.
#[derive(Component, Clone, Copy, Debug)]
pub struct HandBones {
    pub left: Entity,
    pub right: Entity,
}

/// The foot bones and the targets driving them.
#[derive(Component, Clone, Copy, Debug)]
pub struct FootBones {
    pub left: Entity,
    pub right: Entity,
}

/// Marks an entity a foot is trying to reach. Placed by the gait, read by the IK.
#[derive(Component, Clone, Copy, Debug)]
pub struct FootTarget {
    /// Which rig it belongs to.
    pub rig: Entity,
    pub is_left: bool,
}

/// Marks a pole target, which is only ever moved by whatever drives the rig.
#[derive(Component, Clone, Copy, Debug)]
pub struct PoleTarget;

pub struct RigPlugin;

impl Plugin for RigPlugin {
    fn build(&self, app: &mut App) {
        app.add_observer(wire_up_rig);
    }
}

/// Walk the loaded skeleton, hang IK chains off both ankles and both wrists, and mark it ready.
fn wire_up_rig(
    ready: On<WorldInstanceReady>,
    mut commands: Commands,
    humanoids: Query<&Humanoid>,
    children: Query<&Children>,
    names: Query<&Name>,
    globals: Query<&GlobalTransform>,
) {
    let root = ready.entity;
    let Ok(config) = humanoids.get(root) else {
        return;
    };

    // Every bone up front, so a rig with a renamed bone fails once and loudly rather than as four
    // systems that quietly do nothing.
    let find = |suffixed: String| {
        let found = find_bone(root, &suffixed, &children, &names);
        if found.is_none() {
            warn!("stickman rig {root}: no bone named {suffixed:?}");
        }
        found
    };
    let (Some(foot_left), Some(foot_right), Some(hand_left), Some(hand_right)) = (
        find(format!("{}.L", config.foot_bone)),
        find(format!("{}.R", config.foot_bone)),
        find(format!("{}.L", config.hand_bone)),
        find(format!("{}.R", config.hand_bone)),
    ) else {
        return;
    };

    let body = globals
        .get(root)
        .copied()
        .unwrap_or(GlobalTransform::IDENTITY);

    for (foot, is_left) in [(foot_left, true), (foot_right, false)] {
        let side = if is_left { 1.0 } else { -1.0 };

        // Knees bend forwards, so the pole goes a long way out in front. Far enough that the rig
        // swinging does not swing the pole past the leg and flip the knee. Parented, because a pole
        // is a *direction* relative to the body and has to turn with it.
        let pole = commands
            .spawn((
                Transform::from_xyz(0.0, 0.0, -50.0),
                PoleTarget,
                ChildOf(root),
            ))
            .id();

        // The foot target is deliberately **not** parented to the rig, and that is the whole
        // difference between walking and skating. A parented target rides along with the body, so
        // it never falls behind, so the gait never sees a foot far enough from its stance to take a
        // step — measured, the drift sat at exactly 0.354 m against a 0.45 m threshold for an
        // entire lap. Planting a foot means leaving it in world space while the body walks away.
        let target = commands
            .spawn((
                Transform::from_translation(body.transform_point(Vec3::new(
                    side * config.feet_spacing,
                    0.0,
                    0.0,
                ))),
                FootTarget { rig: root, is_left },
            ))
            .id();
        commands.entity(foot).insert(IkChain::new(target, pole));
    }

    for (hand, is_left) in [(hand_left, true), (hand_right, false)] {
        let side = if is_left { 1.0 } else { -1.0 };

        // Elbows bend the other way from knees, hence the sign.
        //
        // The hand target hangs by the hip, measured off the rig rather than guessed: the model's
        // rest pose is a T-pose with the hands 0.8 m out at 1.45 m up, and the arm is 0.41 + 0.39
        // long. A first guess of 0.3 m out at 0.9 m up and 0.3 m forward left both arms sticking
        // straight out in front like a sleepwalker — reachable, so the IK reported `Exact` and
        // there was nothing to see but the render.
        let pole = commands
            .spawn((
                Transform::from_xyz(0.0, 0.0, 50.0),
                PoleTarget,
                ChildOf(root),
            ))
            .id();
        let target = commands
            .spawn((Transform::from_xyz(side * 0.26, 0.86, -0.06), ChildOf(root)))
            .id();
        commands.entity(hand).insert(IkChain::new(target, pole));
    }

    commands.entity(root).insert((
        RigReady,
        HandBones {
            left: hand_left,
            right: hand_right,
        },
        FootBones {
            left: foot_left,
            right: foot_right,
        },
    ));
}

/// Depth-first search for a bone by name.
///
/// Public because a consumer occasionally needs a bone the rig does not name — a weapon socket, a
/// head to attach a camera to — and re-implementing the walk in every caller is worse than
/// exporting this one.
pub fn find_bone(
    root: Entity,
    name: &str,
    children: &Query<&Children>,
    names: &Query<&Name>,
) -> Option<Entity> {
    if names.get(root).is_ok_and(|found| found.as_str() == name) {
        return Some(root);
    }
    children.get(root).ok().and_then(|list| {
        list.iter()
            .find_map(|child| find_bone(child, name, children, names))
    })
}
