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
//!
//! # A skeleton without a glTF
//!
//! A game that draws its own character — rigid parts hung on the bones, say — does not need the
//! model, only its skeleton. Put a [`SkeletonSpec`] on the root beside [`Humanoid`] and the bones
//! are spawned from it and wired up the same way, with no glTF loader and no scene in the build.
//! [`SkeletonSpec::stickman`] is the shipped model's own skeleton; a game with other proportions
//! describes its own, bone for bone, under the same names.

use bevy::prelude::*;
#[cfg(feature = "gltf")]
use bevy::world_serialization::WorldInstanceReady;

use crate::ik::IkChain;

/// How far below its own rest pose the shipped model's root has to sit, in metres.
///
/// A property of the model rather than a tuning knob, which is why it lives here instead of being
/// redeclared by everything that spawns one. Its rest pose has the legs dead straight and splayed
/// from a single hip point out to feet 0.357 m apart — already at full extension — so with the root
/// at floor level the only place a foot can reach is directly beneath the hip. Measured at 1.6 m/s,
/// no drop at all left 41% of leg solves out of range; this leaves none.
///
/// Owners apply it themselves, because only the owner knows where its floor is.
pub const HIP_DROP: f32 = 0.1;

/// Ask for a humanoid rig to be wired up when its scene finishes loading.
///
/// Bone names are the glTF's, without the `.L`/`.R` suffix — both sides are found from one name.
#[derive(Component, Clone, Debug)]
pub struct Humanoid {
    pub foot_bone: String,
    pub hand_bone: String,
    pub torso_bone: String,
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
            // The rig's own rest spacing, measured: its feet sit 0.357 m apart. Anything much
            // narrower is a crouch, because pulling a straight splayed leg inwards is the only way
            // to shorten it. See [`Gait::stance_width`](crate::gait::Gait::stance_width).
            feet_spacing: 0.25,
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

/// The torso bone and the rotation the model was authored with, so a lean can be applied on top of
/// the rest pose rather than replacing it.
#[derive(Component, Clone, Copy, Debug)]
pub struct TorsoBone {
    pub entity: Entity,
    pub rest: Quat,
}

/// The foot bones and the targets driving them.
#[derive(Component, Clone, Copy, Debug)]
pub struct FootBones {
    pub left: Entity,
    pub right: Entity,
}

/// Every entity the rig's limbs reach for or bend towards, `[left, right]`.
///
/// The targets and poles are spawned by the rig rather than the game, so without this a game that
/// wants to move an arm has nothing to hold. Most of the time [`crate::pose::StickmanPose`] is the
/// better handle — it reaches *over* these rather than moving them, so the gait never notices —
/// but a game that wants the underlying entities has them here.
#[derive(Component, Clone, Copy, Debug)]
pub struct LimbTargets {
    pub hands: [Entity; 2],
    pub feet: [Entity; 2],
    pub elbow_poles: [Entity; 2],
    pub knee_poles: [Entity; 2],
}

/// Where a hand hangs at rest, in the rig root's space: by the hip, an arm's length below the
/// shoulder. See `wire_up_rig` for how this was arrived at.
pub const HAND_REST: Vec3 = Vec3::new(0.22, 0.62, 0.0);

/// One bone of a [`SkeletonSpec`].
#[derive(Clone, Debug, PartialEq)]
pub struct BoneSpec {
    /// The name the rig looks it up by, with the `.L`/`.R` suffix where it has one.
    pub name: String,
    /// Index of the parent bone in [`SkeletonSpec::bones`]; `None` hangs it off the rig root.
    pub parent: Option<usize>,
    /// The rest pose, relative to the parent. A bone points along its own `+Y`, at its child — the
    /// glTF convention, which the IK relies on (it measures a bone from where its child sits).
    pub rest: Transform,
}

/// A skeleton described in code, built under the rig root instead of loaded from a glTF.
///
/// Goes on the rig root, beside [`Humanoid`]: the bones are spawned when it is added and the rig
/// is wired up exactly as a loaded one would be, so [`RigReady`] and everything after it works the
/// same. The bones carry a [`Name`], a [`Transform`] and nothing else — what to draw on them is the
/// game's business.
///
/// The bones a [`Humanoid`] needs are its foot, hand and torso bones with `.L`/`.R` suffixes, each
/// foot and hand two parents below its hip or shoulder, as in [`SkeletonSpec::stickman`]. **`.L` is
/// the rig's `+X` side**, as it is on the shipped model, whose figure faces `-Z` — so `.L` is the
/// figure's own right. Every `[left, right]` pair in this crate means `[.L, .R]`.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct SkeletonSpec {
    pub bones: Vec<BoneSpec>,
    /// Where the `.L` hand hangs at rest in the rig root's space; the `.R` hand is mirrored.
    /// [`HAND_REST`] for the shipped model.
    pub hand_rest: Vec3,
}

impl SkeletonSpec {
    /// The shipped model's skeleton (`assets/stickman.glb`), bone for bone.
    pub fn stickman() -> Self {
        let mut spec = SkeletonSpec {
            bones: Vec::new(),
            hand_rest: HAND_REST,
        };
        use std::f32::consts::FRAC_1_SQRT_2;
        let q = |x: f32, y: f32, z: f32, w: f32| Quat::from_xyzw(x, y, z, w).normalize();
        let armature = spec.push("RigArmature", None, Transform::from_xyz(0.0, 0.8766, 0.0));
        for (side, sign) in [("L", 1.0), ("R", -1.0)] {
            let leg = spec.push(
                &format!("Leg.{side}"),
                Some(armature),
                Transform::from_xyz(0.0, 0.1254, 0.0).with_rotation(q(
                    0.0,
                    0.0,
                    -sign * 0.9858,
                    0.168,
                )),
            );
            let lower = spec.push(
                &format!("LowerLeg.{side}"),
                Some(leg),
                Transform::from_xyz(0.0, 0.5952, 0.0).with_rotation(q(
                    0.0,
                    0.0,
                    sign * 0.0141,
                    0.9999,
                )),
            );
            spec.push(
                &format!("Foot.{side}"),
                Some(lower),
                Transform::from_xyz(0.0, 0.4473, 0.0).with_rotation(q(
                    -FRAC_1_SQRT_2,
                    0.0,
                    0.0,
                    FRAC_1_SQRT_2,
                )),
            );
        }
        let torso = spec.push(
            "Torso",
            Some(armature),
            Transform::from_xyz(0.0, 0.1283, 0.0),
        );
        spec.push("Head", Some(torso), Transform::from_xyz(0.0, 0.4492, 0.0));
        for (side, sign) in [("L", 1.0), ("R", -1.0)] {
            let arm = spec.push(
                &format!("Arm.{side}"),
                Some(torso),
                Transform::from_xyz(0.0, 0.4492, 0.0).with_rotation(q(
                    0.0,
                    0.0,
                    -sign * FRAC_1_SQRT_2,
                    FRAC_1_SQRT_2,
                )),
            );
            let upper = spec.push(
                &format!("UpperArm.{side}"),
                Some(arm),
                Transform::from_xyz(0.0, 0.4143, 0.0),
            );
            spec.push(
                &format!("Hand.{side}"),
                Some(upper),
                Transform::from_xyz(0.0, 0.391, 0.0).with_rotation(q(
                    0.0,
                    0.0,
                    sign * FRAC_1_SQRT_2,
                    FRAC_1_SQRT_2,
                )),
            );
        }
        spec
    }

    /// Add a bone, returning its index for children to name as their parent.
    pub fn push(&mut self, name: &str, parent: Option<usize>, rest: Transform) -> usize {
        self.bones.push(BoneSpec {
            name: name.into(),
            parent,
            rest,
        });
        self.bones.len() - 1
    }

    /// The index of the bone called `name`.
    pub fn index(&self, name: &str) -> Option<usize> {
        self.bones.iter().position(|bone| bone.name == name)
    }

    /// A bone's rest pose in the rig root's space.
    pub fn rest_in_root(&self, index: usize) -> Transform {
        let mut transform = Transform::IDENTITY;
        let mut at = Some(index);
        while let Some(i) = at {
            transform = self.bones[i].rest * transform;
            at = self.bones[i].parent;
        }
        transform
    }
}

/// The rotation of a bone pointing along `direction` (its `+Y`) whose `-Z` is turned as close to
/// `forward` as that allows — for describing a [`SkeletonSpec`] by where its joints are rather than
/// by angles.
pub fn bone_facing(direction: Vec3, forward: Vec3) -> Quat {
    let y = direction.normalize_or(Vec3::Y);
    let mut back = -(forward - y * forward.dot(y));
    if back.length_squared() < 1e-8 {
        back = y.any_orthonormal_vector();
    }
    let z = back.normalize();
    let x = y.cross(z);
    Quat::from_mat3(&Mat3::from_cols(x, y, z)).normalize()
}

/// On a rig root whose bones were built from its [`SkeletonSpec`]: the bone entities, in the
/// spec's order.
#[derive(Component, Clone, Debug)]
pub struct BuiltSkeleton {
    pub bones: Vec<Entity>,
}

impl BuiltSkeleton {
    /// The entity of the bone called `name` in `spec`.
    pub fn bone(&self, spec: &SkeletonSpec, name: &str) -> Option<Entity> {
        spec.index(name)
            .and_then(|index| self.bones.get(index).copied())
    }
}

/// Marks an entity a foot is trying to reach. Placed by the gait, read by the IK.
#[derive(Component, Clone, Copy, Debug)]
pub struct FootTarget {
    /// Which rig it belongs to.
    pub rig: Entity,
    pub is_left: bool,
}

/// How far a leg can reach, measured off the rig rather than guessed at.
///
/// **This model's rest pose has the legs dead straight**, splayed from a single hip point at the
/// centreline out to the feet 0.357 m apart — so the rest pose is already at *full* extension and
/// every reachable foot position is inside a sphere of radius [`Legs::reach`] around that one point.
/// Measured rather than configured because the numbers that matter here — where the hip is, how
/// long the leg is — are facts about the glTF, and every one of them that was guessed instead was
/// wrong: a guessed 0.2 m hip spacing against a real 0.0, and a guessed stance that put half of
/// every stride outside the leg's range.
#[derive(Component, Clone, Copy, Debug)]
pub struct Legs {
    /// Where the hip joint sits, in the rig root's local space.
    pub hip: Vec3,
    /// Thigh plus shin, in metres. Nothing beyond this is reachable at any pose.
    pub reach: f32,
}

impl Legs {
    /// The nearest point to `target` this leg can actually reach, given the rig root.
    ///
    /// Pulled in **horizontally**, keeping the height: a foot target that is too far away is too
    /// far *along the ground*, and shortening the ground distance keeps the foot on the floor where
    /// a straight pull towards the hip would lift it into the air.
    ///
    /// Without this, a body moving faster than its own gait can step just puts the target out of
    /// range and the leg poses straight — which reads as a stiff walk rather than as the bug it is.
    /// With it, an over-driven character's feet skid, which is both visible and what really happens
    /// to someone on a too-fast treadmill.
    pub fn reachable(&self, body: &GlobalTransform, target: Vec3) -> Vec3 {
        self.reachable_from(body, self.hip, target)
    }

    /// [`Legs::reachable`] for one particular leg.
    ///
    /// [`Legs::hip`] is measured off the `.L` leg. On the shipped model both legs hang from one
    /// point on the centreline, so it serves either; a skeleton with its hips apart has the `.R`
    /// hip mirrored across the root, and clamping that foot against the other hip would pull it
    /// towards the wrong side.
    pub fn reachable_side(&self, body: &GlobalTransform, target: Vec3, is_left: bool) -> Vec3 {
        let hip = if is_left {
            self.hip
        } else {
            self.hip * Vec3::new(-1.0, 1.0, 1.0)
        };
        self.reachable_from(body, hip, target)
    }

    fn reachable_from(&self, body: &GlobalTransform, hip: Vec3, target: Vec3) -> Vec3 {
        // A hair inside, because a leg at exactly full extension is a straight leg and reads as a
        // limp: the knee has no bend direction left to be drawn to the pole.
        let limit = self.reach * 0.98;
        let hip = body.transform_point(hip);
        let drop = hip.y - target.y;
        let flat = Vec3::new(target.x - hip.x, 0.0, target.z - hip.z);
        // Nothing at this height is reachable at all — the floor fell away. Put the foot as far
        // down as the leg goes and let it dangle.
        let Some(room) = (limit * limit - drop * drop).try_sqrt() else {
            return hip - Vec3::Y * limit;
        };
        if flat.length() <= room {
            return target;
        }
        target - flat.normalize() * (flat.length() - room)
    }
}

/// `sqrt` that says so when there is no answer.
trait TrySqrt {
    fn try_sqrt(self) -> Option<f32>;
}

impl TrySqrt for f32 {
    fn try_sqrt(self) -> Option<f32> {
        (self > 0.0).then(|| self.sqrt())
    }
}

/// Marks a pole target, which is only ever moved by whatever drives the rig.
#[derive(Component, Clone, Copy, Debug)]
pub struct PoleTarget;

pub struct RigPlugin;

impl Plugin for RigPlugin {
    fn build(&self, app: &mut App) {
        #[cfg(feature = "gltf")]
        app.add_observer(wire_up_rig);
        app.add_observer(build_skeleton)
            .add_observer(drop_foot_targets)
            // Not in the observer: see [`measure_legs`].
            .add_systems(Update, measure_legs);
    }
}

/// Walk the loaded skeleton, hang IK chains off both ankles and both wrists, and mark it ready.
#[cfg(feature = "gltf")]
fn wire_up_rig(
    ready: On<WorldInstanceReady>,
    mut commands: Commands,
    humanoids: Query<&Humanoid>,
    children: Query<&Children>,
    names: Query<&Name>,
    globals: Query<&GlobalTransform>,
    locals: Query<&Transform>,
) {
    let root = ready.entity;
    let Ok(config) = humanoids.get(root) else {
        return;
    };
    let body = globals
        .get(root)
        .copied()
        .unwrap_or(GlobalTransform::IDENTITY);
    wire_rig(
        &mut commands,
        root,
        config,
        body,
        HAND_REST,
        |name| find_bone(root, name, &children, &names),
        |entity| {
            locals
                .get(entity)
                .map(|local| local.rotation)
                .unwrap_or_default()
        },
    );
}

/// Spawn the bones a [`SkeletonSpec`] describes, and wire them up as [`wire_up_rig`] does a loaded
/// model's.
///
/// In the observer, so the rig is ready the same frame the root was spawned. The bones are only
/// commands at this point — which is why the wiring is handed their entities and rest poses here
/// rather than finding them by walking the hierarchy.
fn build_skeleton(
    add: On<Add<SkeletonSpec>>,
    mut commands: Commands,
    rigs: Query<(&SkeletonSpec, Option<&Humanoid>, Option<&GlobalTransform>)>,
) {
    let root = add.entity;
    let Ok((spec, config, body)) = rigs.get(root) else {
        return;
    };
    let mut bones: Vec<Entity> = Vec::with_capacity(spec.bones.len());
    for bone in &spec.bones {
        let parent = bone
            .parent
            .and_then(|index| bones.get(index).copied())
            .unwrap_or(root);
        #[cfg_attr(not(feature = "view"), allow(unused_mut))]
        let mut entity = commands.spawn((Name::new(bone.name.clone()), bone.rest, ChildOf(parent)));
        // So that meshes hung on a bone inherit the rig's visibility; without it every mesh below
        // a bone is a hierarchy with a hole in it, which Bevy warns about and does not hide.
        #[cfg(feature = "view")]
        entity.insert(Visibility::default());
        bones.push(entity.id());
    }
    let built = BuiltSkeleton { bones };
    let config = config.cloned().unwrap_or_default();
    wire_rig(
        &mut commands,
        root,
        &config,
        body.copied().unwrap_or(GlobalTransform::IDENTITY),
        spec.hand_rest,
        |name| built.bone(spec, name),
        |entity| {
            built
                .bones
                .iter()
                .position(|bone| *bone == entity)
                .map_or(Quat::IDENTITY, |index| spec.bones[index].rest.rotation)
        },
    );
    commands.entity(root).insert(built);
}

/// A rig's foot targets live in world space, not under the rig, so nothing despawns them with it.
fn drop_foot_targets(
    remove: On<Remove<LimbTargets>>,
    mut commands: Commands,
    rigs: Query<&LimbTargets>,
) {
    if let Ok(targets) = rigs.get(remove.entity) {
        for foot in targets.feet {
            commands.entity(foot).try_despawn();
        }
    }
}

/// Hang IK chains off both ankles and both wrists of a skeleton, and mark it ready.
fn wire_rig(
    commands: &mut Commands,
    root: Entity,
    config: &Humanoid,
    body: GlobalTransform,
    hand_rest: Vec3,
    find_bone: impl Fn(&str) -> Option<Entity>,
    rest_rotation: impl Fn(Entity) -> Quat,
) {
    // Every bone up front, so a rig with a renamed bone fails once and loudly rather than as four
    // systems that quietly do nothing.
    let find = |suffixed: String| {
        let found = find_bone(&suffixed);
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

    let mut feet = [Entity::PLACEHOLDER; 2];
    let mut knee_poles = [Entity::PLACEHOLDER; 2];
    let mut hands = [Entity::PLACEHOLDER; 2];
    let mut elbow_poles = [Entity::PLACEHOLDER; 2];

    for (foot, is_left) in [(foot_left, true), (foot_right, false)] {
        let side = if is_left { 1.0 } else { -1.0 };
        let index = usize::from(!is_left);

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
        feet[index] = target;
        knee_poles[index] = pole;
    }

    for (hand, is_left) in [(hand_left, true), (hand_right, false)] {
        let side = if is_left { 1.0 } else { -1.0 };
        let index = usize::from(!is_left);

        // Elbows bend the other way from knees, hence the sign.
        //
        // The hand target hangs by the hip, measured off the rig rather than guessed: the model's
        // rest pose is a T-pose with the hands 0.8 m out at 1.45 m up, and the arm is 0.41 + 0.39
        // long. A first guess of 0.3 m out at 0.9 m up and 0.3 m forward left both arms sticking
        // straight out in front like a sleepwalker — reachable, so the IK reported `Exact` and
        // there was nothing to see but the render. The second, at 0.86 up, left the hand only
        // 0.49 m below a shoulder on a 0.805 m arm, so the elbow folded and the forearm jutted
        // forwards. An arm hangs when the hand is about an arm's length below the shoulder.
        let pole = commands
            .spawn((
                Transform::from_xyz(0.0, 0.0, 50.0),
                PoleTarget,
                ChildOf(root),
            ))
            .id();
        let target = commands
            .spawn((
                Transform::from_translation(hand_rest * Vec3::new(side, 1.0, 1.0)),
                ChildOf(root),
            ))
            .id();
        commands.entity(hand).insert(IkChain::new(target, pole));
        hands[index] = target;
        elbow_poles[index] = pole;
    }

    // Optional: a rig with no torso just does not lean. Everything else still works, so this
    // warns and carries on rather than refusing to wire the rig up at all.
    match find(config.torso_bone.clone()) {
        Some(entity) => {
            let rest = rest_rotation(entity);
            commands.entity(root).insert(TorsoBone { entity, rest });
        }
        None => warn!("stickman rig {root}: no torso bone, it will not lean into its walk"),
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
        LimbTargets {
            hands,
            feet,
            elbow_poles,
            knee_poles,
        },
    ));
}

/// Read the thigh and shin lengths and the hip's position off the loaded skeleton, once.
///
/// **A frame later than `wire_up_rig`, and that is not an accident.** Inside the scene-ready
/// observer the bone entities exist but their `GlobalTransform`s have not been propagated yet, so
/// every bone reads as the origin — measured, that gave a leg 0 m long and a hip at the world
/// origin, which the gait then dutifully clamped every foot target to, three metres from the body.
/// The bug looked like a broken clamp and was a stale transform.
///
/// Once measured, the gait puts the feet down on the ground under the rig, as a landing does —
/// see `gait::land`.
fn measure_legs(
    mut commands: Commands,
    rigs: Query<
        (
            Entity,
            Option<&Humanoid>,
            &FootBones,
            &GlobalTransform,
            Has<BuiltSkeleton>,
        ),
        (With<RigReady>, Without<Legs>),
    >,
    parents: Query<&ChildOf>,
    globals: Query<&GlobalTransform>,
) {
    for (root, config, feet, body, built) in &rigs {
        let measure = || {
            let foot = feet.left;
            let knee = parents.get(foot).map(ChildOf::parent).ok()?;
            let hip = parents.get(knee).map(ChildOf::parent).ok()?;
            let at = |entity: Entity| globals.get(entity).ok().map(|g| g.translation());
            let (foot, knee, hip) = (at(foot)?, at(knee)?, at(hip)?);
            Some(Legs {
                hip: body.affine().inverse().transform_point3(hip),
                reach: hip.distance(knee) + knee.distance(foot),
            })
        };
        match measure() {
            // A leg of no length means the skeleton is not the shape this expects; clamping
            // against it would pin every foot to one point, so leave the gait unclamped instead.
            Some(legs) if legs.reach > 1e-3 => {
                commands.entity(root).insert(legs);
            }
            // Built this frame: its transforms have not been propagated yet, so every bone still
            // reads as the origin. Wiring it up already found every bone it needs.
            _ if built => {}
            _ => warn!(
                "stickman rig {root}: no knee and hip above {:?}.L, feet will not be reach-limited",
                config.map_or("Foot".into(), |c| c.foot_bone.clone()),
            ),
        }
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gait::{Gait, GaitPlugin, Ground, GroundCallback, Grounded};
    use crate::ik::IkPlugin;
    use crate::pose::PosePlugin;

    fn app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            TransformPlugin,
            RigPlugin,
            IkPlugin,
            GaitPlugin,
            PosePlugin,
        ));
        app
    }

    fn spawn(app: &mut App, at: Vec3, gait: Gait) -> Entity {
        app.world_mut()
            .spawn((
                Transform::from_translation(at),
                Humanoid::default(),
                gait,
                SkeletonSpec::stickman(),
            ))
            .id()
    }

    /// The shipped skeleton in code measures as the model does: a leg 0.595 + 0.447 long from a
    /// hip on the centreline a metre up.
    #[test]
    fn a_built_stickman_is_wired_and_measured() {
        let mut app = app();
        let root = spawn(&mut app, Vec3::new(10.0, 0.0, 5.0), Gait::default());
        for _ in 0..3 {
            app.update();
        }
        let world = app.world();
        assert!(world.entity(root).contains::<RigReady>());
        let legs = *world
            .entity(root)
            .get::<Legs>()
            .expect("legs were not measured");
        assert!((legs.reach - 1.0425).abs() < 1e-3, "{}", legs.reach);
        assert!(
            legs.hip.distance(Vec3::new(0.0, 1.002, 0.0)) < 1e-3,
            "{:?}",
            legs.hip
        );
        assert!(world.entity(root).contains::<TorsoBone>());
    }

    /// Wired the frame it was spawned, before its transform was propagated, a built rig still
    /// starts with its feet under it rather than at the world origin.
    #[test]
    fn a_built_rig_starts_with_its_feet_under_it() {
        let mut app = app();
        let at = Vec3::new(10.0, 0.0, 5.0);
        let root = spawn(&mut app, at, Gait::default());
        for _ in 0..3 {
            app.update();
        }
        let targets = *app.world().entity(root).get::<LimbTargets>().unwrap();
        for foot in targets.feet {
            let foot = app
                .world()
                .entity(foot)
                .get::<Transform>()
                .unwrap()
                .translation;
            assert!(foot.distance(at) < 0.5, "a foot started at {foot:?}");
        }
    }

    /// Foot targets live in world space; despawning the rig takes them with it.
    #[test]
    fn foot_targets_go_with_the_rig() {
        let mut app = app();
        let root = spawn(&mut app, Vec3::ZERO, Gait::default());
        app.update();
        let targets = *app.world().entity(root).get::<LimbTargets>().unwrap();
        app.world_mut().entity_mut(root).despawn();
        app.update();
        for foot in targets.feet {
            assert!(
                app.world().get_entity(foot).is_err(),
                "a foot target outlived its rig"
            );
        }
    }

    /// `Ground::Callback` puts the feet where the app's own trace says the ground is.
    #[test]
    fn the_ground_callback_is_the_ground() {
        let mut app = app();
        app.insert_resource(GroundCallback::new(|from, reach| {
            (from.y - reach < 0.3).then_some(Vec3::new(from.x, 0.3, from.z))
        }));
        let root = spawn(
            &mut app,
            Vec3::new(0.0, 0.3 - HIP_DROP, 0.0),
            Gait {
                ground: Ground::Callback,
                ..default()
            },
        );
        app.update();
        app.update();
        // A landing puts both feet straight down onto the ground.
        app.world_mut().entity_mut(root).insert(Grounded(false));
        app.update();
        app.world_mut().entity_mut(root).insert(Grounded(true));
        app.update();
        let targets = *app.world().entity(root).get::<LimbTargets>().unwrap();
        for foot in targets.feet {
            let y = app
                .world()
                .entity(foot)
                .get::<Transform>()
                .unwrap()
                .translation
                .y;
            assert!((y - 0.3).abs() < 1e-4, "a foot landed at {y}");
        }
    }

    #[test]
    fn a_bone_faces_where_it_is_told() {
        let rotation = bone_facing(Vec3::NEG_Y, Vec3::NEG_Z);
        assert!((rotation * Vec3::Y).distance(Vec3::NEG_Y) < 1e-5);
        assert!((rotation * Vec3::NEG_Z).distance(Vec3::NEG_Z) < 1e-5);
    }
}
