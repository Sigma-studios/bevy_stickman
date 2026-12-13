//! Driving a rig's bones from [`two_bone`].
//!
//! The old crate put an `IkConstraint` on the end-effector bone with a `chain_length`, and walked
//! that many parents up. [`IkChain`] keeps the same shape — it goes on the ankle or the wrist, and
//! the knee and hip are found by walking up two parents — because that is what a glTF skeleton
//! gives you and it means no rig authoring changes.
//!
//! # Why this writes rotations and not positions
//!
//! A skeleton is a transform hierarchy: the only thing that can move an ankle is rotating the bones
//! above it. So the solver's answer, which is *positions* for the joint and the end, has to be
//! turned back into two rotations. Both are computed from the same snapshot of the hierarchy in one
//! pass, with the second accounting for the fact that the first has already swung the joint — see
//! [`solve_chains`]. Doing it in two passes with a transform propagation in between would work too,
//! and would cost a whole extra propagation of every bone in the rig.

use bevy::prelude::*;
use bevy::transform::systems::{
    mark_dirty_trees, propagate_parent_transforms, sync_simple_transforms,
};

/// Set `STICKMAN_IK_DEBUG` to have every solve logged.
///
/// Read once rather than per limb per frame — `std::env::var` allocates, and this sits in the
/// innermost loop of the rig.
static IK_DEBUG: std::sync::LazyLock<bool> =
    std::sync::LazyLock::new(|| std::env::var("STICKMAN_IK_DEBUG").is_ok());

use crate::two_bone::{self, Reach};

/// A two-bone IK chain, placed on the **end** bone: the ankle or the wrist.
///
/// The joint and root are its parent and grandparent in the skeleton.
#[derive(Component, Clone, Copy, Debug)]
pub struct IkChain {
    /// Entity whose global translation the end of the chain should reach.
    pub target: Entity,
    /// Entity the joint is drawn towards — what stops a knee bending backwards.
    pub pole: Entity,
    /// Rotates the bend plane about the root-to-target axis, for rigs whose joint does not bend
    /// straight at the pole.
    pub pole_angle: f32,
    pub enabled: bool,
    /// Somewhere else to reach for, blended over [`IkChain::target`].
    ///
    /// This is how a pose takes a limb away from whatever normally drives it without disturbing
    /// that driver: the gait keeps planting its foot target where it always would, and a jump or a
    /// dive simply reaches somewhere else for as long as it wants to. Set by
    /// [`crate::pose::StickmanPose`]; anything else may set it too.
    pub aim: Option<Aim>,
    /// Hold the end bone at this world rotation, whatever the two bones above it are doing.
    ///
    /// `None` leaves the end bone at its own local rotation, so it turns with the limb — a hand
    /// following its forearm. A foot wants the opposite: flat on the floor while the shin swings
    /// over it. Set outright in the same solve, so it costs nothing and is never a frame behind.
    pub end_rotation: Option<Quat>,
}

/// A world-space override for one chain: where to reach and where to bend, and how much.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aim {
    pub at: Vec3,
    /// Where to draw the joint instead of the chain's own pole, if anywhere.
    pub pole: Option<Vec3>,
    /// 0 is the chain's own target, 1 is [`Aim::at`].
    pub weight: f32,
}

impl IkChain {
    pub fn new(target: Entity, pole: Entity) -> Self {
        Self {
            target,
            pole,
            pole_angle: 0.0,
            enabled: true,
            aim: None,
            end_rotation: None,
        }
    }

    /// The target and pole the solver should use, given where the chain's own entities are.
    pub fn resolve(&self, target: Vec3, pole: Vec3) -> (Vec3, Vec3) {
        match self.aim {
            Some(aim) if aim.weight > 0.0 => {
                let weight = aim.weight.min(1.0);
                (
                    target.lerp(aim.at, weight),
                    aim.pole.map_or(pole, |wanted| pole.lerp(wanted, weight)),
                )
            }
            _ => (target, pole),
        }
    }
}

/// How a chain's two bones are rolled about their own length at rest: the normal of the plane the
/// limb bends in, in each bone's own space. Recorded by the first solve.
#[derive(Component, Clone, Copy, Debug)]
pub struct IkRest {
    pub upper: Vec3,
    pub lower: Vec3,
}

/// What the last solve did, for debugging a rig that looks wrong.
///
/// [`Reach::Stretched`] every frame means the target is out of the limb's range, which is a
/// targeting bug and not a solver one; without this it looks identical to IK that does not work.
#[derive(Component, Clone, Copy, Debug)]
pub struct IkResult {
    pub reach: Reach,
    /// How far the *solution* was from the target. Zero whenever the target is in range, which is
    /// exactly why it is not enough on its own: it says nothing about whether the rotations written
    /// onto the skeleton put the bone where the solution said. Compare [`IkResult::end`] against
    /// the bone's own `GlobalTransform` for that.
    pub error: f32,
    /// Where the solver put the joint and the end, in world space.
    pub joint: Vec3,
    pub end: Vec3,
}

/// Runs the IK.
///
/// # Why this runs *after* propagation and then propagates again
///
/// The solver works in world space: it needs to know where the hip actually is to aim a leg at a
/// world-space foot target. Running before [`TransformSystems::Propagate`] — the obvious slot,
/// since the bones it writes have to reach the renderer — means every `GlobalTransform` it reads
/// was computed at the end of the *previous* frame, so it aims the leg from where the hip was one
/// frame ago.
///
/// That is invisible in every way that matters except the one that counts. The solution is exact,
/// so [`IkResult`] reports no error; the pose is wrong by however far the body moved since. On a
/// stickman walking at 1.6 m/s this measured as **33 mm of average pose error with the solver
/// reporting zero**, and it reads as planted feet skating along the floor.
///
/// So: solve against transforms that are current, then re-run Bevy's propagation over what was
/// touched. The second pass is not a second full propagation — `mark_dirty_trees` only walks the
/// subtrees whose `Transform` actually changed, which is the four bones this just wrote.
pub struct IkPlugin;

/// The solve and the propagation after it, for anything that has to aim a chain first.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IkSystems;

impl Plugin for IkPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            PostUpdate,
            (
                solve_chains,
                mark_dirty_trees,
                propagate_parent_transforms,
                sync_simple_transforms,
            )
                .chain()
                .in_set(IkSystems)
                .after(TransformSystems::Propagate),
        );
    }
}

/// Solve every chain, writing local rotations onto the root and joint bones.
pub fn solve_chains(
    mut commands: Commands,
    chains: Query<(Entity, &IkChain, Option<&IkRest>)>,
    parents: Query<&ChildOf>,
    globals: Query<&GlobalTransform>,
    mut locals: Query<&mut Transform>,
) {
    for (end, chain, rest) in &chains {
        if !chain.enabled {
            continue;
        }

        // Ankle → knee → hip, and one more for the hip's own parent, which is what turns a world
        // rotation back into the local one the hierarchy stores.
        let Ok(joint) = parents.get(end).map(ChildOf::parent) else {
            continue;
        };
        let Ok(root) = parents.get(joint).map(ChildOf::parent) else {
            continue;
        };
        let above_root = parents.get(root).map(ChildOf::parent).ok();

        let (Ok(end_global), Ok(joint_global), Ok(root_global)) =
            (globals.get(end), globals.get(joint), globals.get(root))
        else {
            continue;
        };
        let (Ok(target), Ok(pole)) = (globals.get(chain.target), globals.get(chain.pole)) else {
            continue;
        };
        let (target_at, pole_at) = chain.resolve(target.translation(), pole.translation());

        let root_at = root_global.translation();
        let joint_at = joint_global.translation();
        let end_at = end_global.translation();

        // Measured from the rig every frame rather than cached at setup. A cached length is wrong
        // the moment anything scales the skeleton, and reads as bones that stretch.
        let upper = root_at.distance(joint_at);
        let lower = joint_at.distance(end_at);
        if upper < 1e-6 || lower < 1e-6 {
            continue;
        }

        let solved = two_bone::solve(root_at, target_at, pole_at, upper, lower, chain.pole_angle);

        // Which way each bone points, in its own space, is where its child sits. How it is rolled
        // about that is taken from the rest pose, the first time the chain is seen, against the
        // chain's own pole: the one frame where the bones are known to be as the model was built.
        let (Ok(joint_local), Ok(end_local)) = (locals.get(joint), locals.get(end)) else {
            continue;
        };
        let (upper_axis, lower_axis) = (joint_local.translation, end_local.translation);
        let rest = rest.copied().unwrap_or_else(|| {
            let normal =
                two_bone::solve(root_at, end_at, pole.translation(), upper, lower, 0.0).normal;
            let rest = IkRest {
                upper: root_global.rotation().inverse() * normal,
                lower: joint_global.rotation().inverse() * normal,
            };
            commands.entity(end).insert(rest);
            rest
        });

        // Set outright, never swung from last frame's rotation: a swing leaves the roll to
        // whatever path the limb took to get here, and it drifts. See [`two_bone::orient`].
        let root_solved = two_bone::orient(
            upper_axis,
            rest.upper,
            solved.joint - root_at,
            solved.normal,
        );
        let joint_solved = two_bone::orient(
            lower_axis,
            rest.lower,
            solved.end - solved.joint,
            solved.normal,
        );

        // Back into the hierarchy's local space.
        let above = above_root
            .and_then(|entity| globals.get(entity).ok())
            .map(|global| global.rotation())
            .unwrap_or(Quat::IDENTITY);
        if let Ok(mut transform) = locals.get_mut(root) {
            transform.rotation = above.inverse() * root_solved;
        }
        if let Ok(mut transform) = locals.get_mut(joint) {
            transform.rotation = root_solved.inverse() * joint_solved;
        }
        if let Some(wanted) = chain.end_rotation
            && let Ok(mut transform) = locals.get_mut(end)
        {
            transform.rotation = joint_solved.inverse() * wanted;
        }

        if *IK_DEBUG {
            info!(
                "chain end={end} upper={upper:.3} lower={lower:.3} target={:?} reach={:?} err={:.3}",
                target_at,
                solved.reach,
                solved.end.distance(target_at),
            );
        }
        commands.entity(end).insert(IkResult {
            reach: solved.reach,
            error: solved.end.distance(target_at),
            joint: solved.joint,
            end: solved.end,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a hip → knee → ankle chain along `-Y`, each bone `length` long, and a target.
    fn rig(app: &mut App, length: f32, target_at: Vec3, pole_at: Vec3) -> (Entity, Entity) {
        let target = app
            .world_mut()
            .spawn(Transform::from_translation(target_at))
            .id();
        let pole = app
            .world_mut()
            .spawn(Transform::from_translation(pole_at))
            .id();

        let ankle = app
            .world_mut()
            .spawn(Transform::from_xyz(0.0, -length, 0.0))
            .id();
        let knee = app
            .world_mut()
            .spawn(Transform::from_xyz(0.0, -length, 0.0))
            .add_child(ankle)
            .id();
        app.world_mut()
            .spawn(Transform::from_xyz(0.0, 1.0, 0.0))
            .add_child(knee);

        app.world_mut()
            .entity_mut(ankle)
            .insert(IkChain::new(target, pole));
        (ankle, target)
    }

    fn app() -> App {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, TransformPlugin, IkPlugin));
        app
    }

    /// The whole point, end to end through the hierarchy: the ankle lands on the target.
    ///
    /// Worth testing at this level and not just in `two_bone`, because everything that can go wrong
    /// between a correct solution and a correct *pose* — stale rotations, world-versus-local
    /// confusion, the parent swing not being carried into the child — lives here and not there.
    #[test]
    fn the_end_bone_reaches_its_target() {
        // The hip sits at y = 1 and each bone is 0.5 long, so every one of these is inside the
        // limb's one-unit reach. Asserting `Exact` below keeps it that way: the first draft of this
        // test had a target 1.08 away and the "failure" was the solver correctly reporting that it
        // could not get there.
        for target_at in [
            Vec3::new(0.4, 0.2, 0.3),
            Vec3::new(-0.5, 0.5, 0.0),
            Vec3::new(0.0, 0.4, -0.5),
        ] {
            let mut app = app();
            let (ankle, _) = rig(&mut app, 0.5, target_at, Vec3::new(0.0, 0.5, 9.0));

            // Twice: once to propagate the rest pose, once to solve from it.
            app.update();
            app.update();

            let result = *app.world().entity(ankle).get::<IkResult>().unwrap();
            assert_eq!(
                result.reach,
                Reach::Exact,
                "{target_at:?} is not actually reachable, so this tests nothing",
            );

            let reached = app
                .world()
                .entity(ankle)
                .get::<GlobalTransform>()
                .unwrap()
                .translation();
            assert!(
                reached.distance(target_at) < 1e-3,
                "ankle reached {reached:?}, wanted {target_at:?}",
            );
        }
    }

    /// Bones must not stretch to get there — the pose has to stay a pose.
    #[test]
    fn the_solved_pose_keeps_the_bone_lengths() {
        let mut app = app();
        let (ankle, _) = rig(
            &mut app,
            0.5,
            Vec3::new(0.35, 0.35, 0.2),
            Vec3::new(0.0, 0.5, 9.0),
        );
        app.update();
        app.update();

        let world = app.world();
        let knee = world.entity(ankle).get::<ChildOf>().unwrap().parent();
        let hip = world.entity(knee).get::<ChildOf>().unwrap().parent();
        let at = |entity: Entity| {
            world
                .entity(entity)
                .get::<GlobalTransform>()
                .unwrap()
                .translation()
        };

        assert!(
            (at(hip).distance(at(knee)) - 0.5).abs() < 1e-3,
            "thigh stretched"
        );
        assert!(
            (at(knee).distance(at(ankle)) - 0.5).abs() < 1e-3,
            "shin stretched"
        );
    }

    /// An out-of-range target is reported rather than silently approximated.
    #[test]
    fn an_unreachable_target_is_reported() {
        let mut app = app();
        let (ankle, _) = rig(
            &mut app,
            0.5,
            Vec3::new(0.0, -9.0, 0.0),
            Vec3::new(0.0, 0.5, 9.0),
        );
        app.update();
        app.update();

        let result = *app.world().entity(ankle).get::<IkResult>().unwrap();
        assert_eq!(result.reach, Reach::Stretched);
        assert!(result.error > 1.0, "error was {}", result.error);
    }

    /// A moving body does not drag its planted foot along.
    ///
    /// This is the one that catches solving against stale transforms. Every other test here holds
    /// the rig still, and a chain solved from last frame's `GlobalTransform`s passes all of them:
    /// the solution is exact, so `IkResult::error` reads zero, and the pose is wrong by however far
    /// the body moved in a frame. Measured on the walking example that was 15 mm per frame and
    /// three metres of skating over four metres walked, with the solver reporting no error at all.
    #[test]
    fn a_planted_foot_stays_put_while_the_body_moves() {
        let mut app = app();
        let target_at = Vec3::new(0.2, 0.3, 0.1);
        let (ankle, _) = rig(&mut app, 0.5, target_at, Vec3::new(0.0, 0.5, 9.0));

        // The hip's parent, which is what a walking body would be.
        let hip = app.world().entity(ankle).get::<ChildOf>().unwrap().parent();
        let hip = app.world().entity(hip).get::<ChildOf>().unwrap().parent();

        app.update();
        for step in 1..=6 {
            app.world_mut()
                .entity_mut(hip)
                .get_mut::<Transform>()
                .unwrap()
                .translation = Vec3::new(0.03 * step as f32, 1.0, 0.02 * step as f32);
            app.update();

            let reached = app
                .world()
                .entity(ankle)
                .get::<GlobalTransform>()
                .unwrap()
                .translation();
            assert!(
                reached.distance(target_at) < 1e-3,
                "the body moved and took the foot with it: step {step} left the ankle at \
                 {reached:?}, {:.4} m from its target",
                reached.distance(target_at),
            );
        }
    }

    /// Disabling a chain leaves the rig's own animation alone.
    #[test]
    fn a_disabled_chain_does_not_touch_the_bones() {
        let mut app = app();
        let (ankle, _) = rig(
            &mut app,
            0.5,
            Vec3::new(0.4, 0.4, 0.0),
            Vec3::new(0.0, 0.5, 9.0),
        );
        app.world_mut()
            .entity_mut(ankle)
            .get_mut::<IkChain>()
            .unwrap()
            .enabled = false;
        app.update();
        app.update();

        let reached = app
            .world()
            .entity(ankle)
            .get::<GlobalTransform>()
            .unwrap()
            .translation();
        assert!(
            reached.distance(Vec3::new(0.0, 0.0, 0.0)) < 1e-4,
            "a disabled chain moved the ankle to {reached:?}",
        );
    }
    /// The same target and pole give the same pose, however the limb got there.
    ///
    /// The bug this guards against: bones swung from last frame's rotation kept whatever roll the
    /// path had left them with, so a leg traced round a loop came back twisted — 45° at the knee
    /// per lap, 180° after four, a skinned leg wrung down to a point. Every other test here checks
    /// where the joints *are*, which that bug never touched.
    #[test]
    fn a_limb_traced_round_a_loop_comes_back_untwisted() {
        let mut app = app();
        let start = Vec3::new(0.2, 0.3, 0.1);
        let (ankle, target) = rig(&mut app, 0.5, start, Vec3::new(0.0, 0.5, 9.0));
        let knee = app.world().entity(ankle).get::<ChildOf>().unwrap().parent();
        let hip = app.world().entity(knee).get::<ChildOf>().unwrap().parent();
        let rotation = |app: &App, bone: Entity| {
            app.world()
                .entity(bone)
                .get::<Transform>()
                .unwrap()
                .rotation
        };
        let move_to = |app: &mut App, at: Vec3| {
            app.world_mut()
                .entity_mut(target)
                .get_mut::<Transform>()
                .unwrap()
                .translation = at;
            app.update();
        };
        app.update();
        app.update();
        let (hip_before, knee_before) = (rotation(&app, hip), rotation(&app, knee));

        for _ in 0..5 {
            for step in 0..60 {
                let turn = step as f32 / 60.0 * std::f32::consts::TAU;
                let offset = Vec3::new(
                    0.3 * turn.sin(),
                    0.25 * (1.0 - turn.cos()),
                    0.3 * (2.0 * turn).sin(),
                );
                move_to(&mut app, start + offset);
            }
        }
        move_to(&mut app, start);

        for (bone, before, what) in [(hip, hip_before, "hip"), (knee, knee_before, "knee")] {
            let drift = rotation(&app, bone).angle_between(before).to_degrees();
            assert!(
                drift < 0.1,
                "the {what} came back {drift:.1}° off where it started"
            );
        }
    }
}
