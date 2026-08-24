//! Deciding where the feet go.
//!
//! The IK will put a foot wherever it is told; this is what tells it. The rule is the one from
//! `stickman_test`, kept because it reads well and costs almost nothing:
//!
//! 1. Each foot has a **stance** — where it would stand if the body stopped right now.
//! 2. A foot that has drifted further than [`Gait::step_length`] from its stance takes a step.
//! 3. **Only one foot steps at a time**, so the body always has something under it.
//! 4. A step interpolates to the new spot and arcs through a sine, so the foot lifts.
//!
//! # Why this is not a walk cycle
//!
//! There is no animation and no clip to blend. Feet are placed against the world and the body moves
//! independently, so the gait is correct at any speed, in any direction, turning or strafing, and on
//! ground that is not flat — none of which a canned cycle gives without a blend tree per case. It
//! is also what makes the character look like it is *reacting* to being pushed around, which matters
//! in a game where players shove each other.

use avian3d::prelude::*;
use bevy::prelude::*;

/// Set `STICKMAN_GAIT_DEBUG` to have every solve logged.
///
/// Read once rather than per limb per frame — `std::env::var` allocates, and this sits in the
/// innermost loop of the rig.
static GAIT_DEBUG: std::sync::LazyLock<bool> =
    std::sync::LazyLock::new(|| std::env::var("STICKMAN_GAIT_DEBUG").is_ok());

use crate::rig::{FootTarget, RigReady};

/// How a rig walks. Goes on the rig root, alongside [`Humanoid`](crate::rig::Humanoid).
#[derive(Component, Clone, Copy, Debug)]
pub struct Gait {
    /// How far a foot may drift from its stance before it steps, in metres.
    ///
    /// Doubles as the stride length, since a foot steps to where the stance *is* — the faster the
    /// body moves, the further past this the stance has already travelled by touchdown.
    pub step_length: f32,
    /// How high the foot arcs mid-step.
    pub step_height: f32,
    /// Steps per second, roughly. A step takes `1.0 / step_speed` seconds.
    pub step_speed: f32,
    /// Half the distance between the feet, in metres.
    pub stance_width: f32,
    /// How far ahead of the body the stance is placed, per metre per second of travel.
    ///
    /// Without this the feet always land *under* the body and the character walks like it is being
    /// dragged. Real walking puts the foot down where the body is about to be.
    pub lead: f32,
    /// How far down to look for the ground from hip height.
    pub ground_reach: f32,
}

impl Default for Gait {
    fn default() -> Self {
        Self {
            // Sized against the rig, not picked for looks. The model's leg is 0.595 + 0.447 =
            // 1.042 long with the hip about a metre up, so a foot much past 0.3 m from under the
            // hip cannot be reached: at 0.45 the solver reported `Stretched` for most of every
            // stride and the character walked with its legs in a splayed V.
            step_length: 0.30,
            step_height: 0.14,
            step_speed: 3.2,
            stance_width: 0.18,
            lead: 0.13,
            ground_reach: 2.0,
        }
    }
}

/// A step in progress, on a foot target entity.
#[derive(Component, Clone, Copy, Debug)]
pub struct Stepping {
    from: Vec3,
    to: Vec3,
    /// 0 at lift-off, 1 at touchdown.
    progress: f32,
}

/// Where the body is going, in world space. Set this from your character controller.
///
/// Kept separate from avian's `LinearVelocity` on purpose: a remote player in a networked game is
/// interpolated rather than simulated and has no rigid body at all, but still has to walk.
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct GaitVelocity(pub Vec3);

pub struct GaitPlugin;

impl Plugin for GaitPlugin {
    fn build(&self, app: &mut App) {
        // Before the IK, which runs in `PostUpdate`: targets move, then the legs follow them in the
        // same frame. The other order costs a frame of lag on every step.
        app.add_systems(Update, (start_steps, advance_steps).chain());
    }
}

/// Where a foot wants to be standing, given where the body is and where it is going.
///
/// Pure, so the part that decides a gait's shape can be tested without a rig, a scene or a GPU.
pub fn stance(body: Vec3, facing: Quat, velocity: Vec3, is_left: bool, gait: &Gait) -> Vec3 {
    let side = if is_left { 1.0 } else { -1.0 };
    let across = facing * Vec3::X * side * gait.stance_width;
    // Only the horizontal part leads: a character falling should not reach its feet downwards.
    let travel = Vec3::new(velocity.x, 0.0, velocity.z) * gait.lead;
    body + across + travel
}

/// Should this foot pick itself up?
///
/// Split out because "one foot at a time" is the rule that makes the whole thing look like walking
/// rather than hopping, and it is the one most easily broken by a later refactor.
pub fn wants_to_step(
    foot: Vec3,
    stance: Vec3,
    another_foot_is_stepping: bool,
    gait: &Gait,
) -> bool {
    !another_foot_is_stepping && foot.distance(stance) > gait.step_length
}

fn start_steps(
    mut commands: Commands,
    rigs: Query<(Entity, &GlobalTransform, &Gait, Option<&GaitVelocity>), With<RigReady>>,
    targets: Query<(Entity, &FootTarget, &GlobalTransform)>,
    stepping: Query<&Stepping>,
    spatial: SpatialQuery,
) {
    for (rig, body, gait, velocity) in &rigs {
        let velocity = velocity.copied().unwrap_or_default().0;
        let mine: Vec<(Entity, &FootTarget, &GlobalTransform)> = targets
            .iter()
            .filter(|(_, foot, _)| foot.rig == rig)
            .collect();
        let busy = mine.iter().any(|(entity, _, _)| stepping.contains(*entity));

        for (entity, foot, at) in &mine {
            let (_, facing, translation) = body.to_scale_rotation_translation();
            let wanted = stance(translation, facing, velocity, foot.is_left, gait);
            let wanted = drop_to_ground(&spatial, wanted, gait, rig);

            if *GAIT_DEBUG {
                info!(
                    "foot left={} at={:?} stance={:?} drift={:.3} limit={:.3} busy={busy}",
                    foot.is_left,
                    at.translation(),
                    wanted,
                    at.translation().distance(wanted),
                    gait.step_length,
                );
            }
            if !wants_to_step(at.translation(), wanted, busy, gait) {
                continue;
            }
            commands.entity(*entity).insert(Stepping {
                from: at.translation(),
                to: wanted,
                progress: 0.0,
            });
            // One per frame per rig: the next foot's turn comes once this step lands.
            break;
        }
    }
}

/// Put a stance point on whatever is under it.
///
/// Falls back to the point itself when nothing is hit, which is what happens at the edge of a
/// platform. A foot placed in mid-air looks better than one snapped to a distant floor, and the
/// character is about to fall off anyway.
fn drop_to_ground(spatial: &SpatialQuery, at: Vec3, gait: &Gait, rig: Entity) -> Vec3 {
    let from = at + Vec3::Y * gait.ground_reach * 0.5;
    let filter = SpatialQueryFilter::default().with_excluded_entities([rig]);
    spatial
        .cast_ray(from, Dir3::NEG_Y, gait.ground_reach, true, &filter)
        .map(|hit| from + Vec3::NEG_Y * hit.distance)
        .unwrap_or(at)
}

fn advance_steps(
    mut commands: Commands,
    time: Res<Time>,
    rigs: Query<&Gait>,
    mut steps: Query<(Entity, &FootTarget, &mut Stepping, &mut Transform)>,
    globals: Query<&GlobalTransform>,
    parents: Query<&ChildOf>,
) {
    for (entity, foot, mut step, mut transform) in &mut steps {
        let Ok(gait) = rigs.get(foot.rig) else {
            continue;
        };

        step.progress += time.delta_secs() * gait.step_speed;
        let along = step.progress.clamp(0.0, 1.0);

        // Ease in and out, so the foot does not start and stop dead.
        let eased = along * along * (3.0 - 2.0 * along);
        let mut at = step.from.lerp(step.to, eased);
        at.y += gait.step_height * (std::f32::consts::PI * along).sin();

        // The target rides the rig, so the world-space arc has to come back into the parent's
        // space or the foot is left behind the moment the body moves.
        transform.translation = match parents.get(entity).ok().map(ChildOf::parent) {
            Some(parent) => globals
                .get(parent)
                .map(|global| global.affine().inverse().transform_point3(at))
                .unwrap_or(at),
            None => at,
        };

        if step.progress >= 1.0 {
            commands.entity(entity).remove::<Stepping>();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Standing still, the feet sit either side of the body and nowhere else.
    #[test]
    fn a_standing_stance_is_symmetric() {
        let gait = Gait::default();
        let left = stance(Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, true, &gait);
        let right = stance(Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, false, &gait);

        assert!((left.x - gait.stance_width).abs() < 1e-6);
        assert!((right.x + gait.stance_width).abs() < 1e-6);
        assert_eq!(left.y, 0.0);
        assert_eq!(left.z, 0.0);
    }

    /// Walking, the stance is *ahead* of the body — otherwise the character looks dragged along.
    #[test]
    fn the_stance_leads_the_body_when_moving() {
        let gait = Gait::default();
        let walking = stance(
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::new(0.0, 0.0, -2.0),
            true,
            &gait,
        );
        assert!(
            walking.z < -0.1,
            "the stance did not lead the body: {walking:?}",
        );
    }

    /// Falling is not walking: vertical speed must not reach the feet downwards.
    #[test]
    fn falling_does_not_move_the_stance() {
        let gait = Gait::default();
        let standing = stance(Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, true, &gait);
        let falling = stance(
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::new(0.0, -9.0, 0.0),
            true,
            &gait,
        );
        assert_eq!(standing, falling);
    }

    /// The stance turns with the body, so a character strafing does not cross its own legs.
    #[test]
    fn the_stance_turns_with_the_body() {
        let gait = Gait::default();
        let turned = stance(
            Vec3::ZERO,
            Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            Vec3::ZERO,
            true,
            &gait,
        );
        assert!(
            turned.z.abs() > gait.stance_width * 0.9,
            "a quarter turn should have put the left foot on the z axis: {turned:?}",
        );
    }

    /// One foot at a time. Without this the character hops, and there is no frame where it is
    /// actually standing on anything.
    #[test]
    fn a_foot_waits_for_the_other_to_land() {
        let gait = Gait::default();
        let far = Vec3::new(gait.step_length * 3.0, 0.0, 0.0);

        assert!(
            wants_to_step(Vec3::ZERO, far, false, &gait),
            "a foot well past its stance should step",
        );
        assert!(
            !wants_to_step(Vec3::ZERO, far, true, &gait),
            "a foot stepped while the other was already in the air",
        );
        assert!(
            !wants_to_step(Vec3::ZERO, Vec3::new(0.01, 0.0, 0.0), false, &gait),
            "a foot stepped when it had barely moved",
        );
    }
}
