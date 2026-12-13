//! Deciding where the feet go.
//!
//! The IK will put a foot wherever it is told; this is what tells it. The rule is the one from
//! `stickman_test`, kept because it reads well and costs almost nothing:
//!
//! 1. Each foot has a **stance** — where it would stand if the body stopped right now.
//! 2. A foot that has drifted a [`stride`] from its stance takes a step.
//! 3. **Only one foot steps at a time**, so the body always has something under it.
//! 4. A step interpolates to the new spot and arcs through a sine, so the foot lifts.
//! 5. It aims at the [`touchdown`] point rather than the stance, because the stance is moving.
//!
//! # Why this is not a walk cycle
//!
//! There is no animation and no clip to blend. Feet are placed against the world and the body moves
//! independently, so the gait is correct at any speed, in any direction, turning or strafing, and on
//! ground that is not flat — none of which a canned cycle gives without a blend tree per case. It
//! is also what makes the character look like it is *reacting* to being pushed around, which matters
//! in a game where players shove each other.
//!
//! # What "correct at any speed" costs
//!
//! Rules 1–4 alone are not. With a fixed stride and a fixed swing rate, a character ambling takes
//! the same lunging steps as one marching, and one moving faster than its legs swing simply leaves
//! its feet behind and drags them. Measured across 0.4 to 5 m/s on this rig, that was 12% of leg
//! solves out of range at the slow end and 45% at the fast one, with five metres of skating in
//! twenty-three. Both ends are fixed by letting the speed set the numbers — [`stride`] and
//! [`swing`] — rather than by picking a stride that suits one speed.
//!
//! Everything the walk is judged on is measurable, and the tuning here came from measuring rather
//! than from watching: `cargo run --example walk` with `WALK_STATS=n` prints the fraction of leg
//! solves that could not reach, how far planted feet slid, and how much of the time both feet were
//! down. A gait bug that is obvious in those numbers can be invisible on screen — see [`crate::ik`]
//! for the one that cost the most.

#[cfg(feature = "avian")]
use avian3d::prelude::*;
use bevy::ecs::system::SystemParam;
use bevy::prelude::*;

/// Set `STICKMAN_GAIT_DEBUG` to have every solve logged.
///
/// Read once rather than per limb per frame — `std::env::var` allocates, and this sits in the
/// innermost loop of the rig.
static GAIT_DEBUG: std::sync::LazyLock<bool> =
    std::sync::LazyLock::new(|| std::env::var("STICKMAN_GAIT_DEBUG").is_ok());

use crate::pose::StickmanPose;
use crate::rig::{FootTarget, Legs, RigReady, TorsoBone};

/// What a rig's feet stand on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ground {
    /// A flat floor at this height, everywhere. No physics world needed.
    Plane(f32),
    /// Whatever the app's [`GroundCallback`] says is there.
    ///
    /// For a game that has a world to stand on and its own way of tracing it — a map format with
    /// its own collision, a physics engine other than avian — and no reason to build a second
    /// physics world just for the feet. Without the resource the feet stay where they were asked
    /// to be, as they do over a gap.
    Callback,
    /// Whatever an avian ray hits on these layers.
    ///
    /// **A rig parented to a character controller needs a mask.** The ray already skips the rig
    /// root, but the body a game hangs a rig off is the rig's *parent* — a capsule, right where the
    /// feet are looking — so with everything on one layer each foot lands on top of its own owner's
    /// collider and the character walks along at hip height. Put the room on its own layer and name
    /// it here.
    #[cfg(feature = "avian")]
    Raycast(LayerMask),
}

impl Default for Ground {
    fn default() -> Self {
        #[cfg(feature = "avian")]
        return Ground::Raycast(LayerMask::ALL);
        #[cfg(not(feature = "avian"))]
        return Ground::Plane(0.0);
    }
}

/// Whether the rig is standing on anything. Goes on the rig root; absent means grounded.
///
/// The gait only knows how to walk. Off the ground there is nothing to step on, so while this is
/// `false` the feet stop stepping and hang under the hips instead — tucked up by
/// [`Gait::air_tuck`] — and the moment it turns `true` again both feet are put straight down under
/// the body, which is what a landing looks like. A jump or a dive that wants its legs somewhere
/// particular says so with [`StickmanPose`]; this is only the default.
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grounded(pub bool);

impl Default for Grounded {
    fn default() -> Self {
        Grounded(true)
    }
}

/// Put on a rig while it runs.
///
/// **The walk cannot run.** It keeps one foot planted at all times and swings the other across the
/// whole stride before the planted one may leave, so the only way it keeps up with a fast body is
/// to swing faster: at 7.5 m/s that is twenty steps a second, a millipede. A run is a different
/// shape. Each foot follows its own cycle, half a cycle apart — on the ground for a short
/// [`Gait::run_duty`] under the body, then a long swing through the air to the next touchdown —
/// at a nearly fixed cadence, and a faster run is a longer stride.
#[derive(Component, Clone, Copy, Debug)]
pub struct Running {
    /// Through the cycle, 0..1. The left foot touches down at 0, the right at 0.5.
    pub phase: f32,
    planted: [Vec3; 2],
    lifted: [Vec3; 2],
}

impl Running {
    /// Where a foot is in its own cycle, 0..1, touching down at 0.
    pub fn foot_phase(&self, is_left: bool) -> f32 {
        (self.phase + if is_left { 0.0 } else { 0.5 }).fract()
    }
}

/// Put on a rig while it is off the ground, so the landing is noticed.
#[derive(Component, Clone, Copy, Debug)]
struct InAir;

/// The app's own ground test, for [`Ground::Callback`].
///
/// Called with a point above where a foot wants to go and how far down to look, it answers with
/// the point on the ground straight below, or `None` when there is nothing within reach. Called a
/// couple of times per step and, for a running rig, once per swinging foot per frame — a ray down,
/// not a sweep, is all it is asked for.
///
/// ```ignore
/// app.insert_resource(GroundCallback::new(move |from, reach| {
///     my_world.ray_down(from, reach).map(|hit| hit.point)
/// }));
/// ```
#[derive(Resource, Clone)]
pub struct GroundCallback(pub std::sync::Arc<dyn Fn(Vec3, f32) -> Option<Vec3> + Send + Sync>);

impl GroundCallback {
    pub fn new(probe: impl Fn(Vec3, f32) -> Option<Vec3> + Send + Sync + 'static) -> Self {
        Self(std::sync::Arc::new(probe))
    }
}

/// The ground, however this build finds it.
#[derive(SystemParam)]
pub struct GroundProbe<'w, 's> {
    /// Optional, so a build with avian in it can still walk on a plane or a callback without a
    /// physics world.
    #[cfg(feature = "avian")]
    spatial: Option<SpatialQuery<'w, 's>>,
    callback: Option<Res<'w, GroundCallback>>,
    _unused: std::marker::PhantomData<&'s ()>,
}

/// How a rig walks. Goes on the rig root, alongside [`Humanoid`](crate::rig::Humanoid).
#[derive(Component, Clone, Copy, Debug)]
pub struct Gait {
    /// The longest stride this rig should ever take, in metres.
    ///
    /// A cap, not a target: see [`stride`]. What a foot actually waits for is the shorter of this
    /// and what [`Gait::step_time`] asks for at the current speed.
    pub step_length: f32,
    /// Roughly how long a foot stays planted, in seconds. This is what sets the cadence.
    ///
    /// **The stride has to follow the speed.** With a fixed trigger distance the character takes
    /// the same enormous stride whatever it is doing: measured, ambling at 0.4 m/s produced a
    /// 0.69 m stride held for over a second at a time, and 12% of leg solves out of range at the
    /// ends of it, because a stride sized for a brisk walk is a lunge at a crawl.
    pub step_time: f32,
    /// How high the foot arcs mid-step.
    pub step_height: f32,
    /// The *slowest* a foot may swing, in steps per second — a step takes `1.0 / step_speed`
    /// seconds. A body outrunning its own legs swings them faster; see [`swing`].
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
    /// What counts as ground. See [`Ground`].
    pub ground: Ground,
    /// How far down the legs hang in the air, as a fraction of their reach. 1 is dead straight.
    pub air_tuck: f32,
    /// Above this speed the rig runs rather than walks: see [`Running`]. Infinite never runs.
    pub run_from: f32,
    /// Seconds for one full running cycle — a step with each foot.
    pub run_cycle: f32,
    /// The fraction of the cycle each foot spends on the ground. Under a half, so there is a moment
    /// with both feet in the air: that is the difference between a run and a fast walk.
    pub run_duty: f32,
    /// How high a running foot swings.
    pub run_step_height: f32,
    /// How far the torso tips into a walk, in radians at [`Gait::lean_speed`] and above.
    ///
    /// Small, and worth having anyway: the feet and the body are driven by completely separate
    /// things here, so without it the character's upper half is rigid while its legs work, which is
    /// the tell that an animation is procedural.
    pub lean_forward: f32,
    /// The same, sideways, for a character strafing or being shoved. Less than
    /// [`Gait::lean_forward`], because a person leaning sideways is off balance and a person
    /// leaning forwards is walking.
    pub lean_across: f32,
    /// The speed at which the lean reaches its full angle, in metres per second.
    pub lean_speed: f32,
}

impl Default for Gait {
    fn default() -> Self {
        Self {
            // Sized against the rig, not picked for looks. The model's leg is 0.595 + 0.447 =
            // 1.042 long with the hip 0.9 up, which leaves about half a metre of floor in front of
            // and behind it within reach — so half a metre is what the longest stride may be.
            // `Legs::reachable` is the backstop for rigs where it is not.
            step_length: 0.55,
            step_time: 0.35,
            step_height: 0.14,
            step_speed: 5.0,
            // Narrower than the rig's own 0.357 m rest spacing, and that costs reach: a leg
            // pulled inwards has to bend. Measured against this model, 0.30 left 2.6% of solves
            // out of range and 0.25 left 0.1%.
            stance_width: 0.25,
            lead: 0.13,
            ground_reach: 2.0,
            ground: Ground::default(),
            air_tuck: 0.8,
            run_from: 3.0,
            // About four and a half steps a second: people go faster mostly by striding further,
            // but these legs are a metre long, and a stride sized for a person's reads as a
            // cartoon bound on them.
            run_cycle: 0.44,
            run_duty: 0.3,
            run_step_height: 0.22,
            lean_forward: 10_f32.to_radians(),
            lean_across: 5_f32.to_radians(),
            lean_speed: 2.5,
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
    /// Fixed when the step starts rather than read each frame: a character that stops mid-step
    /// should finish putting its foot down, not slow the foot to a halt in the air.
    speed: f32,
}

/// Where the body is going, in world space. Set this from your character controller.
///
/// Kept separate from avian's `LinearVelocity` on purpose: a remote player in a networked game is
/// interpolated rather than simulated and has no rigid body at all, but still has to walk.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct GaitVelocity(pub Vec3);

pub struct GaitPlugin;

impl Plugin for GaitPlugin {
    fn build(&self, app: &mut App) {
        // Before the IK, which runs in `PostUpdate`: targets move, then the legs follow them in the
        // same frame. The other order costs a frame of lag on every step.
        app.add_systems(
            Update,
            (
                (land, start_steps, advance_steps, run, hang_feet).chain(),
                lean_torso,
            ),
        );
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

/// Where to actually aim a step, as opposed to where the stance is when it starts.
///
/// **A step aimed at the stance always lands behind it.** The stance travels with the body, so over
/// the [`Gait::step_speed`] it takes to swing, it moves on by another `velocity / step_speed` —
/// measured on the walking example, a foot aimed at its stance touched down 0.23 m short of it, and
/// then had only the remaining 0.37 m of [`Gait::step_length`] to drift through before it was due to
/// step again. The gait ran at a frantic five steps a second and no amount of tuning the other
/// numbers moved it, because the loss was being reintroduced on every step.
///
/// Leading the aim by the flight time is what a person does throwing to someone walking.
pub fn touchdown(stance: Vec3, velocity: Vec3, swing: f32) -> Vec3 {
    stance + Vec3::new(velocity.x, 0.0, velocity.z) / swing.max(1e-3)
}

/// How far a foot should drift before stepping, at this speed.
///
/// Proportional to speed, so the cadence stays put and the stride shrinks as the character slows —
/// which is what a person does — with a floor so that standing still does not ask for a stride of
/// zero and step continuously, and [`Gait::step_length`] as the ceiling the legs can actually
/// reach.
pub fn stride(speed: f32, gait: &Gait) -> f32 {
    (speed * gait.step_time).clamp(gait.step_length * 0.2, gait.step_length)
}

/// How fast to swing a foot, in steps per second.
///
/// At least [`Gait::step_speed`], and faster when the body is outrunning it: a foot has to cross a
/// whole stride while the stance runs half a stride away, or it lands short and is immediately due
/// to step again. Measured, a body driven at twice its gait's comfortable speed spent 45% of its
/// solves with a leg stretched straight and skated five metres in twenty-three.
pub fn swing(speed: f32, gait: &Gait) -> f32 {
    let stride = stride(speed, gait);
    gait.step_speed.max(2.0 * speed / stride.max(1e-3))
}

/// Should this foot pick itself up?
///
/// Split out because "one foot at a time" is the rule that makes the whole thing look like walking
/// rather than hopping, and it is the one most easily broken by a later refactor.
pub fn wants_to_step(
    foot: Vec3,
    stance: Vec3,
    another_foot_is_stepping: bool,
    trigger: f32,
) -> bool {
    !another_foot_is_stepping && foot.distance(stance) > trigger
}

/// How far to tip the torso, given where the body is going in its own frame of reference.
///
/// Pure, and separate from the system, because "which way does a walking body lean" is a question
/// about a direction and a couple of angles and should not need a scene to answer.
pub fn lean(local_velocity: Vec3, gait: &Gait) -> Quat {
    let at = (local_velocity / gait.lean_speed.max(1e-3)).clamp(-Vec3::ONE, Vec3::ONE);
    // Forward is `-Z`, so walking forwards is a negative rotation about `X`, which tips the top of
    // the torso the way the body is going.
    Quat::from_euler(
        EulerRot::XYZ,
        at.z * gait.lean_forward,
        0.0,
        -at.x * gait.lean_across,
    )
}

/// Tip the torso into the walk.
///
/// In `Update`, so the lean is propagated before the IK solves in `PostUpdate` — on this rig the
/// torso carries the arms, and solving them from an un-leaned shoulder leaves the hands a frame
/// behind the body.
///
/// A pose's own torso rotation goes on top of the lean rather than instead of it, so a smash
/// wound up at a run still leans into the run.
fn lean_torso(
    rigs: Query<
        (
            &GlobalTransform,
            &Gait,
            &TorsoBone,
            Option<&GaitVelocity>,
            Option<&StickmanPose>,
        ),
        With<RigReady>,
    >,
    mut locals: Query<&mut Transform>,
) {
    for (body, gait, torso, velocity, pose) in &rigs {
        let velocity = velocity.copied().unwrap_or_default().0;
        let local = body.rotation().inverse() * velocity;
        let Ok(mut transform) = locals.get_mut(torso.entity) else {
            continue;
        };
        let extra = pose.map_or(Quat::IDENTITY, |pose| pose.torso);
        transform.rotation = torso.rest * lean(local, gait) * extra;
    }
}

fn start_steps(
    mut commands: Commands,
    rigs: Query<
        (
            Entity,
            &GlobalTransform,
            &Gait,
            Option<&GaitVelocity>,
            Option<&Legs>,
        ),
        (With<RigReady>, Without<InAir>, Without<Running>),
    >,
    targets: Query<(Entity, &FootTarget, &GlobalTransform)>,
    stepping: Query<&Stepping>,
    probe: GroundProbe,
) {
    for (rig, body, gait, velocity, legs) in &rigs {
        let velocity = velocity.copied().unwrap_or_default().0;
        let mine: Vec<(Entity, &FootTarget, &GlobalTransform)> = targets
            .iter()
            .filter(|(_, foot, _)| foot.rig == rig)
            .collect();
        let busy = mine.iter().any(|(entity, _, _)| stepping.contains(*entity));

        let speed = Vec3::new(velocity.x, 0.0, velocity.z).length();
        let swing = swing(speed, gait);

        for (entity, foot, at) in &mine {
            let (_, facing, translation) = body.to_scale_rotation_translation();
            // Two different questions, and they want two different points: a foot steps when it
            // has drifted too far from where it *should be standing now*, and it steps to where
            // that spot will have got to by the time the foot arrives.
            let here = stance(translation, facing, velocity, foot.is_left, gait);
            let ground = |point| {
                let point = drop_to_ground(&probe, point, gait, rig);
                // Last, and after the ground: a target the leg cannot reach is not a target, it is
                // a straight leg. See [`Legs::reachable`].
                legs.map_or(point, |legs| legs.reachable_side(body, point, foot.is_left))
            };
            let wanted = ground(here);

            if *GAIT_DEBUG {
                info!(
                    "foot left={} at={:?} stance={:?} drift={:.3} limit={:.3} busy={busy}",
                    foot.is_left,
                    at.translation(),
                    wanted,
                    at.translation().distance(wanted),
                    stride(speed, gait),
                );
            }
            if !wants_to_step(at.translation(), wanted, busy, stride(speed, gait)) {
                continue;
            }
            commands.entity(*entity).insert(Stepping {
                from: at.translation(),
                to: ground(touchdown(here, velocity, swing)),
                progress: 0.0,
                speed: swing,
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
fn drop_to_ground(probe: &GroundProbe, at: Vec3, gait: &Gait, rig: Entity) -> Vec3 {
    match gait.ground {
        Ground::Plane(height) => {
            let _ = rig;
            Vec3::new(at.x, height, at.z)
        }
        Ground::Callback => {
            let from = at + Vec3::Y * gait.ground_reach * 0.5;
            probe
                .callback
                .as_ref()
                .and_then(|callback| (callback.0)(from, gait.ground_reach))
                .unwrap_or(at)
        }
        #[cfg(feature = "avian")]
        Ground::Raycast(layers) => {
            let from = at + Vec3::Y * gait.ground_reach * 0.5;
            let filter = SpatialQueryFilter::from_mask(layers).with_excluded_entities([rig]);
            probe
                .spatial
                .as_ref()
                .and_then(|spatial| {
                    spatial.cast_ray(from, Dir3::NEG_Y, gait.ground_reach, true, &filter)
                })
                .map(|hit| from + Vec3::NEG_Y * hit.distance)
                .unwrap_or(at)
        }
    }
}

/// Start and stop running, and place the feet of every rig that is.
fn run(
    mut commands: Commands,
    time: Res<Time>,
    mut rigs: Query<
        (
            Entity,
            &GlobalTransform,
            &Gait,
            Option<&GaitVelocity>,
            Option<&Legs>,
            Option<&mut Running>,
        ),
        (With<RigReady>, Without<InAir>),
    >,
    mut targets: Query<(Entity, &FootTarget, &mut Transform)>,
    probe: GroundProbe,
) {
    for (rig, body, gait, velocity, legs, running) in &mut rigs {
        let velocity = velocity.copied().unwrap_or_default().0;
        let flat = Vec3::new(velocity.x, 0.0, velocity.z);
        let speed = flat.length();
        let Some(mut running) = running else {
            if speed > gait.run_from {
                // From wherever the walk left the feet, and nothing half-stepped.
                let mut planted = [Vec3::ZERO; 2];
                for (entity, foot, transform) in &targets {
                    if foot.rig == rig {
                        planted[usize::from(!foot.is_left)] = transform.translation;
                        commands.entity(entity).remove::<Stepping>();
                    }
                }
                commands.entity(rig).insert(Running {
                    phase: 0.0,
                    planted,
                    lifted: planted,
                });
            }
            continue;
        };
        // A little below the threshold before walking again, so a speed hovering around it does
        // not flicker between the two.
        if speed < gait.run_from * 0.8 {
            commands.entity(rig).remove::<Running>();
            continue;
        }

        let before = running.phase;
        running.phase = (before + time.delta_secs() / gait.run_cycle.max(1e-3)).fract();
        let (_, facing, translation) = body.to_scale_rotation_translation();
        // The body passes over a planted foot halfway through its stance.
        let half_stance = gait.run_duty * gait.run_cycle * 0.5;

        for (_, foot, mut transform) in &mut targets {
            if foot.rig != rig {
                continue;
            }
            let side = usize::from(!foot.is_left);
            let offset = if foot.is_left { 0.0 } else { 0.5 };
            let was = (before + offset).fract();
            let now = running.foot_phase(foot.is_left);
            let under = stance(translation, facing, Vec3::ZERO, foot.is_left, gait);
            let ground = |point: Vec3| drop_to_ground(&probe, point, gait, rig);

            let at = if now < gait.run_duty {
                let touched_down = was >= gait.run_duty || now < was;
                if touched_down {
                    running.planted[side] = ground(under + flat * half_stance);
                }
                running.planted[side]
            } else {
                if was < gait.run_duty && now >= was {
                    running.lifted[side] = running.planted[side];
                }
                let along = (now - gait.run_duty) / (1.0 - gait.run_duty);
                let until_touchdown = (1.0 - now) * gait.run_cycle;
                let next = ground(under + flat * (until_touchdown + half_stance));
                let eased = along * along * (3.0 - 2.0 * along);
                let mut at = running.lifted[side].lerp(next, eased);
                at.y += gait.run_step_height * (std::f32::consts::PI * along).sin();
                at
            };
            transform.translation =
                legs.map_or(at, |legs| legs.reachable_side(body, at, foot.is_left));
        }
    }
}

/// Where a foot hangs in the air, in the rig root's space.
pub fn hang(is_left: bool, gait: &Gait, legs: Option<&Legs>) -> Vec3 {
    let side = if is_left { 1.0 } else { -1.0 };
    // The same numbers `Legs` would measure off the shipped model, for a rig not yet measured.
    let (hip, reach) = legs.map_or((Vec3::new(0.0, 0.9, 0.0), 1.04), |legs| {
        (legs.hip, legs.reach)
    });
    Vec3::new(
        // The hip is the `.L` one; a skeleton with its hips apart mirrors it for the `.R` foot.
        side * hip.x.abs().max(gait.stance_width * 0.8),
        hip.y - reach * gait.air_tuck,
        // A little forward, so the knees bend the way knees bend.
        -0.08,
    )
}

/// Leave the ground, and come back to it.
///
/// Taking off drops any step in progress: a step is a foot travelling between two places on the
/// floor, and there is no floor. Landing puts both feet down under the body at once — the one-foot
/// rule is about walking, and nobody lands a jump one foot at a time.
fn land(
    mut commands: Commands,
    rigs: Query<
        (
            Entity,
            &GlobalTransform,
            &Gait,
            Option<&Grounded>,
            Has<InAir>,
            Option<Ref<Legs>>,
        ),
        (With<RigReady>, Without<FootTarget>),
    >,
    mut targets: Query<(Entity, &FootTarget, &mut Transform, &mut GlobalTransform)>,
    probe: GroundProbe,
) {
    for (rig, body, gait, grounded, in_air, legs) in &rigs {
        let grounded = grounded.copied().unwrap_or_default();
        // A rig just measured stands where it was wired up, which was before anything knew
        // where it is — the world origin, for a rig built under a body somewhere else, or the
        // root's own height rather than the ground. It lands, the first time it can.
        let fresh = legs.as_ref().is_some_and(Ref::is_added) && grounded.0 && !in_air;
        let legs = legs.as_deref();
        match (grounded.0, in_air || fresh) {
            (false, false) => {
                commands.entity(rig).insert(InAir).remove::<Running>();
                for (entity, foot, _, _) in &targets {
                    if foot.rig == rig {
                        commands.entity(entity).remove::<Stepping>();
                    }
                }
            }
            (true, true) => {
                commands.entity(rig).remove::<InAir>();
                let (_, facing, translation) = body.to_scale_rotation_translation();
                for (entity, foot, mut transform, mut global) in &mut targets {
                    if foot.rig != rig {
                        continue;
                    }
                    commands.entity(entity).remove::<Stepping>();
                    let here = stance(translation, facing, Vec3::ZERO, foot.is_left, gait);
                    let point = drop_to_ground(&probe, here, gait, rig);
                    transform.translation =
                        legs.map_or(point, |legs| legs.reachable_side(body, point, foot.is_left));
                    // And the global, which is what the walk reads a foot's position from: left
                    // stale, the walk saw the foot still hanging where it was in the air and
                    // stepped it down from there, one foot landing a step after the other.
                    *global = GlobalTransform::from(*transform);
                }
            }
            _ => {}
        }
    }
}

/// Keep the feet under the hips while the rig is in the air.
fn hang_feet(
    rigs: Query<(Entity, &GlobalTransform, &Gait, Option<&Legs>), (With<RigReady>, With<InAir>)>,
    mut targets: Query<(&FootTarget, &mut Transform)>,
) {
    for (rig, body, gait, legs) in &rigs {
        for (foot, mut transform) in &mut targets {
            if foot.rig == rig {
                transform.translation = body.transform_point(hang(foot.is_left, gait, legs));
            }
        }
    }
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

        step.progress += time.delta_secs() * step.speed;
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
        let trigger = stride(1.6, &gait);
        let far = Vec3::new(trigger * 3.0, 0.0, 0.0);

        assert!(
            wants_to_step(Vec3::ZERO, far, false, trigger),
            "a foot well past its stance should step",
        );
        assert!(
            !wants_to_step(Vec3::ZERO, far, true, trigger),
            "a foot stepped while the other was already in the air",
        );
        assert!(
            !wants_to_step(Vec3::ZERO, Vec3::new(0.01, 0.0, 0.0), false, trigger),
            "a foot stepped when it had barely moved",
        );
    }

    /// Walking forwards tips the torso forwards, and standing still does not tip it at all.
    #[test]
    fn the_torso_leans_the_way_it_is_going() {
        let gait = Gait::default();
        assert_eq!(lean(Vec3::ZERO, &gait), Quat::IDENTITY);

        // Forward is `-Z`. The top of the torso should end up further forward than it started.
        let up = Vec3::Y;
        let forwards = lean(Vec3::new(0.0, 0.0, -gait.lean_speed), &gait) * up;
        assert!(
            forwards.z < -0.1,
            "walking forwards leaned the torso to {forwards:?}",
        );
        let backwards = lean(Vec3::new(0.0, 0.0, gait.lean_speed), &gait) * up;
        assert!(
            backwards.z > 0.1,
            "backing up leaned the torso the wrong way"
        );

        // And it saturates rather than folding a sprinting character in half.
        let fast = lean(Vec3::new(0.0, 0.0, -50.0), &gait) * up;
        assert!(
            (fast.z - forwards.z).abs() < 1e-5,
            "the lean kept growing past `lean_speed`: {fast:?} against {forwards:?}",
        );
    }

    /// A slow walk takes small steps and a brisk one takes long ones, and neither takes a stride
    /// longer than the legs can reach.
    #[test]
    fn the_stride_follows_the_speed() {
        let gait = Gait::default();
        let (slow, brisk, sprint) = (stride(0.4, &gait), stride(1.6, &gait), stride(6.0, &gait));

        assert!(
            slow < brisk,
            "an amble strode as far as a brisk walk: {slow} vs {brisk}",
        );
        assert!(
            slow > 0.0,
            "a slow walk asked for a stride of nothing and would step every frame",
        );
        assert_eq!(
            sprint, gait.step_length,
            "a sprint asked for a stride past what the legs can reach",
        );
    }

    /// Outrun the gait and the feet swing faster, rather than the legs stretching after them.
    #[test]
    fn the_swing_keeps_up_with_the_body() {
        let gait = Gait::default();
        assert_eq!(
            swing(0.0, &gait),
            gait.step_speed,
            "standing still should swing at the resting rate",
        );

        // A stride has to be crossed before the stance has run half of one further away.
        for speed in [1.6, 3.2, 6.0, 12.0] {
            let flight = 1.0 / swing(speed, &gait);
            assert!(
                speed * flight <= stride(speed, &gait) * 0.51,
                "at {speed} m/s the stance outran the foot: it moved {:.3} m during a {flight:.3} s \
                 swing across a {:.3} m stride",
                speed * flight,
                stride(speed, &gait),
            );
        }
    }
}
