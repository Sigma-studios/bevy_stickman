//! A stickman walking on avian 0.7.
//!
//! ```text
//! cargo run --example walk
//! ```
//!
//! The phase gate for the extraction: the rig loads, the material swaps, the feet find the ground,
//! and the legs bend the right way while the body moves. The body is driven on a fixed path rather
//! than by input, because the question here is whether the *rig* works — a controller would add its
//! own bugs to the ones being looked for.
//!
//! `SPACE` stops and starts the walk, so the standing pose can be judged too; it is the one a player
//! sees most.
//!
//! `WALK_SCREENSHOT=path` with `WALK_FRAMES=n` saves a frame and quits, so a rig change can be
//! looked at without a person sitting in front of it.
//!
//! `WALK_STATS=n` walks for `n` frames, prints what the legs actually did, and quits. A leg that
//! cannot reach where the gait put its foot still produces a pose — the straightest one it has — so
//! an over-long stride looks like a slightly stiff walk rather than like a bug. The number that
//! gives it away is the fraction of solves coming back [`Reach::Stretched`], and it is not visible
//! from a screenshot. `WALK_HIP_DROP`, `WALK_STEP_LENGTH`, `WALK_STEP_SPEED` and `WALK_SPEED`
//! override the tuning so a sweep is a shell loop rather than a recompile.

use avian3d::prelude::*;
use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::world_serialization::WorldAssetRoot;
use bevy_stickman::gait::Stepping;
use bevy_stickman::prelude::*;
use bevy_stickman::rig::Humanoid;
use bevy_stickman::rig::{FootBones, FootTarget, HandBones, RigReady};
use bevy_stickman::two_bone::Reach;

/// How wide a circle the stickman walks, in metres.
const CIRCLE: f32 = 3.0;
/// And how fast, in metres per second. A brisk walk.
const SPEED: f32 = 1.6;

/// How far the body sits below where its own rest pose would put it.
///
/// **Not a fudge factor — it is what standing looks like.** This model's rest pose has the legs dead
/// straight and splayed from a single hip point out to feet 0.357 m apart, so it is already at full
/// extension: the only positions the foot can reach are on a sphere of exactly one leg length, and
/// every stride is inside it. Lowering the body bends the knees and gives the stride somewhere to
/// come from, exactly as a real walk cycle does. Measured on this rig at 1.6 m/s, no drop at all
/// left 41% of leg solves out of range; 0.1 m leaves none.
const HIP_DROP: f32 = 0.1;

/// Read a float from the environment, so a sweep is a shell loop and not a recompile.
fn tuned(name: &str, default: f32) -> f32 {
    std::env::var(name)
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(default)
}

/// The knobs a sweep moves. Kept in a resource rather than read per frame because
/// `std::env::var` allocates and `drive_body` runs every frame.
#[derive(Resource)]
struct Tuning {
    hip_drop: f32,
    speed: f32,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            hip_drop: tuned("WALK_HIP_DROP", HIP_DROP),
            speed: tuned("WALK_SPEED", SPEED),
        }
    }
}

fn main() -> AppExit {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugins::default(),
            StickmanMaterialPlugin,
            RigPlugin,
            IkPlugin,
            GaitPlugin,
        ))
        .init_resource::<Walking>()
        .init_resource::<Tuning>()
        .init_resource::<Stats>()
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (toggle_walking, drive_body, follow, dump_rig, screenshot).chain(),
        )
        // In `Last`, not `PostUpdate`: the IK now runs *after* transform propagation and
        // propagates again itself, so anything measuring in `PostUpdate` has no defined order
        // against it and would sometimes read the pose from before the solve.
        .add_systems(Last, measure)
        .run()
}

#[derive(Resource)]
struct Walking {
    on: bool,
    /// Radians around the circle.
    around: f32,
}

impl Default for Walking {
    fn default() -> Self {
        Self {
            on: true,
            around: 0.0,
        }
    }
}

#[derive(Component)]
struct Body;

#[derive(Component)]
struct Follow;

/// Keep the camera on the stickman.
///
/// A fixed camera is useless here: the body walks a three-metre circle, so for most of the loop the
/// thing being judged is a centimetre tall on the far side of the screen.
fn follow(
    bodies: Query<&Transform, (With<Body>, Without<Follow>)>,
    mut cameras: Query<&mut Transform, With<Follow>>,
) {
    let Ok(body) = bodies.single() else {
        return;
    };
    let head = body.translation + Vec3::Y * 0.9;
    for mut camera in &mut cameras {
        // Off to the side and slightly above: legs read best from side-on, which is the whole
        // point of looking at this.
        camera.translation = head + body.rotation * Vec3::new(2.6, 0.5, 0.6);
        camera.look_at(head, Vec3::Y);
    }
}

fn setup(
    mut commands: Commands,
    assets: Res<AssetServer>,
    tuning: Res<Tuning>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Camera3d::default(),
        Follow,
        Transform::from_xyz(0.0, 3.0, 8.0).looking_at(Vec3::new(0.0, 0.9, 0.0), Vec3::Y),
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 8_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // The floor is a real collider, because the gait finds the ground by casting at it.
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(40.0, 40.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.55, 0.56, 0.58),
            perceptual_roughness: 0.95,
            ..default()
        })),
        RigidBody::Static,
        Collider::cuboid(40.0, 0.02, 40.0),
        Transform::from_xyz(0.0, -0.01, 0.0),
    ));

    let default = Gait::default();
    commands.spawn((
        Body,
        Stickman,
        Humanoid::default(),
        Gait {
            step_length: tuned("WALK_STEP_LENGTH", default.step_length),
            step_speed: tuned("WALK_STEP_SPEED", default.step_speed),
            lead: tuned("WALK_LEAD", default.lead),
            stance_width: tuned("WALK_STANCE_WIDTH", default.stance_width),
            ..default
        },
        GaitVelocity::default(),
        WorldAssetRoot(assets.load("stickman.glb#Scene0")),
        Transform::from_xyz(CIRCLE, -tuning.hip_drop, 0.0),
    ));
}

/// Save a frame and quit, for looking at the rig from a script.
fn screenshot(mut commands: Commands, mut frame: Local<u32>, mut exit: MessageWriter<AppExit>) {
    let Ok(path) = std::env::var("WALK_SCREENSHOT") else {
        return;
    };
    *frame += 1;
    // Late enough that the glTF has loaded, the rig is wired and the feet have taken a step or two.
    let after: u32 = std::env::var("WALK_FRAMES")
        .ok()
        .and_then(|frames| frames.parse().ok())
        .unwrap_or(180);
    if *frame == after {
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(path));
    } else if *frame == after + 8 {
        exit.write(AppExit::Success);
    }
}

/// Print where the rig's bones actually are, once, so targets can be placed from measurements
/// rather than from guesses about how tall the model is.
fn dump_rig(
    rigs: Query<(Entity, &GlobalTransform, &HandBones, &FootBones), With<RigReady>>,
    globals: Query<&GlobalTransform>,
    children: Query<&Children>,
    material_names: Query<&bevy::gltf::GltfMaterialName>,
    parents: Query<&ChildOf>,
    names: Query<&Name>,
    mut done: Local<bool>,
) {
    if *done || std::env::var("WALK_DUMP").is_err() {
        return;
    }
    for (entity, root, hands, feet) in &rigs {
        let at = |entity: Entity| {
            globals
                .get(entity)
                .map(|global| global.translation())
                .unwrap_or(Vec3::NAN)
        };
        println!("RIG root {:?}", root.translation());
        println!(
            "  hand.L {:?}  hand.R {:?}",
            at(hands.left),
            at(hands.right)
        );
        println!("  foot.L {:?}  foot.R {:?}", at(feet.left), at(feet.right));
        // Walk up each leg the same way the IK does, so the numbers the gait is tuned against are
        // the rig's own and not a guess at how wide a person is.
        for (foot, side) in [(feet.left, "L"), (feet.right, "R")] {
            let Ok(knee) = parents.get(foot).map(ChildOf::parent) else {
                continue;
            };
            let Ok(hip) = parents.get(knee).map(ChildOf::parent) else {
                continue;
            };
            let named = |entity: Entity| {
                names
                    .get(entity)
                    .map(|name| name.to_string())
                    .unwrap_or_else(|_| format!("{entity}"))
            };
            println!(
                "  leg.{side}: {} -> {} -> {}",
                named(hip),
                named(knee),
                named(foot),
            );
            println!(
                "  hip.{side} {:?} knee {:?} upper={:.3} lower={:.3} total={:.3}",
                at(hip),
                at(knee),
                at(hip).distance(at(knee)),
                at(knee).distance(at(foot)),
                at(hip).distance(at(knee)) + at(knee).distance(at(foot)),
            );
        }
        let mut seen: Vec<String> = children
            .iter_descendants(entity)
            .filter_map(|child| material_names.get(child).ok())
            .map(|name| name.0.clone())
            .collect();
        seen.sort();
        seen.dedup();
        println!("  glTF materials: {seen:?}");
        *done = true;
    }
}

/// How many frames to run before believing anything, in [`measure`].
///
/// The glTF loads asynchronously and the first frames after it lands have the rig in its rest pose
/// with the feet wherever the gait first put them. Measuring those makes every run look worse than
/// the walk actually is.
const WARM_UP: u32 = 90;

/// `WALK_STATS=n`, read once — this sits in a per-frame system and `std::env::var` allocates.
static STATS_FRAMES: std::sync::LazyLock<Option<u32>> = std::sync::LazyLock::new(|| {
    std::env::var("WALK_STATS")
        .ok()
        .and_then(|n| n.parse().ok())
});

/// Where everything was on one frame.
#[derive(Clone, Copy)]
struct Snapshot {
    body: Vec3,
    /// Left, then right.
    foot: [Vec3; 2],
    target: [Vec3; 2],
}

/// What the legs did, accumulated over a run.
#[derive(Resource, Default)]
struct Stats {
    seen: u32,
    measured: u32,
    solves: u32,
    stretched: u32,
    error_total: f32,
    error_worst: f32,
    /// How far the *bone* ended up from its target, as opposed to how far the solver thought it
    /// would. These are not the same number: `IkResult::error` is the distance from the solution's
    /// end point to the target, which says nothing about whether the rotations written onto the
    /// skeleton actually put the bone there.
    pose_worst: f32,
    pose_total: f32,
    unposed_worst: f32,
    unposed_total: f32,
    /// How far planted feet slid, summed. This is the skating number.
    slide: f32,
    slide_worst: f32,
    travelled: f32,
    planted_frames: u32,
    /// Frames with both feet down. A walk that never has both feet on the ground is not a walk,
    /// it is a run — and one that always does is a shuffle.
    both_down: u32,
    /// Steps taken, and how far apart the feet got. Together these say whether the character is
    /// walking or shuffling — a gait with no stretch and no skate can still be a mincing
    /// half-centimetre trot, and the numbers above would all look perfect.
    steps: u32,
    stride_worst: f32,
    /// The same slide, measured on the *target* rather than the bone. If the target is still and
    /// the foot is not, the IK is at fault; if both move, whatever places targets is.
    target_slide: f32,
    was: Option<Snapshot>,
    was_planted: [bool; 2],
}

/// Count what a screenshot cannot show.
///
/// Two things go wrong in a gait and neither is visible in a still frame. A leg that cannot reach
/// its foot target still poses — straight — so an over-long stride reads as a stiff walk rather
/// than as a failure; that is `stretched`. And a foot that is supposed to be planted can creep
/// along the floor a millimetre a frame, which is invisible per frame and is *skating* over a
/// second; that is `slide`, summed only over feet the gait says are standing still, and worth
/// reading against the distance the body covered in the same window.
fn measure(
    mut stats: ResMut<Stats>,
    mut exit: MessageWriter<AppExit>,
    rigs: Query<(Entity, &FootBones), With<RigReady>>,
    targets: Query<(Entity, &FootTarget, Option<&Stepping>)>,
    results: Query<&IkResult>,
    globals: Query<&GlobalTransform>,
    bodies: Query<&Transform, With<Body>>,
) {
    let Some(wanted) = *STATS_FRAMES else {
        return;
    };
    let (Ok((rig, feet)), Ok(body)) = (rigs.single(), bodies.single()) else {
        return;
    };
    let mut target_entities = [Entity::PLACEHOLDER; 2];
    for (entity, foot, _) in &targets {
        if foot.rig == rig {
            target_entities[usize::from(!foot.is_left)] = entity;
        }
    }

    stats.seen += 1;
    if stats.seen <= WARM_UP {
        return;
    }
    stats.measured += 1;

    let at = |entity: Entity| {
        globals
            .get(entity)
            .map(|g| g.translation())
            .unwrap_or(Vec3::NAN)
    };
    let now = Snapshot {
        body: body.translation,
        foot: [at(feet.left), at(feet.right)],
        target: [at(target_entities[0]), at(target_entities[1])],
    };

    let planted = [true, false].map(|is_left| {
        targets
            .iter()
            .find(|(_, foot, _)| foot.rig == rig && foot.is_left == is_left)
            .is_some_and(|(_, _, stepping)| stepping.is_none())
    });

    if let Some(was) = stats.was {
        stats.travelled += now.body.distance(was.body);
        for (index, &down) in planted.iter().enumerate() {
            // Planted on *both* frames. The frame a step ends on has the foot arriving at its
            // touchdown point with `Stepping` already removed, and counting that reads as a
            // several-centimetre slide when the foot was still in the air for most of it.
            if !down || !stats.was_planted[index] {
                continue;
            }
            stats.planted_frames += 1;
            let flat = |before: Vec3, after: Vec3| {
                Vec3::new(after.x - before.x, 0.0, after.z - before.z).length()
            };
            let slid = flat(was.foot[index], now.foot[index]);
            stats.slide += slid;
            stats.slide_worst = stats.slide_worst.max(slid);
            stats.target_slide += flat(was.target[index], now.target[index]);
        }
    }
    stats.both_down += u32::from(planted[0] && planted[1]);
    let was_planted = stats.was_planted;
    for (&down, &was_down) in planted.iter().zip(&was_planted) {
        stats.steps += u32::from(was_down && !down);
    }
    let apart = now.foot[0] - now.foot[1];
    stats.stride_worst = stats
        .stride_worst
        .max(Vec3::new(apart.x, 0.0, apart.z).length());
    stats.was = Some(now);
    stats.was_planted = planted;

    for (index, foot) in [feet.left, feet.right].into_iter().enumerate() {
        let Ok(result) = results.get(foot) else {
            continue;
        };
        let missed = now.foot[index].distance(now.target[index]);
        stats.pose_total += missed;
        stats.pose_worst = stats.pose_worst.max(missed);
        // Splits the blame: how far the bone is from where the *solver* put it, as opposed to how
        // far the solver was from the target.
        let unposed = now.foot[index].distance(result.end);
        stats.unposed_total += unposed;
        stats.unposed_worst = stats.unposed_worst.max(unposed);
        stats.solves += 1;
        stats.stretched += u32::from(result.reach == Reach::Stretched);
        stats.error_total += result.error;
        stats.error_worst = stats.error_worst.max(result.error);
    }

    if stats.measured < wanted {
        return;
    }
    let solves = stats.solves.max(1) as f32;
    println!(
        "STATS frames={} solves={} stretched={:.1}% solver_err={:.4}m (worst {:.3}m) \
         pose_err={:.4}m (worst {:.3}m) unposed={:.4}m (worst {:.3}m) \
         plant_slide={:.3}m over {} planted frames, both_down={:.0}% steps={} stride={:.2}m \
         (targets moved {:.3}m) travelled={:.1}m",
        stats.measured,
        stats.solves,
        100.0 * stats.stretched as f32 / solves,
        stats.error_total / solves,
        stats.error_worst,
        stats.pose_total / solves,
        stats.pose_worst,
        stats.unposed_total / solves,
        stats.unposed_worst,
        stats.slide,
        stats.planted_frames,
        100.0 * stats.both_down as f32 / stats.measured.max(1) as f32,
        stats.steps,
        stats.stride_worst,
        stats.target_slide,
        stats.travelled,
    );
    exit.write(AppExit::Success);
}

fn toggle_walking(keys: Res<ButtonInput<KeyCode>>, mut walking: ResMut<Walking>) {
    if keys.just_pressed(KeyCode::Space) {
        walking.on = !walking.on;
    }
}

/// Carry the body around a circle, and tell the gait how fast it is going.
///
/// The velocity is handed over explicitly rather than read from a rigid body: the gait has to work
/// for a networked remote too, and a remote is interpolated, not simulated.
fn drive_body(
    time: Res<Time>,
    tuning: Res<Tuning>,
    mut walking: ResMut<Walking>,
    mut bodies: Query<(&mut Transform, &mut GaitVelocity), With<Body>>,
) {
    let step = if walking.on {
        time.delta_secs() * tuning.speed / CIRCLE
    } else {
        0.0
    };
    walking.around += step;

    for (mut transform, mut velocity) in &mut bodies {
        let (sin, cos) = walking.around.sin_cos();
        let at = Vec3::new(cos * CIRCLE, -tuning.hip_drop, sin * CIRCLE);
        let ahead = Vec3::new(-sin, 0.0, cos);

        velocity.0 = ahead * if walking.on { tuning.speed } else { 0.0 };
        transform.translation = at;
        transform.look_to(ahead, Vec3::Y);
    }
}
