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

use avian3d::prelude::*;
use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::world_serialization::WorldAssetRoot;
use bevy_stickman::prelude::*;
use bevy_stickman::rig::Humanoid;
use bevy_stickman::rig::{FootBones, HandBones, RigReady};

/// How wide a circle the stickman walks, in metres.
const CIRCLE: f32 = 3.0;
/// And how fast, in metres per second. A brisk walk.
const SPEED: f32 = 1.6;

/// How far the body sits below where its own rest pose would put it.
///
/// **Not a fudge factor — it is what standing looks like.** This model's rest pose has the legs dead
/// straight, so the hip sits at exactly one leg length above the foot and the leg can only reach the
/// ground *directly below it*. Any stance to the side or in front is then out of range: measured,
/// 35% of leg solves came back `Stretched` with a worst miss of 0.29 m, which is the splayed-V walk
/// it produced. Lowering the body bends the knees and gives the stride somewhere to come from,
/// exactly as a real walk cycle does. The feet stay on the ground because they are IK-driven to it.
const HIP_DROP: f32 = 0.1;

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
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (toggle_walking, drive_body, follow, dump_rig, screenshot).chain(),
        )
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

    commands.spawn((
        Body,
        Stickman,
        Humanoid::default(),
        Gait::default(),
        GaitVelocity::default(),
        WorldAssetRoot(assets.load("stickman.glb#Scene0")),
        Transform::from_xyz(CIRCLE, -HIP_DROP, 0.0),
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
    mut walking: ResMut<Walking>,
    mut bodies: Query<(&mut Transform, &mut GaitVelocity), With<Body>>,
) {
    let step = if walking.on {
        time.delta_secs() * SPEED / CIRCLE
    } else {
        0.0
    };
    walking.around += step;

    for (mut transform, mut velocity) in &mut bodies {
        let (sin, cos) = walking.around.sin_cos();
        let at = Vec3::new(cos * CIRCLE, -HIP_DROP, sin * CIRCLE);
        let ahead = Vec3::new(-sin, 0.0, cos);

        velocity.0 = ahead * if walking.on { SPEED } else { 0.0 };
        transform.translation = at;
        transform.look_to(ahead, Vec3::Y);
    }
}
