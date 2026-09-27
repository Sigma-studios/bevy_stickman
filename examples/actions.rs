//! A stickman doing things other than walking: reaching, jumping, diving, swinging.
//!
//! `cargo run --example actions` cycles through every pose below. No physics world: the floor is a
//! [`Ground::Plane`], which is all a flat room needs.
//!
//! - `ACTION=<name>` holds one pose instead of cycling (`ready`, `bump`, `set`, `block`, `smash`,
//!   `jump`, `dive`).
//! - `ACTION_SHOT=path.png` saves a frame after `ACTION_FRAMES` (default 120) and quits, for
//!   looking at a pose from a script.

use std::f32::consts::FRAC_PI_2;

use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::world_serialization::WorldAssetRoot;
use bevy_stickman::prelude::*;

/// Seconds each action is shown for while cycling.
const EACH: f32 = 1.6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    Ready,
    Bump,
    Set,
    Block,
    Smash,
    Jump,
    Dive,
}

const ALL: [Action; 7] = [
    Action::Ready,
    Action::Bump,
    Action::Set,
    Action::Block,
    Action::Smash,
    Action::Jump,
    Action::Dive,
];

impl Action {
    fn named(name: &str) -> Option<Self> {
        ALL.into_iter()
            .find(|action| format!("{action:?}").eq_ignore_ascii_case(name))
    }

    /// The pose over the action's length, `t` in `0..=1`, and how the body itself moves: a height
    /// above the floor, a pitch forward, and whether the feet are down.
    fn at(self, t: f32) -> (StickmanPose, f32, f32, bool) {
        // Root-local: forward is -Z, up is +Y, shoulders about 1.45 up.
        let both = |at: Vec3, pole: Vec3| {
            [
                LimbPose::at(at).with_pole(pole),
                LimbPose::at(at * Vec3::new(-1.0, 1.0, 1.0))
                    .with_pole(pole * Vec3::new(-1.0, 1.0, 1.0)),
            ]
        };
        let hands = |at, pole| StickmanPose {
            hands: both(at, pole),
            ..default()
        };
        let arc = (t * std::f32::consts::PI).sin();
        match self {
            Action::Ready => (
                hands(Vec3::new(0.25, 1.0, -0.35), Vec3::new(1.0, 0.6, 0.5)),
                -0.18,
                0.0,
                true,
            ),
            Action::Bump => {
                let track = PoseTrack::new()
                    .key(0.0, hands(Vec3::new(0.25, 1.0, -0.35), Vec3::new(1.0, 0.6, 0.5)), Easing::Smooth)
                    .key(0.35, hands(Vec3::new(0.04, 0.8, -0.5), Vec3::new(0.6, 0.4, 1.0)), Easing::Out)
                    .key(0.6, hands(Vec3::new(0.04, 1.05, -0.6), Vec3::new(0.6, 0.4, 1.0)), Easing::Smooth);
                (track.sample(t), -0.25 + 0.12 * arc, 0.0, true)
            }
            Action::Set => {
                let track = PoseTrack::new()
                    .key(0.0, hands(Vec3::new(0.14, 1.75, -0.2), Vec3::new(1.0, 1.2, 0.3)), Easing::Smooth)
                    .key(0.5, hands(Vec3::new(0.1, 2.1, -0.35), Vec3::new(1.0, 1.4, 0.3)), Easing::Out);
                (track.sample(t), -0.12 + 0.1 * arc, 0.0, true)
            }
            Action::Block => (
                hands(Vec3::new(0.16, 2.2, -0.12), Vec3::new(0.6, 1.8, 1.0)),
                0.55 * arc,
                0.0,
                arc < 0.05,
            ),
            Action::Smash => {
                let wind = StickmanPose {
                    hands: [
                        LimbPose::at(Vec3::new(0.3, 1.9, -0.45)).with_pole(Vec3::new(1.0, 1.4, 0.0)),
                        LimbPose::at(Vec3::new(-0.35, 1.95, 0.35)).with_pole(Vec3::new(-1.0, 1.2, 0.0)),
                    ],
                    torso: Quat::from_rotation_y(-0.5) * Quat::from_rotation_x(0.25),
                    ..default()
                };
                let hit = StickmanPose {
                    hands: [
                        LimbPose::at(Vec3::new(0.3, 1.2, -0.35)).with_pole(Vec3::new(1.0, 1.0, 0.0)),
                        LimbPose::at(Vec3::new(-0.1, 2.15, -0.45)).with_pole(Vec3::new(-1.0, 1.4, 0.3)),
                    ],
                    torso: Quat::from_rotation_y(0.3) * Quat::from_rotation_x(-0.3),
                    ..default()
                };
                let follow = StickmanPose {
                    hands: [
                        LimbPose::at(Vec3::new(0.3, 0.9, -0.2)).with_pole(Vec3::new(1.0, 0.8, 0.0)),
                        LimbPose::at(Vec3::new(0.15, 0.9, -0.4)).with_pole(Vec3::new(-0.5, 1.0, 0.5)),
                    ],
                    torso: Quat::from_rotation_y(0.4) * Quat::from_rotation_x(-0.2),
                    ..default()
                };
                let track = PoseTrack::new()
                    .key(0.0, wind, Easing::Smooth)
                    .key(0.55, wind, Easing::Smooth)
                    .key(0.7, hit, Easing::In)
                    .key(0.9, follow, Easing::Out);
                (track.sample(t), 0.8 * arc, 0.0, arc < 0.05)
            }
            Action::Jump => (StickmanPose::default(), 0.7 * arc, 0.0, arc < 0.05),
            Action::Dive => {
                let stretched = StickmanPose {
                    hands: both(Vec3::new(0.12, 2.15, -0.15), Vec3::new(0.8, 1.6, 1.0)),
                    feet: [
                        LimbPose::at(Vec3::new(0.14, -0.08, 0.25)).with_pole(Vec3::new(0.3, 0.5, -1.0)),
                        LimbPose::at(Vec3::new(-0.14, -0.08, 0.25)).with_pole(Vec3::new(-0.3, 0.5, -1.0)),
                    ],
                    ..default()
                };
                let pitch = (t * 3.0).min(1.0) * 1.35;
                (stretched, 0.35 * (1.0 - t), pitch, false)
            }
        }
    }
}

#[derive(Component)]
struct Body;

#[derive(Component)]
struct Label;

#[derive(Resource)]
struct Showing {
    fixed: Option<Action>,
}

fn main() -> AppExit {
    let fixed = std::env::var("ACTION")
        .ok()
        .and_then(|name| Action::named(&name));
    App::new()
        .add_plugins((DefaultPlugins, StickmanPlugins))
        .insert_resource(Showing { fixed })
        .add_systems(Startup, setup)
        .add_systems(Update, (perform, screenshot))
        .run()
}

fn setup(
    mut commands: Commands,
    assets: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(2.6, 1.6, -1.6).looking_at(Vec3::new(0.0, 1.0, 0.0), Vec3::Y),
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 8_000.0,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(20.0, 20.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.86, 0.78, 0.6),
            perceptual_roughness: 0.95,
            ..default()
        })),
    ));
    commands.spawn((
        Body,
        Stickman,
        StickmanColor(Color::srgb(0.8, 0.15, 0.1)),
        Humanoid::default(),
        Gait {
            ground: Ground::Plane(0.0),
            ..default()
        },
        GaitVelocity::default(),
        Grounded(true),
        StickmanPose::default(),
        WorldAssetRoot(assets.load("stickman.glb#Scene0")),
        Transform::from_xyz(0.0, -HIP_DROP, 0.0),
    ));
    commands.spawn((
        Label,
        Text::new(""),
        Node {
            position_type: PositionType::Absolute,
            top: px(12),
            left: px(12),
            ..default()
        },
    ));
}

fn perform(
    time: Res<Time>,
    showing: Res<Showing>,
    mut bodies: Query<(&mut Transform, &mut StickmanPose, &mut Grounded), With<Body>>,
    mut labels: Query<&mut Text, With<Label>>,
) {
    let elapsed = time.elapsed_secs();
    let (action, t) = match showing.fixed {
        Some(action) => (action, (elapsed / EACH).fract()),
        None => {
            let index = (elapsed / EACH) as usize % ALL.len();
            (ALL[index], (elapsed / EACH).fract())
        }
    };
    let (pose, height, pitch, grounded) = action.at(t);
    for (mut transform, mut current, mut feet) in &mut bodies {
        // The pitch is about the hips rather than the feet, so a dive tips over forwards instead
        // of falling flat from the ankles.
        let hips = Vec3::Y * 0.9;
        let rotation = Quat::from_rotation_x(-pitch.min(FRAC_PI_2));
        transform.rotation = rotation;
        transform.translation = Vec3::new(0.0, height - HIP_DROP, 0.0) + hips - rotation * hips;
        *current = pose;
        feet.0 = grounded;
    }
    for mut label in &mut labels {
        **label = format!("{action:?}");
    }
}

fn screenshot(mut commands: Commands, mut frame: Local<u32>, mut exit: MessageWriter<AppExit>) {
    let Ok(path) = std::env::var("ACTION_SHOT") else {
        return;
    };
    *frame += 1;
    let after: u32 = std::env::var("ACTION_FRAMES")
        .ok()
        .and_then(|frames| frames.parse().ok())
        .unwrap_or(120);
    if *frame == after {
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(path));
    } else if *frame == after + 8 {
        exit.write(AppExit::Success);
    }
}
