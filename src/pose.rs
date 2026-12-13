//! Putting the limbs somewhere on purpose.
//!
//! The gait decides where the feet go and nothing decides where the hands go — they hang. A game
//! that wants a character to *do* something, reach up, swing, dive, needs to say where each limb
//! should be for a moment and have the rig blend there and back. That is [`StickmanPose`].
//!
//! # A pose reaches over the rig, it does not move it
//!
//! Every limb is still driven by its own target: the gait keeps planting feet, the hands keep
//! hanging. A pose sets [`IkChain::aim`] on the chain, which the solver blends over the target by
//! the limb's weight. So a pose that fades out hands a limb back to exactly where the rig would
//! have had it, planted foot included, and nothing the gait was in the middle of is lost.
//!
//! # Keyframes
//!
//! [`PoseTrack`] is the small amount of animation a game needs on top: a list of poses at
//! normalised times, eased between. Games that compute their poses procedurally can ignore it and
//! write [`StickmanPose`] directly.

use bevy::prelude::*;

use crate::ik::{Aim, IkChain, IkSystems};
use crate::rig::{FootBones, HandBones, RigReady};

/// One limb's part in a pose: where the end of it goes and where its joint bends towards, both in
/// the rig root's own space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LimbPose {
    pub at: Vec3,
    /// Where the elbow or knee is drawn, root-local. `None` keeps the rig's own pole.
    pub pole: Option<Vec3>,
    /// 0 leaves the limb to the rig, 1 puts it exactly at [`LimbPose::at`].
    pub weight: f32,
}

impl Default for LimbPose {
    fn default() -> Self {
        Self {
            at: Vec3::ZERO,
            pole: None,
            weight: 0.0,
        }
    }
}

impl LimbPose {
    pub fn at(at: Vec3) -> Self {
        Self {
            at,
            pole: None,
            weight: 1.0,
        }
    }

    pub fn with_pole(mut self, pole: Vec3) -> Self {
        self.pole = Some(pole);
        self
    }

    pub fn weighted(mut self, weight: f32) -> Self {
        self.weight = weight;
        self
    }

    /// Part way from `self` to `other`.
    ///
    /// A limb one side does not use is blended *from where the other side has it*, so fading a
    /// pose in does not first drag the limb to the root's origin: an unweighted limb has no
    /// position worth blending from.
    pub fn lerp(self, other: Self, t: f32) -> Self {
        let from = if self.weight > 0.0 { self.at } else { other.at };
        let to = if other.weight > 0.0 {
            other.at
        } else {
            self.at
        };
        let pole = match (self.pole, other.pole) {
            (Some(a), Some(b)) => Some(a.lerp(b, t)),
            (a, b) => {
                if t < 0.5 {
                    a.or(b)
                } else {
                    b.or(a)
                }
            }
        };
        Self {
            at: from.lerp(to, t),
            pole,
            weight: self.weight + (other.weight - self.weight) * t,
        }
    }
}

/// Where the limbs should be right now. Goes on the rig root, beside the gait.
///
/// Arrays are `[left, right]`, the rig's own sides.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct StickmanPose {
    pub hands: [LimbPose; 2],
    pub feet: [LimbPose; 2],
    /// Composed on top of the torso's rest rotation and its lean. Identity for none.
    pub torso: Quat,
}

impl Default for StickmanPose {
    fn default() -> Self {
        Self {
            hands: [LimbPose::default(); 2],
            feet: [LimbPose::default(); 2],
            torso: Quat::IDENTITY,
        }
    }
}

impl StickmanPose {
    /// Part way from `self` to `other`, limb by limb.
    pub fn lerp(&self, other: &Self, t: f32) -> Self {
        let t = t.clamp(0.0, 1.0);
        Self {
            hands: [
                self.hands[0].lerp(other.hands[0], t),
                self.hands[1].lerp(other.hands[1], t),
            ],
            feet: [
                self.feet[0].lerp(other.feet[0], t),
                self.feet[1].lerp(other.feet[1], t),
            ],
            torso: self.torso.slerp(other.torso, t),
        }
    }

    /// The same pose, with every limb's weight scaled — how a whole pose fades in and out.
    pub fn faded(mut self, amount: f32) -> Self {
        let amount = amount.clamp(0.0, 1.0);
        for limb in self.hands.iter_mut().chain(self.feet.iter_mut()) {
            limb.weight *= amount;
        }
        self.torso = Quat::IDENTITY.slerp(self.torso, amount);
        self
    }

    /// Mirror left for right, for a pose authored on one side.
    pub fn mirrored(&self) -> Self {
        let flip = |limb: LimbPose| LimbPose {
            at: limb.at * Vec3::new(-1.0, 1.0, 1.0),
            pole: limb.pole.map(|pole| pole * Vec3::new(-1.0, 1.0, 1.0)),
            weight: limb.weight,
        };
        let (axis, angle) = self.torso.to_axis_angle();
        Self {
            hands: [flip(self.hands[1]), flip(self.hands[0])],
            feet: [flip(self.feet[1]), flip(self.feet[0])],
            torso: Quat::from_axis_angle(axis * Vec3::new(1.0, -1.0, -1.0), angle),
        }
    }
}

/// How a [`PoseTrack`] moves between two keys.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Easing {
    Linear,
    /// Slow at both ends: a limb settling into a pose.
    #[default]
    Smooth,
    /// Fast start, slow finish: a swing that snaps through and follows through.
    Out,
    /// Slow start, fast finish: a wind-up released.
    In,
}

impl Easing {
    pub fn apply(self, t: f32) -> f32 {
        let t = t.clamp(0.0, 1.0);
        match self {
            Easing::Linear => t,
            Easing::Smooth => t * t * (3.0 - 2.0 * t),
            Easing::Out => 1.0 - (1.0 - t) * (1.0 - t),
            Easing::In => t * t,
        }
    }
}

/// Poses at normalised times, eased between. `keys` is sorted by time.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseTrack {
    /// `(time in 0..=1, pose, how to ease *into* this key)`.
    pub keys: Vec<(f32, StickmanPose, Easing)>,
}

impl PoseTrack {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn key(mut self, time: f32, pose: StickmanPose, ease: Easing) -> Self {
        self.keys.push((time, pose, ease));
        self.keys.sort_by(|a, b| a.0.total_cmp(&b.0));
        self
    }

    /// The pose at `t`, held at either end.
    pub fn sample(&self, t: f32) -> StickmanPose {
        let Some(first) = self.keys.first() else {
            return StickmanPose::default();
        };
        if t <= first.0 {
            return first.1;
        }
        for pair in self.keys.windows(2) {
            let (from, to) = (&pair[0], &pair[1]);
            if t <= to.0 {
                let span = (to.0 - from.0).max(1e-6);
                return from.1.lerp(&to.1, to.2.apply((t - from.0) / span));
            }
        }
        self.keys.last().map(|key| key.1).unwrap_or_default()
    }
}

pub struct PosePlugin;

impl Plugin for PosePlugin {
    fn build(&self, app: &mut App) {
        // After propagation, so the root's `GlobalTransform` is this frame's, and before the
        // solve that reads the aims.
        app.add_systems(
            PostUpdate,
            aim_limbs
                .in_set(PoseSystems)
                .after(TransformSystems::Propagate)
                .before(IkSystems),
        );
    }
}

/// Where each rig's [`StickmanPose`] becomes aims on its chains: `PostUpdate`, after transform
/// propagation and before [`IkSystems`].
///
/// A game that works its pose out from where the bones are *this* frame — a hand reaching from
/// the shoulder as the body leans — writes the pose `.after(TransformSystems::Propagate)` and
/// `.before(PoseSystems)`, and the limbs follow in the same frame.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PoseSystems;

/// Turn each rig's pose into world-space aims on its four chains.
fn aim_limbs(
    rigs: Query<
        (
            &GlobalTransform,
            Option<&StickmanPose>,
            &HandBones,
            &FootBones,
        ),
        With<RigReady>,
    >,
    mut chains: Query<&mut IkChain>,
) {
    for (body, pose, hands, feet) in &rigs {
        let pose = pose.copied().unwrap_or_default();
        let limbs = [
            (hands.left, pose.hands[0]),
            (hands.right, pose.hands[1]),
            (feet.left, pose.feet[0]),
            (feet.right, pose.feet[1]),
        ];
        for (bone, limb) in limbs {
            let Ok(mut chain) = chains.get_mut(bone) else {
                continue;
            };
            let aim = (limb.weight > 0.0).then(|| Aim {
                at: body.transform_point(limb.at),
                pole: limb.pole.map(|pole| body.transform_point(pole)),
                weight: limb.weight,
            });
            if chain.aim != aim {
                chain.aim = aim;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arms_up() -> StickmanPose {
        StickmanPose {
            hands: [
                LimbPose::at(Vec3::new(0.2, 2.1, 0.0)),
                LimbPose::at(Vec3::new(-0.2, 2.1, 0.0)),
            ],
            ..default()
        }
    }

    /// Fading a pose in from nothing does not drag the hand through the root first.
    #[test]
    fn blending_from_nothing_keeps_the_position() {
        let halfway = StickmanPose::default().lerp(&arms_up(), 0.5);
        assert_eq!(halfway.hands[0].at, Vec3::new(0.2, 2.1, 0.0));
        assert!((halfway.hands[0].weight - 0.5).abs() < 1e-6);
    }

    #[test]
    fn a_track_holds_its_ends_and_eases_between() {
        let down = StickmanPose {
            hands: [
                LimbPose::at(Vec3::new(0.2, 0.6, 0.0)),
                LimbPose::at(Vec3::new(-0.2, 0.6, 0.0)),
            ],
            ..default()
        };
        let track =
            PoseTrack::new()
                .key(0.2, down, Easing::Linear)
                .key(0.8, arms_up(), Easing::Linear);
        assert_eq!(track.sample(0.0), down);
        assert_eq!(track.sample(1.0), arms_up());
        let mid = track.sample(0.5).hands[0].at.y;
        assert!((mid - 1.35).abs() < 1e-4, "{mid}");
    }

    #[test]
    fn mirroring_swaps_the_sides() {
        let one_arm = StickmanPose {
            hands: [LimbPose::at(Vec3::new(0.3, 1.8, -0.2)), LimbPose::default()],
            ..default()
        };
        let other = one_arm.mirrored();
        assert_eq!(other.hands[1].at, Vec3::new(-0.3, 1.8, -0.2));
        assert_eq!(other.hands[0].weight, 0.0);
    }

    #[test]
    fn an_aim_blends_over_the_target() {
        let mut chain = IkChain::new(Entity::PLACEHOLDER, Entity::PLACEHOLDER);
        chain.aim = Some(Aim {
            at: Vec3::new(2.0, 0.0, 0.0),
            pole: None,
            weight: 0.25,
        });
        let (target, pole) = chain.resolve(Vec3::ZERO, Vec3::Z);
        assert_eq!(target, Vec3::new(0.5, 0.0, 0.0));
        assert_eq!(pole, Vec3::Z);
    }
}
