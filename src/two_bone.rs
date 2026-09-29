//! Two-bone inverse kinematics, in closed form.
//!
//! This replaces `bevy_mod_inverse_kinematics`, which the stickman used through an unpinned git
//! dependency on an abandoned repository. That crate solves a chain of arbitrary length with CCD —
//! twenty iterations of nudging each joint toward the target. Every call site in the stickman
//! passes `chain_length: 2`, and a two-bone chain has an exact answer from the law of cosines, so
//! the iteration was approximating something that can simply be computed.
//!
//! Closed form also means it cannot half-converge. CCD with a fixed iteration count lands
//! *somewhere near* the target and the residual depends on how far the limb had to travel that
//! frame, which reads as feet that lag and then catch up. [`solve`] either reaches the target or
//! reports [`Reach::Stretched`] because the target is further away than the limb is long.
//!
//! # The pole
//!
//! A two-bone chain reaching a target has a whole circle of valid solutions — the joint can sit
//! anywhere on a cone around the root-to-target axis. The pole picks one, and it is what stops a
//! knee bending sideways or backwards. Everything the solver does about the pole happens in the
//! plane perpendicular to that axis.

use bevy::prelude::*;

/// Where the joint and the end of the chain should go.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Solution {
    /// World-space position for the middle joint — the knee or the elbow.
    pub joint: Vec3,
    /// World-space position for the end of the chain — the ankle or the wrist.
    ///
    /// Equal to the target when it is in range, and the furthest point along the direction of the
    /// target when it is not.
    pub end: Vec3,
    /// The normal of the plane the chain bends in, perpendicular to both bones — the hinge axis
    /// of the joint. What pins down a bone's roll: see [`orient`].
    pub normal: Vec3,
    pub reach: Reach,
}

/// Whether the target was actually reachable.
///
/// Worth reporting rather than hiding: a limb that is [`Stretched`](Reach::Stretched) every frame
/// means the target is being placed wrong, and silently clamping makes that look like a solver bug
/// instead of a targeting one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reach {
    /// The chain reaches the target exactly.
    Exact,
    /// The target is further than the two bones can span; the chain points at it, straightened.
    Stretched,
    /// The target is closer than the folded chain can get; the chain is folded as far as it goes.
    TooClose,
}

/// How straight a chain may get.
///
/// A perfectly straight limb is a singularity: the bend plane is undefined, and the next frame's
/// solve can flip the joint to the other side of the axis, which reads as a knee snapping
/// backwards. Holding a fraction of a degree of bend keeps the plane well defined.
const STRAIGHTEST: f32 = 0.999;

/// Solve a two-bone chain.
///
/// `root` is the hip or shoulder, `target` is where the ankle or wrist should end up, and `pole`
/// is a point the joint is drawn towards — the knee points at it. `upper` and `lower` are the two
/// bone lengths. `pole_angle` rotates the bend plane about the root-to-target axis, for rigs whose
/// joint does not bend directly towards the pole.
///
/// Distances are whatever unit the rest of the app uses; nothing here assumes metres.
pub fn solve(
    root: Vec3,
    target: Vec3,
    pole: Vec3,
    upper: f32,
    lower: f32,
    pole_angle: f32,
) -> Solution {
    let span = target - root;
    let distance = span.length();

    // A target exactly on the root leaves no axis to build the bend plane from. Any direction is
    // as good as any other, so take one rather than returning NaN.
    let axis = if distance > 1e-6 {
        span / distance
    } else {
        Vec3::Y
    };

    let longest = upper + lower;
    // How close the end can get: the bones fold onto each other. Never zero, even for two bones of
    // exactly the same length, because the law of cosines below divides by this and a limb folded
    // dead flat is a target sitting on its own root — rare, but it happens the instant a foot
    // target is placed on the hip, and a NaN there propagates into the transform and deletes the
    // whole rig from the screen.
    let shortest = ((upper - lower).abs() / STRAIGHTEST).max(1e-4);
    let (reach, distance) = if distance > longest * STRAIGHTEST {
        (Reach::Stretched, longest * STRAIGHTEST)
    } else if distance < shortest {
        (Reach::TooClose, shortest)
    } else {
        (Reach::Exact, distance)
    };

    // The angle at the root between the axis and the upper bone, from the law of cosines on the
    // triangle (root, joint, end).
    let cosine = ((upper * upper + distance * distance - lower * lower) / (2.0 * upper * distance))
        .clamp(-1.0, 1.0);
    let angle = cosine.acos();

    // The bend direction: the pole, projected into the plane perpendicular to the axis. That
    // projection is the whole job — only the component of the pole across the axis says anything
    // about which way the joint should go.
    let bend = perpendicular_towards(axis, pole - root);
    let bend = Quat::from_axis_angle(axis, pole_angle) * bend;

    let joint = root + (axis * angle.cos() + bend * angle.sin()) * upper;
    Solution {
        joint,
        end: root + axis * distance,
        normal: axis.cross(bend),
        reach,
    }
}

/// The part of `towards` that is perpendicular to `axis`, normalised.
///
/// Falls back to an arbitrary perpendicular when `towards` is parallel to the axis or zero, which
/// is what happens when a pole target has been left at the origin or placed straight ahead of the
/// limb. Returning a valid direction rather than NaN means a misplaced pole gives a limb that bends
/// oddly instead of a rig that vanishes.
fn perpendicular_towards(axis: Vec3, towards: Vec3) -> Vec3 {
    let flattened = towards - axis * towards.dot(axis);
    flattened
        .try_normalize()
        .unwrap_or_else(|| axis.any_orthonormal_vector())
}

/// The rotation taking a bone's own `axis` onto `to_axis` **and** its own `normal` onto
/// `to_normal`: where the bone points, and its roll about that.
///
/// This is what a two-bone solve has to write, rather than [`aim`]'s shortest swing. A swing says
/// nothing about roll, so a bone swung from wherever it was last frame picks up a little twist
/// every time the limb traces a loop and never gives it back — measured, a knee chasing a target
/// round a circle and back to where it started was twisted 45° off its thigh after one lap and
/// 180° after four, which on a skinned leg is a limb wrung down to a point. Taking the roll from
/// the bend plane instead makes the pose a function of the target and pole alone.
///
/// Both pairs need not be exactly perpendicular; each normal is orthogonalised against its axis.
pub fn orient(axis: Vec3, normal: Vec3, to_axis: Vec3, to_normal: Vec3) -> Quat {
    let basis = |axis: Vec3, normal: Vec3| {
        let axis = axis.normalize();
        let normal = perpendicular_towards(axis, normal);
        Mat3::from_cols(axis, normal, axis.cross(normal))
    };
    Quat::from_mat3(&(basis(to_axis, to_normal) * basis(axis, normal).transpose())).normalize()
}

/// Rotate a bone so that it points from `from` towards `to`, and return the new **world** rotation.
///
/// `current` is the bone's current world rotation and `points` is the direction the bone currently
/// points in, in world space — usually the direction to the next joint down the chain. Working in
/// deltas like this means the solver never has to know a rig's bone axis convention: whether the
/// exporter made bones point down `+Y` or `-Z` is already baked into `points`.
pub fn aim(current: Quat, points: Vec3, from: Vec3, to: Vec3) -> Quat {
    let (Some(points), Some(wanted)) = (points.try_normalize(), (to - from).try_normalize()) else {
        return current;
    };
    Quat::from_rotation_arc(points, wanted) * current
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(left: Vec3, right: Vec3, tolerance: f32, what: &str) {
        assert!(
            left.distance(right) < tolerance,
            "{what}: {left:?} is not within {tolerance} of {right:?}",
        );
    }

    /// The point of a closed form: the chain lands *on* the target, not near it.
    #[test]
    fn a_reachable_target_is_hit_exactly() {
        let solved = solve(
            Vec3::ZERO,
            Vec3::new(0.6, -0.5, 0.2),
            Vec3::new(0.0, 0.0, 5.0),
            0.5,
            0.5,
            0.0,
        );

        assert_eq!(solved.reach, Reach::Exact);
        assert_close(
            solved.end,
            Vec3::new(0.6, -0.5, 0.2),
            1e-4,
            "the end did not reach the target",
        );
    }

    /// And the bones keep their lengths while doing it — the constraint CCD only approaches.
    #[test]
    fn the_bones_keep_their_lengths() {
        for target in [
            Vec3::new(0.3, -0.9, 0.0),
            Vec3::new(-0.7, -0.2, 0.4),
            Vec3::new(0.0, -0.35, 0.0),
            Vec3::new(0.1, 0.8, -0.3),
        ] {
            let solved = solve(
                Vec3::ZERO,
                target,
                Vec3::new(0.0, 0.0, 3.0),
                0.45,
                0.55,
                0.0,
            );
            assert!(
                (solved.joint.length() - 0.45).abs() < 1e-4,
                "upper bone became {} reaching {target:?}",
                solved.joint.length(),
            );
            assert!(
                (solved.end.distance(solved.joint) - 0.55).abs() < 1e-3,
                "lower bone became {} reaching {target:?}",
                solved.end.distance(solved.joint),
            );
        }
    }

    /// The pole is the only thing deciding which way a knee bends, so it had better decide it.
    #[test]
    fn the_joint_bends_towards_the_pole() {
        let root = Vec3::ZERO;
        let target = Vec3::new(0.0, -0.9, 0.0);

        let forward = solve(root, target, Vec3::new(0.0, 0.0, 5.0), 0.5, 0.5, 0.0);
        let backward = solve(root, target, Vec3::new(0.0, 0.0, -5.0), 0.5, 0.5, 0.0);

        assert!(
            forward.joint.z > 0.1,
            "knee did not go towards the pole in front: {:?}",
            forward.joint,
        );
        assert!(
            backward.joint.z < -0.1,
            "knee did not go towards the pole behind: {:?}",
            backward.joint,
        );
    }

    /// Out of range is reported, not hidden. A foot target under the floor should say so.
    #[test]
    fn an_unreachable_target_stretches_and_says_so() {
        let solved = solve(
            Vec3::ZERO,
            Vec3::new(0.0, -4.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            0.5,
            0.5,
            0.0,
        );

        assert_eq!(solved.reach, Reach::Stretched);
        // Straight down, and no longer than the limb.
        assert!(solved.end.y < 0.0 && solved.end.length() <= 1.0 + 1e-4);
        assert!(
            solved.end.distance(solved.joint) <= 0.5 + 1e-3,
            "the lower bone stretched to {}",
            solved.end.distance(solved.joint),
        );
    }

    /// A straight limb has no bend plane, and the frame after it would pick one at random.
    ///
    /// The failure this guards against is a knee that snaps to the other side for one frame when a
    /// leg extends fully, which is exactly when a walk cycle extends it.
    #[test]
    fn a_fully_extended_limb_still_knows_which_way_it_bends() {
        let pole = Vec3::new(0.0, 0.0, 5.0);
        let mut previous = solve(Vec3::ZERO, Vec3::new(0.0, -0.9, 0.0), pole, 0.5, 0.5, 0.0);

        // Walk the target out past full extension and back, one millimetre at a time.
        for step in 0..40 {
            let depth = 0.90 + step as f32 * 0.001;
            let solved = solve(Vec3::ZERO, Vec3::new(0.0, -depth, 0.0), pole, 0.5, 0.5, 0.0);
            assert!(
                solved.joint.z > 0.0,
                "the knee flipped behind the leg at depth {depth}: {:?}",
                solved.joint,
            );
            assert!(
                solved.joint.distance(previous.joint) < 0.05,
                "the knee jumped {} m between {} and {depth}",
                solved.joint.distance(previous.joint),
                depth - 0.001,
            );
            previous = solved;
        }
    }

    /// Degenerate input gives a usable pose rather than NaN.
    ///
    /// A pole left at the origin, or placed straight along the limb, is a rig-authoring mistake.
    /// It should look wrong, not delete the character.
    #[test]
    fn a_useless_pole_does_not_produce_nans() {
        for pole in [
            Vec3::ZERO,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ] {
            let solved = solve(Vec3::ZERO, Vec3::new(0.0, -0.9, 0.0), pole, 0.5, 0.5, 0.0);
            assert!(
                solved.joint.is_finite() && solved.end.is_finite(),
                "pole {pole:?} gave {solved:?}",
            );
            assert!((solved.joint.length() - 0.5).abs() < 1e-3);
        }
    }

    /// A target on top of the root has no direction at all, and must still not be NaN.
    ///
    /// Two bones of *equal* length is the case that broke: the closest the chain can fold to is
    /// then exactly zero, so the law of cosines divided by a zero distance. Unequal lengths never
    /// reach it, which is why it survived the first pass of tests.
    #[test]
    fn a_target_on_the_root_does_not_produce_nans() {
        for (upper, lower) in [(0.5, 0.5), (0.45, 0.55), (0.5, 0.2)] {
            let solved = solve(Vec3::ZERO, Vec3::ZERO, Vec3::Z, upper, lower, 0.0);
            assert!(
                solved.joint.is_finite() && solved.end.is_finite(),
                "bones {upper}/{lower} gave {solved:?}",
            );
            assert_eq!(solved.reach, Reach::TooClose);
            assert!(
                (solved.joint.length() - upper).abs() < 1e-3,
                "bones {upper}/{lower}: upper bone became {}",
                solved.joint.length(),
            );
        }
    }

    /// `aim` has to work whatever axis the exporter pointed the bones down.
    #[test]
    fn aiming_is_independent_of_the_rigs_bone_axis() {
        for points in [Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::new(1.0, 1.0, 0.0)] {
            let points = points.normalize();
            let rotated = aim(Quat::IDENTITY, points, Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
            assert_close(
                rotated * points,
                Vec3::X,
                1e-5,
                "aiming did not point the bone at the target",
            );
        }
    }
}
