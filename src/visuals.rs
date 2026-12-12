//! Visuals: wheel meshes and suspension parts that read the physics values
//! once per frame and never write back.
//!
//! Order per frame: the physics engine interpolates the body; then
//! [`Vehicle::update_visuals`] and the wheel poses; then the chassis parts,
//! which read the wheels as drawn.

use crate::math::*;
use crate::settings::AxleSettings;
use crate::vehicle::Vehicle;
use crate::wheel::Wheel;

/// Steering wheel degrees per degree at the wheels.
pub const STEERING_WHEEL_TURNS: Real = 6.0;
/// m, the coil spring model's length along its y axis at scale 1.
pub const SPRING_MODEL_LENGTH: Real = 0.32;
/// m, length of the straight segment models (shafts, rods, beams) at scale 1.
pub const SEGMENT_MODEL_LENGTH: Real = 1.0;
/// N of tire force per metre of debug line: 1 m per 5 kN.
pub const DEBUG_FORCE_PER_METRE: Real = 5000.0;
/// Links shorter than this are left alone, m.
pub const MIN_LINK_LENGTH: Real = 0.001;

/// A position and a rotation. For visuals: the body as drawn this frame, the
/// interpolated transform, not the simulation pose.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Pose {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Pose {
    pub fn new(position: Vec3, rotation: Quat) -> Self {
        Pose { position, rotation }
    }

    /// A local point in world space.
    pub fn transform_point(&self, local: Vec3) -> Vec3 {
        self.position + self.rotation.rotate(local)
    }

    /// A world point in the pose's local space: x right, y up, z forward.
    pub fn inverse_transform_point(&self, world: Vec3) -> Vec3 {
        self.rotation.inverse().rotate(world - self.position)
    }

    /// A world direction in the pose's local space.
    pub fn inverse_rotate(&self, world: Vec3) -> Vec3 {
        self.rotation.inverse().rotate(world)
    }

    /// The pose between the last two physics steps, for engines that do not interpolate themselves.
    pub fn interpolate(previous: Pose, current: Pose, alpha: Real) -> Pose {
        let t = clamp01(alpha);
        let (a, mut b) = (previous.rotation, current.rotation);
        if a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0.0 {
            b = Quat::new(-b.x, -b.y, -b.z, -b.w); // the short way round
        }
        let rotation = Quat::new(
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t,
            a.w + (b.w - a.w) * t,
        )
        .normalize();
        Pose { position: previous.position.lerp(current.position, t), rotation }
    }
}

/// Camber of the visible wheel, deg, between the two settings by the spring
/// length. The tire model treats every tire as upright; this is display only.
pub fn camber(s: &AxleSettings, spring_length: Real) -> Real {
    let travel = s.suspension_travel;
    lerp(s.bump_camber, s.droop_camber, if travel > 0.0 { spring_length / travel } else { 1.0 })
}

/// Rotation of a wheel mesh in the body's space: steering about up, camber
/// about forward, spin about the axle – in that order, spin last, so the wheel
/// always turns about its own steered and tilted axle.
pub fn wheel_local_rotation(steer_angle: Real, side: Real, camber: Real, spin_angle: Real) -> Quat {
    Quat::axis_angle(Vec3::UP, steer_angle)
        * Quat::axis_angle(Vec3::FORWARD, -side * camber)
        * Quat::axis_angle(Vec3::RIGHT, spin_angle)
}

/// Where the wheel mesh goes: the mount minus up times the spring length,
/// turned by the visible steer angle, the camber and the shown spin.
/// Call [`Wheel::update_visual`] (or [`Vehicle::update_visuals`]) first.
pub fn wheel_pose(wheel: &Wheel, s: &AxleSettings, body: Pose) -> Pose {
    let position = body.transform_point(wheel.local_mount - Vec3::UP * wheel.spring_length);
    let rotation = body.rotation
        * wheel_local_rotation(
            wheel.visual_steer_angle,
            wheel.side,
            camber(s, wheel.spring_length),
            wheel.spin_angle,
        );
    Pose { position, rotation }
}

impl Vehicle {
    /// The poses of all wheel meshes, axle by axle, left before right, for the body as drawn.
    pub fn wheel_poses(&self, body: Pose) -> Vec<Pose> {
        let mut poses = Vec::with_capacity(self.axles.len() * 2);
        for (axle, s) in self.axles.iter().zip(&self.settings().axles) {
            poses.push(wheel_pose(&axle.left, s, body));
            poses.push(wheel_pose(&axle.right, s, body));
        }
        poses
    }
}

/// Suspension carrier: keeps its x and z and copies the wheel's height.
/// Returns the carrier's local y under its parent, the axle frame at `frame_height`.
pub fn carrier_height(body: Pose, wheel_position: Vec3, frame_height: Real) -> Real {
    body.inverse_transform_point(wheel_position).y - frame_height
}

/// Steering knuckle: the wheel's steering angle, deg, read from the axle
/// direction of the wheel as drawn. Spin does not change that direction, and
/// camber scales both parts alike.
pub fn knuckle_angle(body: Pose, wheel_rotation: Quat) -> Real {
    let axle = body.inverse_rotate(wheel_rotation.rotate(Vec3::RIGHT));
    (-axle.z).atan2(axle.x) * RAD_TO_DEG
}

/// Knuckle rotation about its local y axis.
pub fn knuckle_rotation(angle: Real) -> Quat {
    Quat::axis_angle(Vec3::UP, angle)
}

/// Centre part (a differential, the centre of an axle beam): the mean height of the two carriers.
pub fn center_part_height(left_carrier_height: Real, right_carrier_height: Real) -> Real {
    (left_carrier_height + right_carrier_height) * 0.5
}

/// Which axis a link's model lies along.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkAxis {
    X,
    Y,
}

/// A part stretched between two points: a spring, a drive or propeller shaft,
/// an axle beam, a tie rod, the steering column, an anti-roll bar or its drop link.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Link {
    /// m, the model's length at scale 1.
    pub length: Real,
    /// The model's origin is at one end; it lies along this axis.
    pub along: LinkAxis,
}

impl Link {
    /// The coil spring model, between the lower mount on the carrier and the upper mount on the body.
    pub const SPRING: Link = Link { length: SPRING_MODEL_LENGTH, along: LinkAxis::Y };
    /// A straight segment along x: shafts, beams, rods.
    pub const SEGMENT: Link = Link { length: SEGMENT_MODEL_LENGTH, along: LinkAxis::X };
    /// A drop link from the carrier to the end of the anti-roll bar, scaled along y.
    pub const DROP_LINK: Link = Link { length: SEGMENT_MODEL_LENGTH, along: LinkAxis::Y };

    /// Places the part: origin at `from`, long axis towards `to`, and the scale
    /// of that axis alone. `None` when the two points coincide.
    pub fn stretch(&self, body: Pose, from: Vec3, to: Vec3) -> Option<LinkPose> {
        let local_from = body.inverse_transform_point(from);
        let span = body.inverse_transform_point(to) - local_from;
        let distance = span.length();
        if distance < MIN_LINK_LENGTH || self.length <= 0.0 {
            return None;
        }
        let along = match self.along {
            LinkAxis::X => Vec3::RIGHT,
            LinkAxis::Y => Vec3::UP,
        };
        Some(LinkPose {
            position: from,
            rotation: body.rotation * Quat::from_to_rotation(along, span * (1.0 / distance)),
            stretch: distance / self.length,
        })
    }
}

/// Where a link goes. Scale only the long axis by `stretch`; the other two
/// keep their value, so a shaft's cross-section does not change with its length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkPose {
    pub position: Vec3,
    pub rotation: Quat,
    pub stretch: Real,
}

/// The damper is not scaled: the body sits on the lower mount, the rod on the
/// upper mount, and the two slide into each other. Returns (body position, rod position).
pub fn damper_parts(lower_mount: Vec3, upper_mount: Vec3) -> (Vec3, Vec3) {
    (lower_mount, upper_mount)
}

/// The steer angle the steering wheel shows: the first knuckle angle that is not zero.
pub fn first_steered_angle(knuckle_angles: &[Real]) -> Real {
    knuckle_angles.iter().copied().find(|a| *a != 0.0).unwrap_or(0.0)
}

/// Steering wheel rotation about its column axis (local z).
pub fn steering_wheel_rotation(steer_angle: Real) -> Quat {
    Quat::axis_angle(Vec3::FORWARD, steer_angle * STEERING_WHEEL_TURNS)
}

/// Whether an axle gets an anti-roll bar and drop links drawn.
pub fn has_anti_roll_bar(s: &AxleSettings) -> bool {
    s.anti_roll_rate > 0.0
}

/// Colours of the debug shapes, as the original draws them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DebugColor {
    /// Suspension ray and wheel circle.
    Cyan,
    /// Tire force.
    Green,
    /// Centre of mass.
    Red,
    /// Turn centre.
    Yellow,
}

/// One debug shape in world space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DebugShape {
    Line { from: Vec3, to: Vec3, color: DebugColor },
    /// A circle about `axis` – the wheel the physics uses: physics steer angle, no camber.
    Circle { center: Vec3, axis: Vec3, radius: Real, color: DebugColor },
    Sphere { center: Vec3, radius: Real, color: DebugColor },
}

impl Vehicle {
    /// Debug shapes from the same values the wheel meshes read: suspension
    /// rays, wheel circles, tire forces, centre of mass and turn centre line.
    pub fn debug_shapes(&self, body: Pose) -> Vec<DebugShape> {
        let s = self.settings();
        let up = body.rotation.rotate(Vec3::UP);
        let mut shapes = Vec::new();
        let mut widest: Real = 0.0;
        for (axle, a) in self.axles.iter().zip(&s.axles) {
            widest = widest.max(a.track_width);
            for wheel in axle.wheels() {
                let mount = body.transform_point(wheel.local_mount);
                shapes.push(DebugShape::Line {
                    from: mount,
                    to: mount - up * a.ray_length(),
                    color: DebugColor::Cyan,
                });
                shapes.push(DebugShape::Circle {
                    center: mount - up * wheel.spring_length,
                    axis: body.rotation.rotate_about_up(wheel.steer_angle, Vec3::RIGHT),
                    radius: wheel.radius,
                    color: DebugColor::Cyan,
                });
                if wheel.is_grounded {
                    shapes.push(DebugShape::Line {
                        from: wheel.contact_point,
                        to: wheel.contact_point + wheel.force * (1.0 / DEBUG_FORCE_PER_METRE),
                        color: DebugColor::Green,
                    });
                }
            }
        }
        shapes.push(DebugShape::Sphere {
            center: body.transform_point(s.center_of_mass),
            radius: 0.1,
            color: DebugColor::Red,
        });
        let reach = widest * 0.5 + s.min_turn_radius();
        shapes.push(DebugShape::Line {
            from: body.transform_point(vec3(-reach, 0.0, s.turn_center)),
            to: body.transform_point(vec3(reach, 0.0, s.turn_center)),
            color: DebugColor::Yellow,
        });
        shapes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camber_follows_the_spring() {
        let s = AxleSettings::front();
        assert_eq!(camber(&s, 0.0), -4.0);
        assert_eq!(camber(&s, s.suspension_travel), 2.0);
        assert!((camber(&s, s.suspension_travel * 0.5) + 1.0).abs() < 1e-4);
    }

    #[test]
    fn knuckle_reads_steer_through_camber_and_spin() {
        let body = Pose::new(vec3(3.0, 1.0, -2.0), Quat::axis_angle(Vec3::UP, 40.0));
        for side in [-1.0, 1.0] {
            let wheel = body.rotation * wheel_local_rotation(25.0, side, -3.0, 123.0);
            assert!((knuckle_angle(body, wheel) - 25.0).abs() < 1e-2);
        }
    }

    #[test]
    fn link_reaches_its_end() {
        let body = Pose::new(vec3(1.0, 0.0, 0.0), Quat::axis_angle(Vec3::UP, 90.0));
        let (from, to) = (vec3(1.0, 0.5, 0.0), vec3(1.0, 0.9, 0.3));
        let pose = Link::SPRING.stretch(body, from, to).unwrap();
        assert!((pose.stretch - 0.5 / 0.32).abs() < 1e-3);
        let tip = pose.position + pose.rotation.rotate(Vec3::UP) * (0.32 * pose.stretch);
        assert!((tip - to).length() < 1e-4);
        assert!(Link::SEGMENT.stretch(body, from, from).is_none());
    }

    #[test]
    fn steering_wheel_follows_the_first_steered_knuckle() {
        assert_eq!(first_steered_angle(&[0.0, 12.0, 10.0]), 12.0);
        let q = steering_wheel_rotation(15.0);
        let turned = q.rotate(Vec3::UP);
        assert!((turned.x + 1.0).abs() < 1e-4 || (turned.x - 1.0).abs() < 1e-4); // 90° about z
    }
}
