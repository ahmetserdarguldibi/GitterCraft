//! Involute gear geometry. Units: millimetres and radians.
//!
//! This crate knows nothing about mechanisms or UI. Contact and force analysis
//! will build on it later, so results are exact involute geometry, not sketches.

use serde::{Deserialize, Serialize};

pub mod drives;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn distance(self, other: Self) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    /// Direction angle from `self` towards `other`.
    pub fn angle_to(self, other: Self) -> f64 {
        (other.y - self.y).atan2(other.x - self.x)
    }

    pub fn polar(self, radius: f64, angle: f64) -> Self {
        Self::new(self.x + radius * angle.cos(), self.y + radius * angle.sin())
    }
}

/// Basic parameters of one involute gear. Radii and outlines belong to the plane
/// of rotation (transverse section).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GearGeometry {
    pub teeth: u32,
    /// Module in the normal section of the teeth.
    pub module: f64,
    /// Reference pressure angle in the normal section, radians.
    pub pressure_angle: f64,
    /// Profile shift coefficient `x` (dimensionless).
    pub profile_shift: f64,
    /// Helix angle in radians, positive for right-hand teeth, 0 for spur gears.
    #[serde(default)]
    pub helix: f64,
}

/// ISO 53 basic rack.
pub const ADDENDUM: f64 = 1.0;
pub const DEDENDUM: f64 = 1.25;

/// Joins curves to one polygon without repeating shared points.
fn flatten(curves: Vec<Vec<Point>>) -> Vec<Point> {
    curves
        .into_iter()
        .flat_map(|mut curve| {
            curve.pop();
            curve
        })
        .collect()
}

impl GearGeometry {
    pub fn pitch_radius(&self) -> f64 {
        self.transverse_module() * f64::from(self.teeth) / 2.0
    }

    pub fn transverse_module(&self) -> f64 {
        self.module / self.helix.cos()
    }

    /// Pressure angle in the plane of rotation.
    pub fn transverse_angle(&self) -> f64 {
        (self.pressure_angle.tan() / self.helix.cos()).atan()
    }

    /// Distance between neighbouring flanks along the line of action.
    pub fn base_pitch(&self) -> f64 {
        std::f64::consts::PI * self.transverse_module() * self.transverse_angle().cos()
    }

    pub fn base_radius(&self) -> f64 {
        self.pitch_radius() * self.transverse_angle().cos()
    }

    pub fn tip_radius(&self) -> f64 {
        self.pitch_radius() + self.module * (ADDENDUM + self.profile_shift)
    }

    pub fn root_radius(&self) -> f64 {
        self.pitch_radius() - self.module * (DEDENDUM - self.profile_shift)
    }

    /// True when a rack cutter would undercut the tooth flank.
    pub fn is_undercut(&self) -> bool {
        self.profile_shift < ADDENDUM - 0.5 * f64::from(self.teeth) * self.transverse_angle().sin().powi(2) / self.helix.cos()
    }

    /// Closed CCW polygon, without repeating the first vertex. Tooth zero faces +X.
    /// Backlash thins each tooth by this arc length at the reference circle.
    /// A pointed tooth ends where its two involutes meet.
    pub fn outline(&self, points_per_flank: usize, backlash: f64) -> Vec<Point> {
        flatten(self.outline_curves(points_per_flank, backlash))
    }

    /// The same outline as smooth pieces; each ends where the next one starts.
    pub fn outline_curves(&self, points_per_flank: usize, backlash: f64) -> Vec<Vec<Point>> {
        let (root, tip) = (self.root_radius(), self.tip_radius());
        if root <= 0.0 || tip <= self.base_radius() {
            return vec![];
        }
        self.tooth_curves(points_per_flank, backlash, [root, tip, tip])
    }

    /// Teeth between the radii `low` and `high` with involute flanks up to `end`
    /// and radial ones where there is no involute.
    fn tooth_curves(&self, points_per_flank: usize, backlash: f64, [low, end, high]: [f64; 3]) -> Vec<Vec<Point>> {
        use std::f64::consts::TAU;
        let (base, pitch) = (self.base_radius(), self.pitch_radius());
        if !self.valid() || !backlash.is_finite() {
            return vec![];
        }
        let step = TAU / f64::from(self.teeth);
        let half = step / 4.0 + (self.transverse_module() * self.profile_shift * self.pressure_angle.tan() - backlash / 2.0) / pitch;
        let offset = half + inv(self.transverse_angle());
        let start = low.max(base);
        let angle = |r: f64| offset - inv((base / r).min(1.0).acos());
        if angle(start) <= 0.0 || !offset.is_finite() {
            return vec![];
        }
        let pointed = angle(end) <= 0.0;
        let (end, high) = if pointed {
            let peak = base / inverse_inv(offset).cos();
            (peak, peak)
        } else {
            (end, high)
        };
        // Sample the pitch circle explicitly so thickness is independent of resolution.
        let n = points_per_flank.clamp(2, 4096);
        let width = |r| angle(r).clamp(0.0, step * 0.499999);
        let mut involute = Vec::new();
        for i in 0..n {
            let r = start + (end - start) * (i as f64 / n as f64);
            if (r - pitch).abs() > 1e-13 * pitch && r < end {
                involute.push((r, width(r)));
            }
        }
        if start <= pitch && pitch < end {
            involute.push((pitch, width(pitch)));
            involute.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        let top = if pointed { 0.0 } else { width(end) };
        involute.push((end, top));
        let foot = involute[0].1;
        let mut flank = Vec::new();
        if low < base {
            flank.push(vec![(low, foot), (start, foot)]);
        }
        flank.push(involute);
        if high > end {
            flank.push(vec![(end, top), (high, top)]);
        }

        let segments = n.div_ceil(3).max(2);
        let arc = |r: f64, from: f64, to: f64| -> Vec<Point> {
            (0..=segments)
                .map(|j| {
                    let t = from + (to - from) * j as f64 / segments as f64;
                    Point::default().polar(r, t)
                })
                .collect()
        };
        let mut curves = Vec::new();
        for k in 0..self.teeth {
            let t = step * f64::from(k);
            for piece in &flank {
                let left = piece.iter().map(|&(r, w)| Point::default().polar(r, t - w));
                curves.push(left.collect());
            }
            if !pointed {
                curves.push(arc(high, t - top, t + top));
            }
            for piece in flank.iter().rev() {
                let right = piece.iter().rev();
                curves.push(right.map(|&(r, w)| Point::default().polar(r, t + w)).collect());
            }
            curves.push(arc(low, t + foot, t + step - foot));
        }
        curves
    }

    fn valid(&self) -> bool {
        self.teeth > 0
            && self.module > 0.0
            && self.tip_radius().is_finite()
            && self.pressure_angle > 0.0
            && self.pressure_angle < std::f64::consts::FRAC_PI_2
            && self.helix.abs() < 1.2
    }
}

fn inv(alpha: f64) -> f64 {
    alpha.tan() - alpha
}

fn inverse_inv(value: f64) -> f64 {
    if value == 0.0 {
        return 0.0;
    }
    // Newton in roll distance u = tan(alpha), avoiding the pole at pi/2.
    let mut u = (3.0 * value).cbrt() + value;
    for _ in 0..16 {
        let delta = (u - u.atan() - value) * (1.0 + 1.0 / (u * u));
        u -= delta;
        if delta.abs() < 1e-15 {
            break;
        }
    }
    u.atan()
}

fn compatible(a: &GearGeometry, b: &GearGeometry) -> bool {
    a.valid() && b.valid() && a.module == b.module && a.pressure_angle == b.pressure_angle && a.helix == -b.helix
}

fn operating_angle(a: &GearGeometry, b: &GearGeometry, d: f64) -> Option<f64> {
    let c = (a.base_radius() + b.base_radius()) / d;
    (compatible(a, b) && c > 0.0 && c <= 1.0).then(|| c.acos())
}

/// Zero-backlash operating centre distance, including profile shift.
/// `None` when module or pressure angle differ, or no solution exists.
pub fn center_distance(a: &GearGeometry, b: &GearGeometry) -> Option<f64> {
    if !compatible(a, b) {
        return None;
    }
    let alpha = a.transverse_angle();
    let x = a.profile_shift + b.profile_shift;
    let d = a.pitch_radius() + b.pitch_radius();
    let v = inv(alpha) + x * a.module * alpha.tan() / d;
    if v < -1e-15 || !v.is_finite() {
        return None;
    }
    let result = d * alpha.cos() / inverse_inv(v.max(0.0)).cos();
    result.is_finite().then_some(result)
}

/// Sum of profile shifts `x_a + x_b` that gives the requested centre distance.
pub fn shift_sum_for_center_distance(a: &GearGeometry, b: &GearGeometry, distance: f64) -> Option<f64> {
    let alpha = a.transverse_angle();
    let sum = (inv(operating_angle(a, b, distance)?) - inv(alpha)) * (a.pitch_radius() + b.pitch_radius()) / (a.module * alpha.tan());
    sum.is_finite().then_some(sum)
}

/// Signed distances from the pitch point along the common base tangent.
fn contact(a: &GearGeometry, b: &GearGeometry, d: f64) -> Option<(f64, f64, f64)> {
    let alpha = operating_angle(a, b, d)?;
    let reach = |g: &GearGeometry| (g.tip_radius().powi(2) - g.base_radius().powi(2)).sqrt() - g.base_radius() * alpha.tan();
    let (start, end) = (-reach(b), reach(a));
    (end > start && (end - start).is_finite()).then_some((alpha, start, end))
}

/// Transverse contact ratio at the given operating centre distance.
pub fn contact_ratio(a: &GearGeometry, b: &GearGeometry, distance: f64) -> Option<f64> {
    let (_, start, end) = contact(a, b, distance)?;
    Some((end - start) / a.base_pitch())
}

/// Active segment of the line of action (start and end of tooth contact) for
/// driver `a` rotating counter-clockwise when `driver_ccw` is true.
pub fn line_of_action(a: &GearGeometry, pos_a: Point, b: &GearGeometry, pos_b: Point, driver_ccw: bool) -> Option<(Point, Point)> {
    let (alpha, start, end) = contact(a, b, pos_a.distance(pos_b))?;
    let axis = pos_a.angle_to(pos_b);
    let pitch = pos_a.polar(a.base_radius() / alpha.cos(), axis);
    let tangent = std::f64::consts::FRAC_PI_2 - alpha;
    let direction = if driver_ccw { axis + tangent } else { axis - tangent };
    Some((pitch.polar(start, direction), pitch.polar(end, direction)))
}
/// Points where the teeth touch when driver `a` stands at `angle_a`, the angle of
/// the centre of its tooth 0. All of them lie on the line of action.
pub fn contact_points(a: &GearGeometry, pos_a: Point, angle_a: f64, b: &GearGeometry, pos_b: Point, driver_ccw: bool) -> Vec<Point> {
    contact(a, b, pos_a.distance(pos_b))
        .map(|found| contact_points_on(a, pos_a, angle_a, pos_a.angle_to(pos_b), found, driver_ccw).1)
        .unwrap_or_default()
}

/// Ends of the line of action and the contact points on it. `axis` points from
/// the driver to the pitch point; `contact` is the operating pressure angle and
/// the range of contact measured from the pitch point.
fn contact_points_on(
    a: &GearGeometry,
    pos_a: Point,
    angle_a: f64,
    axis: f64,
    (alpha, start, end): (f64, f64, f64),
    driver_ccw: bool,
) -> ([Point; 2], Vec<Point>) {
    use std::f64::consts::FRAC_PI_2;
    let turn = if driver_ccw { 1. } else { -1. };
    let base = a.base_radius();
    // Angle from the centre of a tooth to the start of its involute.
    let half_tooth = (FRAC_PI_2 + 2. * a.profile_shift * a.pressure_angle.tan()) / f64::from(a.teeth) + inv(a.transverse_angle());
    // The driving flank crosses the line of action at this distance from the
    // point where the line leaves the base circle; measured from the pitch point.
    let position = base * (turn * (angle_a - axis) + half_tooth + alpha) - base * alpha.tan();
    let first = start + (position - start).rem_euclid(a.base_pitch());
    let pitch = pos_a.polar(base / alpha.cos(), axis);
    let direction = axis + turn * (FRAC_PI_2 - alpha);
    let points = (0..).map(|k| first + f64::from(k) * a.base_pitch()).take_while(|s| *s <= end).map(|s| pitch.polar(s, direction)).collect();
    ([start, end].map(|s| pitch.polar(s, direction)), points)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    fn gear(teeth: u32) -> GearGeometry {
        GearGeometry { teeth, module: 2., pressure_angle: 20f64.to_radians(), profile_shift: 0., helix: 0. }
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-8, "{a} vs {b}");
    }

    #[test]
    fn standard_pair() {
        let (a, b) = (gear(20), gear(40));
        near(a.base_radius(), 18.793852416);
        near(a.root_radius(), 17.5);
        near(a.tip_radius(), 22.);
        near(center_distance(&a, &b).unwrap(), 60.);
        near(contact_ratio(&a, &b, 60.).unwrap(), 1.6351859636);
        assert!(gear(17).is_undercut() && !gear(18).is_undercut());
        for ccw in [true, false] {
            let p = Point::new(60., 0.);
            let (s, e) = line_of_action(&a, Point::default(), &b, p, ccw).unwrap();
            near(p.distance(s), b.tip_radius());
            near(Point::default().distance(e), a.tip_radius());
            assert_eq!(s.y < 0., ccw);
        }
        let mut shifted = a;
        shifted.profile_shift = 0.5;
        let d = center_distance(&shifted, &b).unwrap();
        assert!(d > 60.9 && d < 61.);
        near(shift_sum_for_center_distance(&a, &b, d).unwrap(), 0.5);
        assert!(shift_sum_for_center_distance(&a, &b, 50.).is_none());
        assert!(center_distance(&a, &GearGeometry { module: 1., ..b }).is_none());
    }

    #[test]
    fn outline_properties() {
        for (z, x, backlash) in [(18, 0., 0.), (24, 0.25, 0.12), (80, 0., 0.), (10, 0.8, 0.)] {
            let g = GearGeometry { profile_shift: x, ..gear(z) };
            let o = Point::default();
            let points = g.outline(12, backlash);
            assert_ne!(points.first(), points.last());
            let mut angles = vec![];
            let mut area = 0.;
            for (&p, &q) in points.iter().zip(points.iter().cycle().skip(1)) {
                let r = o.distance(p);
                assert!(r >= g.root_radius() - 1e-9 && r <= g.tip_radius() + 1e-9);
                assert!(p.distance(q) > 1e-10);
                let cross = p.x * q.y - p.y * q.x;
                assert!(cross >= -1e-9);
                area += cross;
                if (r - g.pitch_radius()).abs() < 1e-9 && o.angle_to(p).abs() < PI / f64::from(z) {
                    angles.push(o.angle_to(p));
                }
            }
            assert!(area > 0.);
            assert_eq!(angles.len(), 2);
            near(angles[0], -angles[1]);
            near(2. * angles[1] * g.pitch_radius(), g.module * (PI / 2. + 2. * x * g.pressure_angle.tan()) - backlash);
            if g.root_radius() < g.base_radius() {
                near(o.distance(points[1]), g.base_radius());
                near(o.angle_to(points[0]), o.angle_to(points[1]));
            }
        }
    }

    #[test]
    fn helical_pair() {
        // z 20/40, mn 2, beta 15 deg: d = mn z / cos(beta).
        let helix = 15f64.to_radians();
        let (a, b) = (GearGeometry { helix, ..gear(20) }, GearGeometry { helix: -helix, ..gear(40) });
        near(a.pitch_radius(), 20. / helix.cos());
        near(center_distance(&a, &b).unwrap(), 60. / helix.cos());
        near(a.tip_radius(), 20. / helix.cos() + 2.);
        near(a.transverse_angle().to_degrees(), 20.646896487);
        // Same hand does not mesh on parallel shafts.
        assert!(center_distance(&a, &a).is_none());
        let shifted = GearGeometry { profile_shift: 0.4, ..a };
        let d = center_distance(&shifted, &b).unwrap();
        near(shift_sum_for_center_distance(&a, &b, d).unwrap(), 0.4);
    }

    #[test]
    fn loops() {
        use drives::*;
        // Equal pulleys: two straight strands and one full turn.
        near(loop_pitches([20., 20.], [10., 10.], 50., 5.), 2. * 50. / 5. + 20.);
        let (z, r) = ([20., 60.], [31.83, 95.49]);
        let d = distance_for_pitches(z, r, 10., 120.).unwrap();
        near(loop_pitches(z, r, d, 10.), 120.);
        // Textbook formula for the length of an open belt.
        let beta = ((r[1] - r[0]) / d).asin();
        let length = 2. * d * beta.cos() + PI * (r[0] + r[1]) + 2. * beta * (r[1] - r[0]);
        assert!((length / 10. - 120.).abs() < 0.01, "{length}");
        near(smallest_wrap(10., 10., 40.), PI);
        assert!(distance_for_pitches(z, r, 10., 5.).is_none());
    }
}
