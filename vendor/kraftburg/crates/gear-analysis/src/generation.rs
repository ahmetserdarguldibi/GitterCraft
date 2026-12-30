//! Local stock grid in gear-fixed coordinates around one space at +Y.
//! A sharp trapezoidal rack rolls at reference radius R, translated by Rθ.
//! The cutter datum shifts by xm while the rolling radius stays unchanged.
use gear_core::GearGeometry;
use std::f64::consts::PI;

pub const WIDTH: usize = 201;
pub const HEIGHT: usize = 151;
pub const STEPS: u16 = 240;
const AIR: u16 = u16::MAX;
const STOCK: u16 = STEPS + 1;

pub struct Cut {
    g: GearGeometry,
    first: Vec<u16>,
    half_angle: f64,
}

#[derive(Clone, Copy)]
pub struct Pose {
    pub angle: f64,
    pub travel_mm: f64,
    sin: f64,
    cos: f64,
    datum: f64,
    pitch: f64,
    slope: f64,
    depth: f64,
}

impl Pose {
    fn inside(&self, x: f64, y: f64) -> bool {
        let h = y * self.cos - x * self.sin - self.datum;
        if h < -self.depth {
            return false;
        }
        let u = x * self.cos + y * self.sin - self.travel_mm;
        let distance = (u - self.pitch * (u / self.pitch).round()).abs();
        distance <= self.pitch / 4. + h * self.slope
    }
}

#[derive(PartialEq, Eq, Clone, Copy, Debug)]
pub enum Cell {
    Air,
    Metal,
    Removed,
    Tool,
}

impl Cut {
    pub fn simulate(g: GearGeometry) -> Result<Self, &'static str> {
        let root = g.root_radius();
        let tip = g.tip_radius();
        if g.helix != 0.
            || g.teeth < 3
            || !g.module.is_finite()
            || g.module <= 0.
            || !root.is_finite()
            || !tip.is_finite()
            || root <= 0.
            || tip <= root
            || !(0.0..PI / 2.).contains(&g.pressure_angle)
            || g.pressure_angle <= 0.
            || 1.25 * g.pressure_angle.tan() >= PI / 4.
        {
            return Err("Geçerli düz dış dişli ve pozitif genişlikte takım ucu gerekli.");
        }
        // Outside this roll interval no point in the window can reach the cutter tip.
        let mut cut = Self { g, first: vec![AIR; WIDTH * HEIGHT], half_angle: (root / tip).acos() + (2. * g.module).atan2(root) };
        let poses: Vec<_> = (0..=STEPS).map(|i| cut.pose(i)).collect();
        for row in 0..HEIGHT {
            for col in 0..WIDTH {
                let (x, y) = cut.point(col, row);
                let radius = x.hypot(y);
                if radius <= tip {
                    cut.first[row * WIDTH + col] =
                        if radius < root { STOCK } else { poses.iter().position(|p| p.inside(x, y)).map_or(STOCK, |i| i as u16) };
                }
            }
        }
        Ok(cut)
    }
    fn point(&self, col: usize, row: usize) -> (f64, f64) {
        let dx = self.g.module / 50.;
        ((col as f64 - 100.) * dx, self.g.root_radius() + (130. - row as f64) * dx)
    }
    pub fn pose(&self, i: u16) -> Pose {
        let angle = self.half_angle * (2. * f64::from(i.min(STEPS)) - f64::from(STEPS)) / f64::from(STEPS);
        let (sin, cos) = angle.sin_cos();
        let r = self.g.pitch_radius();
        Pose {
            angle,
            travel_mm: r * angle,
            sin,
            cos,
            datum: r + self.g.profile_shift * self.g.module,
            pitch: PI * self.g.module,
            slope: self.g.pressure_angle.tan(),
            depth: 1.25 * self.g.module,
        }
    }
    pub fn frame(&self, i: u16) -> Vec<Cell> {
        let i = i.min(STEPS);
        let pose = self.pose(i);
        self.first
            .iter()
            .enumerate()
            .map(|(idx, &first)| {
                let (x, y) = self.point(idx % WIDTH, idx / WIDTH);
                if pose.inside(x, y) {
                    Cell::Tool
                } else if first == AIR {
                    Cell::Air
                } else if first <= i {
                    Cell::Removed
                } else {
                    Cell::Metal
                }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> GearGeometry {
        GearGeometry { teeth: 20, module: 2., pressure_angle: 20_f64.to_radians(), profile_shift: 0., helix: 0. }
    }
    #[test]
    fn stock_survives_below_root_and_sweep_is_symmetric() {
        let c = Cut::simulate(sample()).unwrap();
        assert_eq!(c.first[131 * WIDTH + 100], STOCK);
        assert!(c.first[129 * WIDTH + 100] <= STEPS);
        assert_eq!(c.first[100], AIR);
        for row in c.first.chunks_exact(WIDTH) {
            for (a, b) in row.iter().zip(row.iter().rev()) {
                assert_eq!(*a <= STEPS, *b <= STEPS);
            }
        }
    }
    #[test]
    fn shift_changes_depth_not_travel() {
        let g = sample();
        let a = Cut::simulate(g).unwrap().pose(STEPS / 2);
        let b = Cut::simulate(GearGeometry { profile_shift: 0.5, ..g }).unwrap();
        assert!(a.inside(0., g.root_radius() + 0.2));
        assert!(!b.pose(STEPS / 2).inside(0., g.root_radius() + 0.2));
        let p = b.pose(STEPS);
        assert_eq!(p.travel_mm, p.angle * g.pitch_radius());
        assert!(Cut::simulate(GearGeometry { helix: 0.1, ..g }).is_err());
    }
}
