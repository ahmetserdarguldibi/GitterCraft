//! Simply supported solid shaft, superposed Euler-Bernoulli point loads.
//! mm, N, N mm, MPa. Constant user-specified torque between supports.
use crate::{Analysis, shafts::direction_on_driven};
use gear_core::{DesignSpec, Mechanism, Motion, Relation, ShaftId};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct Load {
    pub z: f64,
    pub transverse: [f64; 2],
}

pub struct Sample {
    pub z: f64,
    pub deflection: [f64; 2],
    pub moment: [f64; 2],
    pub twist_rad: f64,
}

pub struct Response {
    pub reactions: [[f64; 2]; 2],
    pub samples: Vec<Sample>,
    pub bending_mpa: f64,
    pub shear_mpa: f64,
}

pub fn norm([x, y]: [f64; 2]) -> f64 {
    x.hypot(y)
}

/// Only symmetric external pairs without a net axial force. Gear locations
/// and bearing span follow the same local axis as the primary sizing model.
pub fn loads(m: &Mechanism, spec: &DesignSpec, motion: &Motion, a: &Analysis, id: ShaftId) -> Option<Vec<Load>> {
    let span = a.shafts.get(&id)?.span;
    let levels = m.layer_positions();
    let mut last = f64::NEG_INFINITY;
    let mut gap = 5_f64;
    for g in m.gears.iter().filter(|g| g.shaft == id) {
        let half = g.length() / 2.;
        last = last.max(*levels.get(&g.layer)? + half);
        gap = gap.max(half);
    }
    let first = last + gap - span;
    let mut forces = vec![];
    for &(mesh, f) in &a.meshes {
        let p = m.gear(mesh.driver)?;
        let q = m.gear(mesh.driven)?;
        let (g, sign) = if p.shaft == id {
            (p, -1.)
        } else if q.shaft == id {
            (q, 1.)
        } else {
            continue;
        };
        if m.mesh_relation(mesh) != Some(Relation::External) || f.axial != 0. {
            return None;
        }
        let unit = direction_on_driven(m, motion, p, q)?;
        let size = sign * spec.load.factor() * f.tangential.hypot(f.radial);
        forces.push(Load { z: *levels.get(&g.layer)? - first, transverse: unit.map(|v| v * size) });
    }
    (!forces.is_empty()).then_some(forces)
}

pub fn solve(span: f64, diameter: f64, elastic: f64, poisson: f64, torque: f64, loads: &[Load]) -> Option<Response> {
    if ![span, diameter, elastic].iter().all(|n| n.is_finite() && *n > 0.)
        || !(0.0..0.5).contains(&poisson)
        || !torque.is_finite()
        || loads.iter().any(|p| !(0.0..=span).contains(&p.z) || !p.transverse.iter().all(|n| n.is_finite()))
    {
        return None;
    }
    let i = PI * diameter.powi(4) / 64.;
    let shear_modulus = elastic / (2. * (1. + poisson));
    let ei = elastic * i;
    let gj = 2. * i * shear_modulus;
    if ![ei, gj].iter().all(|v| v.is_finite() && *v > 0.) {
        return None;
    }
    let mut reactions = [[0.; 2]; 2];
    for load in loads {
        for (k, &v) in load.transverse.iter().enumerate() {
            reactions[0][k] -= v * (1. - load.z / span);
            reactions[1][k] -= v * (load.z / span);
        }
    }
    if !reactions.iter().flatten().all(|v| v.is_finite()) {
        return None;
    }
    // Include all point loads: on a linear moment segment the norm is convex.
    let mut locations: Vec<_> = (0..=128).map(|n| span * (n as f64 / 128.)).chain(loads.iter().map(|p| p.z)).collect();
    locations.sort_by(f64::total_cmp);
    locations.dedup();
    let mut peak = 0_f64;
    let mut samples = Vec::with_capacity(locations.len());
    for z in locations {
        let mut deflection = [0.; 2];
        let mut moment = [0.; 2];
        for load in loads {
            let a = load.z;
            let b = span - a;
            let (dist, opposite) = if z <= a { (z, b) } else { (span - z, a) };
            let m = dist * opposite / span;
            let y = m * (span * span - dist * dist - opposite * opposite) / (6. * ei);
            for (k, &v) in load.transverse.iter().enumerate() {
                deflection[k] += v * y;
                moment[k] += v * m;
            }
        }
        let twist_rad = torque * z / gj;
        if ![norm(moment), norm(deflection), twist_rad].iter().all(|v| v.is_finite()) {
            return None;
        }
        peak = peak.max(norm(moment));
        samples.push(Sample { z, deflection, moment, twist_rad });
    }
    let bending_mpa = 32. * peak / (PI * diameter.powi(3));
    let shear_mpa = 16. * torque.abs() / (PI * diameter.powi(3));
    (bending_mpa.is_finite() && shear_mpa.is_finite()).then_some(Response { reactions, samples, bending_mpa, shear_mpa })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn beam_center_load_and_torsion() {
        let r = solve(100., 20., 200000., 0.25, 12000., &[Load { z: 50., transverse: [300., -400.] }]).unwrap();
        assert_eq!(r.reactions, [[-150., 200.]; 2]);
        let i = PI * 20_f64.powi(4) / 64.;
        let mid = &r.samples[64];
        assert!((norm(mid.deflection) - 500. * 100_f64.powi(3) / (48. * 200000. * i)).abs() < 1e-12);
        assert_eq!(norm(mid.moment), 12500.);
        let end = r.samples.last().unwrap();
        assert_eq!(norm(end.deflection), 0.);
        assert!((end.twist_rad - 12000. * 100. / (80000. * 2. * i)).abs() < 1e-12);
    }
    #[test]
    fn beam_off_grid_force_and_invalid_load() {
        let mut f = Load { z: 33., transverse: [-100., 0.] };
        let r = solve(100., 20., 200000., 0.3, 0., &[f]).unwrap();
        assert!(r.samples.iter().any(|s| s.z == 33. && (norm(s.moment) - 2211.).abs() < 1e-9));
        f.z = 101.;
        assert!(solve(100., 20., 200000., 0.3, 0., &[f]).is_none());
    }
}
