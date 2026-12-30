//! Percentile control for nodal surfaces and beam networks.
//! Calibrate once over the actual stock before contouring any slab.
use super::{
    FieldEvaluator, Grid, Layer, MEMORY, Point, Trig, combine, evaluator, projected, truss, voxel,
};
use std::f32::consts::TAU;

impl Trig for f32 {
    fn constant(x: f64) -> Self {
        x as Self
    }
    fn sin(self) -> Self {
        crate::det::sin(self.into()) as Self
    }
    fn cos(self) -> Self {
        crate::det::cos(self.into()) as Self
    }
}

pub(super) fn validate(l: &Layer) -> Result<(), &'static str> {
    let studio = &l.design.studio;
    let [start, end] = [studio.density, studio.density_end];
    if start == 0. && end == 0. {
        return Ok(());
    }
    if !(0. < start
        && start < 100.
        && (0.0..100.).contains(&end)
        && matches!(l.family.as_str(), "tpms" | "truss"))
        || l.level != 0.
        || l.gradient != 0.
        || !l.blend.is_empty()
    {
        return Err(
            "Choose 0–100% material on a single built-in field with zero level and thickness gradient",
        );
    }
    Ok(())
}

type RegionField = (
    super::advanced::Region,
    Option<FieldEvaluator<f32>>,
    Option<super::porosity::Field>,
    f64,
);
struct ThresholdRamp {
    source: super::advanced::Ramp,
    range: [f64; 2],
    values: [f64; 3],
}
impl ThresholdRamp {
    fn sample(&self, q: Point, span: Point) -> f64 {
        let [min, max] = self.range;
        let t = ((self.source.coordinate(q, span) - min) / (max - min).max(1e-10)).clamp(0., 1.);
        let [a, m, b] = self.values;
        if t <= 0.5 {
            a + (m - a) * 2. * t
        } else {
            m + (b - m) * (2. * t - 1.)
        }
    }
}
pub(super) struct Calibration {
    field: Option<FieldEvaluator<f32>>,
    pub(super) limits: [f64; 2],
    gradients: Vec<ThresholdRamp>,
    regions: Vec<RegionField>,
    axis: usize,
    rotation: (f64, f64),
}
impl Calibration {
    fn site(&self, l: &Layer, q: Point, span: Point) -> Option<(Point, f64)> {
        let dims = projected(span, self.axis);
        let [u, v, h] = projected(q, self.axis);
        let f = h / dims[2];
        let f = if l.axis.starts_with('-') { 1. - f } else { f };
        let t = (100. * f - l.start) / (l.end - l.start);
        if !(0.0..=1.).contains(&t) {
            return None;
        }
        let (sn, cs) = self.rotation;
        let xyz = [u * cs - v * sn, u * sn + v * cs, h].map(|a| a / l.pitch);
        Some(if let Some(var) = &l.design.variation {
            (
                var.phases(xyz, l.pitch, dims),
                var.fraction([u, v, h], dims, t),
            )
        } else {
            (xyz, t)
        })
    }
    fn raw(&self, l: &Layer, p: Point) -> Option<f32> {
        let r = if let Some(custom) = &l.design.studio.field {
            let v = custom.value(p).0 as f32;
            if l.phase.is_empty() { v.abs() } else { v }
        } else if let Some(field) = self.field {
            let [x, y, z] = p.map(|s| s as f32 * TAU);
            let v = field(x, y, z);
            if l.phase.is_empty() { v.abs() } else { v }
        } else if l.pattern == "Beam graph" {
            super::catalog::graph_distance(&l.design.cage, p) as f32
        } else {
            super::lattice(&l.pattern, p[0], p[1], p[2]) as f32
        };
        r.is_finite().then_some(r)
    }
    pub(super) fn material(&self, l: &Layer, q: Point, span: Point, depth: f64) -> Option<f64> {
        let (point, t) = self.site(l, q, span)?;
        let [a, b] = self.limits;
        let threshold = if self.gradients.is_empty() {
            a + (b - a) * l.grade(t)
        } else {
            self.gradients
                .iter()
                .map(|r| r.sample(q, span))
                .sum::<f64>()
                / self.gradients.len() as f64
        };
        let delta = threshold - f64::from(self.raw(l, point)?);
        let score = if l.phase == "Positive" { -delta } else { delta };
        // Preserve inclusive rank membership at a contour node. Keep the
        // displacement well below one sample in the interpolated volume.
        let unit = if self.field.is_some() {
            l.pitch / f64::from(TAU)
        } else {
            l.pitch
        };
        let mut core = truss::union_at(
            l,
            point,
            if score == 0. {
                unit * 1e-6
            } else {
                unit * score
            },
            projected(span, self.axis),
            t,
        );
        for (region, field, pore, cut) in &self.regions {
            let value = region.raw(*field, pore.as_ref(), point, l.pitch, &l.phase);
            let signed = if field.is_some() && l.phase == "Positive" {
                value - cut
            } else {
                cut - value
            };
            let distance =
                signed * region.pitch / if field.is_some() { f64::from(TAU) } else { 1. };
            core = region.mix(core, distance, t);
        }
        Some(depth.min(if l.skin > 0. {
            core.max(l.skin - depth)
        } else {
            core
        }))
    }
}
pub(super) fn percentile(values: &mut [f32], percent: f64) -> Result<f64, &'static str> {
    if values.is_empty() {
        return Err("The density interval misses the stock. Refine sampling or widen the interval");
    }
    let rank = ((percent / 100. * values.len() as f64).ceil() as usize)
        .saturating_sub(1)
        .min(values.len() - 1);
    Ok(f64::from(
        *values.select_nth_unstable_by(rank, f32::total_cmp).1,
    ))
}
pub(super) fn calibrate(
    l: &Layer,
    grid: &Grid,
    low: Point,
    span: Point,
    stock: &voxel::Field<'_>,
    total: usize,
    budget: usize,
) -> Result<Calibration, &'static str> {
    let mut c = Calibration {
        field: if l.family == "tpms" {
            Some(evaluator(&l.pattern).ok_or("Unknown periodic field")?)
        } else {
            None
        },
        axis: match l.axis.as_str() {
            "X" | "-X" => 0,
            "Y" | "-Y" => 1,
            _ => 2,
        },
        rotation: crate::det::sin_cos(l.angle),
        limits: [0.; 2],
        gradients: vec![],
        regions: vec![],
    };
    if total > budget / size_of::<f32>() {
        return Err(MEMORY);
    }
    let mut values = Vec::new();
    values.try_reserve_exact(total).map_err(|_| MEMORY)?;
    let mut bounds = vec![[f64::INFINITY, f64::NEG_INFINITY]; l.design.studio.advanced.ramps.len()];
    for i in 0..total {
        let p = grid.point(i);
        if stock(p) >= 0.
            && let Some((xyz, _)) = c.site(l, combine(p, low, |x, y| x - y), span)
        {
            let q = combine(p, low, |x, y| x - y);
            for (r, [a, b]) in l.design.studio.advanced.ramps.iter().zip(&mut bounds) {
                let t = r.coordinate(q, span);
                *a = a.min(t);
                *b = b.max(t);
            }
            values.push(c.raw(l, xyz).ok_or("Non-finite sampled structure field")?);
        }
    }
    let quantile = |d| if l.phase == "Positive" { 100. - d } else { d };
    let first = percentile(&mut values, quantile(l.design.studio.density))?;
    let end = l.design.studio.density_end;
    c.limits = [
        first,
        if end == 0. {
            first
        } else {
            percentile(&mut values, quantile(end))?
        },
    ];
    let settings = &l.design.studio.advanced;
    for (ramp, range) in settings.ramps.iter().zip(bounds) {
        let [lo, hi] = ramp.density;
        let first = percentile(&mut values, quantile(lo))?;
        let last = percentile(&mut values, quantile(hi))?;
        let middle = if let Some(d) = ramp.middle {
            percentile(&mut values, quantile(d))?
        } else {
            (first + last) * 0.5
        };
        c.gradients.push(ThresholdRamp {
            source: *ramp,
            range,
            values: [first, middle, last],
        });
    }
    for region in &settings.regions {
        let field = evaluator::<f32>(&region.name);
        let pore = super::porosity::configured(&region.name, None);
        values.clear();
        for i in 0..total {
            let p = grid.point(i);
            if stock(p) >= 0.
                && let Some((point, _)) = c.site(l, combine(p, low, |x, y| x - y), span)
            {
                let raw = region.raw(field, pore.as_ref(), point, l.pitch, &l.phase) as f32;
                if !raw.is_finite() {
                    return Err("Invalid secondary field");
                }
                values.push(raw);
            }
        }
        let cut = percentile(
            &mut values,
            if field.is_some() {
                quantile(region.density)
            } else {
                region.density
            },
        )?;
        c.regions.push((region.clone(), field, pore, cut));
    }
    Ok(c)
}

#[cfg(test)]
mod tests {
    use super::super::tests::layer;
    use super::*;
    use cad_values::Vec3;

    #[test]
    fn voxel_material_regions_and_helical_thresholds() {
        let mut l = layer("tpms", "Gyroid");
        l.design.studio.density = 30.;
        let build = |l: &Layer| {
            voxel::generate_domain(Vec3::new(4., 4., 4.), l, Some(0.2), None)
                .unwrap()
                .1
        };
        let original = build(&l);
        let mut ramp = layer("tune", "Gradient axis");
        ramp.design.cage = vec![0, 2000, 6000];
        super::super::adjust(&mut l, &ramp).unwrap();
        ramp.pattern = "Helical gradient".into();
        ramp.angle = std::f64::consts::TAU;
        ramp.design.cage = vec![2, 1500, 4500, 6500];
        super::super::adjust(&mut l, &ramp).unwrap();
        let graded = build(&l);
        assert_ne!(original.grid().3, graded.grid().3);
        let mut m = layer("tune", "Material region");
        m.blend = "BCC".into();
        m.level = 35.;
        m.start = 25.;
        m.end = 75.;
        m.design.cage = vec![2];
        super::super::adjust(&mut l, &m).unwrap();
        let joined = build(&l);
        assert_ne!(graded.grid().3, joined.grid().3);
        m.design.cage = vec![4, 2500];
        m.blend = "S. Diamond".into();
        super::super::adjust(&mut l, &m).unwrap();
        assert_ne!(joined.grid().3, build(&l).grid().3);
    }

    #[test]
    fn voxel_material_volume_match_preserves_classification() {
        let mut l = layer("truss", "BCC");
        l.design.studio.density = 30.;
        let build =
            |l: &Layer| voxel::generate_domain(Vec3::new(4., 4., 4.), l, Some(0.2), None).unwrap();
        let (_, before, _) = build(&l);
        super::super::adjust(&mut l, &layer("tune", "Volume match")).unwrap();
        let (_, after, (vertices, triangles)) = build(&l);
        assert!(
            before
                .grid()
                .3
                .iter()
                .zip(after.grid().3)
                .all(|(&a, &b)| (a > 0.) == (b > 0.))
        );
        let volume = triangles
            .iter()
            .map(|face| {
                let [a, b, c] = face.map(|i| vertices[i as usize]);
                a.x * (b.y * c.z - b.z * c.y)
                    + a.y * (b.z * c.x - b.x * c.z)
                    + a.z * (b.x * c.y - b.y * c.x)
            })
            .sum::<f64>()
            .abs()
            / 6.;
        assert!((volume / 64. - 0.3).abs() < 0.0002, "{volume}");
    }

    #[test]
    fn voxel_material_thin_saddles_recover_the_whole_closed_grid() {
        let (stock, _) = voxel::Primitive::Block {
            low: [0.; 3].into(),
            size: [4.1, 4.3, 4.7].into(),
        }
        .evaluate(0.25, None)
        .unwrap();
        for name in ["S. Diamond Surface", "PMY"] {
            let mut l = layer("tpms", name);
            l.axis = "-Y".into();
            l.angle = 0.3;
            l.pitch = 3.23;
            l.thickness = 0.685;
            l.gradient = 35.;
            let (volume, (_, faces)) = stock
                .structure_at(&[l], 0.19, None, true)
                .unwrap_or_else(|err| panic!("{name}: {err}"));
            assert!(!faces.is_empty() && volume.grid().3.iter().any(|&v| v > 0.));
        }
    }

    #[test]
    fn voxel_material_open_and_minimal_surfaces() {
        let mut l = layer("tpms", "Gyroid");
        let (stock, _, _) =
            voxel::generate_domain(Vec3::new(4., 4., 4.), &l, Some(0.2), None).unwrap();
        super::super::adjust(&mut l, &layer("tune", "Zero surface")).unwrap();
        let (points, faces) = stock.level_surface(&l, Some(0.2), None).unwrap();
        assert!(!faces.is_empty());
        assert!(points.iter().all(|p| {
            [p.x, p.y, p.z]
                .into_iter()
                .all(|x| (-1e-6..=4.000001).contains(&x))
        }));
        let mut rbf = layer("tpms", "Gyroid");
        let mut radial = layer("tune", "RBF field");
        radial.pitch = 1.;
        radial.level = 0.18;
        super::super::adjust(&mut rbf, &radial).unwrap();
        let mut solid = rbf.clone();
        solid.phase = "Negative".into();
        let (closed, _) = stock.structure_at(&[solid], 0.15, None, true).unwrap();
        assert!(closed.sample([0.5; 3]) < 0. && closed.sample([3.5; 3]) > 0.);
        super::super::adjust(&mut rbf, &layer("tune", "Zero surface")).unwrap();
        let (nodes, triangles) = stock.level_surface(&rbf, Some(0.1), None).unwrap();
        assert!(!triangles.is_empty());
        // The independent one-dimensional seven-Gaussian root at level 0.18.
        for axis in 0..3 {
            let extent = nodes
                .iter()
                .map(|p| [p.x, p.y, p.z][axis])
                .fold(0., f64::max);
            assert!(
                (extent - 2.086_364_902_48).abs() < 0.005,
                "{axis}: {extent}"
            );
        }
        for name in ["Implicit surface", "Parametric surface"] {
            for kind in 0..3 {
                let mut base = layer("tpms", "Gyroid");
                base.thickness = 0.4;
                let mut tool = layer("tune", name);
                tool.pitch = 1.;
                tool.design.cage = vec![kind, 1, 1, 1, 24];
                super::super::adjust(&mut base, &tool).unwrap();
                let (_, (_, faces)) = stock
                    .structure_at(&[base], 0.2, None, true)
                    .unwrap_or_else(|err| panic!("{name} {kind}: {err}"));
                assert!(!faces.is_empty());
            }
        }
    }

    #[test]
    fn reference_ranks_for_all_tpms_fields() {
        // Owner's independent scalar evaluator, 17 x 11 x 10 asymmetric
        // sites. Columns are the sheet, phase A and phase B cutoffs at 30%.
        let fixtures: [(&str, [f64; 3]); 22] = [
            ("Gyroid", [0.4683286, -0.6647206, 0.56058866]),
            ("S. Primitive", [0.5533794, -1.0105917, 0.4535128]),
            ("S. Diamond Surface", [0.26683018, -0.3472497, 0.3427252]),
            ("S. Diamond", [0.38570458, -0.5204414, 0.4792437]),
            ("Neovius", [0.6940634, -1.4854423, 0.642959]),
            ("Lidinoid", [0.4393919, -0.27660388, 0.9634708]),
            ("IWP", [1.3038299, -1.8987269, 1.4482324]),
            ("FRD", [0.7912387, -0.6404434, 1.2567074]),
            ("PMY", [0.3818729, -0.48895168, 0.6470003]),
            ("Fischer Koch S", [0.3101051, -0.40156543, 0.40994197]),
            ("Fischer Koch Y", [0.27919638, -0.33403027, 0.38596874]),
            ("Split P", [0.4370227, -0.71607774, 0.42843366]),
            ("Tubular P", [0.5524202, -0.80676574, 0.7501388]),
            ("Tubular G", [0.47806606, -0.72971654, 0.5169302]),
            ("Schwarz CLP", [0.49389228, -0.63798654, 0.6293516]),
            ("Lonsdaleite", [0.44789535, -0.6868086, 0.05535224]),
            ("Octo", [1.5044234, -2.434548, 0.9291422]),
            ("Schwarz H", [0.6135357, -0.9542746, -0.16001996]),
            ("KP Minimal", [0.17725179, -0.3209674, 0.17954767]),
            ("Batwing (genus 25)", [0.08921314, -0.15072326, 0.15981823]),
            ("Manta (genus 19)", [0.1475307, -0.22571239, 0.2113119]),
            ("C(I₂−Y**) (PNS)", [0.7564843, -0.99060816, 0.9796612]),
        ];
        for (name, limits) in fixtures {
            let field = evaluator::<f32>(name).unwrap();
            let mut samples: Vec<_> = (0..1870)
                .map(|i| {
                    let [a, b, c] =
                        [i % 17, (i / 17) % 11, i / 187].map(|x| (x as f32 + 0.321) * 0.375);
                    field(a, b, c)
                })
                .collect();
            let a = percentile(&mut samples, 30.).unwrap();
            let b = percentile(&mut samples, 70.).unwrap();
            for v in &mut samples {
                *v = v.abs();
            }
            let sheet = percentile(&mut samples, 30.).unwrap();
            for (got, target) in [sheet, a, b].into_iter().zip(limits) {
                assert!((target - got).abs() < 0.00001, "{name} {target} {got}");
            }
        }
    }
    #[test]
    fn every_periodic_material_can_be_contoured_from_density() {
        for (name, _) in super::super::supported_fields::<f32>() {
            let mut l = layer("tpms", name);
            l.design.studio.density = 30.;
            let (stock, grid, (_, triangles)) =
                voxel::generate_domain(Vec3::new(4., 4., 4.), &l, Some(0.125), None)
                    .unwrap_or_else(|err| panic!("{name}: {err}"));
            assert!(!triangles.is_empty(), "{name}");
            let (origin, h, [nx, ny, _], data) = grid.grid();
            let (mut active, mut inside) = (0, 0);
            for (i, &value) in data.iter().enumerate() {
                let p = [i % nx, (i / nx) % ny, i / (nx * ny)];
                if stock.sample(std::array::from_fn(|j| origin[j] + p[j] as f64 * h[j])) >= 0. {
                    inside += 1;
                    active += usize::from(value > 0.);
                }
            }
            let fraction = active as f64 / inside as f64;
            assert!((fraction - 0.30).abs() < 0.01, "{name}: {fraction}");
        }
    }
    #[test]
    fn density_is_calibrated_inside_the_stock_in_all_three_phases() {
        let stock = voxel::Primitive::Ball {
            center: Vec3::new(3., 3., 3.),
            radius: 2.9,
        }
        .evaluate(0.2, None)
        .unwrap()
        .0;
        for phase in ["", "Negative", "Positive"] {
            let mut l = layer("tpms", "Gyroid");
            l.phase = phase.into();
            l.design.studio.density = 32.;
            let (grid, mesh) = stock.structure_at(&[l], 0.2, None, true).unwrap();
            assert!(!mesh.1.is_empty());
            let (origin, h, [nx, ny, _], data) = grid.grid();
            let (mut active, mut inside) = (0, 0);
            for (i, &value) in data.iter().enumerate() {
                let p = [i % nx, (i / nx) % ny, i / (nx * ny)];
                if stock.sample(std::array::from_fn(|j| origin[j] + p[j] as f64 * h[j])) >= 0. {
                    inside += 1;
                    active += usize::from(value > 0.);
                }
            }
            let fraction = active as f64 / inside as f64;
            assert!((fraction - 0.32).abs() < 0.003, "{phase}: {fraction}");
        }
    }
}
