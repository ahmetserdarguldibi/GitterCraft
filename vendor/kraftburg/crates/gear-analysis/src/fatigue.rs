//! Preliminary cumulative damage using user-supplied log-log S-N segments.
//! Only single-mesh cylindrical gears with one load cycle per turn.
use crate::power::DutyResult;
use gear_core::{Gear, GearKind, Mechanism};

pub struct Damage {
    pub root: f64,
    pub faces: [f64; 2],
    pub reversing: bool,
    pub flank: f64,
    pub hours: f64,
}

pub fn estimate(m: &Mechanism, gear: &Gear, results: &[DutyResult]) -> Result<Damage, &'static str> {
    let unsupported = "Tek kavramalı silindirik dişli gerekli.";
    let invalid = "Kaynaklı, geçerli S-N eğrileri ve tamamlanmış yük adımları gerekli.";
    let range = "Gerilme S-N verisinin dışında. Ekstrapolasyon yapılmadı.";
    let grade = gear.grade.as_ref().ok_or(invalid)?;
    let data = grade.fatigue.as_ref().filter(|f| f.valid()).ok_or(invalid)?;
    if grade.source.trim().is_empty() || results.is_empty() || results.len() != m.duty.len() {
        return Err(invalid);
    }
    let mut meshes = m.meshes.iter().filter(|x| x.driver == gear.id || x.driven == gear.id);
    let mesh = meshes.next().ok_or(unsupported)?;
    if meshes.next().is_some()
        || [mesh.driver, mesh.driven]
            .iter()
            .any(|id| !m.gear(*id).is_some_and(|g| matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone | GearKind::Ring)))
    {
        return Err(unsupported);
    }

    let curve = |values: &[f64]| data.cycles.iter().copied().zip(values.iter().copied()).collect::<Vec<_>>();
    let mut roots = Vec::new();
    let mut surfaces = Vec::new();
    let mut seconds = 0.;
    for (r, step) in results.iter().zip(&m.duty) {
        let turns = *r.revolutions.get(&gear.shaft).ok_or(invalid)?;
        let s = r.analysis.gears.get(&gear.id).ok_or(invalid)?;
        seconds += r.seconds;
        roots.push((turns, s.bending_stress, step.reverse));
        surfaces.push((turns, s.contact_stress, step.reverse));
    }
    let root = crate::spectrum::damage(&curve(&data.bending_mpa), &roots).ok_or(range)?.iter().sum::<f64>();
    let faces = crate::spectrum::damage(&curve(&data.contact_mpa), &surfaces).ok_or(range)?;
    let flank = faces[0].max(faces[1]);
    let hours = seconds / 3600. / root.max(flank);
    if !hours.is_finite() || hours <= 0. {
        return Err(invalid);
    }
    Ok(Damage { root, flank, hours, faces, reversing: m.duty.iter().any(|s| s.reverse != m.duty[0].reverse) })
}
