//! Project files (JSON).

use serde::{Deserialize, Serialize};

use crate::{DesignSpec, Imported, Mechanism, kind::is_valid};

pub const FILE_VERSION: u32 = 2;
/// Written while a file has nothing that older programs would lose.
const PLAIN_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Project {
    pub version: u32,
    pub spec: DesignSpec,
    pub mechanism: Mechanism,
    /// Parts from CAD files, since version 2.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub imports: Vec<Imported>,
}

#[derive(Debug, thiserror::Error)]
pub enum ProjectError {
    #[error("dosya okunamadı: {0}")]
    Format(#[from] serde_json::Error),
    #[error("dosya daha yeni bir Kraftburg sürümüyle kaydedilmiş")]
    NewerVersion,
    #[error("dosyadaki dişli verileri tutarsız")]
    Inconsistent,
}

impl Project {
    pub fn new(spec: DesignSpec, mechanism: Mechanism) -> Self {
        Self { version: PLAIN_VERSION, spec, mechanism, imports: Vec::new() }
    }

    pub fn with_imports(mut self, imports: Vec<Imported>) -> Self {
        self.version = if imports.is_empty() { PLAIN_VERSION } else { FILE_VERSION };
        self.imports = imports;
        self
    }

    pub fn to_json(&self) -> Result<String, ProjectError> {
        Ok(serde_json::to_string_pretty(self)?)
    }

    pub fn from_json(text: &str) -> Result<Self, ProjectError> {
        let project: Self = serde_json::from_str(text)?;
        if project.version > FILE_VERSION {
            return Err(ProjectError::NewerVersion);
        }
        if !project.is_consistent() {
            return Err(ProjectError::Inconsistent);
        }
        Ok(project)
    }

    fn is_consistent(&self) -> bool {
        let m = &self.mechanism;
        let unique = |mut ids: Vec<u32>| {
            let count = ids.len();
            ids.sort_unstable();
            ids.dedup();
            ids.len() == count
        };
        unique(self.imports.iter().map(|p| p.id).collect())
            && self.imports.iter().all(Imported::is_consistent)
            && unique(m.shafts.iter().map(|s| s.id.0).collect())
            && unique(m.gears.iter().map(|g| g.id.0).collect())
            && m.shafts.iter().all(|s| s.position.x.is_finite() && s.position.y.is_finite())
            && m.gears.iter().all(|g| {
                is_valid(g.kind, &g.geometry)
                    && g.face_width > 0.0
                    && g.grade.as_ref().is_none_or(|grade| grade.data.is_valid() && grade.fatigue.as_ref().is_none_or(|f| f.aligned()))
                    && g.rating.as_ref().is_none_or(|r| {
                        r.iso.iter().chain(&r.agma).chain(&r.limits_mpa).chain(&r.wear).chain([&r.test_limit_n]).all(|v| v.is_finite() && *v >= 0.)
                    })
                    && g.axial_center.is_none_or(f64::is_finite)
                    && g.manufacturing.is_none_or(|v| v.valid())
                    && (g.sizes.is_valid()
                        || (g.sizes.bore == Some(0.0)
                            && m.shaft(g.shaft).is_some_and(|s| s.axis_only)
                            && crate::BodySizes { bore: None, ..g.sizes }.is_valid()))
                    && g.tilt.abs() <= std::f64::consts::FRAC_PI_2
                    && m.shaft(g.shaft).is_some()
            })
            && m.meshes.iter().all(|e| e.driver != e.driven && m.gear(e.driver).is_some() && m.gear(e.driven).is_some())
            && m.shafts.iter().all(|s| {
                s.standalone.is_none_or(|p| {
                    p.length.is_finite()
                        && p.length > 0.0
                        && p.z.is_finite()
                        && (crate::space::dot(p.axis, p.axis) - 1.0).abs() < 1e-6
                        && s.diameter.is_some()
                        && !m.gears.iter().any(|g| g.shaft == s.id)
                }) && s.diameter.is_none_or(|d| d.is_finite() && d > 0.0)
                    && s.ramps.iter().all(|r| {
                        r.inertia > 0.
                            && r.seconds > 0.
                            && r.resistance_nm >= 0.
                            && r.repeats > 0
                            && [r.start_rpm, r.end_rpm, r.inertia, r.seconds, r.resistance_nm].iter().all(|v| v.is_finite())
                    })
                    && s.output_weight.is_finite()
                    && s.output_weight >= 0.0
                    && s.stage_efficiency > 0.0
                    && s.stage_efficiency <= 1.0
            })
            && m.turn.is_valid()
            && m.layer_shift.is_finite()
            && m.mounts_fit()
            && m.shafts.iter().all(|s| {
                (!s.axis_only || (s.mounted.is_none() && s.standalone.is_none()))
                    && s.face_mate.is_none_or(|(id, _, offset)| {
                        s.mounted.is_some() && offset.is_finite() && offset >= 0. && m.gear(id).is_some_and(|g| g.shaft == s.id)
                    })
                    && s.mounted.is_none_or(|p| {
                        s.standalone.is_none()
                            && s.diameter.is_some()
                            && p.center.iter().all(|x| x.is_finite())
                            && p.length.is_finite()
                            && p.length > 0.
                            && (crate::space::dot(p.axis, p.axis) - 1.).abs() < 1e-6
                    })
            })
            && m.duty.iter().all(|step| step.valid())
            && self.spec.material.data().is_valid()
            && self.spec.inputs.iter().all(|i| i.rpm.is_finite() && i.rpm > 0.0)
            && self.spec.outputs.iter().all(|o| o.rpm.is_finite() && o.rpm > 0.0 && o.input < self.spec.inputs.len())
    }
}
