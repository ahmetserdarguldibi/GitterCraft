//! Parts read from CAD files, and seating gears on their round faces.
//!
//! An imported part is only looked at, never calculated: it keeps its triangles and the
//! cylinders found on it. A gear put on one of these cylinders gets a shaft of its own in a
//! [`TrainFrame`], so that it stays on the axis whatever happens to the other gears.

use std::sync::Arc;

use base64::Engine;
use base64::engine::general_purpose::STANDARD;
use gear_geometry::{GearGeometry, Point, shift_sum_for_center_distance};
use serde::{Deserialize, Deserializer, Serialize, Serializer, de::Error};

use crate::build::free_shaft_name;
use crate::edit::{MAX_SHIFT, MIN_TEETH};
use crate::space::{V3, cross, dot, perpendicular, unit};
use crate::{DesignSpec, GearId, GearKind, InputSpec, Mechanism, MountedShaft, ShaftId, ShaftRole, TrainFrame, Turn};

/// No round face.
pub const FLAT: u16 = u16::MAX;
/// Axes closer than this, in mm, count as one.
const SAME_LINE: f64 = 1e-3;
const PARALLEL: f64 = 1e-6;
/// Free space between a gear and the face it sits beside, in mm.
const GAP: f64 = 1.0;

/// Triangles of a part; faces are counter-clockwise seen from outside.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<[u32; 3]>,
    /// Index into [`Imported::rounds`] for every face, or [`FLAT`].
    pub round: Vec<u16>,
}

impl Mesh {
    pub fn is_consistent(&self) -> bool {
        self.round.len() == self.faces.len()
            && self.vertices.iter().flatten().all(|v| v.is_finite())
            && self.faces.iter().flatten().all(|&i| (i as usize) < self.vertices.len())
    }

    /// Lowest and highest corner; `None` without vertices.
    pub fn bounds(&self) -> Option<[[f32; 3]; 2]> {
        let first = *self.vertices.first()?;
        Some(
            self.vertices
                .iter()
                .fold([first; 2], |[low, high], v| [std::array::from_fn(|i| low[i].min(v[i])), std::array::from_fn(|i| high[i].max(v[i]))]),
        )
    }
}

/// Numbers are stored as base64, which is a tenth of the size of a JSON list.
#[derive(Serialize, Deserialize)]
struct PackedMesh {
    vertices: String,
    faces: String,
    round: String,
}

impl Serialize for Mesh {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let pack = |bytes: Vec<u8>| STANDARD.encode(bytes);
        let bytes = |v: &[f32; 3]| v.map(f32::to_le_bytes).concat();
        PackedMesh {
            vertices: pack(self.vertices.iter().flat_map(bytes).collect()),
            faces: pack(self.faces.iter().flat_map(|f| f.map(u32::to_le_bytes).concat()).collect()),
            round: pack(self.round.iter().flat_map(|r| r.to_le_bytes()).collect()),
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Mesh {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let packed = PackedMesh::deserialize(deserializer)?;
        let unpack = |text: &str, size: usize| -> Result<Vec<u8>, D::Error> {
            let bytes = STANDARD.decode(text).map_err(D::Error::custom)?;
            if bytes.len().is_multiple_of(size) { Ok(bytes) } else { Err(D::Error::custom("incomplete mesh")) }
        };
        let word = |b: &[u8], i: usize| [b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]];
        let mesh = Self {
            vertices: unpack(&packed.vertices, 12)?.chunks_exact(12).map(|b| std::array::from_fn(|i| f32::from_le_bytes(word(b, i)))).collect(),
            faces: unpack(&packed.faces, 12)?.chunks_exact(12).map(|b| std::array::from_fn(|i| u32::from_le_bytes(word(b, i)))).collect(),
            round: unpack(&packed.round, 2)?.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect(),
        };
        if mesh.is_consistent() { Ok(mesh) } else { Err(D::Error::custom("inconsistent mesh")) }
    }
}

/// A cylinder found on a part: a pin that a gear can sit on, or a hole.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Round {
    /// Middle of the axis.
    pub center: V3,
    /// Unit vector.
    pub axis: V3,
    pub radius: f64,
    pub length: f64,
    pub hole: bool,
}

impl Round {
    fn is_valid(&self) -> bool {
        self.center.iter().all(|v| v.is_finite())
            && (dot(self.axis, self.axis) - 1.0).abs() < 1e-6
            && [self.radius, self.length].iter().all(|v| v.is_finite() && *v > 0.0)
    }

    /// Both cylinders have one axis.
    pub fn is_coaxial(&self, center: V3, axis: V3) -> bool {
        let away = std::array::from_fn(|i| center[i] - self.center[i]);
        let aside = cross(away, self.axis);
        let bend = cross(axis, self.axis);
        dot(bend, bend).sqrt() < PARALLEL && dot(aside, aside).sqrt() < SAME_LINE
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Imported {
    pub id: u32,
    pub name: String,
    /// Name of the file it came from.
    pub source: String,
    /// Parts with the same number are selected and moved together until they are separated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[u8; 3]>,
    #[serde(default)]
    pub hidden: bool,
    #[serde(default)]
    pub see_through: bool,
    /// How far it was moved from its place in the file.
    #[serde(default)]
    pub shift: V3,
    /// It turns together with this shaft.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turns_with: Option<ShaftId>,
    pub mesh: Arc<Mesh>,
    pub rounds: Arc<Vec<Round>>,
}

impl Imported {
    pub fn is_consistent(&self) -> bool {
        self.shift.iter().all(|v| v.is_finite())
            && self.rounds.iter().all(Round::is_valid)
            && self.mesh.is_consistent()
            && self.mesh.round.iter().all(|&r| r == FLAT || usize::from(r) < self.rounds.len())
    }

    /// A cylinder where it is now.
    pub fn round(&self, index: usize) -> Option<Round> {
        let mut round = *self.rounds.get(index)?;
        round.center = std::array::from_fn(|i| round.center[i] + self.shift[i]);
        Some(round)
    }

    /// Shafts of gears that were seated on this part.
    pub fn seated(&self, mechanism: &Mechanism) -> Vec<ShaftId> {
        mechanism
            .shafts
            .iter()
            .filter(|s| s.frame.is_some() && s.pinned)
            .filter(|s| {
                mechanism
                    .axis_line(s.id)
                    .is_some_and(|(center, axis)| (0..self.rounds.len()).filter_map(|i| self.round(i)).any(|r| r.is_coaxial(center, axis)))
            })
            .map(|s| s.id)
            .collect()
    }

    /// Lets go of a shaft that is gone or no longer lies on this part.
    pub fn release_missing(&mut self, mechanism: &Mechanism) {
        if let Some(shaft) = self.turns_with
            && !self.seated(mechanism).contains(&shaft)
        {
            self.turns_with = None;
        }
    }
}

/// A gear for a cylinder of an imported part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fitting {
    /// Spur, helical or herringbone.
    pub kind: GearKind,
    pub teeth: u32,
    pub module: f64,
    pub helix: f64,
    pub width: f64,
    /// Middle of the gear along the axis of the cylinder, from its middle.
    pub at: f64,
    /// A gear on a parallel axis that drives this one. It decides everything but the kind of
    /// shaft: size, place along the axis and number of teeth.
    pub mate: Option<GearId>,
}

#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum SeatError {
    #[error("bu ölçülerle dişli oluşmuyor")]
    InvalidSize,
    #[error("dişli Ø{0:.2} mm delik için küçük; diş sayısını ya da modülü artırın")]
    TooSmall(f64),
    #[error("dişli silindirin dışında kalıyor; konumunu değiştirin")]
    OffTheEnd,
    #[error("dişlinin eşi bu eksene paralel değil; başka bir eş seçin")]
    NotParallel,
    #[error("iki eksen arasındaki {0:.2} mm bu modülle tam sayıda dişe denk gelmiyor; eş dişlinin diş sayısını ya da modülünü değiştirin")]
    Distance(f64),
    #[error("bu eksende zaten dönen bir dişli var; eş seçmeden takın")]
    Driven,
}

impl Fitting {
    /// Sizes that fit the cylinder. `at` is where the user pointed, `side` tells from which
    /// end of the axis a hole is looked at.
    pub fn suggest(round: &Round, at: f64, side: f64) -> Self {
        let modules = crate::STANDARD_MODULES;
        let wanted = (round.radius / 5.0).max(1.0);
        let module = modules.into_iter().min_by(|a, b| (a - wanted).abs().total_cmp(&(b - wanted).abs())).unwrap_or(1.0);
        let width = if round.hole { 10.0 * module } else { (10.0 * module).min(round.length) };
        let mut new = Self { kind: GearKind::Cylindrical, teeth: 20, module, helix: 0.0, width, at: 0.0, mate: None };
        while new.teeth < 200 && 0.8 * new.loose().body_radius() < 1.2 * round.radius {
            new.teeth += 1;
        }
        new.at = if round.hole {
            new.beside(round, side)
        } else {
            let room = ((round.length - width) / 2.0).max(0.0);
            at.clamp(-room, room)
        };
        new
    }

    /// Place of the gear just outside a hole.
    pub fn beside(&self, round: &Round, side: f64) -> f64 {
        side.signum() * (round.length / 2.0 + GAP + self.width / 2.0)
    }

    fn loose(&self) -> crate::Gear {
        crate::Gear::loose(self.kind, self.geometry(), self.width)
    }

    fn geometry(&self) -> GearGeometry {
        GearGeometry { teeth: self.teeth, module: self.module, pressure_angle: 20_f64.to_radians(), profile_shift: 0.0, helix: self.helix }
    }
}

impl Mechanism {
    /// A point on the shaft's axis and its direction, in space. Only for shafts
    /// perpendicular to their drawing plane.
    pub fn axis_line(&self, id: ShaftId) -> Option<(V3, V3)> {
        let shaft = self.shaft(id)?;
        if !self.is_upright(id) || shaft.standalone.is_some() {
            return None;
        }
        let turn = self.shaft_turn(id);
        Some((turn.apply([shaft.position.x, shaft.position.y, 0.0]), turn.apply([0.0, 0.0, 1.0])))
    }

    /// Gears on axes parallel to the cylinder that a gear on it could run with.
    pub fn mates_for(&self, round: &Round) -> Vec<GearId> {
        self.gears
            .iter()
            .filter(|g| matches!(g.kind, GearKind::Cylindrical | GearKind::Herringbone))
            .filter(|g| self.frame(g.shaft).is_some())
            .filter(|g| {
                self.axis_line(g.shaft).is_some_and(|(center, axis)| {
                    let bend = cross(axis, round.axis);
                    dot(bend, bend).sqrt() < PARALLEL && !round.is_coaxial(center, axis)
                })
            })
            .map(|g| g.id)
            .collect()
    }
}

/// Turn whose Z axis is `axis`.
fn turn_to(axis: V3) -> Turn {
    let x = perpendicular(axis);
    Turn::from_axes([x, cross(axis, x), axis])
}

/// First motor without a shaft, or a new one like the first.
fn free_motor(mechanism: &Mechanism, spec: &mut DesignSpec) -> (usize, String) {
    let used = |i| mechanism.shafts.iter().any(|s| s.role == ShaftRole::Input(i));
    let index = (0..).find(|&i| !used(i)).unwrap_or_default();
    if index >= spec.inputs.len() {
        let like = spec.inputs.first().cloned();
        spec.inputs.push(InputSpec {
            name: format!("Motor {}", index + 1),
            position: None,
            ..like.unwrap_or_else(|| crate::build::empty_spec().inputs.remove(0))
        });
    }
    (index, spec.inputs[index].name.clone())
}

/// Puts a gear on a cylinder. A pin carries the gear itself; through a hole goes a new shaft.
/// Without a mate the gear gets a motor of its own.
pub fn seat(mechanism: &mut Mechanism, spec: &mut DesignSpec, round: &Round, fitting: &Fitting) -> Result<GearId, SeatError> {
    let mut m = mechanism.clone();
    let mut new_spec = spec.clone();
    let axis = unit(round.axis).ok_or(SeatError::InvalidSize)?;
    let mut fitting = *fitting;
    let mate = match fitting.mate {
        Some(id) if !m.mates_for(round).contains(&id) => return Err(SeatError::NotParallel),
        Some(id) => m.gear(id).cloned(),
        None => None,
    };

    // A gear may already sit on this axis.
    let shared = m
        .shafts
        .iter()
        .filter(|s| s.frame.is_some())
        .find(|s| m.axis_line(s.id).is_some_and(|(center, own)| round.is_coaxial(center, own)))
        .map(|s| s.id);
    if shared.is_some() && mate.is_some() {
        return Err(SeatError::Driven);
    }
    let next = ShaftId(m.shafts.iter().map(|s| s.id.0 + 1).max().unwrap_or(0));
    let parallel = |f: &TrainFrame| {
        let bend = cross(f.turn.apply([0.0, 0.0, 1.0]), axis);
        dot(bend, bend).sqrt() < PARALLEL
    };
    let frame = mate
        .as_ref()
        .and_then(|g| m.frame(g.shaft))
        .or_else(|| shared.and_then(|id| m.frame(id)))
        .or_else(|| m.shafts.iter().filter_map(|s| s.frame).find(parallel))
        .unwrap_or_else(|| TrainFrame { anchor: next, turn: turn_to(axis) });
    let middle = frame.turn.undo(round.center);
    let position = Point::new(middle[0], middle[1]);
    // The frame may look along the axis from the other end.
    let along = frame.turn.undo(axis)[2].signum();

    let layers = m.layer_positions();
    let fresh = layers.keys().next_back().map_or(0, |l| l + 1);
    let mut geometry = fitting.geometry();
    let mut layer = fresh;
    if let Some(mate) = &mate {
        let from = m.gear_position(mate.id).unwrap_or_default();
        let distance = from.distance(position);
        geometry = matching(&mate.geometry, distance).ok_or(SeatError::Distance(distance))?;
        fitting.kind = mate.kind;
        fitting.width = mate.face_width;
        fitting.at = along * (layers[&mate.layer] - middle[2]);
        layer = mate.layer;
    }
    if geometry.teeth < MIN_TEETH
        || !crate::kind::is_valid(fitting.kind, &geometry)
        || !(fitting.width.is_finite() && fitting.width > 0.0 && fitting.at.is_finite())
    {
        return Err(SeatError::InvalidSize);
    }
    if !round.hole && fitting.at.abs() > round.length / 2.0 + 1e-6 {
        return Err(SeatError::OffTheEnd);
    }

    let z = middle[2] + along * fitting.at;
    let shaft = match shared {
        Some(id) => id,
        None => {
            let (role, name) = if mate.is_some() {
                (ShaftRole::Intermediate, free_shaft_name(&m))
            } else {
                let (index, name) = free_motor(&m, &mut new_spec);
                (ShaftRole::Input(index), name)
            };
            let id = m.add_shaft(name, role, position, true);
            debug_assert_eq!(id, next);
            if let Some(s) = m.shaft_mut(id) {
                s.frame = Some(frame);
                s.diameter = Some(2.0 * round.radius);
                s.diameter_fixed = true;
                s.axis_only = !round.hole;
            }
            id
        }
    };
    let radius = m.shaft_radius(shaft);
    if round.hole
        && let Some(s) = m.shaft_mut(shaft)
        && !s.axis_only
    {
        // Through the hole and a little past the gear.
        let gear = [z - fitting.width / 2.0 - 2.0 * GAP, z + fitting.width / 2.0 + 2.0 * GAP];
        let mut span = [middle[2] - round.length / 2.0, middle[2] + round.length / 2.0];
        if let Some(old) = s.mounted {
            span[0] = span[0].min(old.center[2] - old.length / 2.0);
            span[1] = span[1].max(old.center[2] + old.length / 2.0);
        }
        let (low, high) = (span[0].min(gear[0]), span[1].max(gear[1]));
        s.mounted = Some(MountedShaft { center: [position.x, position.y, (low + high) / 2.0], axis: [0.0, 0.0, 1.0], length: high - low });
    }
    let id = m.add_element(shaft, fitting.kind, geometry, fitting.width, layer);
    if let Some(gear) = m.gear_mut(id) {
        gear.axial_center = Some(z);
        if gear.largest_bore() < radius - 1e-9 {
            return Err(SeatError::TooSmall(2.0 * radius));
        }
    }
    if let Some(mate) = &mate {
        m.add_mesh(mate.id, id);
    }
    *mechanism = m;
    *spec = new_spec;
    Ok(id)
}

/// Geometry that runs with `mate` at a fixed distance: the number of teeth that needs the
/// least profile shift.
fn matching(mate: &GearGeometry, distance: f64) -> Option<GearGeometry> {
    let ideal = 2.0 * distance / mate.transverse_module() - f64::from(mate.teeth);
    if !ideal.is_finite() || ideal < f64::from(MIN_TEETH) - 1.0 {
        return None;
    }
    let middle = ideal.round() as u32;
    (middle.saturating_sub(2)..=middle + 2)
        .filter(|&teeth| teeth >= MIN_TEETH)
        .filter_map(|teeth| {
            let own = GearGeometry { teeth, profile_shift: 0.0, helix: 0.0 - mate.helix, ..*mate };
            let shift = shift_sum_for_center_distance(mate, &own, distance)? - mate.profile_shift;
            // Rounding noise is not worth showing.
            let shift = if shift.abs() < 1e-9 { 0.0 } else { shift };
            (shift.abs() <= MAX_SHIFT).then_some(GearGeometry { profile_shift: shift, ..own })
        })
        .min_by(|a, b| a.profile_shift.abs().total_cmp(&b.profile_shift.abs()))
}
