//! Sizes of the body that carries the teeth: bore, web, hub and holes.
//!
//! The user's wishes are stored in [`BodySizes`]. Whether they fit depends on
//! the teeth and the shaft, which may change later, so [`Gear::body`] works out
//! the real shape each time.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::{EditError, Gear, GearId, GearKind, Mechanism, Relation};

/// Thinnest wall in mm that is left between two surfaces.
pub const MIN_WALL: f64 = 0.5;
pub const MAX_HOLES: u32 = 24;

/// What the user chose, in mm; `None` leaves the choice to the program.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BodySizes {
    /// Diameter of the bore; otherwise that of the shaft.
    pub bore: Option<f64>,
    /// Material under the teeth, measured along the radius.
    pub rim: Option<f64>,
    /// Thickness of the disc between rim and hub; otherwise the full width.
    pub web: Option<f64>,
    pub hub: Option<Hub>,
    pub holes: Option<Holes>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Hub {
    pub diameter: f64,
    /// Whole length along the shaft; the hub is centred on the gear.
    pub length: f64,
}

/// Evenly spaced holes through the web.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Holes {
    pub count: u32,
    pub diameter: f64,
}

/// Which size does not fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum BodyIssue {
    #[error("delik mile ya da dişlinin gövdesine uymuyor")]
    Bore,
    #[error("gövde kalınlığı ya da çember kalınlığı dişliye sığmıyor")]
    Web,
    #[error("göbek ölçüleri sığmıyor")]
    Hub,
    #[error("hafifletme delikleri gövdeye sığmıyor")]
    Holes,
}

/// Shape of a body that is more than a plain disc. Radii and lengths in mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Disc {
    pub recess: Option<Recess>,
    pub hub: Option<HubShape>,
    pub holes: Option<HoleRing>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Recess {
    /// Inner radius of the rim.
    pub radius: f64,
    /// Half thickness of the web.
    pub half: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HubShape {
    pub radius: f64,
    /// Half length.
    pub half: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoleRing {
    pub count: u32,
    pub radius: f64,
    /// Distance of the holes from the axis.
    pub orbit: f64,
    /// Largest radius of the flat face that holds them.
    pub outer: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    /// Radius of the bore.
    pub bore: f64,
    /// `None` for a plain disc and for kinds that cannot have more.
    pub disc: Option<Disc>,
}

impl BodySizes {
    pub fn is_plain(&self) -> bool {
        *self == Self::default()
    }

    /// All numbers are usable at all; whether they fit is another question.
    pub fn is_valid(&self) -> bool {
        let size = |v: f64| v.is_finite() && v > 0.0 && v <= 10_000.0;
        [self.bore, self.rim, self.web]
            .into_iter()
            .flatten()
            .chain(self.hub.iter().flat_map(|h| [h.diameter, h.length]))
            .chain(self.holes.iter().map(|h| h.diameter))
            .all(size)
            && self.holes.is_none_or(|h| (2..=MAX_HOLES).contains(&h.count))
    }
}

/// Largest radius of `count` holes between two circles.
pub fn largest_hole(inner: f64, outer: f64, count: u32) -> f64 {
    let orbit = (inner + outer) / 2.0;
    let across = (outer - inner) / 2.0 - MIN_WALL;
    let around = orbit * (PI / f64::from(count.max(2))).sin() - MIN_WALL / 2.0;
    across.min(around)
}

impl Gear {
    /// The kind is a disc on a shaft and can have a web, a hub and holes.
    pub fn has_disc(&self) -> bool {
        matches!(
            self.kind,
            GearKind::Cylindrical
                | GearKind::Herringbone
                | GearKind::WormWheel
                | GearKind::FlatPulley
                | GearKind::VPulley(_)
                | GearKind::TimingPulley
                | GearKind::Sprocket
        )
    }

    /// Material between the teeth and the outside of a ring, the back of a rack
    /// or the recess of a disc.
    pub fn rim(&self) -> f64 {
        let module = self.geometry.module;
        self.sizes.rim.unwrap_or(match self.kind {
            GearKind::Ring | GearKind::PlanetSet { .. } => 2.5 * module,
            GearKind::Rack => 2.75 * module,
            _ => (0.12 * self.body_radius()).max(2.0 * MIN_WALL),
        })
    }

    /// Lowest and highest flat face, measured from the middle.
    pub fn faces(&self) -> [f64; 2] {
        let half = self.face_width / 2.0;
        match self.kind {
            GearKind::VPulley(section) => {
                let end = half + 0.15 * section.height();
                [-end, end]
            }
            GearKind::TimingPulley => {
                let half = 1.1 * half;
                // One side has a flange.
                [-half - 0.2 * PI * self.geometry.module, half]
            }
            _ => [-half, half],
        }
    }

    /// Length along the shaft, including the hub.
    pub fn length(&self) -> f64 {
        let hub = self.sizes.hub.filter(|_| self.has_disc());
        hub.map_or(self.face_width, |h| h.length.max(self.face_width))
    }

    pub fn largest_bore(&self) -> f64 {
        let share = match self.kind {
            // The body gets narrower towards the apex.
            GearKind::BevelPinion { .. } | GearKind::BevelWheel { .. } => 0.55,
            _ => 0.8,
        };
        share * self.body_radius()
    }

    /// Body without any wishes of the user.
    fn plain_body(&self, shaft_radius: f64) -> Body {
        Body { bore: shaft_radius.min(0.8 * self.body_radius()), disc: None }
    }

    pub fn body(&self, shaft_radius: f64) -> Result<Body, BodyIssue> {
        let sizes = &self.sizes;
        let mut body = self.plain_body(shaft_radius);
        if self.kind == GearKind::Rack {
            return Ok(body);
        }
        if let Some(diameter) = sizes.bore {
            let bore = diameter / 2.0;
            if bore < shaft_radius - 1e-9 || bore > self.largest_bore() + 1e-9 {
                return Err(BodyIssue::Bore);
            }
            body.bore = bore;
        }
        if !self.has_disc() || (sizes.web.is_none() && sizes.hub.is_none() && sizes.holes.is_none()) {
            return Ok(body);
        }
        let [low, high] = self.faces();
        let inner = sizes.hub.map_or(body.bore, |h| h.diameter / 2.0);
        if inner < body.bore || (sizes.hub.is_some() && inner < body.bore + MIN_WALL - 1e-9) {
            return Err(BodyIssue::Hub);
        }
        let outer = match sizes.web {
            Some(_) => self.body_radius() - self.rim(),
            None => self.body_radius(),
        };
        if outer < inner + MIN_WALL - 1e-9 {
            return Err(if sizes.web.is_some() { BodyIssue::Web } else { BodyIssue::Hub });
        }
        let recess = match sizes.web {
            Some(web) if web / 2.0 > high.min(-low) - 1e-6 || self.rim() < MIN_WALL - 1e-9 => {
                return Err(BodyIssue::Web);
            }
            web => web.map(|web| Recess { radius: outer, half: web / 2.0 }),
        };
        let level = recess.map_or(high.max(-low), |r| r.half);
        let hub = match sizes.hub {
            Some(hub) if hub.length / 2.0 < level + 1e-6 => return Err(BodyIssue::Hub),
            hub => hub.map(|hub| HubShape { radius: inner, half: hub.length / 2.0 }),
        };
        let holes = match sizes.holes {
            Some(h) if h.diameter / 2.0 > largest_hole(inner, outer, h.count) + 1e-9 => {
                return Err(BodyIssue::Holes);
            }
            holes => holes.map(|h| HoleRing { count: h.count, radius: h.diameter / 2.0, orbit: (inner + outer) / 2.0, outer }),
        };
        body.disc = Some(Disc { recess, hub, holes });
        Ok(body)
    }
}

impl Mechanism {
    /// Longest hub that does not hit the disc of a ring or a planet carrier.
    pub fn longest_hub(&self, gear: &Gear) -> f64 {
        self.meshes
            .iter()
            .filter(|m| m.driver == gear.id && matches!(self.mesh_relation(**m), Some(Relation::Internal | Relation::Planetary)))
            .filter_map(|m| self.gear(m.driven))
            .map(|ring| ring.face_width)
            .fold(1000.0, f64::min)
    }

    /// Use the suggested bore until an unmounted gear has an explicit bore.
    pub fn bore_limit(&self, gear: &Gear) -> f64 {
        if gear.sizes.bore.is_some() && self.shaft(gear.shaft).is_some_and(|s| s.axis_only) { 0.0 } else { self.shaft_radius(gear.shaft) }
    }

    pub fn body_issue(&self, gear: &Gear) -> Option<BodyIssue> {
        match gear.body(self.bore_limit(gear)) {
            Err(issue) => Some(issue),
            Ok(Body { disc: Some(Disc { hub: Some(hub), .. }), .. }) if 2.0 * hub.half > self.longest_hub(gear) + 1e-9 => Some(BodyIssue::Hub),
            Ok(_) => None,
        }
    }

    /// The body to build; a plain one when the chosen sizes do not fit.
    pub fn body(&self, gear: &Gear) -> Body {
        let shaft = self.bore_limit(gear);
        match self.body_issue(gear) {
            None => gear.body(shaft).unwrap_or_else(|_| gear.plain_body(shaft)),
            Some(_) => gear.plain_body(shaft),
        }
    }
}

/// Changes the body of one gear; no other part is touched. Sizes that do not fit
/// are refused, unless the old ones did not fit either and are being repaired.
pub fn set_body(mechanism: &mut Mechanism, id: GearId, sizes: BodySizes) -> Result<(), EditError> {
    let before = mechanism.gear(id).ok_or(EditError::UnknownGear)?;
    if !sizes.is_valid() {
        return Err(EditError::InvalidGear);
    }
    let was_wrong = mechanism.body_issue(before).is_some();
    let after = Gear { sizes, ..before.clone() };
    if let Some(issue) = mechanism.body_issue(&after)
        && !was_wrong
    {
        return Err(EditError::Body(issue));
    }
    if let Some(gear) = mechanism.gear_mut(id) {
        *gear = after;
    }
    Ok(())
}
