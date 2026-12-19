//! Timing pulleys and timing belts: trapezoidal teeth of exact arcs and straight flanks.
//!
//! A belt's pitch `p` is measured along its backing's midline, which keeps its length when the
//! belt bends: a belt of `z` teeth is `z·p` long, and laid out as a ring its midline is the pitch
//! circle, radius `z·p/(2π)`. Its teeth point inwards from the root circle (half the thickness
//! inside the midline) by the tooth height. Each tooth spans half a pitch at its root, with
//! straight flanks at the flank angle (measured at the root against the inward radial line), and
//! a tip arc around the centre.
//!
//! A pulley's grooves take the belt's teeth wrapped around it. On a pulley of `z` teeth the pitch
//! circle is the belt's midline: the land (the pulley's tooth between two grooves) lies half the
//! belt thickness and the clearance inside it, and the groove floor the tooth height further in.
//! Along the pitch circle a groove is half a pitch wide at the land and narrower by the flanks at
//! the floor, and the clearance widens it by that much on each side. The straight belt gives the
//! widest groove floor any belt of these inputs needs.
//!
//! Both are drawn tooth by tooth around the centre like the involute gears: the land of a pulley,
//! and a tooth of a belt, point along the axis.

use super::{GearOutline, GearRefusal, GearSizes, MAX_LENGTH, Pt, Seg, pattern};
use crate::det::DetMath;

/// The fewest teeth a pulley or belt takes.
pub const MIN_TIMING_TEETH: u32 = 8;
/// The most teeth a pulley or belt takes.
pub const MAX_TIMING_TEETH: u32 = 500;
/// Narrowest tooth tip and groove (mm, radians for angles).
const SMALLEST: f64 = 1e-6;

/// The inputs of a timing pulley.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pulley {
    /// The number of teeth (grooves).
    pub teeth: u32,
    /// The belt's pitch (mm).
    pub pitch: f64,
    /// The belt's thickness: its backing, from the tooth roots to its back (mm).
    pub belt_thickness: f64,
    /// The belt's tooth height (mm).
    pub tooth_height: f64,
    /// The flank angle (radians), at least 0 and below 90°.
    pub flank_angle: f64,
    /// How much deeper and wider each groove is than the belt tooth (mm), zero or more.
    pub clearance: f64,
}

/// The inputs of a timing belt laid out as a ring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Belt {
    /// The number of teeth.
    pub teeth: u32,
    /// The pitch (mm), along the backing's midline.
    pub pitch: f64,
    /// The thickness of the backing (mm).
    pub thickness: f64,
    /// The tooth height (mm).
    pub tooth_height: f64,
    /// The flank angle (radians), at least 0 and below 90°.
    pub flank_angle: f64,
}

/// Refuse a number of teeth, a length or an angle out of range.
fn check(teeth: u32, lengths: &[(&'static str, f64)], flank_angle: f64) -> Result<(), GearRefusal> {
    if !lengths
        .iter()
        .map(|l| l.1)
        .chain([flank_angle])
        .all(f64::is_finite)
    {
        return Err(GearRefusal::NotFinite);
    }
    if !(MIN_TIMING_TEETH..=MAX_TIMING_TEETH).contains(&teeth) {
        return Err(GearRefusal::Teeth {
            least: MIN_TIMING_TEETH,
            most: MAX_TIMING_TEETH,
        });
    }
    for (name, value) in lengths {
        if !(*value > 0.0 && *value <= MAX_LENGTH) {
            return Err(GearRefusal::NotPositive(name));
        }
    }
    if !(flank_angle >= 0.0 && flank_angle < std::f64::consts::FRAC_PI_2) {
        return Err(GearRefusal::FlankAngle);
    }
    Ok(())
}

/// The curves of a trapezoidal tooth over the half tooth's points `b` (on the far circle, at the
/// tooth's root) and `a` (on the near circle, at its tip), with the given roles for the far arcs,
/// the flanks and the near arc.
fn segs<'a>(far: [&'a str; 2], near: &'a str) -> [(&'a str, Seg); 5] {
    use Pt::{Centre, L, PrevX, R, X};
    let (b, a) = (0, 1);
    [
        (far[0], Seg::Arc(Centre, L(b), X)),
        ("flank_l", Seg::Line(L(b), L(a))),
        (near, Seg::Arc(Centre, R(a), L(a))),
        ("flank_r", Seg::Line(R(b), R(a))),
        (far[1], Seg::Arc(Centre, PrevX, R(b))),
    ]
}

/// A point `radius` from the centre, `angle` to the left of +Y.
fn polar_left(radius: f64, angle: f64) -> [f64; 2] {
    let (s, c) = angle.det_sin_cos();
    [-radius * s, radius * c]
}

/// The circles of a pulley (radii, mm) and its corners' angles (radians from the land's middle).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PulleyShape {
    /// The pitch circle: the belt's midline.
    pub pitch: f64,
    /// The land (the outside of the pulley).
    pub land: f64,
    /// The groove floor.
    pub floor: f64,
    /// Where the land meets a flank.
    pub land_angle: f64,
    /// Where the groove floor meets a flank.
    pub floor_angle: f64,
}

impl Pulley {
    /// The pulley's circles and corners, refusing inputs that leave no pulley.
    pub fn shape(&self) -> Result<PulleyShape, GearRefusal> {
        check(
            self.teeth,
            &[
                ("pitch", self.pitch),
                ("belt thickness", self.belt_thickness),
                ("tooth height", self.tooth_height),
            ],
            self.flank_angle,
        )?;
        if !self.clearance.is_finite() {
            return Err(GearRefusal::NotFinite);
        }
        let quarter = self.pitch / 4.0;
        if quarter - self.tooth_height * self.flank_angle.det_tan() <= SMALLEST {
            return Err(GearRefusal::NoBeltTip);
        }
        if !(self.clearance >= 0.0 && self.clearance < quarter - SMALLEST) {
            return Err(GearRefusal::Clearance);
        }
        let z = f64::from(self.teeth);
        let pitch = z * self.pitch / (2.0 * std::f64::consts::PI);
        let land = pitch - self.belt_thickness / 2.0 - self.clearance;
        let floor = land - self.tooth_height;
        if floor <= SMALLEST {
            return Err(GearRefusal::ReachesCentre);
        }
        let middle = std::f64::consts::PI / z;
        let half_land = quarter + self.clearance;
        let half_floor = quarter - self.tooth_height * self.flank_angle.det_tan() + self.clearance;
        Ok(PulleyShape {
            pitch,
            land,
            floor,
            land_angle: middle - half_land / pitch,
            floor_angle: middle - half_floor / pitch,
        })
    }
}

/// The outline of pulley `p` with its centre at `origin` and the middle of its first land towards
/// `toward`: the grooves and lands, and a construction pitch circle.
pub fn pulley_outline(
    p: &Pulley,
    origin: [f64; 2],
    toward: [f64; 2],
) -> Result<GearOutline, GearRefusal> {
    let shape = p.shape()?;
    let middle = std::f64::consts::PI / f64::from(p.teeth);
    let sizes = GearSizes {
        pitch_diameter: Some(2.0 * shape.pitch),
        tip_diameter: Some(2.0 * shape.land),
        ..GearSizes::default()
    };
    pattern(
        p.teeth,
        origin,
        toward,
        polar_left(shape.floor, middle),
        &[
            ("b", polar_left(shape.floor, shape.floor_angle)),
            ("a", polar_left(shape.land, shape.land_angle)),
        ],
        &segs(["groove_l", "groove_r"], "land"),
        &[("pitch", shape.pitch, true)],
        shape.land,
        sizes,
    )
}

/// The circles of a belt laid out as a ring (radii, mm) and how far a flank turns from its root
/// to its tip around the centre (radians).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeltShape {
    /// The pitch circle: the backing's midline.
    pub pitch: f64,
    /// The tooth roots.
    pub root: f64,
    /// The tooth tips (inside the roots).
    pub tip: f64,
    /// The belt's back.
    pub outer: f64,
    /// The flank's turn around the centre.
    pub flank_turn: f64,
}

impl Belt {
    /// The belt's circles, refusing inputs that leave no belt.
    pub fn shape(&self) -> Result<BeltShape, GearRefusal> {
        check(
            self.teeth,
            &[
                ("pitch", self.pitch),
                ("thickness", self.thickness),
                ("tooth height", self.tooth_height),
            ],
            self.flank_angle,
        )?;
        let z = f64::from(self.teeth);
        let pitch = z * self.pitch / (2.0 * std::f64::consts::PI);
        let root = pitch - self.thickness / 2.0;
        let tip = root - self.tooth_height;
        if tip <= SMALLEST {
            return Err(GearRefusal::ReachesCentre);
        }
        let sin = self.flank_angle.det_sin();
        if tip <= root * sin {
            return Err(GearRefusal::NoBeltTip);
        }
        // The flank leaves the root at the flank angle against the inward radial line and meets
        // the tip circle where the sine rule puts it.
        let flank_turn = (root / tip * sin).det_asin() - self.flank_angle;
        if std::f64::consts::PI / z - 2.0 * flank_turn <= SMALLEST {
            return Err(GearRefusal::NoBeltTip);
        }
        Ok(BeltShape {
            pitch,
            root,
            tip,
            outer: pitch + self.thickness / 2.0,
            flank_turn,
        })
    }
}

/// The outline of belt `b` laid out as a ring with its centre at `origin` and its first tooth
/// towards `toward`: the teeth, the belt's back (`outer`) and a construction pitch circle.
pub fn belt_outline(
    b: &Belt,
    origin: [f64; 2],
    toward: [f64; 2],
) -> Result<GearOutline, GearRefusal> {
    let shape = b.shape()?;
    let z = f64::from(b.teeth);
    let middle = std::f64::consts::PI / z;
    let edge = middle / 2.0;
    let sizes = GearSizes {
        pitch_diameter: Some(2.0 * shape.pitch),
        tip_diameter: Some(2.0 * shape.tip),
        outer_diameter: Some(2.0 * shape.outer),
        length: Some(z * b.pitch),
        ..GearSizes::default()
    };
    pattern(
        b.teeth,
        origin,
        toward,
        polar_left(shape.root, middle),
        &[
            ("b", polar_left(shape.root, edge)),
            ("a", polar_left(shape.tip, edge - shape.flank_turn)),
        ],
        &segs(["land_l", "land_r"], "tip"),
        &[("outer", shape.outer, false), ("pitch", shape.pitch, true)],
        shape.tip,
        sizes,
    )
}

/// The centre distance (mm) of two pulleys of `one` and `two` teeth that an open belt of
/// `belt` teeth wraps tight, all of pitch `pitch` (mm).
///
/// The belt's pitch length `L = z·p` is the two straight spans and the two wraps. With pitch
/// radii `r₁`, `r₂` and centre distance `C`, `L ≈ 2C + π(r₁ + r₂) + (r₂ − r₁)²/C`; solving that
/// for `C` gives `C = p/4·(f + √(f² − 2·((z₂ − z₁)/π)²))` with `f = z − (z₁ + z₂)/2`. A belt
/// too short for that, or so short the pitch circles would overlap, is refused.
pub fn belt_centre_distance(pitch: f64, belt: f64, one: f64, two: f64) -> Result<f64, GearRefusal> {
    if !(pitch.is_finite() && pitch > 0.0 && pitch <= MAX_LENGTH) {
        return Err(GearRefusal::NotPositive("the pitch"));
    }
    let whole = |z: f64| {
        z.fract() == 0.0 && z >= f64::from(MIN_TIMING_TEETH) && z <= f64::from(MAX_TIMING_TEETH)
    };
    if !(whole(belt) && whole(one) && whole(two)) {
        return Err(GearRefusal::Teeth {
            least: MIN_TIMING_TEETH,
            most: MAX_TIMING_TEETH,
        });
    }
    let free = belt - (one + two) / 2.0;
    let skew = (two - one) / std::f64::consts::PI;
    let discriminant = free * free - 2.0 * skew * skew;
    if free <= 0.0 || discriminant < 0.0 {
        return Err(GearRefusal::BeltTooShort);
    }
    let distance = pitch / 4.0 * (free + discriminant.sqrt());
    if !distance.is_finite() || distance < pitch * (one + two) / (2.0 * std::f64::consts::PI) {
        return Err(GearRefusal::BeltTooShort);
    }
    Ok(distance)
}

/// Whether a line from `a` to `b` between pulley centres `one` and `two` lies the near way round:
/// `a` to `one` and `b` to `two`, rather than crossed over.
pub fn span_ends_in_order(a: [f64; 2], b: [f64; 2], one: [f64; 2], two: [f64; 2]) -> bool {
    let far = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).det_hypot(p[1] - q[1]);
    far(a, one) + far(b, two) <= far(a, two) + far(b, one)
}

#[cfg(test)]
mod tests {
    use super::super::testing::region_areas;
    use super::*;

    fn pulley(teeth: u32, clearance: f64, pitch: f64, t: f64, h: f64, degrees: f64) -> Pulley {
        Pulley {
            teeth,
            pitch,
            belt_thickness: t,
            tooth_height: h,
            flank_angle: degrees.to_radians(),
            clearance,
        }
    }

    fn belt(teeth: u32, pitch: f64, t: f64, h: f64, degrees: f64) -> Belt {
        Belt {
            teeth,
            pitch,
            thickness: t,
            tooth_height: h,
            flank_angle: degrees.to_radians(),
        }
    }

    /// Areas from the Python reference (SketchedGears, `pulley_area`), exact for arcs and lines.
    #[test]
    fn belt_centre_distance_matches_the_reference() {
        // Equal pulleys: the spans are (z - z1)·p/2 apart.
        assert_eq!(belt_centre_distance(5.0, 64.0, 12.0, 12.0), Ok(130.0));
        let free: f64 = 64.0 - 30.0 / 2.0;
        let skew = 10.0 / std::f64::consts::PI;
        let want = 2.0 / 4.0 * (free + (free * free - 2.0 * skew * skew).sqrt());
        assert_eq!(belt_centre_distance(2.0, 64.0, 10.0, 20.0), Ok(want));
        assert_eq!(
            belt_centre_distance(5.0, 20.0, 20.0, 20.0),
            Err(GearRefusal::BeltTooShort)
        );
        assert!(belt_centre_distance(0.0, 64.0, 12.0, 12.0).is_err());
        assert!(belt_centre_distance(f64::NAN, 64.0, 12.0, 12.0).is_err());
        assert!(belt_centre_distance(5.0, 64.5, 12.0, 12.0).is_err());
        assert!(belt_centre_distance(5.0, f64::INFINITY, 12.0, 12.0).is_err());
    }

    #[test]
    fn pulley_areas_match_the_reference() {
        let cases = [
            (pulley(12, 0.1, 5.0, 2.0, 1.2, 20.0), 197.0846296987475),
            (pulley(30, 0.0, 5.0, 2.0, 1.2, 20.0), 1573.9259211674675),
            (pulley(20, 0.2, 3.0, 1.5, 0.8, 10.0), 208.0545342528702),
            (pulley(200, 0.1, 2.0, 1.4, 0.75, 20.0), 12277.667749231721),
            (pulley(10, 0.1, 2.0, 1.4, 0.75, 20.0), 13.210143006410775),
        ];
        for (p, want) in cases {
            let outline = pulley_outline(&p, [1.0, 2.0], [-3.0, 2.0]).unwrap();
            let areas = region_areas(&outline);
            assert_eq!(areas.len(), 1, "{p:?}");
            assert!(
                (areas[0] - want).abs() < 1e-9 * want,
                "{p:?}: {areas:?} vs {want}"
            );
        }
    }

    /// The belt's inside and its material match the Python reference (`build_arc_belt`).
    #[test]
    fn belt_areas_match_the_reference() {
        let cases = [
            (
                belt(64, 5.0, 2.0, 1.2, 20.0),
                7679.48659963931,
                792.3880793193193,
            ),
            (
                belt(101, 5.0, 2.0, 1.2, 20.0),
                19548.38989998394,
                1253.9963736749487,
            ),
            (
                belt(60, 3.0, 1.5, 0.8, 10.0),
                2382.74051836384,
                332.3367055925087,
            ),
        ];
        for (b, inside, material) in cases {
            let outline = belt_outline(&b, [0.0, 0.0], [1.0, 1.0]).unwrap();
            let areas = region_areas(&outline);
            assert_eq!(areas.len(), 2, "{b:?}");
            assert!(
                (areas[1] - inside).abs() < 1e-9 * inside,
                "{b:?}: {areas:?}"
            );
            assert!(
                ((areas[0] - areas[1]) - material).abs() < 1e-8 * material,
                "{b:?}"
            );
        }
    }

    /// A pulley of zero clearance takes the belt's teeth: its groove floor lies on a circle the
    /// tooth height inside the land, as the belt's tip circle lies inside its root circle.
    #[test]
    fn a_pulley_takes_its_belt() {
        let p = pulley(30, 0.0, 5.0, 2.0, 1.2, 20.0).shape().unwrap();
        let b = belt(30, 5.0, 2.0, 1.2, 20.0).shape().unwrap();
        assert!((p.land - b.root).abs() < 1e-12 && (p.floor - b.tip).abs() < 1e-12);
    }

    #[test]
    fn refusals() {
        assert!(matches!(
            pulley_outline(&pulley(7, 0.1, 5.0, 2.0, 1.2, 20.0), [0.0, 0.0], [0.0, 1.0]),
            Err(GearRefusal::Teeth { .. })
        ));
        assert_eq!(
            pulley(12, 1.25, 5.0, 2.0, 1.2, 20.0).shape(),
            Err(GearRefusal::Clearance)
        );
        assert_eq!(
            pulley(12, 0.1, 5.0, 2.0, 0.0, 20.0).shape(),
            Err(GearRefusal::NotPositive("tooth height"))
        );
        assert_eq!(
            pulley(12, 0.1, 5.0, 2.0, 1.2, 90.0).shape(),
            Err(GearRefusal::FlankAngle)
        );
        assert_eq!(
            pulley(8, 0.1, 1.0, 2.0, 0.2, 20.0).shape(),
            Err(GearRefusal::ReachesCentre)
        );
        assert_eq!(
            belt(64, 5.0, 2.0, 4.0, 20.0).shape(),
            Err(GearRefusal::NoBeltTip)
        );
    }

    #[test]
    fn hostile_inputs_never_panic() {
        let values = [
            f64::NAN,
            f64::INFINITY,
            -1.0,
            0.0,
            1e-300,
            0.5,
            2.0,
            1e9,
            f64::MAX,
        ];
        for teeth in [0, 8, 500, 501, u32::MAX] {
            for &pitch in &values {
                for &height in &values {
                    for &angle in &[f64::NAN, 0.0, 0.35, 1.5707, 2.0] {
                        let p = pulley(teeth, 0.1, pitch, 2.0, height, angle.to_degrees());
                        if let Ok(o) = pulley_outline(&p, [0.0, 0.0], [0.0, 1.0]) {
                            assert!(o.points.iter().all(|p| p.1.iter().all(|v| v.is_finite())));
                        }
                        let b = belt(teeth, pitch, 2.0, height, angle.to_degrees());
                        if let Ok(o) = belt_outline(&b, [0.0, 0.0], [0.0, 1.0]) {
                            assert!(o.points.iter().all(|p| p.1.iter().all(|v| v.is_finite())));
                        }
                    }
                }
            }
        }
    }
}
