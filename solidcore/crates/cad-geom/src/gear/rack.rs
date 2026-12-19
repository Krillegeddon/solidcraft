//! Racks: a straight row of involute teeth (straight flanks at the pressure angle), with a solid
//! back. The rack is placed by its start: where its first rising flank crosses the pitch line.
//! Its travel runs from there along the pitch line, the teeth on one side of it and the back on
//! the other.
//!
//! Each tooth is the cogwheel's basic rack: pitch `π·m`, addendum `m` above the pitch line,
//! dedendum `1.25·m` below it, tooth thickness on the pitch line half the pitch less the backlash.
//! The back lies `back_height` from the pitch line, beyond the tooth roots.

use super::{
    GearCurve, GearOutline, GearPiece, GearRefusal, GearSizes, MAX_LENGTH, MAX_MODULE, direction,
    finished,
};
use crate::det::DetMath;

/// The fewest teeth a rack takes.
pub const MIN_RACK_TEETH: u32 = 1;
/// The most teeth a rack takes.
pub const MAX_RACK_TEETH: u32 = 500;
/// The rack's dedendum over its module.
pub const RACK_DEDENDUM: f64 = 1.25;
/// Narrowest tooth tip and root space (mm).
const SMALLEST: f64 = 1e-6;

/// The inputs of a rack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rack {
    /// The number of teeth, from [`MIN_RACK_TEETH`] to [`MAX_RACK_TEETH`].
    pub teeth: u32,
    /// The module (mm): the pitch over π.
    pub module: f64,
    /// The pressure angle (radians), above 0 and below 45°.
    pub pressure_angle: f64,
    /// The backlash (mm): the tooth is this much thinner on the pitch line than half the pitch.
    pub backlash: f64,
    /// How far the back lies from the pitch line (mm), more than the dedendum.
    pub back_height: f64,
    /// The teeth stand on the travel's right instead of its left.
    pub flipped: bool,
}

impl Rack {
    fn check_inputs(&self) -> Result<(), GearRefusal> {
        let numbers = [
            self.module,
            self.pressure_angle,
            self.backlash,
            self.back_height,
        ];
        if !numbers.iter().all(|v| v.is_finite()) {
            return Err(GearRefusal::NotFinite);
        }
        if !(MIN_RACK_TEETH..=MAX_RACK_TEETH).contains(&self.teeth) {
            return Err(GearRefusal::Teeth {
                least: MIN_RACK_TEETH,
                most: MAX_RACK_TEETH,
            });
        }
        if !(self.module > 0.0 && self.module <= MAX_MODULE) {
            return Err(GearRefusal::Module);
        }
        if !(self.pressure_angle > 0.0 && self.pressure_angle < std::f64::consts::FRAC_PI_4) {
            return Err(GearRefusal::PressureAngle);
        }
        if !(self.backlash >= 0.0 && self.backlash <= 0.5 * self.module) {
            return Err(GearRefusal::Backlash);
        }
        let least = RACK_DEDENDUM * self.module;
        if !(self.back_height > least && self.back_height <= MAX_LENGTH) {
            return Err(GearRefusal::BackHeight { least });
        }
        Ok(())
    }

    /// The pitch: from one tooth to the next (mm).
    pub fn pitch(&self) -> f64 {
        std::f64::consts::PI * self.module
    }
}

/// Where a rack goes, from the references it is placed by (see [`rack_placement`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RackPlacement {
    /// The start: where the first rising flank crosses the pitch line.
    pub start: [f64; 2],
    /// A point ahead of the start along the travel.
    pub toward: [f64; 2],
    /// The teeth stand on the travel's right.
    pub flipped: bool,
    /// The back point's distance from the pitch line, when one was given.
    pub back_height: Option<f64>,
}

/// Place a rack. Its pitch line runs along `line` (its two ends) when given, else at `angle`
/// (radians from +X) through `start`; `start` is put on the line unless `start_is_on_line`.
/// A `back` point off the pitch line picks the side of the back (the teeth stand on the other),
/// whether it lies ahead of or behind the start picks the travel, and its distance from the pitch
/// line is returned as the back height. Without one the rack runs along the line, teeth on its
/// left.
pub fn rack_placement(
    start: [f64; 2],
    line: Option<([f64; 2], [f64; 2])>,
    angle: f64,
    start_is_on_line: bool,
    back: Option<[f64; 2]>,
) -> Result<RackPlacement, GearRefusal> {
    let finite = start
        .iter()
        .chain(line.iter().flat_map(|(a, b)| a.iter().chain(b)))
        .chain(back.iter().flatten())
        .chain([&angle])
        .all(|v| v.is_finite());
    if !finite {
        return Err(GearRefusal::NotFinite);
    }
    let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
    let sub = |a: [f64; 2], b: [f64; 2]| [a[0] - b[0], a[1] - b[1]];
    let (along, start) = match line {
        Some((a, b)) => {
            let d = sub(b, a);
            let length = d[0].det_hypot(d[1]);
            if !(length > SMALLEST) {
                return Err(GearRefusal::PitchLine);
            }
            let u = [d[0] / length, d[1] / length];
            let start = if start_is_on_line {
                start
            } else {
                let t = dot(sub(start, a), u);
                [a[0] + u[0] * t, a[1] + u[1] * t]
            };
            (u, start)
        }
        None => {
            let (s, c) = angle.det_sin_cos();
            ([c, s], start)
        }
    };
    let (mut travel, mut flipped, mut back_height) = (along, false, None);
    if let Some(back) = back {
        let left = [-along[1], along[0]];
        let (ahead, across) = (dot(sub(back, start), along), dot(sub(back, start), left));
        if ahead.abs() <= SMALLEST {
            return Err(GearRefusal::BackBeside);
        }
        if across.abs() <= SMALLEST {
            return Err(GearRefusal::BackOnPitchLine);
        }
        if ahead < 0.0 {
            travel = [-along[0], -along[1]];
        }
        // The teeth stand on the travel's left unless the back is there.
        flipped = (across > 0.0) == (ahead > 0.0);
        back_height = Some(across.abs());
    }
    Ok(RackPlacement {
        start,
        toward: [start[0] + travel[0], start[1] + travel[1]],
        flipped,
        back_height,
    })
}

/// The outline of rack `r` with its start at `origin` and its travel towards `toward`: the teeth,
/// the two ends and the back, and a construction pitch line.
pub fn rack_outline(
    r: &Rack,
    origin: [f64; 2],
    toward: [f64; 2],
) -> Result<GearOutline, GearRefusal> {
    r.check_inputs()?;
    let travel = direction(origin, toward)?;
    let side = if r.flipped {
        [travel[1], -travel[0]]
    } else {
        [-travel[1], travel[0]]
    };
    let m = r.module;
    let pitch = r.pitch();
    let thickness = pitch / 2.0 - r.backlash;
    let depth = RACK_DEDENDUM * m;
    let tan = r.pressure_angle.det_tan();
    if thickness - 2.0 * m * tan <= SMALLEST {
        return Err(GearRefusal::NoTip);
    }
    if pitch - thickness - 2.0 * depth * tan <= SMALLEST {
        return Err(GearRefusal::RackGap);
    }
    let z = r.teeth as usize;
    let length = pitch * z as f64;
    // A local point (x along the travel, y towards the teeth) in the sketch.
    let place = |x: f64, y: f64| -> [f64; 2] {
        [
            origin[0] + x * travel[0] + y * side[0],
            origin[1] + x * travel[1] + y * side[1],
        ]
    };
    let first = -depth * tan;
    let floor = -r.back_height;
    let mut points: Vec<(String, [f64; 2])> = Vec::with_capacity(4 * z + 6);
    points.push(("start".into(), origin));
    for k in 0..z {
        let at = pitch * k as f64;
        points.push((format!("t{k}.c"), place(first + at, -depth)));
        points.push((format!("t{k}.ql"), place(m * tan + at, m)));
        points.push((format!("t{k}.qr"), place(thickness - m * tan + at, m)));
        points.push((
            format!("t{k}.rr"),
            place(thickness + depth * tan + at, -depth),
        ));
    }
    let tail = points.len();
    let (end, back_r, back_l, pitch_l, pitch_r) = (tail, tail + 1, tail + 2, tail + 3, tail + 4);
    points.push(("end".into(), place(first + length, -depth)));
    points.push(("back_r".into(), place(first + length, floor)));
    points.push(("back_l".into(), place(first, floor)));
    points.push(("pitch_l".into(), place(first, 0.0)));
    points.push(("pitch_r".into(), place(first + length, 0.0)));
    let corner = |k: usize| if k < z { 1 + 4 * k } else { end };
    let mut pieces = Vec::with_capacity(4 * z + 4);
    let mut line = |role: String, a: usize, b: usize, construction: bool, loose: bool| {
        pieces.push(GearPiece {
            role,
            curve: GearCurve::Line { a, b },
            construction,
            loose,
        })
    };
    for k in 0..z {
        let (c, ql, qr, rr) = (corner(k), corner(k) + 1, corner(k) + 2, corner(k) + 3);
        line(format!("t{k}.flank_l"), c, ql, false, false);
        line(format!("t{k}.tip"), ql, qr, false, false);
        line(format!("t{k}.flank_r"), qr, rr, false, false);
        line(format!("t{k}.root"), rr, corner(k + 1), false, false);
    }
    // The ends and the back are loose: held square to the pitch line, the back where its height
    // or a back point puts it.
    line("end_r".into(), end, back_r, false, true);
    line("back".into(), back_r, back_l, false, true);
    line("end_l".into(), back_l, corner(0), false, true);
    line("pitch".into(), pitch_l, pitch_r, true, false);
    let axis_end = place(length, 0.0);
    let sizes = GearSizes {
        length: Some(length),
        ..GearSizes::default()
    };
    finished(points, pieces, axis_end, sizes)
}

#[cfg(test)]
mod tests {
    use super::super::testing::region_areas;
    use super::*;

    fn rack(teeth: u32, module: f64, degrees: f64, backlash: f64, back: f64) -> Rack {
        Rack {
            teeth,
            module,
            pressure_angle: degrees.to_radians(),
            backlash,
            back_height: back,
            flipped: false,
        }
    }

    /// The area is the back's strip plus a trapezoid per tooth, worked out by hand.
    #[test]
    fn area_is_the_back_and_the_teeth() {
        for r in [
            rack(8, 1.0, 20.0, 0.0, 3.25),
            rack(1, 2.5, 14.5, 0.1, 3.6),
            rack(40, 0.5, 25.0, 0.05, 3.625),
        ] {
            let outline = rack_outline(&r, [2.0, 1.0], [5.0, 5.0]).unwrap();
            let areas = region_areas(&outline);
            assert_eq!(areas.len(), 1);
            let (m, p, tan) = (r.module, r.pitch(), r.pressure_angle.tan());
            let (s, d) = (p / 2.0 - r.backlash, 1.25 * m);
            let tooth = (d + m) * ((s + 2.0 * d * tan) + (s - 2.0 * m * tan)) / 2.0;
            let want = f64::from(r.teeth) * (p * (r.back_height - d) + tooth);
            assert!(
                (areas[0] - want).abs() < 1e-9 * want,
                "{r:?}: {areas:?} vs {want}"
            );
        }
    }

    /// The start lies on the pitch line, the teeth on the travel's left, and the axis along the
    /// travel.
    #[test]
    fn placed_by_its_start() {
        let outline =
            rack_outline(&rack(3, 1.0, 20.0, 0.0, 3.25), [0.0, 0.0], [0.0, -4.0]).unwrap();
        let at = |name: &str| {
            outline
                .points
                .iter()
                .find(|p| p.0 == name)
                .map(|p| p.1)
                .unwrap()
        };
        // Travelling down (−Y), the teeth stand to the right (+X).
        assert!(at("t0.ql")[0] > 0.99 && at("back_l")[0] < -3.0);
        assert!((outline.axis_end[1] + 3.0 * std::f64::consts::PI).abs() < 1e-12);
        assert!(at("pitch_l")[0].abs() < 1e-12);
        // Flipped, the teeth stand to the left and the back to the right.
        let mut r = rack(3, 1.0, 20.0, 0.0, 3.25);
        r.flipped = true;
        let flipped = rack_outline(&r, [0.0, 0.0], [0.0, -4.0]).unwrap();
        let at = |name: &str| {
            flipped
                .points
                .iter()
                .find(|p| p.0 == name)
                .map(|p| p.1)
                .unwrap()
        };
        assert!(at("t0.ql")[0] < -0.99 && (at("back_l")[0] - 3.25).abs() < 1e-12);
        assert_eq!(region_areas(&flipped), region_areas(&outline));
    }

    /// The back point picks the side and the travel, and gives the back height.
    #[test]
    fn placed_by_its_references() {
        let line = Some(([0.0, 0.0], [10.0, 0.0]));
        // Below the line and ahead: runs along it, teeth on its left (up).
        let p = rack_placement([3.0, 2.0], line, 0.0, false, Some([5.0, -4.0])).unwrap();
        assert_eq!(
            (p.start, p.toward, p.flipped, p.back_height),
            ([3.0, 0.0], [4.0, 0.0], false, Some(4.0))
        );
        // Above and ahead: teeth down, on the travel's right.
        let p = rack_placement([3.0, 0.0], line, 0.0, true, Some([5.0, 4.0])).unwrap();
        assert!(p.flipped && p.toward == [4.0, 0.0]);
        // Above and behind: runs the other way, teeth down, which is its left.
        let p = rack_placement([3.0, 0.0], line, 0.0, true, Some([1.0, 4.0])).unwrap();
        assert!(!p.flipped && p.toward == [2.0, 0.0]);
        assert_eq!(
            rack_placement([3.0, 0.0], line, 0.0, true, Some([3.0, 4.0])),
            Err(GearRefusal::BackBeside)
        );
        assert_eq!(
            rack_placement([3.0, 0.0], line, 0.0, true, Some([6.0, 0.0])),
            Err(GearRefusal::BackOnPitchLine)
        );
        assert_eq!(
            rack_placement([0.0, 0.0], Some(([1.0, 1.0], [1.0, 1.0])), 0.0, false, None),
            Err(GearRefusal::PitchLine)
        );
    }

    #[test]
    fn refusals() {
        assert!(matches!(
            rack_outline(&rack(0, 1.0, 20.0, 0.0, 3.0), [0.0, 0.0], [1.0, 0.0]),
            Err(GearRefusal::Teeth { .. })
        ));
        assert_eq!(
            rack_outline(&rack(4, 1.0, 20.0, 0.0, 1.25), [0.0, 0.0], [1.0, 0.0]),
            Err(GearRefusal::BackHeight { least: 1.25 })
        );
        assert_eq!(
            rack_outline(&rack(4, 1.0, 44.0, 0.5, 3.0), [0.0, 0.0], [1.0, 0.0]),
            Err(GearRefusal::NoTip)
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
            1.0,
            1e9,
            f64::MAX,
        ];
        for teeth in [0, 1, 500, 501, u32::MAX] {
            for &module in &values {
                for &back in &values {
                    for &angle in &[f64::NAN, 0.0, 0.35, 0.785] {
                        let r = rack(teeth, module, angle.to_degrees(), 0.0, back);
                        if let Ok(o) = rack_outline(&r, [0.0, 0.0], [1.0, 0.0]) {
                            assert!(o.points.iter().all(|p| p.1.iter().all(|v| v.is_finite())));
                        }
                    }
                }
            }
        }
    }
}
