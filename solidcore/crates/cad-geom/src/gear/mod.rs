//! Involute spur gear outlines for sketches: where the points and curves of a cogwheel lie, on
//! plain numbers, so a sketch can draw a gear that follows its inputs without computing geometry
//! of its own.
//!
//! The tooth is an unshifted, full-depth metric spur tooth: pitch diameter `m·z`, addendum `m`,
//! dedendum `1.2·m + 0.0508 mm`. Half a tooth points along the gear's axis and is made of named
//! points: the middle of the tooth space `X` on the root circle, the end `R` of the root arc, the
//! root fillet's centre `F` and end `L`, the start `S` of the involute flank, its two Bézier
//! handles `HS` and `HQ`, and the tip corner `Q`. The other half is its mirror image about the
//! axis, and the teeth repeat around the centre.
//!
//! - The root arc and the tip arc are exact arcs around the centre.
//! - The root fillet is an exact arc tangent to the root circle and to the radial line `L`-`S`
//!   below the base circle (the line keeps at least 5 % of the module, so the fillet never meets
//!   the involute itself).
//! - Each flank is one cubic Bézier segment from `S` to `Q`, a Hermite interpolation of the
//!   involute in its roll angle: its end points and end tangents are the involute's, and it lies
//!   within about 2 µm per mm of module of it.
//!
//! Backlash is the whole backlash of a gear pair: each gear is thinned by half of it at the
//! pitch circle, so two gears given the same value mesh with exactly that backlash.
//!
//! Lengths are millimetres and angles radians.

use crate::det::DetMath;

mod internal;
mod rack;
mod timing;

pub use internal::{
    InternalGear, InternalRadii, internal_fillet_limit, internal_half_tooth, internal_outline,
    minimum_teeth,
};
pub use rack::{
    MAX_RACK_TEETH, MIN_RACK_TEETH, RACK_DEDENDUM, Rack, RackPlacement, rack_outline,
    rack_placement,
};
pub use timing::{
    Belt, BeltShape, MAX_TIMING_TEETH, MIN_TIMING_TEETH, Pulley, PulleyShape, belt_centre_distance,
    belt_outline, pulley_outline, span_ends_in_order,
};

/// The fewest teeth a cogwheel takes: with fewer, the flank would start below the root fillet's
/// reach and the teeth would need undercut, which this profile does not draw.
pub const MIN_TEETH: u32 = 8;
/// The most teeth a cogwheel takes: each tooth is fifteen sketch points and nine curves.
pub const MAX_TEETH: u32 = 500;
/// The dedendum is `DEDENDUM_FACTOR · m + DEDENDUM_EXTRA` (mm): a deeper root than `1.25·m`
/// for modules over about 1 mm, as the fine-pitch convention has it.
pub const DEDENDUM_FACTOR: f64 = 1.2;
/// See [`DEDENDUM_FACTOR`]: 0.002 in.
pub const DEDENDUM_EXTRA: f64 = 0.0508;
/// The radial line from the fillet to the involute is at least this share of the module long.
pub(crate) const LINE_MARGIN: f64 = 0.05;
/// The fillet's centre lies within this share of half a tooth pitch of the tooth's middle, so the
/// root arc never shrinks to nothing.
pub(crate) const FILLET_MARGIN: f64 = 0.95;
/// At the base circle the involute's roll angle is zero and so would the start handle's length
/// be; it keeps at least this share of the tip handle's.
pub(crate) const MIN_START_HANDLE: f64 = 0.02;
/// Largest module and root fillet radius taken (mm): a gear of 500 teeth of this module is 50 m
/// across, inside a sketch's range.
pub const MAX_MODULE: f64 = 100.0;
/// Largest other length taken (mm): a back thickness, a belt's pitch or thickness.
pub const MAX_LENGTH: f64 = 10_000.0;
/// Largest backlash taken, as a share of the module.
const MAX_BACKLASH_SHARE: f64 = 0.5;
/// Bisection steps for the largest root fillet: 2^-60 of the module.
pub(crate) const LIMIT_STEPS: usize = 60;

/// The inputs of an external involute spur gear (a cogwheel).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpurGear {
    /// The number of teeth, from [`MIN_TEETH`] to [`MAX_TEETH`].
    pub teeth: u32,
    /// The module (mm): the pitch diameter over the number of teeth.
    pub module: f64,
    /// The radius of the fillet at the root of each flank (mm), above zero and at most
    /// [`fillet_limit`].
    pub root_fillet: f64,
    /// The pressure angle (radians), above 0 and below 45°.
    pub pressure_angle: f64,
    /// The whole backlash of a pair of gears (mm), zero or more; each gear is thinned by half.
    pub backlash: f64,
}

/// Why a gear cannot be drawn. The text says which input to change.
#[derive(Clone, Debug, PartialEq)]
pub enum GearRefusal {
    /// A number is not finite.
    NotFinite,
    /// The number of teeth is out of range.
    Teeth {
        /// The fewest teeth this kind takes.
        least: u32,
        /// The most teeth this kind takes.
        most: u32,
    },
    /// The module is not above zero, or too large.
    Module,
    /// The root fillet radius is not above zero.
    FilletNotPositive,
    /// The pressure angle is not between 0 and 45°.
    PressureAngle,
    /// The backlash is below zero or too large.
    Backlash,
    /// The root fillet does not fit: the largest that does (mm).
    FilletTooLarge {
        /// The largest root fillet radius that fits (mm).
        limit: f64,
    },
    /// The fillet leaves no involute flank.
    NoFlank,
    /// The pressure angle and backlash leave no tooth at the tip.
    NoTip,
    /// A ring gear's back thickness is not above zero, or too large.
    BackThickness,
    /// A rack's back does not lie beyond its tooth roots, or lies too far.
    BackHeight {
        /// The dedendum: the back must lie further than this from the pitch line (mm).
        least: f64,
    },
    /// A rack's pitch line has no length.
    PitchLine,
    /// A rack's back point lies neither ahead of nor behind its start.
    BackBeside,
    /// A rack's back point lies on its pitch line.
    BackOnPitchLine,
    /// An internal gear has too few teeth for its pressure angle.
    TooFewInternalTeeth {
        /// The fewest it takes.
        least: u32,
    },
    /// A rack's pressure angle leaves no space between its tooth roots.
    RackGap,
    /// A length (named) is not above zero, or too large.
    NotPositive(&'static str),
    /// A flank angle is not from 0 up to 90°.
    FlankAngle,
    /// A pulley's clearance is below zero or leaves no land between its grooves.
    Clearance,
    /// A belt tooth (or a pulley's groove for it) has no tip left.
    NoBeltTip,
    /// The teeth reach the centre.
    ReachesCentre,
    /// A belt and its pulleys have different pitches.
    PitchMismatch,
    /// A belt is too short to go around its pulleys.
    BeltTooShort,
}

impl std::fmt::Display for GearRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            GearRefusal::NotFinite => write!(f, "every gear input must be a finite number"),
            GearRefusal::Teeth { least, most } => write!(
                f,
                "the number of teeth must be a whole number from {least} to {most}"
            ),
            GearRefusal::Module => write!(
                f,
                "the module must be greater than 0 mm and at most {MAX_MODULE} mm"
            ),
            GearRefusal::FilletNotPositive => {
                write!(f, "the root fillet radius must be greater than 0 mm")
            }
            GearRefusal::PressureAngle => write!(
                f,
                "the pressure angle must be greater than 0° and less than 45°"
            ),
            GearRefusal::Backlash => write!(
                f,
                "the backlash must be zero or more, and at most half the module"
            ),
            GearRefusal::FilletTooLarge { limit } => write!(
                f,
                "the root fillet radius is too large: use less than {limit:.4} mm for these inputs"
            ),
            GearRefusal::NoFlank => write!(
                f,
                "the root fillet leaves no involute flank: reduce the root fillet radius"
            ),
            GearRefusal::NoTip => write!(
                f,
                "the pressure angle and backlash leave no tooth thickness at the tip: reduce either"
            ),
            GearRefusal::BackThickness => write!(
                f,
                "the back thickness must be greater than 0 mm and at most {MAX_LENGTH} mm"
            ),
            GearRefusal::BackHeight { least } => write!(
                f,
                "the back must lie more than the dedendum ({least:.4} mm) from the pitch line, beyond the tooth roots, and at most {MAX_LENGTH} mm"
            ),
            GearRefusal::PitchLine => write!(f, "the pitch line has no length"),
            GearRefusal::BackBeside => write!(
                f,
                "the back point must lie ahead of or behind the start along the pitch line: that picks which way the rack runs"
            ),
            GearRefusal::BackOnPitchLine => write!(
                f,
                "the back point must lie off the pitch line, on the side the rack's back goes"
            ),
            GearRefusal::TooFewInternalTeeth { least } => write!(
                f,
                "the tooth tips would lie inside the base circle: use at least {least} teeth at this pressure angle, or a larger pressure angle"
            ),
            GearRefusal::RackGap => write!(
                f,
                "the pressure angle leaves no space between the tooth roots: reduce it"
            ),
            GearRefusal::NotPositive(name) => write!(
                f,
                "the {name} must be greater than 0 mm and at most {MAX_LENGTH} mm"
            ),
            GearRefusal::FlankAngle => {
                write!(f, "the flank angle must be at least 0° and less than 90°")
            }
            GearRefusal::Clearance => write!(
                f,
                "the clearance must be zero or more, and less than a quarter of the pitch"
            ),
            GearRefusal::NoBeltTip => write!(
                f,
                "the tooth height and flank angle leave no tooth tip: reduce either, or increase the pitch"
            ),
            GearRefusal::ReachesCentre => write!(
                f,
                "the teeth reach the centre: use more teeth, or a smaller thickness or tooth height"
            ),
            GearRefusal::PitchMismatch => {
                write!(f, "the belt and both pulleys must have the same pitch")
            }
            GearRefusal::BeltTooShort => write!(
                f,
                "the belt is too short to go around both pulleys: give the belt more teeth, or the pulleys fewer"
            ),
        }
    }
}

impl std::error::Error for GearRefusal {}

/// The circles of a spur gear (radii, mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpurRadii {
    /// Half the pitch diameter `m·z`: where two meshing gears roll on each other.
    pub pitch: f64,
    /// The base circle the involute unrolls from.
    pub base: f64,
    /// The tip (addendum) circle.
    pub tip: f64,
    /// The root (dedendum) circle.
    pub root: f64,
}

impl SpurGear {
    /// The gear's circles.
    pub fn radii(&self) -> SpurRadii {
        let pitch = self.module * f64::from(self.teeth) / 2.0;
        SpurRadii {
            pitch,
            base: pitch * self.pressure_angle.det_cos(),
            tip: pitch + self.module,
            root: pitch - (DEDENDUM_FACTOR * self.module + DEDENDUM_EXTRA),
        }
    }

    /// Refuse inputs out of range, before any geometry.
    pub(crate) fn check_inputs(&self) -> Result<(), GearRefusal> {
        if ![
            self.module,
            self.root_fillet,
            self.pressure_angle,
            self.backlash,
        ]
        .iter()
        .all(|v| v.is_finite())
        {
            return Err(GearRefusal::NotFinite);
        }
        if !(MIN_TEETH..=MAX_TEETH).contains(&self.teeth) {
            return Err(GearRefusal::Teeth {
                least: MIN_TEETH,
                most: MAX_TEETH,
            });
        }
        if !(self.module > 0.0 && self.module <= MAX_MODULE) {
            return Err(GearRefusal::Module);
        }
        if !(self.root_fillet > 0.0) {
            return Err(GearRefusal::FilletNotPositive);
        }
        if !(self.pressure_angle > 0.0 && self.pressure_angle < std::f64::consts::FRAC_PI_4) {
            return Err(GearRefusal::PressureAngle);
        }
        if !(self.backlash >= 0.0 && self.backlash <= MAX_BACKLASH_SHARE * self.module) {
            return Err(GearRefusal::Backlash);
        }
        Ok(())
    }

    /// Half the tooth's angle at the base circle (radians from the tooth's middle): the
    /// involute of the left flank starts there.
    fn base_half_angle(&self) -> f64 {
        let z = f64::from(self.teeth);
        let d = self.module * z;
        let alpha = self.pressure_angle;
        std::f64::consts::PI / (2.0 * z) - self.backlash / (2.0 * d) + (alpha.det_tan() - alpha)
    }
}

/// The involute's roll angle at radius `r` (zero on and inside the base circle).
pub(crate) fn roll(r: f64, base: f64) -> f64 {
    let q = r / base;
    (q * q - 1.0).max(0.0).sqrt()
}

/// Where the left flank's involute lies at radius `r`: the polar angle from the tooth's middle
/// towards the left, and the direction of its tangent there (from the middle, same sense).
fn involute_at(r: f64, base: f64, theta0: f64) -> (f64, f64) {
    let psi = theta0 - roll(r, base);
    (psi + (base / r).min(1.0).det_acos(), psi)
}

/// Where the flank starts and how the fillet meets it, for checking that the fillet fits.
struct FlankStart {
    /// The flank start `S` (magnitudes: x to the left, y along the tooth).
    s: [f64; 2],
    /// The flank's direction at `S` from the tooth's middle (radians).
    psi: f64,
    /// The radius of `S`.
    radius: f64,
    /// `S` across the flank direction.
    sn: f64,
    /// The fillet centre's offset across the flank direction.
    c: f64,
    /// Squared distance along the flank direction to the fillet's centre; negative: no fillet.
    u2: f64,
}

fn flank_start(g: &SpurGear, fillet: f64) -> FlankStart {
    let radii = g.radii();
    let theta0 = g.base_half_angle();
    let delta = LINE_MARGIN * g.module;
    let line = (radii.root * radii.root + 2.0 * radii.root * fillet)
        .max(0.0)
        .sqrt();
    let radius = radii.base.max(line + delta);
    let (angle, psi) = involute_at(radius, radii.base, theta0);
    let (sin_a, cos_a) = angle.det_sin_cos();
    let s = [radius * sin_a, radius * cos_a];
    let (sin_p, cos_p) = psi.det_sin_cos();
    let sn = s[0] * cos_p - s[1] * sin_p;
    let c = sn + fillet;
    let outer = radii.root + fillet;
    FlankStart {
        s,
        psi,
        radius,
        sn,
        c,
        u2: outer * outer - c * c,
    }
}

/// Whether a root fillet of radius `fillet` fits between the root arc and the radial line.
fn fillet_fits(g: &SpurGear, fillet: f64) -> bool {
    let start = flank_start(g, fillet);
    if !(start.u2 > 0.0) {
        return false;
    }
    let u = start.u2.sqrt();
    let (sin_p, cos_p) = start.psi.det_sin_cos();
    let f = [start.c * cos_p + u * sin_p, u * cos_p - start.c * sin_p];
    let line_length = start.s[0] * sin_p + start.s[1] * cos_p - u;
    let delta = LINE_MARGIN * g.module;
    f[0].det_atan2(f[1]) <= FILLET_MARGIN * std::f64::consts::PI / f64::from(g.teeth)
        && line_length >= delta / 2.0
}

/// The largest root fillet radius (mm) that fits a gear of these inputs (its own `root_fillet`
/// is not read); zero when none does.
pub fn fillet_limit(g: &SpurGear) -> f64 {
    let (mut low, mut high) = (0.0, g.module);
    if !fillet_fits(g, high * 1e-9) {
        return 0.0;
    }
    for _ in 0..LIMIT_STEPS {
        let middle = (low + high) / 2.0;
        if fillet_fits(g, middle) {
            low = middle;
        } else {
            high = middle;
        }
    }
    low
}

/// The left half of a tooth pointing along +Y from the centre at the origin: each point's x is
/// negative (to the left), its mirror image on the right has x positive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HalfTooth {
    /// The middle of the tooth space, on the root circle.
    pub x: [f64; 2],
    /// Where the root arc ends and the fillet starts.
    pub r: [f64; 2],
    /// The fillet's centre.
    pub f: [f64; 2],
    /// Where the fillet ends and the radial line starts.
    pub l: [f64; 2],
    /// Where the radial line ends and the involute flank starts.
    pub s: [f64; 2],
    /// The flank's Bézier handle at `S`.
    pub hs: [f64; 2],
    /// The flank's Bézier handle at `Q`.
    pub hq: [f64; 2],
    /// The tip corner, on the tip circle.
    pub q: [f64; 2],
}

/// Work out half a tooth (see [`HalfTooth`]), refusing inputs that leave no valid tooth.
pub fn half_tooth(g: &SpurGear) -> Result<HalfTooth, GearRefusal> {
    g.check_inputs()?;
    let radii = g.radii();
    let theta0 = g.base_half_angle();
    let start = flank_start(g, g.root_fillet);
    if radii.tip <= start.radius {
        return Err(GearRefusal::NoFlank);
    }
    if !fillet_fits(g, g.root_fillet) {
        return Err(GearRefusal::FilletTooLarge {
            limit: fillet_limit(g),
        });
    }
    let (sin_s, cos_s) = start.psi.det_sin_cos();
    let u = start.u2.sqrt();
    let f = [start.c * cos_s + u * sin_s, u * cos_s - start.c * sin_s];
    let l = [start.sn * cos_s + u * sin_s, u * cos_s - start.sn * sin_s];
    let share = radii.root / (radii.root + g.root_fillet);
    let r = [f[0] * share, f[1] * share];
    let (sin_x, cos_x) = (std::f64::consts::PI / f64::from(g.teeth)).det_sin_cos();
    let x = [radii.root * sin_x, radii.root * cos_x];
    let (tip_angle, tip_psi) = involute_at(radii.tip, radii.base, theta0);
    if !(tip_angle > 0.0) {
        return Err(GearRefusal::NoTip);
    }
    let (sin_q, cos_q) = tip_angle.det_sin_cos();
    let q = [radii.tip * sin_q, radii.tip * cos_q];
    // Hermite in the roll angle t: |dP/dt| = base·t, so a handle a third of the way is
    // base·t·Δt/3 long, along the flank's tangent at its end.
    let (t_s, t_q) = (roll(start.radius, radii.base), roll(radii.tip, radii.base));
    let dt = t_q - t_s;
    let start_length = radii.base * t_s.max(MIN_START_HANDLE * t_q) * dt / 3.0;
    let end_length = radii.base * t_q * dt / 3.0;
    let (sin_t, cos_t) = tip_psi.det_sin_cos();
    let hs = [
        start.s[0] + start_length * sin_s,
        start.s[1] + start_length * cos_s,
    ];
    let hq = [q[0] - end_length * sin_t, q[1] - end_length * cos_t];
    let left = |p: [f64; 2]| [-p[0], p[1]];
    let tooth = HalfTooth {
        x: left(x),
        r: left(r),
        f: left(f),
        l: left(l),
        s: left(start.s),
        hs: left(hs),
        hq: left(hq),
        q: left(q),
    };
    let all = [
        tooth.x, tooth.r, tooth.f, tooth.l, tooth.s, tooth.hs, tooth.hq, tooth.q,
    ];
    if all.iter().flatten().all(|v| v.is_finite()) {
        Ok(tooth)
    } else {
        Err(GearRefusal::NotFinite)
    }
}

/// One curve of a gear outline, its points by index into [`GearOutline::points`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GearCurve {
    /// A straight segment.
    Line {
        /// Its start.
        a: usize,
        /// Its end.
        b: usize,
    },
    /// An arc counter-clockwise around `c` from `a` to `b` (always under half a turn).
    Arc {
        /// Its centre.
        c: usize,
        /// Its start.
        a: usize,
        /// Its end.
        b: usize,
    },
    /// A cubic Bézier segment over four control points.
    Bezier {
        /// Start, start handle, end handle, end.
        pts: [usize; 4],
    },
    /// A full circle around `c` (a construction circle).
    Circle {
        /// Its centre.
        c: usize,
        /// Its radius (mm).
        r: f64,
    },
}

/// A curve of a gear outline with its role.
#[derive(Clone, Debug, PartialEq)]
pub struct GearPiece {
    /// What the curve is, unique within the outline, such as `t3.flank_l` or `pitch`: a sketch
    /// names its curve after it so the names stay put when the inputs change.
    pub role: String,
    /// The curve.
    pub curve: GearCurve,
    /// A drawing aid rather than part of the outline (the pitch circle).
    pub construction: bool,
    /// Drawn outside the gear's rigid group: a rack's ends and back, which constraints hold
    /// square to its pitch line so the back can follow other geometry.
    pub loose: bool,
}

/// The sizes of a drawn gear worth reporting (mm); each kind gives those it has.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GearSizes {
    /// The pitch diameter: where meshing gears roll on each other, or a belt's midline.
    pub pitch_diameter: Option<f64>,
    /// The diameter at the teeth's tips (inside for an internal gear or a belt).
    pub tip_diameter: Option<f64>,
    /// The diameter of the back of a ring gear or a belt.
    pub outer_diameter: Option<f64>,
    /// A rack's pitch line length, or a belt's length along its pitch line.
    pub length: Option<f64>,
    /// The largest root fillet radius these inputs take.
    pub fillet_limit: Option<f64>,
}

/// Everything a sketch draws for a gear, placed: points (named, unique within the outline) and the
/// curves between them. Point 0 is the anchor the gear is placed by (its centre, or a rack's
/// start on its pitch line).
#[derive(Clone, Debug, PartialEq)]
pub struct GearOutline {
    /// Each point's name (such as `t3.sl`) and place.
    pub points: Vec<(String, [f64; 2])>,
    /// The curves.
    pub pieces: Vec<GearPiece>,
    /// Where the gear's axis line ends: on the tip circle at the middle of the first tooth, or
    /// along a rack's pitch line.
    pub axis_end: [f64; 2],
    /// Sizes worth reporting.
    pub sizes: GearSizes,
}

/// A point `length` from `origin` at `angle` (radians from +X, counter-clockwise): the far end of
/// a gear's axis when the gear is placed at an angle.
pub fn toward(origin: [f64; 2], angle: f64, length: f64) -> [f64; 2] {
    let (s, c) = angle.det_sin_cos();
    [origin[0] + length * c, origin[1] + length * s]
}

/// The unit direction from `origin` to `toward`; +Y when they coincide.
pub(crate) fn direction(origin: [f64; 2], toward: [f64; 2]) -> Result<[f64; 2], GearRefusal> {
    if !origin.iter().chain(&toward).all(|v| v.is_finite()) {
        return Err(GearRefusal::NotFinite);
    }
    let along = [toward[0] - origin[0], toward[1] - origin[1]];
    let length = along[0].det_hypot(along[1]);
    Ok(if length > 1e-12 {
        [along[0] / length, along[1] / length]
    } else {
        [0.0, 1.0]
    })
}

/// A point of one tooth of a round gear, for [`pattern`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum Pt {
    /// The gear's centre.
    Centre,
    /// The middle of the tooth space on the tooth's left, shared with the next tooth.
    X,
    /// The middle of the tooth space on the tooth's right (the previous tooth's `X`).
    PrevX,
    /// The left copy of the half tooth's point `i`.
    L(usize),
    /// The right (mirrored) copy of the half tooth's point `i`.
    R(usize),
}

/// A curve of one tooth of a round gear, for [`pattern`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum Seg {
    Line(Pt, Pt),
    /// Around the first point, the short way between the other two.
    Arc(Pt, Pt, Pt),
    Bezier([Pt; 4]),
}

/// Repeat a symmetric tooth `teeth` times around `origin`, its first copy pointing towards
/// `toward`. The tooth is given pointing along +Y from the origin: `x`, the middle of the tooth
/// space on its left, and the left half's `named` points (x negative); the right half is their
/// mirror image. `segs` are the tooth's curves by role, `extra` the circles around the centre
/// (role, radius, construction), and the axis ends `axis_length` from the centre.
#[allow(clippy::too_many_arguments)]
pub(crate) fn pattern(
    teeth: u32,
    origin: [f64; 2],
    toward: [f64; 2],
    x: [f64; 2],
    named: &[(&str, [f64; 2])],
    segs: &[(&str, Seg)],
    extra: &[(&str, f64, bool)],
    axis_length: f64,
    sizes: GearSizes,
) -> Result<GearOutline, GearRefusal> {
    let up = direction(origin, toward)?;
    let z = teeth as usize;
    let step = 2.0 * std::f64::consts::PI / f64::from(teeth);
    // Tooth k is the first one turned k steps counter-clockwise. A local point (x, y) of a tooth
    // along +Y lies at x·right + y·up, right being `up` turned a quarter clockwise.
    let frames: Vec<([f64; 2], [f64; 2])> = (0..z)
        .map(|k| {
            let (s, c) = (step * k as f64).det_sin_cos();
            let u = [up[0] * c - up[1] * s, up[0] * s + up[1] * c];
            ([u[1], -u[0]], u)
        })
        .collect();
    let place = |k: usize, p: [f64; 2]| -> [f64; 2] {
        let (right, u) = frames.get(k).copied().unwrap_or(([1.0, 0.0], [0.0, 1.0]));
        [
            origin[0] + p[0] * right[0] + p[1] * u[0],
            origin[1] + p[0] * right[1] + p[1] * u[1],
        ]
    };
    let per_tooth = 1 + 2 * named.len();
    let mut points: Vec<(String, [f64; 2])> = Vec::with_capacity(1 + per_tooth * z);
    points.push(("centre".into(), origin));
    // Per tooth: x (shared with the next tooth's right side), then left and right of the rest.
    for k in 0..z {
        points.push((format!("t{k}.x"), place(k, x)));
        for (name, p) in named {
            points.push((format!("t{k}.{name}l"), place(k, *p)));
            points.push((format!("t{k}.{name}r"), place(k, [-p[0], p[1]])));
        }
    }
    let index = |k: usize, p: Pt| -> usize {
        // The right side's tooth space middle is the previous tooth's left one: tooth k's left x
        // lies half a pitch counter-clockwise, where tooth k+1's right side ends.
        let base = |k: usize| 1 + (k % z.max(1)) * per_tooth;
        match p {
            Pt::Centre => 0,
            Pt::X => base(k),
            Pt::PrevX => base(k + z - 1),
            Pt::L(i) => base(k) + 1 + 2 * i,
            Pt::R(i) => base(k) + 2 + 2 * i,
        }
    };
    let pos = |i: usize| points.get(i).map(|p| p.1).unwrap_or(origin);
    let mut pieces = Vec::with_capacity(segs.len() * z + extra.len());
    for k in 0..z {
        for (role, seg) in segs {
            let at = |p: Pt| index(k, p);
            let curve = match *seg {
                Seg::Line(a, b) => GearCurve::Line { a: at(a), b: at(b) },
                Seg::Arc(c, a, b) => short_arc(&pos, at(c), at(a), at(b)),
                Seg::Bezier(pts) => GearCurve::Bezier { pts: pts.map(at) },
            };
            pieces.push(GearPiece {
                role: format!("t{k}.{role}"),
                curve,
                construction: false,
                loose: false,
            });
        }
    }
    for (role, r, construction) in extra {
        pieces.push(GearPiece {
            role: (*role).into(),
            curve: GearCurve::Circle { c: 0, r: *r },
            construction: *construction,
            loose: false,
        });
    }
    let axis_end = [
        origin[0] + up[0] * axis_length,
        origin[1] + up[1] * axis_length,
    ];
    finished(points, pieces, axis_end, sizes)
}

/// An arc around point `c` from `a` to `b` the short way, oriented counter-clockwise.
pub(crate) fn short_arc(
    pos: &impl Fn(usize) -> [f64; 2],
    c: usize,
    a: usize,
    b: usize,
) -> GearCurve {
    let (pc, pa, pb) = (pos(c), pos(a), pos(b));
    let cross = (pa[0] - pc[0]) * (pb[1] - pc[1]) - (pa[1] - pc[1]) * (pb[0] - pc[0]);
    if cross >= 0.0 {
        GearCurve::Arc { c, a, b }
    } else {
        GearCurve::Arc { c, a: b, b: a }
    }
}

/// The outline, once every number in it is finite.
pub(crate) fn finished(
    points: Vec<(String, [f64; 2])>,
    pieces: Vec<GearPiece>,
    axis_end: [f64; 2],
    sizes: GearSizes,
) -> Result<GearOutline, GearRefusal> {
    let radii = pieces.iter().filter_map(|p| match p.curve {
        GearCurve::Circle { r, .. } => Some(r),
        _ => None,
    });
    if !points
        .iter()
        .flat_map(|p| p.1)
        .chain(axis_end)
        .chain(radii)
        .all(|v| v.is_finite())
    {
        return Err(GearRefusal::NotFinite);
    }
    Ok(GearOutline {
        points,
        pieces,
        axis_end,
        sizes,
    })
}

/// The outline of cogwheel `g` with its centre at `origin` and its first tooth pointing towards
/// `toward` (any point other than the origin along the gear's axis).
pub fn spur_outline(
    g: &SpurGear,
    origin: [f64; 2],
    toward: [f64; 2],
) -> Result<GearOutline, GearRefusal> {
    let tooth = half_tooth(g)?;
    let radii = g.radii();
    let named = [
        ("r", tooth.r),
        ("f", tooth.f),
        ("l", tooth.l),
        ("s", tooth.s),
        ("hs", tooth.hs),
        ("hq", tooth.hq),
        ("q", tooth.q),
    ];
    let sizes = GearSizes {
        pitch_diameter: Some(2.0 * radii.pitch),
        tip_diameter: Some(2.0 * radii.tip),
        fillet_limit: Some(fillet_limit(g)),
        ..GearSizes::default()
    };
    pattern(
        g.teeth,
        origin,
        toward,
        tooth.x,
        &named,
        &INVOLUTE_SEGS,
        &[("pitch", radii.pitch, true)],
        radii.tip,
        sizes,
    )
}

/// The curves of an involute tooth (cogwheel or internal gear) over the half tooth's points
/// `r, f, l, s, hs, hq, q`: root arc, fillet, radial line, flank, tip and back down.
pub(crate) const INVOLUTE_SEGS: [(&str, Seg); 9] = {
    use Pt::{Centre, L, PrevX, R, X};
    let (r, f, l, s, hs, hq, q) = (0, 1, 2, 3, 4, 5, 6);
    [
        ("root_l", Seg::Arc(Centre, L(r), X)),
        ("fillet_l", Seg::Arc(L(f), L(r), L(l))),
        ("line_l", Seg::Line(L(l), L(s))),
        ("flank_l", Seg::Bezier([L(s), L(hs), L(hq), L(q)])),
        ("tip", Seg::Arc(Centre, R(q), L(q))),
        ("flank_r", Seg::Bezier([R(s), R(hs), R(hq), R(q)])),
        ("line_r", Seg::Line(R(l), R(s))),
        ("fillet_r", Seg::Arc(R(f), R(r), R(l))),
        ("root_r", Seg::Arc(Centre, PrevX, R(r))),
    ]
};

#[cfg(test)]
pub(crate) mod testing {
    use super::{GearCurve, GearOutline};
    use std::collections::HashMap;

    /// Twice the area swept from the origin along a curve from its start to its end
    /// (x dy − y dx); `reverse` walks it from its end.
    pub(crate) fn swept(outline: &GearOutline, curve: &GearCurve, reverse: bool) -> f64 {
        let p = |i: usize| outline.points[i].1;
        let line = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
        let value = match *curve {
            GearCurve::Line { a, b } => line(p(a), p(b)),
            GearCurve::Arc { c, a, b } => {
                let (pc, pa, pb) = (p(c), p(a), p(b));
                let a0 = (pa[1] - pc[1]).atan2(pa[0] - pc[0]);
                let a1 = (pb[1] - pc[1]).atan2(pb[0] - pc[0]);
                let sweep = (a1 - a0).rem_euclid(2.0 * std::f64::consts::PI);
                let r = (pa[0] - pc[0]).hypot(pa[1] - pc[1]);
                let a1 = a0 + sweep;
                r * r * sweep + r * (pc[0] * (a1.sin() - a0.sin()) - pc[1] * (a1.cos() - a0.cos()))
            }
            GearCurve::Bezier { pts } => {
                let [p0, p1, p2, p3] = pts.map(p);
                // Gauss-Legendre with five points: exact for the degree-5 integrand.
                let gauss = [
                    (0.0, 128.0 / 225.0),
                    (
                        -(5.0 - 2.0 * (10.0_f64 / 7.0).sqrt()).sqrt() / 3.0,
                        (322.0 + 13.0 * 70.0_f64.sqrt()) / 900.0,
                    ),
                    (
                        (5.0 - 2.0 * (10.0_f64 / 7.0).sqrt()).sqrt() / 3.0,
                        (322.0 + 13.0 * 70.0_f64.sqrt()) / 900.0,
                    ),
                    (
                        -(5.0 + 2.0 * (10.0_f64 / 7.0).sqrt()).sqrt() / 3.0,
                        (322.0 - 13.0 * 70.0_f64.sqrt()) / 900.0,
                    ),
                    (
                        (5.0 + 2.0 * (10.0_f64 / 7.0).sqrt()).sqrt() / 3.0,
                        (322.0 - 13.0 * 70.0_f64.sqrt()) / 900.0,
                    ),
                ];
                gauss
                    .iter()
                    .map(|(s, w)| {
                        let t = (s + 1.0) / 2.0;
                        let u = 1.0 - t;
                        let at = |i: usize| {
                            u * u * u * p0[i]
                                + 3.0 * u * u * t * p1[i]
                                + 3.0 * u * t * t * p2[i]
                                + t * t * t * p3[i]
                        };
                        let d = |i: usize| {
                            3.0 * (u * u * (p1[i] - p0[i])
                                + 2.0 * u * t * (p2[i] - p1[i])
                                + t * t * (p3[i] - p2[i]))
                        };
                        w * (at(0) * d(1) - at(1) * d(0)) / 2.0
                    })
                    .sum()
            }
            GearCurve::Circle { r, .. } => 2.0 * std::f64::consts::PI * r * r,
        };
        if reverse { -value } else { value }
    }

    /// The areas of the closed regions an outline's curves bound (construction curves left out),
    /// largest first: each chain of curves is walked end to end, each circle is its own.
    pub(crate) fn region_areas(outline: &GearOutline) -> Vec<f64> {
        let ends = |c: &GearCurve| match *c {
            GearCurve::Line { a, b } | GearCurve::Arc { a, b, .. } => Some((a, b)),
            GearCurve::Bezier { pts } => Some((pts[0], pts[3])),
            GearCurve::Circle { .. } => None,
        };
        let drawn: Vec<&GearCurve> = outline
            .pieces
            .iter()
            .filter(|p| !p.construction)
            .map(|p| &p.curve)
            .collect();
        let mut at: HashMap<usize, Vec<usize>> = HashMap::new();
        for (i, c) in drawn.iter().enumerate() {
            if let Some((a, b)) = ends(c) {
                at.entry(a).or_default().push(i);
                at.entry(b).or_default().push(i);
            }
        }
        assert!(
            at.values().all(|v| v.len() == 2),
            "every curve end meets exactly one other"
        );
        let mut used = vec![false; drawn.len()];
        let mut areas = Vec::new();
        for start in 0..drawn.len() {
            if used[start] {
                continue;
            }
            let Some((first, _)) = ends(drawn[start]) else {
                areas.push(swept(outline, drawn[start], false).abs() / 2.0);
                used[start] = true;
                continue;
            };
            let (mut curve, mut from, mut twice) = (start, first, 0.0);
            loop {
                used[curve] = true;
                let (a, b) = ends(drawn[curve]).unwrap();
                twice += swept(outline, drawn[curve], from != a);
                let to = if from == a { b } else { a };
                match at[&to].iter().copied().find(|&n| n != curve) {
                    Some(next) if !used[next] => {
                        curve = next;
                        from = to;
                    }
                    _ => break,
                }
            }
            areas.push(twice.abs() / 2.0);
        }
        areas.sort_by(|a, b| b.total_cmp(a));
        areas
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gear(teeth: u32, module: f64, root_fillet: f64, degrees: f64, backlash: f64) -> SpurGear {
        SpurGear {
            teeth,
            module,
            root_fillet,
            pressure_angle: degrees.to_radians(),
            backlash,
        }
    }

    /// Twice the area swept from the origin along a segment, arc or Bézier (x dy − y dx).
    fn swept(outline: &GearOutline, curve: &GearCurve, reverse: bool) -> f64 {
        let p = |i: usize| outline.points[i].1;
        let line = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
        let value = match *curve {
            GearCurve::Line { a, b } => line(p(a), p(b)),
            GearCurve::Arc { c, a, b } => {
                let (pc, pa, pb) = (p(c), p(a), p(b));
                let a0 = (pa[1] - pc[1]).atan2(pa[0] - pc[0]);
                let a1 = (pb[1] - pc[1]).atan2(pb[0] - pc[0]);
                let sweep = (a1 - a0).rem_euclid(2.0 * std::f64::consts::PI);
                let r = (pa[0] - pc[0]).hypot(pa[1] - pc[1]);
                let a1 = a0 + sweep;
                r * r * sweep + r * (pc[0] * (a1.sin() - a0.sin()) - pc[1] * (a1.cos() - a0.cos()))
            }
            GearCurve::Bezier { pts } => {
                let [p0, p1, p2, p3] = pts.map(p);
                let gauss = [
                    (-(3.0_f64 / 5.0).sqrt(), 5.0 / 9.0),
                    (0.0, 8.0 / 9.0),
                    ((3.0_f64 / 5.0).sqrt(), 5.0 / 9.0),
                ];
                gauss
                    .iter()
                    .map(|(s, w)| {
                        let t = (s + 1.0) / 2.0;
                        let u = 1.0 - t;
                        let at = |i: usize| {
                            u * u * u * p0[i]
                                + 3.0 * u * u * t * p1[i]
                                + 3.0 * u * t * t * p2[i]
                                + t * t * t * p3[i]
                        };
                        let d = |i: usize| {
                            3.0 * (u * u * (p1[i] - p0[i])
                                + 2.0 * u * t * (p2[i] - p1[i])
                                + t * t * (p3[i] - p2[i]))
                        };
                        w * (at(0) * d(1) - at(1) * d(0)) / 2.0
                    })
                    .sum()
            }
            GearCurve::Circle { .. } => 0.0,
        };
        if reverse { -value } else { value }
    }

    /// The area inside the drawn outline: each curve integrated in the direction the outline is
    /// walked counter-clockwise (left half from the tip down, right half up to the tip).
    fn drawn_area(outline: &GearOutline) -> f64 {
        let mut twice = 0.0;
        for piece in outline.pieces.iter().filter(|p| !p.construction) {
            let role = piece.role.split('.').nth(1).unwrap_or("");
            // Walked counter-clockwise: right half from the root to the tip, tip arc from right
            // to left, left half from the tip down to the root.
            let reverse = match role {
                "root_l" | "root_r" | "tip" => false,
                "fillet_l" | "fillet_r" => {
                    // The fillet runs R → L on the right walk and L → R on the left one; the
                    // arc's own direction is counter-clockwise from its `a`.
                    let GearCurve::Arc { a, .. } = piece.curve else {
                        unreachable!()
                    };
                    let r_first = outline.points[a].0.ends_with(".rr")
                        || outline.points[a].0.ends_with(".rl");
                    (role == "fillet_r") != r_first
                }
                "line_r" | "flank_r" => false,
                "line_l" | "flank_l" => true,
                _ => unreachable!(),
            };
            twice += swept(outline, &piece.curve, reverse);
        }
        twice / 2.0
    }

    /// The area inside the true involute outline, sampled finely (the reference of the Python
    /// add-in): exact arcs and the involute where the drawn flank is a Bézier.
    fn involute_area(g: &SpurGear) -> f64 {
        let t = half_tooth(g).unwrap();
        let radii = g.radii();
        let theta0 = g.base_half_angle();
        let samples = 4000;
        let mut left: Vec<[f64; 2]> = Vec::new();
        let angle = |p: [f64; 2]| p[0].atan2(p[1]);
        let arc = |pts: &mut Vec<[f64; 2]>, c: [f64; 2], r: f64, a0: f64, a1: f64| {
            let sweep = (a1 - a0 + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI)
                - std::f64::consts::PI;
            for i in 0..=samples {
                let a = a0 + sweep * i as f64 / samples as f64;
                pts.push([c[0] + r * a.sin(), c[1] + r * a.cos()]);
            }
        };
        let m = |p: [f64; 2]| [-p[0], p[1]];
        let (x, r, f, l, s, q) = (m(t.x), m(t.r), m(t.f), m(t.l), m(t.s), m(t.q));
        arc(&mut left, [0.0, 0.0], radii.root, angle(x), angle(r));
        let rel = |p: [f64; 2]| [p[0] - f[0], p[1] - f[1]];
        arc(
            &mut left,
            f,
            rel(r)[0].hypot(rel(r)[1]),
            angle(rel(r)),
            angle(rel(l)),
        );
        left.push(l);
        let rs = s[0].hypot(s[1]);
        for i in 0..=samples {
            let rr = rs + (radii.tip - rs) * i as f64 / samples as f64;
            let p = (radii.base / rr).min(1.0).acos();
            let a = theta0 - (p.tan() - p);
            left.push([rr * a.sin(), rr * a.cos()]);
        }
        arc(&mut left, [0.0, 0.0], radii.tip, angle(q), 0.0);
        let mut outline: Vec<[f64; 2]> = left.iter().map(|p| [-p[0], p[1]]).collect();
        outline.extend(left.iter().rev().copied());
        let twice: f64 = outline
            .windows(2)
            .map(|w| w[0][0] * w[1][1] - w[0][1] * w[1][0])
            .sum();
        f64::from(g.teeth) * twice.abs() / 2.0
    }

    /// Points from the Python reference (SketchedGears 0.18.4 with the SolidCraft plugin's
    /// Hermite handles), as magnitudes: the left point is (−x, y).
    #[test]
    fn half_tooth_matches_the_reference() {
        let t = half_tooth(&gear(24, 1.0, 0.15, 20.0, 0.0)).unwrap();
        let expect = [
            (t.x, [1.403052145, 10.657239104]),
            (t.r, [1.010191069, 10.701626729]),
            (t.f, [1.024287807, 10.850962866]),
            (t.l, [0.874771807, 10.863003034]),
            (t.s, [0.905124564, 11.239926576]),
            (t.hs, [0.907110313, 11.26458581]),
            (t.hq, [0.943475608, 11.905602588]),
            (t.q, [0.357730054, 12.995077114]),
        ];
        for (got, want) in expect {
            assert!(
                (got[0] + want[0]).abs() < 1e-8 && (got[1] - want[1]).abs() < 1e-8,
                "{got:?} vs {want:?}"
            );
        }
    }

    /// The drawn outline's exact area matches the Python reference's drawn area, and lies within
    /// the flank tolerance of the true involute's.
    #[test]
    fn outline_areas_match_the_reference() {
        let cases = [
            (gear(24, 1.0, 0.15, 20.0, 0.0), 444.152448967702),
            (gear(8, 1.0, 0.15, 20.0, 0.0), 47.315745223305214),
            (gear(100, 2.0, 0.3, 20.0, 0.1), 31316.01661005335),
            (gear(17, 1.5, 0.2, 25.0, 0.05), 498.6742895998855),
            (gear(12, 0.5, 0.1, 14.5, 0.0), 26.847110660205832),
        ];
        for (g, reference) in cases {
            let outline = spur_outline(&g, [3.0, -2.0], [3.0, 5.0]).unwrap();
            // Moved off the origin: the swept area picks up nothing for a closed outline.
            let area = drawn_area(&outline);
            let regions = testing::region_areas(&outline);
            assert_eq!(regions.len(), 1);
            assert!(
                (regions[0] - area).abs() < 1e-9 * area,
                "{regions:?} vs {area}"
            );
            assert!(
                (area - reference).abs() < 1e-7 * reference,
                "{g:?}: {area} vs {reference}"
            );
            let involute = involute_area(&g);
            assert!(
                (area - involute).abs() < 5e-4 * involute,
                "{g:?}: {area} vs involute {involute}"
            );
        }
    }

    /// The outline is closed: every point of a tooth curve is shared by exactly two curve ends,
    /// and turning the gear turns the outline without changing it.
    #[test]
    fn outline_is_closed_and_turns() {
        let g = gear(9, 2.0, 0.3, 20.0, 0.0);
        let a = spur_outline(&g, [0.0, 0.0], [0.0, 1.0]).unwrap();
        let mut ends = vec![0usize; a.points.len()];
        for p in &a.pieces {
            match p.curve {
                GearCurve::Line { a, b } | GearCurve::Arc { a, b, .. } => {
                    ends[a] += 1;
                    ends[b] += 1;
                }
                GearCurve::Bezier { pts } => {
                    ends[pts[0]] += 1;
                    ends[pts[3]] += 1;
                }
                GearCurve::Circle { .. } => {}
            }
        }
        for (i, (name, _)) in a.points.iter().enumerate() {
            let on_curve = !(name == "centre" || name.contains(".f") || name.contains(".h"));
            assert_eq!(ends[i], if on_curve { 2 } else { 0 }, "{name}");
        }
        assert_eq!(a.pieces.len(), 9 * 9 + 1);
        let b = spur_outline(&g, [0.0, 0.0], toward([0.0, 0.0], 0.0, 3.0)).unwrap();
        // Pointing along +X instead of +Y: a quarter turn clockwise.
        for (p, q) in a.points.iter().zip(&b.points) {
            assert!((p.1[1] - q.1[0]).abs() < 1e-9 && (p.1[0] + q.1[1]).abs() < 1e-9);
        }
        assert!((b.axis_end[0] - g.radii().tip).abs() < 1e-12);
    }

    #[test]
    fn refusals() {
        assert_eq!(
            half_tooth(&gear(7, 1.0, 0.15, 20.0, 0.0)),
            Err(GearRefusal::Teeth {
                least: 8,
                most: 500
            })
        );
        assert_eq!(
            half_tooth(&gear(24, 0.0, 0.15, 20.0, 0.0)),
            Err(GearRefusal::Module)
        );
        assert_eq!(
            half_tooth(&gear(24, 1.0, 0.0, 20.0, 0.0)),
            Err(GearRefusal::FilletNotPositive)
        );
        assert_eq!(
            half_tooth(&gear(24, 1.0, 0.15, 45.0, 0.0)),
            Err(GearRefusal::PressureAngle)
        );
        assert_eq!(
            half_tooth(&gear(24, 1.0, 0.15, 20.0, -0.1)),
            Err(GearRefusal::Backlash)
        );
        assert_eq!(
            half_tooth(&gear(24, f64::NAN, 0.15, 20.0, 0.0)),
            Err(GearRefusal::NotFinite)
        );
        let g = gear(24, 1.0, 0.15, 20.0, 0.0);
        let limit = fillet_limit(&g);
        assert!(limit > 0.15 && limit < 1.0, "{limit}");
        assert!(
            half_tooth(&SpurGear {
                root_fillet: limit * 0.999,
                ..g
            })
            .is_ok()
        );
        assert!(matches!(
            half_tooth(&SpurGear {
                root_fillet: limit * 1.01,
                ..g
            }),
            Err(GearRefusal::FilletTooLarge { .. })
        ));
    }

    /// Hostile inputs never panic.
    #[test]
    fn hostile_inputs_never_panic() {
        let values = [
            f64::NAN,
            f64::INFINITY,
            -1.0,
            0.0,
            1e-300,
            1e-9,
            0.5,
            1.0,
            44.0,
            1e9,
            f64::MAX,
        ];
        for teeth in [0, 1, 8, 9, 499, 500, 501, u32::MAX] {
            for &module in &values {
                for &fillet in &values {
                    for &angle in &[f64::NAN, 0.0, 0.3, 0.785, 1.0] {
                        let g = SpurGear {
                            teeth: teeth.min(600),
                            module,
                            root_fillet: fillet,
                            pressure_angle: angle,
                            backlash: 0.0,
                        };
                        if let Ok(outline) = spur_outline(&g, [0.0, 0.0], [0.0, 1.0]) {
                            assert!(
                                outline
                                    .points
                                    .iter()
                                    .all(|p| p.1.iter().all(|v| v.is_finite()))
                            );
                        }
                        let _ = fillet_limit(&g);
                    }
                }
            }
        }
    }
}
