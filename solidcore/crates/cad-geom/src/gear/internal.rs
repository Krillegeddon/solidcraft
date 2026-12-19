//! Internal (ring) gears: the cogwheel's tooth turned inside out. One tooth points along +Y towards
//! the centre: its tip arc lies inside, on the tip circle `rp − m`, and its root arc outside, on
//! the root circle `rp + 1.2·m + 0.0508 mm` (the cogwheel's dedendum, so a pinion's tip clearance
//! in the ring equals a cogwheel pair's). The flank is the involute from the tip up to `rp + m`,
//! the highest radius a standard pinion's tip reaches; above it a straight line along the flank's
//! tangent and the root fillet reach the root circle. A plain circle `back_thickness` outside the
//! root circle is the ring's back.
//!
//! The left flank's polar angle from +Y is `θ0 + inv(α_r)` with `θ0 = π/(2z) − b/(2d) − inv(α)`:
//! the tooth widens outwards. Backlash is the whole backlash of the pair; this gear is thinned by
//! half of it. The tip must lie outside the base circle, which takes enough teeth (34 at 20°).

use super::{
    DEDENDUM_EXTRA, DEDENDUM_FACTOR, FILLET_MARGIN, GearOutline, GearRefusal, GearSizes,
    INVOLUTE_SEGS, LIMIT_STEPS, LINE_MARGIN, MAX_LENGTH, MIN_START_HANDLE, SpurGear, pattern, roll,
};
use crate::det::DetMath;

/// The inputs of an internal involute spur gear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InternalGear {
    /// Teeth, module, root fillet, pressure angle and backlash, as a cogwheel's; the number of
    /// teeth must also reach [`minimum_teeth`].
    pub gear: SpurGear,
    /// How far the ring's back lies outside the root circle (mm), above zero.
    pub back_thickness: f64,
}

/// The fewest teeth an internal gear takes at `pressure_angle` (radians): with fewer, its tooth
/// tips would lie inside the base circle, where there is no involute.
pub fn minimum_teeth(pressure_angle: f64) -> u32 {
    let cos = pressure_angle.det_cos();
    if !(cos < 1.0) || !cos.is_finite() {
        return u32::MAX;
    }
    let least = (2.0 / (1.0 - cos)).floor() + 1.0;
    if least < f64::from(u32::MAX) {
        (least as u32).max(super::MIN_TEETH)
    } else {
        u32::MAX
    }
}

/// The circles of an internal gear (radii, mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InternalRadii {
    /// Half the pitch diameter `m·z`.
    pub pitch: f64,
    /// The base circle.
    pub base: f64,
    /// The tip circle, inside the pitch circle.
    pub tip: f64,
    /// The root circle, outside the pitch circle.
    pub root: f64,
    /// Where the involute flank starts: the highest radius a standard pinion reaches.
    pub flank_start: f64,
    /// The ring's back.
    pub outer: f64,
}

impl InternalGear {
    /// The gear's circles.
    pub fn radii(&self) -> InternalRadii {
        let g = &self.gear;
        let pitch = g.module * f64::from(g.teeth) / 2.0;
        let root = pitch + DEDENDUM_FACTOR * g.module + DEDENDUM_EXTRA;
        InternalRadii {
            pitch,
            base: pitch * g.pressure_angle.det_cos(),
            tip: pitch - g.module,
            root,
            flank_start: pitch + g.module,
            outer: root + self.back_thickness,
        }
    }

    fn check_inputs(&self) -> Result<(), GearRefusal> {
        self.gear.check_inputs()?;
        if !self.back_thickness.is_finite() {
            return Err(GearRefusal::NotFinite);
        }
        if !(self.back_thickness > 0.0 && self.back_thickness <= MAX_LENGTH) {
            return Err(GearRefusal::BackThickness);
        }
        let least = minimum_teeth(self.gear.pressure_angle);
        if self.gear.teeth < least {
            return Err(GearRefusal::TooFewInternalTeeth { least });
        }
        Ok(())
    }

    /// Half the tooth's angle at the base circle (radians from the tooth's middle).
    fn base_half_angle(&self) -> f64 {
        let g = &self.gear;
        let z = f64::from(g.teeth);
        let d = g.module * z;
        let alpha = g.pressure_angle;
        std::f64::consts::PI / (2.0 * z) - g.backlash / (2.0 * d) - (alpha.det_tan() - alpha)
    }
}

/// Where the left flank's involute lies at radius `r`: the polar angle from the tooth's middle
/// towards the left, and the direction of its outward tangent there.
fn involute_at(r: f64, base: f64, theta0: f64) -> (f64, f64) {
    let psi = theta0 + roll(r, base);
    (psi - (base / r).min(1.0).det_acos(), psi)
}

/// The flank start `S` and the root fillet that joins it to the root circle, as magnitudes (x to
/// the left, y along the tooth).
struct Fillet {
    s: [f64; 2],
    psi: f64,
    f: [f64; 2],
    l: [f64; 2],
    r: [f64; 2],
    /// The straight line's length from the fillet to `S`.
    line: f64,
}

fn fillet(g: &InternalGear, fillet: f64) -> Option<Fillet> {
    let radii = g.radii();
    let theta0 = g.base_half_angle();
    let (angle, psi) = involute_at(radii.flank_start, radii.base, theta0);
    let (sin_a, cos_a) = angle.det_sin_cos();
    let s = [radii.flank_start * sin_a, radii.flank_start * cos_a];
    let (sin_p, cos_p) = psi.det_sin_cos();
    let sn = s[0] * cos_p - s[1] * sin_p;
    let sd = s[0] * sin_p + s[1] * cos_p;
    let c = sn + fillet;
    // The fillet lies inside the root circle: its centre is `root − fillet` from the centre.
    let inner = radii.root - fillet;
    let u2 = inner * inner - c * c;
    if !(fillet < radii.root) || !(u2 > 0.0) || !(inner > 0.0) {
        return None;
    }
    let u = u2.sqrt();
    let f = [c * cos_p + u * sin_p, u * cos_p - c * sin_p];
    let l = [sn * cos_p + u * sin_p, u * cos_p - sn * sin_p];
    let share = radii.root / inner;
    Some(Fillet {
        s,
        psi,
        f,
        l,
        r: [f[0] * share, f[1] * share],
        line: u - sd,
    })
}

fn fillet_fits(g: &InternalGear, radius: f64) -> bool {
    fillet(g, radius).is_some_and(|f| {
        f.line >= LINE_MARGIN * g.gear.module / 2.0
            && f.f[0].det_atan2(f.f[1])
                <= FILLET_MARGIN * std::f64::consts::PI / f64::from(g.gear.teeth)
    })
}

/// The largest root fillet radius (mm) that fits an internal gear of these inputs (its own
/// `root_fillet` is not read); zero when none does.
pub fn internal_fillet_limit(g: &InternalGear) -> f64 {
    let (mut low, mut high) = (0.0, g.gear.module);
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

/// The left half of an internal tooth pointing along +Y towards the centre, in the order of
/// [`super::HalfTooth`]: `x` and `r` on the root circle, `q` on the tip circle.
pub fn internal_half_tooth(g: &InternalGear) -> Result<super::HalfTooth, GearRefusal> {
    g.check_inputs()?;
    let radii = g.radii();
    let theta0 = g.base_half_angle();
    if !fillet_fits(g, g.gear.root_fillet) {
        return Err(GearRefusal::FilletTooLarge {
            limit: internal_fillet_limit(g),
        });
    }
    let start = fillet(g, g.gear.root_fillet).ok_or(GearRefusal::FilletTooLarge { limit: 0.0 })?;
    let (sin_x, cos_x) = (std::f64::consts::PI / f64::from(g.gear.teeth)).det_sin_cos();
    let x = [radii.root * sin_x, radii.root * cos_x];
    let (tip_angle, tip_psi) = involute_at(radii.tip, radii.base, theta0);
    if !(tip_angle > 0.0) {
        return Err(GearRefusal::NoTip);
    }
    let (sin_q, cos_q) = tip_angle.det_sin_cos();
    let q = [radii.tip * sin_q, radii.tip * cos_q];
    // Hermite in the roll angle t, from S (outside) inwards to Q: |dP/dt| = base·t.
    let (t_s, t_q) = (
        roll(radii.flank_start, radii.base),
        roll(radii.tip, radii.base),
    );
    let dt = t_s - t_q;
    let start_length = radii.base * t_s.max(MIN_START_HANDLE * t_q) * dt / 3.0;
    let end_length = radii.base * t_q * dt / 3.0;
    let (sin_s, cos_s) = start.psi.det_sin_cos();
    let (sin_t, cos_t) = tip_psi.det_sin_cos();
    // The handles point along the flank from S towards Q: inwards.
    let hs = [
        start.s[0] - start_length * sin_s,
        start.s[1] - start_length * cos_s,
    ];
    let hq = [q[0] + end_length * sin_t, q[1] + end_length * cos_t];
    let left = |p: [f64; 2]| [-p[0], p[1]];
    let tooth = super::HalfTooth {
        x: left(x),
        r: left(start.r),
        f: left(start.f),
        l: left(start.l),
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

/// The outline of internal gear `g` with its centre at `origin` and its first tooth pointing
/// towards `toward` (from the ring towards the centre along that line): the teeth, the ring's
/// back (`outer`) and a construction pitch circle.
pub fn internal_outline(
    g: &InternalGear,
    origin: [f64; 2],
    toward: [f64; 2],
) -> Result<GearOutline, GearRefusal> {
    let tooth = internal_half_tooth(g)?;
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
        outer_diameter: Some(2.0 * radii.outer),
        fillet_limit: Some(internal_fillet_limit(g)),
        ..GearSizes::default()
    };
    pattern(
        g.gear.teeth,
        origin,
        toward,
        tooth.x,
        &named,
        &INVOLUTE_SEGS,
        &[("outer", radii.outer, false), ("pitch", radii.pitch, true)],
        radii.tip,
        sizes,
    )
}

#[cfg(test)]
mod tests {
    use super::super::testing::region_areas;
    use super::*;

    fn ring(
        teeth: u32,
        module: f64,
        fillet: f64,
        degrees: f64,
        backlash: f64,
        back: f64,
    ) -> InternalGear {
        InternalGear {
            gear: SpurGear {
                teeth,
                module,
                root_fillet: fillet,
                pressure_angle: degrees.to_radians(),
                backlash,
            },
            back_thickness: back,
        }
    }

    /// Points from the Python reference (SketchedGears 0.18.4 with the SolidCraft plugin's
    /// Hermite handles), as magnitudes: the left point is (−x, y).
    #[test]
    fn half_tooth_matches_the_reference() {
        let t = internal_half_tooth(&ring(64, 1.0, 0.15, 20.0, 0.0, 2.0)).unwrap();
        let expect = [
            (t.x, [1.6315394255261109, 33.210747955186946]),
            (t.r, [1.445111728956301, 33.219382184664916]),
            (t.f, [1.4385925847750047, 33.069523915760115]),
            (t.l, [1.3042981879801507, 33.136344683411394]),
            (t.s, [1.2251377104215153, 32.977250303663936]),
            (t.hs, [0.8184844258883627, 32.15997059451681]),
            (t.hq, [0.585772469797605, 31.485657000446757]),
            (t.q, [0.455561147686562, 30.996652465076266]),
        ];
        for (got, want) in expect {
            assert!(
                (got[0] + want[0]).abs() < 1e-8 && (got[1] - want[1]).abs() < 1e-8,
                "{got:?} vs {want:?}"
            );
        }
    }

    /// The two regions (the ring and the space inside its teeth) match the Python reference's
    /// drawn areas.
    #[test]
    fn regions_match_the_reference() {
        let cases = [
            (
                ring(64, 1.0, 0.15, 20.0, 0.0, 2.0),
                3226.1335746820805,
                677.6688347803702,
            ),
            (
                ring(40, 1.5, 0.2, 20.0, 0.1, 2.0),
                2843.9498727782193,
                755.9278262084104,
            ),
            (
                ring(100, 0.5, 0.05, 25.0, 0.0, 3.0),
                1966.6558657135529,
                612.1780828055144,
            ),
            (
                ring(34, 1.0, 0.1, 20.0, 0.0, 2.0),
                911.4891196686564,
                376.8620074566044,
            ),
        ];
        for (g, inside, material) in cases {
            let outline = internal_outline(&g, [4.0, -1.0], [4.0, 3.0]).unwrap();
            let areas = region_areas(&outline);
            assert_eq!(areas.len(), 2, "{g:?}");
            let outer = std::f64::consts::PI * g.radii().outer.powi(2);
            assert!((areas[0] - outer).abs() < 1e-9 * outer, "{g:?}: {areas:?}");
            assert!(
                (areas[1] - inside).abs() < 1e-7 * inside,
                "{g:?}: {} vs {inside}",
                areas[1]
            );
            assert!(
                ((areas[0] - areas[1]) - material).abs() < 1e-6 * material,
                "{g:?}"
            );
        }
    }

    #[test]
    fn refusals() {
        assert_eq!(minimum_teeth(20f64.to_radians()), 34);
        assert_eq!(
            internal_half_tooth(&ring(33, 1.0, 0.1, 20.0, 0.0, 2.0)),
            Err(GearRefusal::TooFewInternalTeeth { least: 34 })
        );
        assert_eq!(
            internal_half_tooth(&ring(64, 1.0, 0.15, 20.0, 0.0, 0.0)),
            Err(GearRefusal::BackThickness)
        );
        let g = ring(64, 1.0, 0.15, 20.0, 0.0, 2.0);
        let limit = internal_fillet_limit(&g);
        assert!(limit > 0.15 && limit < 1.0, "{limit}");
        let mut big = g;
        big.gear.root_fillet = limit * 1.01;
        assert!(matches!(
            internal_half_tooth(&big),
            Err(GearRefusal::FilletTooLarge { .. })
        ));
        big.gear.root_fillet = limit * 0.999;
        assert!(internal_half_tooth(&big).is_ok());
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
        for teeth in [0, 8, 34, 500, u32::MAX] {
            for &module in &values {
                for &back in &values {
                    for &angle in &[f64::NAN, 0.0, 0.35, 0.785, 1.0] {
                        let g = ring(teeth.min(600), module, 0.1, angle.to_degrees(), 0.0, back);
                        if let Ok(o) = internal_outline(&g, [0.0, 0.0], [0.0, 1.0]) {
                            assert!(o.points.iter().all(|p| p.1.iter().all(|v| v.is_finite())));
                        }
                        let _ = internal_fillet_limit(&g);
                        let _ = minimum_teeth(angle);
                    }
                }
            }
        }
    }
}
