//! Gears in sketches (cogwheels, internal gears, racks, timing pulleys and belts): their inputs are expressions over the design's parameters, worked out here
//! before every solve (`Document::apply_gear_values`). When a value changed, the gear is drawn
//! again where its axis lies now; the outline itself comes from `cad_geom::gear`.

use std::collections::BTreeMap;

use cad_geom::gear::{
    Belt, GearOutline, GearRefusal, InternalGear, Pulley, Rack, SpurGear, belt_outline, internal_outline, pulley_outline, rack_outline, spur_outline,
};
use cad_values::Vec2;
use solidcraft_sketch::{GearKind, Sketch, SketchGear};

use crate::expr::{Kind, Value};
use crate::{DocError, Result};

/// The unit each gear input is worked out in.
fn input_kind(key: &str) -> Result<Kind> {
    match key {
        "teeth" => Ok(Kind::Unitless),
        "module" | "root_fillet" | "backlash" | "back_thickness" | "pitch" | "belt_thickness" | "thickness" | "tooth_height" | "clearance" => {
            Ok(Kind::Length)
        }
        "pressure_angle" | "flank_angle" => Ok(Kind::Angle),
        _ => Err(DocError::Invalid(format!("unknown gear input `{key}`"))),
    }
}

/// The values of a gear's inputs over the design's parameters: lengths in mm, the pressure angle
/// in degrees and the number of teeth as a count.
pub fn values(vals: &BTreeMap<String, Value>, kind: GearKind, inputs: &BTreeMap<String, String>) -> Result<BTreeMap<String, f64>> {
    let mut out = BTreeMap::new();
    for key in kind.inputs() {
        let expression = inputs.get(key).ok_or_else(|| DocError::Invalid(format!("the gear has no `{key}`")))?;
        let unit = input_kind(key)?;
        let v = crate::eval::val(vals, expression, unit).map_err(|e| DocError::Expr(format!("gear {key}: {e}")))?;
        let v = if unit == Kind::Angle { v.to_degrees() } else { v };
        if !v.is_finite() {
            return Err(DocError::Invalid(format!("the gear's {key} is not a number")));
        }
        out.insert(key.to_string(), v);
    }
    Ok(out)
}

/// A value of these values (see [`values`]).
fn get(values: &BTreeMap<String, f64>, key: &str) -> Result<f64> {
    values.get(key).copied().ok_or_else(|| DocError::Invalid(format!("the gear has no `{key}`")))
}

/// The number of teeth of these values, a whole number from `least` to `most`.
fn teeth(values: &BTreeMap<String, f64>, least: u32, most: u32) -> Result<u32> {
    let teeth = get(values, "teeth")?;
    if teeth.fract() != 0.0 || !(f64::from(least)..=f64::from(most)).contains(&teeth) {
        return Err(DocError::Invalid(GearRefusal::Teeth { least, most }.to_string()));
    }
    Ok(teeth as u32)
}

/// The cogwheel of these values (see [`values`]); also the involute part of an internal gear,
/// whose teeth are checked again against its own range.
pub fn spur(values: &BTreeMap<String, f64>) -> Result<SpurGear> {
    let most = cad_geom::gear::MAX_TEETH;
    Ok(SpurGear {
        teeth: teeth(values, cad_geom::gear::MIN_TEETH, most)?,
        module: get(values, "module")?,
        root_fillet: get(values, "root_fillet")?,
        pressure_angle: get(values, "pressure_angle")?.to_radians(),
        backlash: get(values, "backlash")?,
    })
}

/// The outline of a gear of these values with its centre (a rack: its start) at `origin` and its
/// first tooth (a rack: its travel) pointing towards `toward`; a `flipped` rack's teeth stand on
/// the travel's right.
pub fn outline(kind: GearKind, values: &BTreeMap<String, f64>, origin: Vec2, toward: Vec2, flipped: bool) -> Result<GearOutline> {
    let (o, t) = ([origin.x, origin.y], [toward.x, toward.y]);
    let drawn = match kind {
        GearKind::Cogwheel => spur_outline(&spur(values)?, o, t),
        GearKind::Internal => internal_outline(&InternalGear { gear: spur(values)?, back_thickness: get(values, "back_thickness")? }, o, t),
        GearKind::Rack => rack_outline(
            &Rack {
                teeth: teeth(values, cad_geom::gear::MIN_RACK_TEETH, cad_geom::gear::MAX_RACK_TEETH)?,
                module: get(values, "module")?,
                pressure_angle: get(values, "pressure_angle")?.to_radians(),
                backlash: get(values, "backlash")?,
                // The back is loose geometry held by constraints; a new rack's is drawn here.
                back_height: values.get("back_height").copied().unwrap_or(cad_geom::gear::RACK_DEDENDUM * get(values, "module")? + 2.0),
                flipped,
            },
            o,
            t,
        ),
        GearKind::Pulley => pulley_outline(
            &Pulley {
                teeth: teeth(values, cad_geom::gear::MIN_TIMING_TEETH, cad_geom::gear::MAX_TIMING_TEETH)?,
                pitch: get(values, "pitch")?,
                belt_thickness: get(values, "belt_thickness")?,
                tooth_height: get(values, "tooth_height")?,
                flank_angle: get(values, "flank_angle")?.to_radians(),
                clearance: get(values, "clearance")?,
            },
            o,
            t,
        ),
        GearKind::Belt => belt_outline(
            &Belt {
                teeth: teeth(values, cad_geom::gear::MIN_TIMING_TEETH, cad_geom::gear::MAX_TIMING_TEETH)?,
                pitch: get(values, "pitch")?,
                thickness: get(values, "thickness")?,
                tooth_height: get(values, "tooth_height")?,
                flank_angle: get(values, "flank_angle")?.to_radians(),
            },
            o,
            t,
        ),
    };
    drawn.map_err(|e| DocError::Invalid(e.to_string()))
}

/// Draw gear `gear` of `sk` again with these inputs and values, where its axis lies now.
pub fn redraw(sk: &mut Sketch, gear: &SketchGear, inputs: BTreeMap<String, String>, values: BTreeMap<String, f64>) -> Result<()> {
    let (origin, toward) = sk.gear_axis(&gear.id).ok_or_else(|| DocError::Invalid(format!("gear {} has lost its axis", gear.id)))?;
    let outline = outline(gear.kind, &values, origin, toward, gear.flipped)?;
    sk.replace_gear(&gear.id, &outline, inputs, values)?;
    Ok(())
}

impl crate::Document {
    /// Work out every gear's inputs over the design's parameters, and draw again (in place) the
    /// gears whose values changed. A gear whose group is gone is left as it is.
    pub fn apply_gear_values(&self, vals: &BTreeMap<String, Value>, sk: &mut Sketch) -> Result<()> {
        for k in 0..sk.gears.len() {
            let Some(gear) = sk.gears.get(k).cloned() else { continue };
            let now = values(vals, gear.kind, &gear.inputs).map_err(|e| DocError::Expr(format!("gear {}: {e}", gear.id)))?;
            if now == gear.values {
                continue;
            }
            redraw(sk, &gear, gear.inputs.clone(), now).map_err(|e| DocError::Invalid(format!("gear {}: {e}", gear.id)))?;
        }
        apply_belt_spans(sk)
    }
}

/// The centre distance belt `belt` of `sk` holds its two pulleys at (mm), from their values now.
pub fn span_length(sk: &Sketch, belt: &SketchGear, pulleys: &[String; 2]) -> Result<f64> {
    let gear = |id: &str| sk.gear(id).ok_or_else(|| DocError::Invalid(format!("pulley {id} is gone")));
    let (one, two) = (gear(&pulleys[0])?, gear(&pulleys[1])?);
    if belt.kind != GearKind::Belt || one.kind != GearKind::Pulley || two.kind != GearKind::Pulley {
        return Err(DocError::Invalid("a length constraint takes a timing belt and two timing pulleys".into()));
    }
    let pitch = get(&belt.values, "pitch")?;
    let same = |g: &SketchGear| get(&g.values, "pitch").map(|p| (p - pitch).abs() <= 1e-9 * pitch.abs().max(1.0));
    if !same(one)? || !same(two)? {
        return Err(DocError::Invalid(GearRefusal::PitchMismatch.to_string()));
    }
    cad_geom::gear::belt_centre_distance(pitch, get(&belt.values, "teeth")?, get(&one.values, "teeth")?, get(&two.values, "teeth")?)
        .map_err(|e| DocError::Invalid(e.to_string()))
}

/// Set every belt's length constraint to the centre distance its belt and pulleys give now. A
/// constraint whose line or dimension is gone is left out; one whose pulley is gone too.
fn apply_belt_spans(sk: &mut Sketch) -> Result<()> {
    let spans: Vec<(SketchGear, solidcraft_sketch::BeltSpan)> = sk.gears.iter().filter_map(|g| g.span.clone().map(|s| (g.clone(), s))).collect();
    for (belt, span) in spans {
        if span.pulleys.iter().any(|p| sk.gear(p).is_none()) {
            continue;
        }
        let Some(k) = sk.constraints.iter().position(|c| c.id == span.constraint) else { continue };
        let length = span_length(sk, &belt, &span.pulleys).map_err(|e| DocError::Invalid(format!("belt {}: {e}", belt.id)))?;
        if let Some(c) = sk.constraints.get_mut(k) {
            c.kind.set_value(length);
        }
    }
    Ok(())
}
