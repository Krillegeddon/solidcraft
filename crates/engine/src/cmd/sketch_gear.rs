//! Gears in sketches: cogwheels, internal gears, racks, timing pulleys and timing belts drawn
//! from their inputs, which stay editable and may be expressions over the design's parameters.
//! A gear is a group of its curves, placed by its centre (a rack: its start) and the direction of
//! its axis; when an input changes, the gear is drawn again where it lies
//! (`solidcraft_doc::sketch_gear`).

use std::collections::BTreeMap;

use cad_values::Vec2;
use serde_json::{Value, json};
use solidcraft_doc::sketch_gear;
use solidcraft_sketch::{GearKind, Sketch, SketchGear};

use super::sketch::{edit, placed_arg};
use super::{CommandSpec, in_sketch};
use crate::params::bad;
use crate::schema::sketch_gear::{
    BeltLengthParams, BeltLengthResult, BeltParams, CogwheelParams, GearEditParams, GearResult, InternalGearParams, PulleyParams, RackParams,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

#[cfg(test)]
#[path = "sketch_gear_tests.rs"]
mod tests;

const COGWHEEL_CONTRACT: TypedContract<CogwheelParams> = TypedContract::new();
const INTERNAL_CONTRACT: TypedContract<InternalGearParams> = TypedContract::new();
const RACK_CONTRACT: TypedContract<RackParams> = TypedContract::new();
const PULLEY_CONTRACT: TypedContract<PulleyParams> = TypedContract::new();
const BELT_CONTRACT: TypedContract<BeltParams> = TypedContract::new();
const EDIT_CONTRACT: TypedContract<GearEditParams> = TypedContract::new();
const LENGTH_CONTRACT: TypedContract<BeltLengthParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("sketch.gear.cogwheel", "Cogwheel", crate::checked!("sketch.gear.cogwheel", cogwheel))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear")
        .enabled(in_sketch)
        .contract(&COGWHEEL_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "center?: [x,y] mm (default [0,0]); on?: a point's id: the centre goes there, held by a coincident constraint (wins over center); angle?: deg, which way the first tooth points (default 90, up); \
             teeth?: 8 to 500 (default 24); module?: mm (default 1); root_fillet?: mm (default 0.15, must fit the tooth); \
             pressure_angle?: deg, above 0 and below 45 (default 20); backlash?: mm, the whole backlash of the pair, each gear thinned by half (default 0); \
             each input a number or an expression over the design's parameters (\"DriveModule\", \"Z1 + 2\"), followed when the parameters change; name?: the group's name. \
             Draws an external involute spur gear (unshifted, addendum m, dedendum 1.2 m + 0.0508 mm): exact root, fillet and tip arcs, each flank one cubic Bezier within about 2 um per mm of module of the involute, \
             and a construction pitch circle. The gear is one rigid group: constrain its centre point to place it and its axis to turn it. \
             Returns gear, kind, group, centre, axis, curves, inputs, values, pitch_diameter, tip_diameter, fillet_limit",
            sketch_target_doc!(),
            created_doc!()
        )),
    CommandSpec::new("sketch.gear.internal", "Internal Gear", crate::checked!("sketch.gear.internal", internal))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear_internal")
        .enabled(in_sketch)
        .contract(&INTERNAL_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "center?, on?, angle?, name?: as in sketch.gear.cogwheel; teeth?: up to 500 and enough for the pressure angle, 34 at 20 deg (default 64); module?: mm (default 1); \
             root_fillet?: mm (default 0.15, must fit); pressure_angle?: deg (default 20); backlash?: mm, the pair's whole backlash (default 0); \
             back_thickness?: mm, the ring's back outside the root circle (default 2); each input a number or an expression over the design's parameters. \
             Draws an internal (ring) involute spur gear: teeth pointing inwards (tip circle m inside the pitch circle, root 1.2 m + 0.0508 mm outside it), exact arcs and Bezier flanks, \
             a round back and a construction pitch circle, as one rigid group. Returns as sketch.gear.cogwheel, with outer_diameter",
            sketch_target_doc!(),
            created_doc!()
        )),
    CommandSpec::new("sketch.gear.rack", "Rack", crate::checked!("sketch.gear.rack", rack))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear_rack")
        .enabled(in_sketch)
        .contract(&RACK_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "line?: a straight line's id, the pitch line: the rack's pitch line is held collinear with it; on?: a point's id, the start (where the first rising flank crosses the pitch line), \
             held there by a coincident constraint (default: the line's first end); center?: [x,y] mm, the start without a point (put on the line); \
             back?: a point's id or [x,y] off the pitch line: the back goes on its side and the teeth on the other, and it ahead of or behind the start picks which way the rack runs; a point's id also holds the back line on that point, so the back follows it; \
             angle?: deg, which way the rack runs without a line (default 0: to the right, teeth up); teeth?: 1 to 500 (default 8); module?: mm (default 1); \
             pressure_angle?: deg (default 20); backlash?: mm, the tooth's thinning on the pitch line (default 0); back_height?: expression, without a back point: a distance dimension from the pitch line to the back, beyond the 1.25 m dedendum (default: [x,y]'s distance, or 3 mm); \
             the ends and the back are sketch lines outside the rigid group, held square to the pitch line; 
             each input a number or an expression over the design's parameters; name?: the group's name. \
             Draws a straight involute rack (pitch pi m, addendum m, dedendum 1.25 m) with a solid back and a construction pitch line, as one rigid group: \
             constrain its start point to place it and its axis (along the pitch line) to turn it. Returns as sketch.gear.cogwheel, with length (the pitch line's)",
            sketch_target_doc!(),
            created_doc!()
        )),
    CommandSpec::new("sketch.gear.pulley", "Timing Pulley", crate::checked!("sketch.gear.pulley", pulley))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear_pulley")
        .enabled(in_sketch)
        .contract(&PULLEY_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "center?, on?, name?: as in sketch.gear.cogwheel; angle?: deg, which way the middle of the first land points (default 90); teeth?: 8 to 500 (default 12); \
             pitch?: mm, the belt's (default 5); belt_thickness?: mm (default 2); tooth_height?: mm (default 1.2); flank_angle?: deg, 0 to under 90 (default 20); \
             clearance?: mm, how much deeper and wider each groove is than the belt tooth (default 0.1); each input a number or an expression over the design's parameters. \
             Draws a timing pulley for the trapezoidal belt of sketch.gear.belt: grooves of exact arcs and straight flanks, the pitch circle (construction) on the belt's midline, as one rigid group. \
             Returns as sketch.gear.cogwheel (tip_diameter: the outside)",
            sketch_target_doc!(),
            created_doc!()
        )),
    CommandSpec::new("sketch.gear.belt", "Timing Belt", crate::checked!("sketch.gear.belt", belt))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear_belt")
        .enabled(in_sketch)
        .contract(&BELT_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "center?, on?, name?: as in sketch.gear.cogwheel; angle?: deg, which way the first tooth lies from the centre (default 90); teeth?: 8 to 500 (default 64); \
             pitch?: mm, along the backing's midline (default 5); thickness?: mm, the backing (default 2); tooth_height?: mm (default 1.2); flank_angle?: deg, 0 to under 90 (default 20); \
             each input a number or an expression over the design's parameters. \
             Draws a trapezoidal timing belt laid out as a ring: teeth pointing inwards (half a pitch wide at the root, straight flanks, exact tip and land arcs), its back, \
             and the construction pitch circle on its midline, as one rigid group. Returns as sketch.gear.cogwheel, with outer_diameter and length (the belt's)",
            sketch_target_doc!(),
            created_doc!()
        )),
    CommandSpec::new("sketch.gear.edit", "Edit Sketch Gear", crate::checked!("sketch.gear.edit", edit_gear))
        .icon("sketch_gear")
        .enabled(in_sketch)
        .contract(&EDIT_CONTRACT)
        .output(output_schema_for::<GearResult>)
        .params(concat!(
            "gear: a gear's id, or one of its curves, points or its axis; the inputs of its kind, as in the command that drew it (sketch.gear.cogwheel, .internal, .rack, .pulley, .belt), each kept when left out. \
             The gear is drawn again where it lies; the teeth it keeps keep their ids, as do its centre, axis and pitch circle, so what is constrained to them stays. Returns as the command that drew it",
            sketch_target_doc!(),
        )),
    CommandSpec::new("sketch.gear.length", "Belt Length", crate::checked!("sketch.gear.length", belt_length))
        .in_sketch_part()
        .at("SKETCH", "CREATE")
        .icon("sketch_gear_length")
        .enabled(in_sketch)
        .contract(&LENGTH_CONTRACT)
        .output(output_schema_for::<BeltLengthResult>)
        .params(concat!(
            "belt: a timing belt (its id, or one of its curves, points or its axis); pulleys: [two timing pulleys], the same way; line: a straight line's id between the pulleys' centres. \
             The line's ends are put on the pulleys' centres (coincident constraints, unless already there) and its length is held at the centre distance the belt wraps tight around the two pulleys (open belt, from the teeth and the pitch). \
             The length is worked out again whenever an input of the belt or either pulley changes; belt and pulleys must share their pitch. A belt has one length constraint: a second call moves it. \
             Returns belt, pulleys, line, constraint, length (mm)",
            sketch_target_doc!(),
        )),
];

/// Every input any gear kind has.
const ALL_INPUTS: &[&str] = &[
    "teeth",
    "module",
    "root_fillet",
    "pressure_angle",
    "backlash",
    "back_thickness",
    "pitch",
    "belt_thickness",
    "thickness",
    "tooth_height",
    "flank_angle",
    "clearance",
];

/// An input parameter: a number or an expression (a non-empty string).
fn input(p: &Value, cmd: &str, key: &str) -> Result<Option<String>> {
    match p.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if !s.trim().is_empty() => Ok(Some(s.trim().to_string())),
        Some(Value::Number(n)) => n
            .as_f64()
            .and_then(crate::params::finite)
            .map(|v| Some(format!("{v}")))
            .ok_or_else(|| bad(cmd, format!("`{key}` must be a finite number"))),
        Some(_) => Err(bad(cmd, format!("`{key}` must be a number or an expression"))),
    }
}

/// The inputs of a `kind` gear a call gives over `old` (or the defaults), each left out kept. An
/// input another kind has is refused.
fn inputs(p: &Value, cmd: &str, kind: GearKind, old: Option<&BTreeMap<String, String>>) -> Result<BTreeMap<String, String>> {
    let own = kind.inputs();
    if let Some(other) = ALL_INPUTS.iter().find(|k| !own.contains(k) && p.get(**k).is_some_and(|v| !v.is_null())) {
        return Err(bad(cmd, format!("a {} has no `{other}`; its inputs are {}", kind_name(kind), own.join(", "))));
    }
    let mut out = BTreeMap::new();
    for (key, default) in kind.defaults() {
        let kept = old.and_then(|o| o.get(*key).cloned()).unwrap_or_else(|| (*default).to_string());
        out.insert((*key).to_string(), input(p, cmd, key)?.unwrap_or(kept));
    }
    Ok(out)
}

/// The kind as replies and messages name it.
fn kind_name(kind: GearKind) -> &'static str {
    match kind {
        GearKind::Cogwheel => "cogwheel",
        GearKind::Internal => "internal",
        GearKind::Rack => "rack",
        GearKind::Pulley => "pulley",
        GearKind::Belt => "belt",
    }
}

/// The reply for gear `id` of `sk`.
fn reply(sk: &Sketch, id: &str, cmd: &str, info: Value) -> Result<Value> {
    let gear = sk.gear(id).ok_or_else(|| bad(cmd, format!("gear `{id}` is gone")))?;
    let group = sk.groups.iter().find(|b| b.id == gear.group).ok_or_else(|| bad(cmd, format!("gear `{id}` has lost its group")))?;
    let sizes =
        sketch_gear::outline(gear.kind, &gear.values, Vec2::ZERO, Vec2::new(0.0, 1.0), gear.flipped).map_err(|e| bad(cmd, e.to_string()))?.sizes;
    // The axis starts at the point the gear is placed by.
    let anchor = sk
        .curve_index(&group.axis)
        .and_then(|c| sk.curves.get(c))
        .and_then(|c| c.kind.ends())
        .and_then(|(a, _)| sk.points.get(a))
        .map(|p| p.id.clone())
        .ok_or_else(|| bad(cmd, format!("gear `{id}` has lost its axis")))?;
    let out = GearResult {
        gear: gear.id.clone(),
        kind: kind_name(gear.kind).into(),
        group: group.id.clone(),
        centre: anchor,
        axis: group.axis.clone(),
        curves: group.curves.clone(),
        inputs: json!(gear.inputs),
        values: json!(gear.values),
        pitch_diameter: sizes.pitch_diameter,
        tip_diameter: sizes.tip_diameter,
        outer_diameter: sizes.outer_diameter,
        length: sizes.length,
        fillet_limit: sizes.fillet_limit,
        sketch: info,
        created: None,
        param_warnings: Vec::new(),
    };
    serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))
}

fn cogwheel(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, GearKind::Cogwheel)
}

fn internal(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, GearKind::Internal)
}

fn rack(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, GearKind::Rack)
}

fn pulley(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, GearKind::Pulley)
}

fn belt(s: &mut Session, p: &Value) -> Result<Value> {
    create(s, p, GearKind::Belt)
}

/// Draw a new `kind` gear.
fn create(s: &mut Session, p: &Value, kind: GearKind) -> Result<Value> {
    let cmd = kind.command();
    let inputs = inputs(p, cmd, kind, None)?;
    let centre = match p.get("center") {
        None | Some(Value::Null) => Vec2::ZERO,
        Some(_) => placed_arg(s, p, "center", cmd)?.0,
    };
    // A rack runs to the right with its teeth up; a round gear's first tooth points up.
    let default_angle = if kind == GearKind::Rack { 0.0 } else { 90.0 };
    let angle = match p.get("angle") {
        None | Some(Value::Null) => default_angle,
        Some(v) => v.as_f64().filter(|a| a.is_finite() && a.abs() <= 1e6).ok_or_else(|| bad(cmd, "`angle` must be a number of degrees"))?,
    };
    let name = match p.get("name") {
        None | Some(Value::Null) => None,
        Some(Value::String(n)) => Some(n.clone()),
        Some(_) => return Err(bad(cmd, "`name` must be text")),
    };
    let on = match p.get("on") {
        None | Some(Value::Null) => None,
        Some(Value::String(id)) => Some(id.clone()),
        Some(_) => return Err(bad(cmd, "`on` must be a point's id")),
    };
    let line = match p.get("line") {
        None | Some(Value::Null) => None,
        Some(Value::String(id)) if kind == GearKind::Rack => Some(id.clone()),
        Some(_) if kind == GearKind::Rack => return Err(bad(cmd, "`line` must be a straight line's id")),
        Some(_) => return Err(bad(cmd, "only a rack takes a pitch line")),
    };
    let back = match p.get("back") {
        None | Some(Value::Null) => None,
        Some(_) if kind != GearKind::Rack => return Err(bad(cmd, "only a rack takes a back point")),
        Some(Value::String(id)) => Some(Err(id.clone())),
        Some(v) => Some(Ok(crate::params::vec2(v).ok_or_else(|| bad(cmd, "`back` must be a point's id or [x, y]"))?)),
    };
    let back_height = match p.get("back_height") {
        None | Some(Value::Null) => None,
        Some(_) if kind != GearKind::Rack => return Err(bad(cmd, "only a rack takes a back height")),
        Some(_) => input(p, cmd, "back_height")?,
    };
    let (id, info) = edit(s, p, cmd, false, |sk: &mut Sketch, doc| {
        let inputs = inputs.clone();
        let line = match &line {
            Some(id) => {
                let c = sk.curve_index(id).ok_or_else(|| bad(cmd, format!("unknown line `{id}`")))?;
                let ends = sk.curves.get(c).filter(|c| matches!(c.kind, solidcraft_sketch::CurveKind::Line { .. })).and_then(|c| c.kind.ends());
                let (a, b) = ends.ok_or_else(|| bad(cmd, format!("`{id}` is not a straight line")))?;
                Some((c, a, b))
            }
            None => None,
        };
        // The start: a point given, else the pitch line's first end, else the coordinates.
        let on = match &on {
            Some(id) => Some(sk.point_index(id).ok_or_else(|| bad(cmd, format!("unknown point `{id}`")))?),
            None if p.get("center").is_none_or(Value::is_null) => line.map(|(_, a, _)| a),
            None => None,
        };
        let mut centre = match on.and_then(|i| sk.point(i)) {
            Some(at) => at,
            None => centre,
        };
        let mut toward = {
            let t = cad_geom::gear::toward([centre.x, centre.y], angle.to_radians(), 1.0);
            Vec2::new(t[0], t[1])
        };
        let mut flipped = false;
        let mut drawn_height = None;
        if kind == GearKind::Rack {
            let ends = line.and_then(|(_, a, b)| Some((sk.point(a)?, sk.point(b)?))).map(|(a, b)| ([a.x, a.y], [b.x, b.y]));
            let back = match &back {
                Some(Ok(v)) => Some([v.x, v.y]),
                Some(Err(id)) => {
                    let at = sk.point_index(id).and_then(|i| sk.point(i)).ok_or_else(|| bad(cmd, format!("unknown point `{id}`")))?;
                    Some([at.x, at.y])
                }
                None => None,
            };
            let placed = cad_geom::gear::rack_placement([centre.x, centre.y], ends, angle.to_radians(), on.is_some(), back)
                .map_err(|e| bad(cmd, e.to_string()))?;
            centre = Vec2::new(placed.start[0], placed.start[1]);
            toward = Vec2::new(placed.toward[0], placed.toward[1]);
            flipped = placed.flipped;
            drawn_height = placed.back_height;
        }
        let values = sketch_gear::values(&doc.evaluation_values(), kind, &inputs).map_err(|e| bad(cmd, e.to_string()))?;
        // A new rack's back is drawn at the back point's height; constraints hold it from then on.
        let mut drawn = values.clone();
        if let Some(height) = drawn_height {
            drawn.insert("back_height".into(), height);
        }
        let outline = sketch_gear::outline(kind, &drawn, centre, toward, flipped).map_err(|e| bad(cmd, e.to_string()))?;
        let made = sk.add_gear(&outline, kind, inputs, values, flipped, name).map_err(|e| bad(cmd, e.to_string()))?;
        if kind == GearKind::Rack {
            hold_back(sk, doc, cmd, &made, back.as_ref(), drawn_height, back_height.as_deref())?;
        }
        if let Some(point) = on {
            let centre = sk.point_index(&made.centre).ok_or_else(|| bad(cmd, "the gear's centre is missing"))?;
            sk.add_constraint(solidcraft_sketch::ConstraintKind::Coincident { p: centre, q: point }, None).map_err(|e| bad(cmd, e.to_string()))?;
        }
        if let Some((line, _, _)) = line {
            let axis = sk.curve_index(&made.axis).ok_or_else(|| bad(cmd, "the rack's axis is missing"))?;
            sk.add_constraint(solidcraft_sketch::ConstraintKind::Collinear { a: axis, b: line }, None).map_err(|e| bad(cmd, e.to_string()))?;
        }
        Ok(made.gear)
    })?;
    let sk = super::sketch_store::read_for_command(s, p, cmd)?;
    reply(&sk, &id, cmd, info)
}

/// Hold a new rack's loose ends square to its pitch line and its back parallel to it, the back
/// line on the back point when one is given by id, else at a back height dimension.
fn hold_back(
    sk: &mut Sketch,
    doc: &mut solidcraft_doc::Document,
    cmd: &str,
    made: &solidcraft_sketch::GearMade,
    back: Option<&std::result::Result<Vec2, String>>,
    drawn_height: Option<f64>,
    back_height: Option<&str>,
) -> Result<()> {
    use solidcraft_sketch::ConstraintKind::{Parallel, Perpendicular, PointLineDistance, PointOnCurve};
    let curve =
        |sk: &Sketch, role: &str| sk.curve_index(&format!("{}.{role}", made.gear)).ok_or_else(|| bad(cmd, format!("the rack's {role} is missing")));
    let (axis, end_l, end_r, line) = (curve(sk, "axis")?, curve(sk, "end_l")?, curve(sk, "end_r")?, curve(sk, "back")?);
    let add = |sk: &mut Sketch, kind, param| sk.add_constraint(kind, param).map_err(|e| bad(cmd, e.to_string()));
    add(sk, Perpendicular { a: end_l, b: axis }, None)?;
    add(sk, Perpendicular { a: end_r, b: axis }, None)?;
    add(sk, Parallel { a: line, b: axis }, None)?;
    match back {
        Some(Err(point)) => {
            let p = sk.point_index(point).ok_or_else(|| bad(cmd, format!("unknown point `{point}`")))?;
            add(sk, PointOnCurve { p, c: line }, None)?;
        }
        _ => {
            let expression = match (back_height, drawn_height) {
                (Some(e), _) => e.to_string(),
                (None, Some(h)) => format!("{} mm", (h * 1e6).round() / 1e6),
                (None, None) => "3 mm".to_string(),
            };
            let corner = sk.point_index(&format!("{}.back_l", made.gear)).ok_or_else(|| bad(cmd, "the rack's back corner is missing"))?;
            let unit = solidcraft_doc::expr::length_unit_or_mm(&doc.units).to_string();
            let parameter = doc.new_model_param(&expression, &unit).map_err(|e| bad(cmd, e.to_string()))?;
            // The parameter's value replaces this before the solve.
            let value = drawn_height.unwrap_or(3.0);
            add(sk, PointLineDistance { p: corner, l: axis, value }, Some(parameter))?;
        }
    }
    Ok(())
}

/// The gear a parameter names: its id, or one of its curves, points or its axis.
fn named_gear(sk: &Sketch, name: &str) -> Option<SketchGear> {
    sk.gear(name).or_else(|| sk.gear_with(name)).cloned()
}

fn edit_gear(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "sketch.gear.edit";
    let name = p.get("gear").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`gear` must be a gear's id"))?.to_string();
    let (id, info) = edit(s, p, cmd, false, |sk: &mut Sketch, doc| {
        let gear = named_gear(sk, &name).ok_or_else(|| bad(cmd, format!("`{name}` is not a gear")))?;
        let inputs = inputs(p, cmd, gear.kind, Some(&gear.inputs))?;
        let values = sketch_gear::values(&doc.evaluation_values(), gear.kind, &inputs).map_err(|e| bad(cmd, e.to_string()))?;
        sketch_gear::redraw(sk, &gear, inputs, values).map_err(|e| bad(cmd, e.to_string()))?;
        Ok(gear.id)
    })?;
    let sk = super::sketch_store::read_for_command(s, p, cmd)?;
    reply(&sk, &id, cmd, info)
}

/// The gear `name` names, of kind `kind`.
fn gear_of(sk: &Sketch, name: &str, kind: GearKind, cmd: &str) -> Result<SketchGear> {
    let gear = named_gear(sk, name).or_else(|| sk.gear_of_group(name).cloned()).ok_or_else(|| bad(cmd, format!("`{name}` is not a gear")))?;
    if gear.kind != kind {
        return Err(bad(cmd, format!("`{name}` is a {}, not a {}", kind_name(gear.kind), kind_name(kind))));
    }
    Ok(gear)
}

fn belt_length(s: &mut Session, p: &Value) -> Result<Value> {
    use solidcraft_sketch::ConstraintKind::{Coincident, Distance, Length};
    let cmd = "sketch.gear.length";
    let text = |key: &str| p.get(key).and_then(Value::as_str).map(str::to_string);
    let belt_name = text("belt").ok_or_else(|| bad(cmd, "`belt` must be a timing belt's id"))?;
    let line_name = text("line").ok_or_else(|| bad(cmd, "`line` must be a straight line's id"))?;
    let pulley_names: Vec<String> = match p.get("pulleys").and_then(Value::as_array) {
        Some(list) if list.len() == 2 => list.iter().filter_map(Value::as_str).map(str::to_string).collect(),
        _ => Vec::new(),
    };
    if pulley_names.len() != 2 {
        return Err(bad(cmd, "`pulleys` must name two timing pulleys"));
    }
    let (out, info) = edit(s, p, cmd, false, |sk: &mut Sketch, _doc| {
        let belt = gear_of(sk, &belt_name, GearKind::Belt, cmd)?;
        let one = gear_of(sk, &pulley_names[0], GearKind::Pulley, cmd)?;
        let two = gear_of(sk, &pulley_names[1], GearKind::Pulley, cmd)?;
        if one.id == two.id {
            return Err(bad(cmd, "pick two different pulleys"));
        }
        let pulleys = [one.id.clone(), two.id.clone()];
        let line = sk.curve_index(&line_name).ok_or_else(|| bad(cmd, format!("unknown line `{line_name}`")))?;
        let line_id = sk.curves.get(line).map(|c| c.id.clone()).unwrap_or_default();
        let (a, b) = sk
            .curves
            .get(line)
            .filter(|c| matches!(c.kind, solidcraft_sketch::CurveKind::Line { .. }))
            .and_then(|c| c.kind.ends())
            .ok_or_else(|| bad(cmd, format!("`{line_name}` is not a straight line")))?;
        if sk.is_gear_reference(line) || sk.gear_with(&line_id).is_some() {
            return Err(bad(cmd, "pick a line of your own between the pulleys' centres, not a gear's curve"));
        }
        let centre =
            |sk: &Sketch, id: &str| sk.point_index(&format!("{id}.centre")).ok_or_else(|| bad(cmd, format!("pulley {id} has lost its centre")));
        let (c1, c2) = (centre(sk, &one.id)?, centre(sk, &two.id)?);
        // Each end goes to the nearer centre.
        let at = |p: usize| sk.point(p).map(|v| [v.x, v.y]).unwrap_or([0.0, 0.0]);
        let in_order = cad_geom::gear::span_ends_in_order(at(a), at(b), at(c1), at(c2));
        let pairs = if in_order { [(a, c1), (b, c2)] } else { [(a, c2), (b, c1)] };
        let length = sketch_gear::span_length(sk, &belt, &pulleys).map_err(|e| bad(cmd, e.to_string()))?;
        for (end, centre) in pairs {
            let held = end == centre
                || sk.constraints.iter().any(|c| matches!(c.kind, Coincident { p, q } if (p, q) == (end, centre) || (q, p) == (end, centre)));
            if !held {
                sk.add_constraint(Coincident { p: end, q: centre }, None).map_err(|e| bad(cmd, e.to_string()))?;
            }
        }
        // The belt's earlier length constraint goes; a length dimension already on the line is taken over.
        if let Some(old) = belt.span.as_ref() {
            sk.constraints.retain(|c| c.id != old.constraint);
        }
        let line = sk.curve_index(&line_id).ok_or_else(|| bad(cmd, "the line is gone"))?;
        let taken = sk.constraints.iter_mut().find(|c| match c.kind {
            Length { l, .. } => l == line,
            Distance { p, q, .. } => (p, q) == (a, b) || (q, p) == (a, b),
            _ => false,
        });
        let constraint = match taken {
            Some(c) => {
                c.param = None;
                c.driven = false;
                c.kind.set_value(length);
                c.id.clone()
            }
            None => sk.add_constraint(Length { l: line, value: length }, None).map_err(|e| bad(cmd, e.to_string()))?,
        };
        if let Some(g) = sk.gears.iter_mut().find(|g| g.id == belt.id) {
            g.span = Some(solidcraft_sketch::BeltSpan { pulleys: pulleys.clone(), line: line_id.clone(), constraint: constraint.clone() });
        }
        Ok(BeltLengthResult { belt: belt.id.clone(), pulleys: pulleys.to_vec(), line: line_id.clone(), constraint, length, sketch: Value::Null })
    })?;
    let out = BeltLengthResult { sketch: info, ..out };
    serde_json::to_value(out).map_err(|e| EngineError::Other(e.to_string()))
}
