//! Contracts and result types for the commands in `cmd/sketch_gear.rs`.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::sketch_ends::SketchTarget;
use super::sketch_equation::Formula;
use super::sketch_shapes::CornerPoint;

/// Draw a cogwheel: an external involute spur gear whose inputs stay editable.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct CogwheelParams {
    /// The gear's centre, as [x, y] or {x, y} in mm. Default [0, 0].
    #[serde(default)]
    pub center: Option<CornerPoint>,
    /// A point of the sketch (its id) to put the centre on: the gear's centre is placed there and
    /// held there by a coincident constraint. Wins over `center`.
    #[serde(default)]
    pub on: Option<String>,
    /// Which way the first tooth points, in degrees counter-clockwise from sketch +X. Default 90
    /// (up).
    #[serde(default)]
    pub angle: Option<f64>,
    /// The number of teeth, 8 to 500: a whole number or an expression over the design's
    /// parameters. Default 24.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The module (the pitch diameter over the number of teeth), above 0 and at most 100 mm: a
    /// length or an expression. Default 1 mm.
    #[serde(default)]
    pub module: Option<Formula>,
    /// The radius of the fillet at each tooth's root, above 0: a length or an expression. It must
    /// fit the tooth. Default 0.15 mm.
    #[serde(default)]
    pub root_fillet: Option<Formula>,
    /// The pressure angle, above 0 and below 45 degrees: an angle or an expression. Default 20 deg.
    #[serde(default)]
    pub pressure_angle: Option<Formula>,
    /// The whole backlash of the gear pair, 0 or more: each gear is thinned by half of it. A
    /// length or an expression. Default 0 mm.
    #[serde(default)]
    pub backlash: Option<Formula>,
    /// The name of the gear's group, shown in the browser. Default none.
    #[serde(default)]
    pub name: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// Draw an internal (ring) gear: involute teeth pointing inwards and a round back.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct InternalGearParams {
    /// The gear's centre, as [x, y] or {x, y} in mm. Default [0, 0].
    #[serde(default)]
    pub center: Option<CornerPoint>,
    /// A point of the sketch (its id) to put the centre on, held there by a coincident
    /// constraint. Wins over `center`.
    #[serde(default)]
    pub on: Option<String>,
    /// Which way the first tooth lies from the centre, in degrees counter-clockwise from sketch
    /// +X. Default 90 (up).
    #[serde(default)]
    pub angle: Option<f64>,
    /// The number of teeth, up to 500 and enough for the pressure angle (34 at 20 degrees): a
    /// whole number or an expression. Default 64.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The module, above 0 and at most 100 mm. Default 1 mm.
    #[serde(default)]
    pub module: Option<Formula>,
    /// The radius of the fillet at each tooth's root, above 0; it must fit. Default 0.15 mm.
    #[serde(default)]
    pub root_fillet: Option<Formula>,
    /// The pressure angle, above 0 and below 45 degrees. Default 20 deg.
    #[serde(default)]
    pub pressure_angle: Option<Formula>,
    /// The whole backlash of the gear pair, 0 or more. Default 0 mm.
    #[serde(default)]
    pub backlash: Option<Formula>,
    /// How far the ring's back lies outside the root circle, above 0. Default 2 mm.
    #[serde(default)]
    pub back_thickness: Option<Formula>,
    /// The name of the gear's group. Default none.
    #[serde(default)]
    pub name: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// Draw a rack: a straight row of involute teeth with a solid back.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct RackParams {
    /// The pitch line: a straight line of the sketch (its id). The rack's pitch line is held
    /// collinear with it, so the rack slides along it and follows it. Default none.
    #[serde(default)]
    pub line: Option<String>,
    /// The start: a point of the sketch (its id) where the first rising flank crosses the pitch
    /// line, held there by a coincident constraint. Default: the pitch line's first end, or
    /// `center`.
    #[serde(default)]
    pub on: Option<String>,
    /// The start as [x, y] or {x, y} in mm, when no point is given; put on the pitch line when one
    /// is. Default [0, 0].
    #[serde(default)]
    pub center: Option<CornerPoint>,
    /// The back point: a point's id or [x, y] mm off the pitch line, on the side the back goes.
    /// Its side picks the side of the back (the teeth stand on the other), whether it lies ahead
    /// of or behind the start picks which way the rack runs, and its distance from the pitch line
    /// is the back height unless `back_height` is given. Default: the back on the right of the
    /// travel.
    #[serde(default)]
    pub back: Option<Value>,
    /// Which way the rack runs, in degrees counter-clockwise from sketch +X, when no pitch line is
    /// given. Default 0 (to the right).
    #[serde(default)]
    pub angle: Option<f64>,
    /// The number of teeth, 1 to 500. Default 8.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The module (the pitch over pi), above 0 and at most 100 mm. Default 1 mm.
    #[serde(default)]
    pub module: Option<Formula>,
    /// The pressure angle, above 0 and below 45 degrees. Default 20 deg.
    #[serde(default)]
    pub pressure_angle: Option<Formula>,
    /// The backlash: the tooth is this much thinner on the pitch line than half the pitch.
    /// Default 0 mm.
    #[serde(default)]
    pub backlash: Option<Formula>,
    /// Without a back point: the distance dimension from the pitch line to the back, more than
    /// the dedendum (1.25 x module), a length or an expression. Default: an [x, y] back's
    /// distance, or 3 mm.
    #[serde(default)]
    pub back_height: Option<Formula>,
    /// The name of the rack's group. Default none.
    #[serde(default)]
    pub name: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// Draw a timing pulley for a trapezoidal timing belt.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PulleyParams {
    /// The pulley's centre, as [x, y] or {x, y} in mm. Default [0, 0].
    #[serde(default)]
    pub center: Option<CornerPoint>,
    /// A point of the sketch (its id) to put the centre on, held there by a coincident
    /// constraint. Wins over `center`.
    #[serde(default)]
    pub on: Option<String>,
    /// Which way the middle of the first land points, in degrees counter-clockwise from sketch
    /// +X. Default 90 (up).
    #[serde(default)]
    pub angle: Option<f64>,
    /// The number of teeth (grooves), 8 to 500. Default 12.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The belt's pitch, above 0. Default 5 mm.
    #[serde(default)]
    pub pitch: Option<Formula>,
    /// The belt's backing thickness, above 0. Default 2 mm.
    #[serde(default)]
    pub belt_thickness: Option<Formula>,
    /// The belt's tooth height, above 0. Default 1.2 mm.
    #[serde(default)]
    pub tooth_height: Option<Formula>,
    /// The belt's flank angle, from 0 up to 90 degrees. Default 20 deg.
    #[serde(default)]
    pub flank_angle: Option<Formula>,
    /// How much deeper and wider each groove is than the belt tooth, 0 or more and under a quarter
    /// of the pitch. Default 0.1 mm.
    #[serde(default)]
    pub clearance: Option<Formula>,
    /// The name of the pulley's group. Default none.
    #[serde(default)]
    pub name: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// Draw a trapezoidal timing belt, laid out as a ring.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BeltParams {
    /// The ring's centre, as [x, y] or {x, y} in mm. Default [0, 0].
    #[serde(default)]
    pub center: Option<CornerPoint>,
    /// A point of the sketch (its id) to put the centre on, held there by a coincident
    /// constraint. Wins over `center`.
    #[serde(default)]
    pub on: Option<String>,
    /// Which way the first tooth lies from the centre, in degrees counter-clockwise from sketch
    /// +X. Default 90 (up).
    #[serde(default)]
    pub angle: Option<f64>,
    /// The number of teeth, 8 to 500. Default 64.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The pitch along the backing's midline, above 0. Default 5 mm.
    #[serde(default)]
    pub pitch: Option<Formula>,
    /// The backing thickness, above 0. Default 2 mm.
    #[serde(default)]
    pub thickness: Option<Formula>,
    /// The tooth height, above 0. Default 1.2 mm.
    #[serde(default)]
    pub tooth_height: Option<Formula>,
    /// The flank angle, from 0 up to 90 degrees. Default 20 deg.
    #[serde(default)]
    pub flank_angle: Option<Formula>,
    /// The name of the belt's group. Default none.
    #[serde(default)]
    pub name: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// Change a gear's inputs; each left out is kept. Only the inputs of the gear's kind are taken.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct GearEditParams {
    /// The gear: its id (`gear1`, `rack1`), or the id of one of its curves, points or its axis.
    /// Required.
    #[serde(default)]
    pub gear: Option<String>,
    /// The number of teeth.
    #[serde(default)]
    pub teeth: Option<Formula>,
    /// The module (cogwheel, internal gear, rack).
    #[serde(default)]
    pub module: Option<Formula>,
    /// The root fillet radius (cogwheel, internal gear).
    #[serde(default)]
    pub root_fillet: Option<Formula>,
    /// The pressure angle (cogwheel, internal gear, rack).
    #[serde(default)]
    pub pressure_angle: Option<Formula>,
    /// The backlash (cogwheel, internal gear, rack).
    #[serde(default)]
    pub backlash: Option<Formula>,
    /// The back thickness (internal gear).
    #[serde(default)]
    pub back_thickness: Option<Formula>,
    /// The pitch (pulley, belt).
    #[serde(default)]
    pub pitch: Option<Formula>,
    /// The belt thickness (pulley).
    #[serde(default)]
    pub belt_thickness: Option<Formula>,
    /// The thickness (belt).
    #[serde(default)]
    pub thickness: Option<Formula>,
    /// The tooth height (pulley, belt).
    #[serde(default)]
    pub tooth_height: Option<Formula>,
    /// The flank angle (pulley, belt).
    #[serde(default)]
    pub flank_angle: Option<Formula>,
    /// The clearance (pulley).
    #[serde(default)]
    pub clearance: Option<Formula>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// What the sketch gear commands return.
#[derive(Debug, Serialize, JsonSchema)]
pub struct GearResult {
    /// The gear's id.
    pub gear: String,
    /// Its kind: cogwheel, internal, rack, pulley or belt.
    pub kind: String,
    /// The group that holds its curves.
    pub group: String,
    /// The id of the point it is placed by (its centre, or a rack's start): constrain it to place
    /// the gear.
    pub centre: String,
    /// Its axis line's id, from that point towards the first tooth (a rack: along its pitch
    /// line): constrain its direction to turn the gear.
    pub axis: String,
    /// Every curve the gear has, the construction pitch circle or line last.
    pub curves: Vec<String>,
    /// Each input's expression, by name.
    pub inputs: Value,
    /// Each input's value: lengths in mm, angles in degrees, the number of teeth.
    pub values: Value,
    /// The pitch diameter (mm): meshing gears' pitch circles touch; a belt's midline.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_diameter: Option<f64>,
    /// The diameter at the teeth's tips (mm): outside for a cogwheel or pulley, inside for an
    /// internal gear or a belt.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_diameter: Option<f64>,
    /// The diameter of the back of an internal gear or belt (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub outer_diameter: Option<f64>,
    /// A rack's pitch line length, or a belt's length (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length: Option<f64>,
    /// The largest root fillet radius these inputs take (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fillet_limit: Option<f64>,
    /// The sketch's solve: `{solved, dof}`.
    pub sketch: Value,
    /// What it added: `{points, curves, constraints, dimensions}`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub created: Option<Value>,
    /// In the warn parameter-check mode: what the call's parameters got wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub param_warnings: Vec<String>,
}

/// Hold a line between two timing pulleys' centres at the centre distance a timing belt wraps
/// tight: a length dimension worked out from the belt's and pulleys' teeth and pitch, again
/// whenever any of them changes.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BeltLengthParams {
    /// The belt: its id (`belt1`), or the id of one of its curves, points or its axis. Required.
    #[serde(default)]
    pub belt: Option<String>,
    /// The two pulleys, each its id (`pulley1`) or one of its curves, points or its axis. Required.
    #[serde(default)]
    pub pulleys: Option<Vec<String>>,
    /// A straight line (its id) between the pulleys' centres: its ends are put on the centres,
    /// and its length is held. Required.
    #[serde(default)]
    pub line: Option<String>,
    /// The sketch (default: the one being edited).
    #[serde(default)]
    pub sketch: Option<SketchTarget>,
}

/// What `sketch.gear.length` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct BeltLengthResult {
    /// The belt's id.
    pub belt: String,
    /// The two pulleys' ids.
    pub pulleys: Vec<String>,
    /// The line's id.
    pub line: String,
    /// The length dimension's id.
    pub constraint: String,
    /// The centre distance it holds now (mm).
    pub length: f64,
    /// The sketch's solve: `{solved, dof}`.
    pub sketch: Value,
}
