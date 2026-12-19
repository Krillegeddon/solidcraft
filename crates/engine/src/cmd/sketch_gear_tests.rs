//! Gears in sketches: a cogwheel drawn from its inputs, followed when they change.
//!
//! The areas are the exact areas of the drawn outline (arcs, lines and one cubic Bézier per
//! flank) from the Python reference of SketchedGears 0.18.4 with the SolidCraft plugin's Hermite
//! handles (`reference/solidcraft_shape.py`, `drawn_area`), for module 1 mm, root fillet 0.15 mm,
//! 20° and no backlash: 24 teeth 444.152448967702 mm², 8 teeth 47.315745223305214 mm².

use cad_geom::det::DetMath;
use serde_json::Value;
use solidcraft_derive::json;

use crate::Session;

const AREA_24: f64 = 444.152448967702;
const AREA_8: f64 = 47.315745223305214;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn volume(s: &mut Session) -> f64 {
    run(s, "inspect.measure", json!({}))["total"]["volume_mm3"].as_f64().unwrap_or(f64::NAN)
}

fn no_trouble(s: &Session) {
    for r in &s.model.results {
        assert!(r.error.is_none() && r.warning.is_none(), "{}: {:?} {:?}", r.name, r.error, r.warning);
    }
}

fn near(got: f64, want: f64, rel: f64) {
    assert!((got - want).abs() <= want.abs() * rel, "got {got}, want {want}");
}

/// A cogwheel with the defaults solves as one rigid piece (its centre and turn free) and extrudes
/// to its outline's exact area times the height.
#[test]
fn a_cogwheel_extrudes_to_its_exact_area() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    let r = run(&mut s, "sketch.gear.cogwheel", json!({"center": [5, -3]}));
    assert_eq!(r["gear"], "gear1", "{r}");
    assert_eq!(r["values"]["teeth"], 24.0, "{r}");
    assert_eq!(r["values"]["pressure_angle"], 20.0, "{r}");
    near(r["pitch_diameter"].as_f64().unwrap(), 24.0, 1e-12);
    near(r["tip_diameter"].as_f64().unwrap(), 26.0, 1e-12);
    assert_eq!(r["curves"].as_array().unwrap().len(), 9 * 24 + 1, "{r}");
    assert_eq!(r["sketch"]["dof"], 3, "{r}");
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 10}));
    no_trouble(&s);
    near(volume(&mut s), AREA_24 * 10.0, 1e-6);
}

/// The inputs follow the design's parameters: fewer teeth make the smaller gear, a parameter's
/// rename reaches the gear, and the reopened design follows them too.
#[test]
fn a_cogwheel_follows_its_parameters() {
    let mut s = Session::default();
    run(&mut s, "parameters.add", json!({"name": "Z", "expression": "24", "unit": ""}));
    run(&mut s, "parameters.add", json!({"name": "DriveModule", "expression": "1 mm"}));
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    let r = run(&mut s, "sketch.gear.cogwheel", json!({"teeth": "Z", "module": "DriveModule", "on": "origin"}));
    assert_eq!(r["sketch"]["dof"], 1, "only its turn is free: {r}");
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 10}));
    no_trouble(&s);
    near(volume(&mut s), AREA_24 * 10.0, 1e-6);
    run(&mut s, "parameters.change", json!({"name": "Z", "expression": "8"}));
    no_trouble(&s);
    near(volume(&mut s), AREA_8 * 10.0, 1e-6);
    // Twice the module is twice the size: four times the area.
    run(&mut s, "parameters.change", json!({"name": "DriveModule", "expression": "2 mm"}));
    // The dedendum's fixed 0.0508 mm does not scale, so the area is not exactly four times.
    let doubled = volume(&mut s);
    assert!(doubled > 3.9 * AREA_8 * 10.0 && doubled < 4.1 * AREA_8 * 10.0, "{doubled}");
    run(&mut s, "parameters.change", json!({"name": "DriveModule", "expression": "1 mm"}));
    let users = run(&mut s, "parameters.users", json!({"name": "Z"}));
    assert!(users.to_string().contains("Gear Teeth"), "{users}");
    run(&mut s, "parameters.rename", json!({"name": "Z", "new_name": "Teeth"}));
    let f = s.doc.find_feature("S").unwrap().id;
    assert_eq!(s.doc.sketch(f).unwrap().gear("gear1").unwrap().inputs["teeth"], "Teeth");
    no_trouble(&s);
    near(volume(&mut s), AREA_8 * 10.0, 1e-6);
    assert!(s.doc.to_json().contains("\"gears\""));
    let mut r = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
    no_trouble(&r);
    near(volume(&mut r), AREA_8 * 10.0, 1e-6);
}

/// Editing a gear changes its inputs and keeps the rest; a gear is named by any of its curves.
#[test]
fn editing_a_cogwheel_keeps_what_it_does_not_change() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    run(&mut s, "sketch.gear.cogwheel", json!({"teeth": 30, "module": 1.5}));
    let r = run(&mut s, "sketch.gear.edit", json!({"gear": "gear1.t4.flank_l", "teeth": 8, "module": "1 mm"}));
    assert_eq!(r["values"]["teeth"], 8.0, "{r}");
    assert_eq!(r["inputs"]["root_fillet"], "0.15 mm", "{r}");
    assert_eq!(r["curves"].as_array().unwrap().len(), 9 * 8 + 1, "{r}");
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 10}));
    no_trouble(&s);
    near(volume(&mut s), AREA_8 * 10.0, 1e-6);
}

/// Inputs that leave no gear are refused with what to change, and change nothing.
#[test]
fn a_cogwheel_refuses_what_leaves_no_gear() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    for (params, words) in [
        (json!({"teeth": 7}), "number of teeth"),
        (json!({"teeth": 12.5}), "number of teeth"),
        (json!({"module": 0}), "module"),
        (json!({"pressure_angle": 45}), "pressure angle"),
        (json!({"root_fillet": 0.9}), "root fillet"),
        (json!({"root_fillet": 5}), "root fillet"),
        (json!({"teeth": "NoSuchParameter"}), "NoSuchParameter"),
    ] {
        let e = s.execute("sketch.gear.cogwheel", &params).unwrap_err().to_string();
        assert!(e.contains(words), "{params}: {e}");
    }
    let f = s.doc.find_feature("S").unwrap().id;
    assert!(s.doc.sketch(f).unwrap().gears.is_empty());
    assert!(s.doc.sketch(f).unwrap().curves.is_empty());
}

/// Each other kind extrudes to its outline's exact area (the Python references of SketchedGears:
/// `drawn_area` for the internal gear, `pulley_area`, `build_arc_belt`; the rack's worked out by
/// hand) and solves as one rigid piece. A ring's band is picked by a point inside it.
#[test]
fn every_kind_extrudes_to_its_exact_area() {
    let tan20 = 20f64.to_radians().det_tan();
    let rack_tooth = (1.25 + 1.0) * ((std::f64::consts::FRAC_PI_2 + 2.5 * tan20) + (std::f64::consts::FRAC_PI_2 - 2.0 * tan20)) / 2.0;
    // The default back lies 3 mm from the pitch line: 1.75 mm below the 1.25 mm roots.
    let rack_area = 8.0 * (std::f64::consts::PI * 1.75 + rack_tooth);
    let cases = [
        // Default inputs; a point inside the material for the rings.
        ("sketch.gear.internal", "ring1", None, 677.6688347803702, 9 * 64 + 2),
        ("sketch.gear.rack", "rack1", None, rack_area, 4 * 8 + 1),
        ("sketch.gear.pulley", "pulley1", None, 197.0846296987475, 5 * 12 + 1),
        ("sketch.gear.belt", "belt1", Some([0.0, 51.5]), 792.3880793193193, 5 * 64 + 2),
    ];
    for (id, gear, point, area, curves) in cases {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
        let r = run(&mut s, id, json!({}));
        assert_eq!(r["gear"], gear, "{r}");
        assert_eq!(r["curves"].as_array().unwrap().len(), curves, "{id}: {r}");
        assert_eq!(r["sketch"]["dof"], 3, "{id}: {r}");
        run(&mut s, "sketch.finish", json!({}));
        let point = point.unwrap_or(if id == "sketch.gear.internal" { [0.0, 34.2] } else { [0.0, 0.0] });
        let profiles = if id == "sketch.gear.internal" || id == "sketch.gear.belt" { json!([{"point": point}]) } else { json!("all") };
        run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 10, "profiles": profiles}));
        no_trouble(&s);
        near(volume(&mut s), area * 10.0, 1e-6);
    }
}

/// Every kind follows its parameters: a new number of teeth draws it again where it lies and keeps
/// its centre's constraint, and an input another kind has is refused.
#[test]
fn every_kind_follows_its_parameters() {
    let mut s = Session::default();
    run(&mut s, "parameters.add", json!({"name": "N", "expression": "40", "unit": ""}));
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    let ring = run(&mut s, "sketch.gear.internal", json!({"on": "origin", "teeth": "N"}));
    assert_eq!(ring["values"]["teeth"], 40.0, "{ring}");
    near(ring["outer_diameter"].as_f64().unwrap(), 2.0 * (20.0 + 1.2 + 0.0508 + 2.0), 1e-12);
    let rack = run(&mut s, "sketch.gear.rack", json!({"center": [0, -40], "teeth": "N / 4"}));
    assert_eq!(rack["centre"], "rack1.start", "{rack}");
    near(rack["length"].as_f64().unwrap(), 10.0 * std::f64::consts::PI, 1e-12);
    let pulley = run(&mut s, "sketch.gear.pulley", json!({"center": [60, 0], "teeth": "N / 2"}));
    near(pulley["pitch_diameter"].as_f64().unwrap(), 20.0 * 5.0 / std::f64::consts::PI, 1e-12);
    let belt = run(&mut s, "sketch.gear.belt", json!({"center": [0, 120], "teeth": "N * 2"}));
    near(belt["length"].as_f64().unwrap(), 400.0, 1e-12);
    let e = s.execute("sketch.gear.edit", &json!({"gear": "rack1", "root_fillet": "0.1 mm"})).unwrap_err().to_string();
    assert!(e.contains("no `root_fillet`"), "{e}");
    let e = s.execute("sketch.gear.edit", &json!({"gear": "ring1", "teeth": 20})).unwrap_err().to_string();
    assert!(e.contains("at least 34 teeth"), "{e}");
    let r = run(&mut s, "sketch.gear.edit", json!({"gear": "belt1.t3.tip", "flank_angle": "10 deg"}));
    assert_eq!((r["kind"].as_str(), r["values"]["flank_angle"].as_f64()), (Some("belt"), Some(10.0)), "{r}");
    assert_eq!(r["sketch"]["dof"], 1 + 3 + 3 + 3, "the ring turns about its held centre; the others are free: {r}");
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "parameters.change", json!({"name": "N", "expression": "48"}));
    no_trouble(&s);
    let f = s.doc.find_feature("S").unwrap().id;
    // The stored sketch keeps what it was drawn with; every solve draws its gears again from the
    // parameters first, as here.
    let mut sk = s.doc.sketch(f).unwrap().clone();
    s.doc.apply_gear_values(&s.doc.evaluation_values(), &mut sk).unwrap();
    let teeth = |id: &str| sk.gear(id).map(|g| g.values["teeth"]);
    assert_eq!((teeth("ring1"), teeth("rack1"), teeth("pulley1"), teeth("belt1")), (Some(48.0), Some(12.0), Some(24.0), Some(96.0)));
    assert!(sk.curve_index("ring1.t47.tip").is_some() && sk.curve_index("rack1.t11.tip").is_some());
}

/// A rack is placed by a pitch line, a start point and a back point: it is held on the line at the
/// start and the back point picks its side and its travel. Given as coordinates, the back is held
/// at that height by a dimension; given as a point, the back line is held on the point.
#[test]
fn a_rack_follows_its_pitch_line_start_and_back() {
    use solidcraft_sketch::ConstraintKind::{PointLineDistance, PointOnCurve};
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    let line = run(&mut s, "sketch.line", json!({"points": [[0, 0], [30, 10]]}));
    // The line's own freedom (its start sits on the origin and is held there).
    let line_dof = line["sketch"]["dof"].as_u64().unwrap();
    let line = line["curves"][0].as_str().unwrap().to_string();
    // The back above the line and behind the start: the rack runs back down the line, teeth below.
    let r = run(&mut s, "sketch.gear.rack", json!({"line": line, "center": [15, 5], "back": [9, 9]}));
    assert_eq!(r["gear"], "rack1", "{r}");
    assert!(r["values"].get("back_height").is_none(), "the back is held by constraints, not an input: {r}");
    let f = s.doc.find_feature("S").unwrap().id;
    let sk = s.doc.sketch(f).unwrap();
    // The back point's distance from the line through (0,0) and (30,10).
    let want = (30.0 * 9.0 - 10.0 * 9.0_f64).abs() / 1000f64.sqrt();
    let corner = sk.point_index("rack1.back_l").unwrap();
    let height = sk.constraints.iter().find_map(|c| match c.kind {
        PointLineDistance { p, value, .. } if p == corner => Some(value),
        _ => None,
    });
    assert!(height.is_some_and(|h| (h - want).abs() < 1e-6), "{height:?} vs {want}");
    assert!(!sk.gear("rack1").unwrap().flipped, "behind and to the left of the line's direction: the teeth stand on the travel's left");
    let at = |id: &str| sk.points[sk.point_index(id).unwrap()].pos;
    let (start, tip, back) = (at("rack1.start"), at("rack1.t0.ql"), at("rack1.back_l"));
    let side = |p: cad_values::Vec2| 30.0 * (p.y - 5.0) - 10.0 * (p.x - 15.0);
    assert!((start.x - 15.0).abs() < 1e-6 && (start.y - 5.0).abs() < 1e-6, "{start:?}");
    assert!(side(tip) < 0.0 && side(back) > 0.0, "the teeth below the line, the back above");
    // Held collinear with the line: free to slide along it and nothing else.
    assert_eq!(r["sketch"]["dof"].as_u64(), Some(line_dof + 1), "the line's own and the slide: {r}");
    // A back point given by id holds the back line on it.
    let p = run(&mut s, "sketch.point", json!({"point": [3, 1]}));
    let start = p["point"].as_str().unwrap().to_string();
    let p = run(&mut s, "sketch.point", json!({"point": [12, -2]}));
    let back = p["point"].as_str().unwrap().to_string();
    run(&mut s, "sketch.gear.rack", json!({"line": line, "on": start, "back": back}));
    let sk = s.doc.sketch(f).unwrap();
    let (b, held) = (sk.point_index(&back).unwrap(), sk.curve_index("rack2.back").unwrap());
    assert!(sk.constraints.iter().any(|c| matches!(c.kind, PointOnCurve { p, c } if p == b && c == held)), "the back held on the point");
    let at = |id: &str| sk.points[sk.point_index(id).unwrap()].pos;
    let (l, r, q) = (at("rack2.back_l"), at("rack2.back_r"), at(&back));
    let off = ((r.x - l.x) * (q.y - l.y) - (r.y - l.y) * (q.x - l.x)).abs() / (r.x - l.x).det_hypot(r.y - l.y);
    assert!(off < 1e-6, "the back line passes through the back point: {off}");
    let e = s.execute("sketch.gear.rack", &json!({"line": line, "back": [6, 2]})).unwrap_err().to_string();
    assert!(e.contains("off the pitch line"), "{e}");
}

/// A belt's length constraint holds the line between two pulleys' centres at the centre distance
/// the belt wraps tight, and works it out again when the belt or a pulley changes. Pulleys of
/// another pitch are refused.
#[test]
fn a_belt_length_follows_the_belt_and_its_pulleys() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    run(&mut s, "sketch.gear.pulley", json!({"on": "origin", "teeth": 12}));
    run(&mut s, "sketch.gear.pulley", json!({"center": [90, 0], "teeth": 24}));
    run(&mut s, "sketch.gear.belt", json!({"center": [0, 150], "teeth": 64}));
    let line = run(&mut s, "sketch.line", json!({"points": [[0, 0], [90, 0]]}));
    let line = line["curves"][0].as_str().unwrap().to_string();
    let r = run(&mut s, "sketch.gear.length", json!({"belt": "belt1.t0.tip", "pulleys": ["pulley1", "pulley2.t0.land"], "line": line}));
    let distance = |belt: f64| {
        let free: f64 = belt - 18.0;
        let skew = 12.0 / std::f64::consts::PI;
        5.0 / 4.0 * (free + (free * free - 2.0 * skew * skew).sqrt())
    };
    near(r["length"].as_f64().unwrap(), distance(64.0), 1e-12);
    let f = s.doc.find_feature("S").unwrap().id;
    let between = |s: &Session| {
        let sk = s.doc.sketch(f).unwrap();
        let at = |id: &str| sk.points[sk.point_index(id).unwrap()].pos;
        let (a, b) = (at("pulley1.centre"), at("pulley2.centre"));
        (b.x - a.x).det_hypot(b.y - a.y)
    };
    near(between(&s), distance(64.0), 1e-9);
    run(&mut s, "sketch.gear.edit", json!({"gear": "belt1", "teeth": 80}));
    near(between(&s), distance(80.0), 1e-9);
    run(&mut s, "sketch.gear.pulley", json!({"center": [0, -90], "pitch": "6 mm"}));
    let e = s.execute("sketch.gear.length", &json!({"belt": "belt1", "pulleys": ["pulley1", "pulley3"], "line": line})).unwrap_err().to_string();
    assert!(e.contains("same pitch"), "{e}");
}

/// A gear's axis and pitch line stay construction when the whole gear is switched to normal
/// geometry and back, as a polygon's circle does.
#[test]
fn a_gears_references_stay_construction() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    let r = run(&mut s, "sketch.gear.rack", json!({}));
    let mut curves: Vec<String> = r["curves"].as_array().unwrap().iter().map(|c| c.as_str().unwrap().to_string()).collect();
    curves.push(r["axis"].as_str().unwrap().to_string());
    let construction = |s: &Session| {
        let f = s.doc.find_feature("S").unwrap().id;
        let sk = s.doc.sketch(f).unwrap();
        let of = |id: &str| sk.curves[sk.curve_index(id).unwrap()].construction;
        (of("rack1.t0.tip"), of("rack1.pitch"), of("rack1.axis"))
    };
    assert_eq!(construction(&s), (false, true, true));
    run(&mut s, "sketch.construction", json!({"curves": curves}));
    assert_eq!(construction(&s), (true, true, true));
    run(&mut s, "sketch.construction", json!({"curves": curves}));
    assert_eq!(construction(&s), (false, true, true), "the pitch line and axis stay construction");
    let e = s.execute("sketch.construction", &json!({"curves": ["rack1.pitch"], "value": false})).unwrap_err().to_string();
    assert!(e.contains("stay construction"), "{e}");
}
