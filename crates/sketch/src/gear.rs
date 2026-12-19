//! Gears in a sketch: the outline of a cogwheel, internal gear, rack, timing pulley or timing belt
//! drawn from its inputs (number of teeth, module or pitch, and the kind's others), which stay
//! editable. The outline's points and curves come from `cad_geom::gear`; the sketch only draws
//! them.
//!
//! A gear is a group ([`crate::SketchGroup`]) of its curves, so the solver places it as one rigid
//! piece: its centre point (a rack: its start on the pitch line; the start of the group's axis)
//! and the axis's direction (the middle of the first tooth; a rack's travel) are what other
//! geometry constrains. The inputs are kept as expressions beside
//! the curves; the document layer works them out before every solve and, when their values
//! change, draws the gear again where its axis now lies. A change that keeps the number of teeth
//! moves the points and keeps every id; a new number of teeth makes the tooth curves again, each
//! named after its tooth and role (`gear1.t3.flank_l`), so the teeth both sides share keep theirs.

use std::collections::{BTreeMap, HashMap, HashSet};

use cad_geom::gear::{GearCurve, GearOutline};
use cad_values::Vec2;
use serde::{Deserialize, Serialize};

use crate::group::GroupScale;
use crate::model::{CurveKind, Result, Sketch, SketchError};

/// The inputs of a cogwheel, by the names its expressions are kept under.
pub const COGWHEEL_INPUTS: [&str; 5] = ["teeth", "module", "root_fillet", "pressure_angle", "backlash"];

/// Each kind's inputs with the expression a new gear takes when a call leaves one out.
const COGWHEEL_DEFAULTS: [(&str, &str); 5] =
    [("teeth", "24"), ("module", "1 mm"), ("root_fillet", "0.15 mm"), ("pressure_angle", "20 deg"), ("backlash", "0 mm")];
const INTERNAL_DEFAULTS: [(&str, &str); 6] =
    [("teeth", "64"), ("module", "1 mm"), ("root_fillet", "0.15 mm"), ("pressure_angle", "20 deg"), ("backlash", "0 mm"), ("back_thickness", "2 mm")];
const RACK_DEFAULTS: [(&str, &str); 4] = [("teeth", "8"), ("module", "1 mm"), ("pressure_angle", "20 deg"), ("backlash", "0 mm")];
const PULLEY_DEFAULTS: [(&str, &str); 6] =
    [("teeth", "12"), ("pitch", "5 mm"), ("belt_thickness", "2 mm"), ("tooth_height", "1.2 mm"), ("flank_angle", "20 deg"), ("clearance", "0.1 mm")];
const BELT_DEFAULTS: [(&str, &str); 5] =
    [("teeth", "64"), ("pitch", "5 mm"), ("thickness", "2 mm"), ("tooth_height", "1.2 mm"), ("flank_angle", "20 deg")];

/// What kind of gear a sketch gear is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GearKind {
    /// An external involute spur gear.
    #[default]
    Cogwheel,
    /// An internal (ring) involute spur gear with a round back.
    Internal,
    /// A straight rack of involute teeth with a solid back.
    Rack,
    /// A timing pulley for a trapezoidal timing belt.
    Pulley,
    /// A trapezoidal timing belt laid out as a ring.
    Belt,
}

impl GearKind {
    /// Every kind, in menu order.
    pub const ALL: [GearKind; 5] = [GearKind::Cogwheel, GearKind::Internal, GearKind::Rack, GearKind::Pulley, GearKind::Belt];

    /// The kind's inputs, each with the expression a new gear takes when it is left out.
    pub fn defaults(self) -> &'static [(&'static str, &'static str)] {
        match self {
            GearKind::Cogwheel => &COGWHEEL_DEFAULTS,
            GearKind::Internal => &INTERNAL_DEFAULTS,
            GearKind::Rack => &RACK_DEFAULTS,
            GearKind::Pulley => &PULLEY_DEFAULTS,
            GearKind::Belt => &BELT_DEFAULTS,
        }
    }

    /// The names of the kind's inputs.
    pub fn inputs(self) -> Vec<&'static str> {
        self.defaults().iter().map(|d| d.0).collect()
    }

    /// The start of a new gear's id (`gear1`, `ring1`, `rack1`, `pulley1`, `belt1`).
    pub fn prefix(self) -> &'static str {
        match self {
            GearKind::Cogwheel => "gear",
            GearKind::Internal => "ring",
            GearKind::Rack => "rack",
            GearKind::Pulley => "pulley",
            GearKind::Belt => "belt",
        }
    }

    /// The kind's create command id.
    pub fn command(self) -> &'static str {
        match self {
            GearKind::Cogwheel => "sketch.gear.cogwheel",
            GearKind::Internal => "sketch.gear.internal",
            GearKind::Rack => "sketch.gear.rack",
            GearKind::Pulley => "sketch.gear.pulley",
            GearKind::Belt => "sketch.gear.belt",
        }
    }

    /// The kind its create command `id` draws.
    pub fn of_command(id: &str) -> Option<GearKind> {
        GearKind::ALL.into_iter().find(|k| k.command() == id)
    }
}

/// A gear drawn in a sketch from its inputs (see the module documentation).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SketchGear {
    /// The gear's id (`gear1`, `rack2`): its points and curves are named `<id>.<role>`.
    pub id: String,
    pub kind: GearKind,
    /// The group that holds its curves, by id.
    pub group: String,
    /// Each input as the user gave it: an expression over the design's parameters, such as
    /// `"DriveModule"` or `"20 deg"`. Keys are [`GearKind::inputs`].
    pub inputs: BTreeMap<String, String>,
    /// The values the curves were last drawn with (mm, degrees, a count), by the same keys.
    pub values: BTreeMap<String, f64>,
    /// A rack's teeth stand on the right of its travel (its axis) instead of the left.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flipped: bool,
    /// A belt's length constraint: a line between two pulleys' centres held at the centre
    /// distance the belt wraps tight, worked out again whenever the belt or a pulley changes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub span: Option<BeltSpan>,
}

/// A belt's length constraint ([`SketchGear::span`]).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BeltSpan {
    /// The two pulleys, by gear id.
    pub pulleys: [String; 2],
    /// The line between their centres, by curve id.
    pub line: String,
    /// The length dimension on that line whose value the belt sets, by constraint id.
    pub constraint: String,
}

/// What [`Sketch::add_gear`] made.
#[derive(Clone, Debug, PartialEq)]
pub struct GearMade {
    pub gear: String,
    pub group: String,
    /// The id of the point it is placed by: its centre, or a rack's start.
    pub centre: String,
    /// The axis line's id.
    pub axis: String,
    /// Every curve the gear drew, the pitch circle last.
    pub curves: Vec<String>,
}

/// Longest input expression a gear keeps (characters).
pub const MAX_GEAR_INPUT: usize = 1024;

impl SketchGear {
    /// Its inputs' expressions, each with what it sets (for the parameters a sketch uses).
    pub fn list(&self) -> Vec<(&'static str, &String)> {
        self.inputs.iter().map(|(k, e)| (input_label(k), e)).collect()
    }

    /// Its inputs' expressions, for renaming the parameters they refer to.
    pub fn inputs_mut(&mut self) -> impl Iterator<Item = &mut String> {
        self.inputs.values_mut()
    }
}

impl Sketch {
    /// The gear `id`.
    pub fn gear(&self, id: &str) -> Option<&SketchGear> {
        self.gears.iter().find(|g| g.id == id)
    }

    /// The gear a curve (a member or its axis) or point belongs to.
    pub fn gear_with(&self, entity: &str) -> Option<&SketchGear> {
        let group = self
            .group_with_member(entity)
            .or_else(|| self.group_of(entity))
            .or_else(|| self.groups.iter().find(|b| b.axis == entity || b.points.iter().any(|(p, _)| p == entity)));
        match group {
            Some(group) => self.gears.iter().find(|g| g.group == group.id),
            // A rack's loose ends and back, by their names.
            None => entity.split_once('.').and_then(|(gear, _)| self.gear(gear)),
        }
    }

    /// Whether curve `c` is a gear's reference, its axis or its pitch circle or line: these stay
    /// construction curves, as a polygon's circle does.
    pub fn is_gear_reference(&self, c: usize) -> bool {
        let Some(curve) = self.curves.get(c) else { return false };
        let Some((gear, role)) = curve.id.rsplit_once('.') else { return false };
        matches!(role, "axis" | "pitch") && self.gear(gear).is_some()
    }

    /// The gear whose group is `group`.
    pub fn gear_of_group(&self, group: &str) -> Option<&SketchGear> {
        self.gears.iter().find(|g| g.group == group)
    }

    /// Where gear `id`'s axis lies: its centre and the far end, which the first tooth points to.
    pub fn gear_axis(&self, id: &str) -> Option<(Vec2, Vec2)> {
        let gear = self.gear(id)?;
        let group = self.groups.iter().find(|b| b.id == gear.group)?;
        let axis = self.curve_index(&group.axis)?;
        let (a, b) = self.curves.get(axis)?.kind.ends()?;
        Some((self.point(a)?, self.point(b)?))
    }

    /// Draw a new gear from `outline` (placed where it should be) with its inputs, as a group named
    /// `name`. The sketch is left as it was if anything fails.
    pub fn add_gear(
        &mut self,
        outline: &GearOutline,
        kind: GearKind,
        inputs: BTreeMap<String, String>,
        values: BTreeMap<String, f64>,
        flipped: bool,
        name: Option<String>,
    ) -> Result<GearMade> {
        check_inputs(kind, &inputs)?;
        self.all_or_nothing(|sk| {
            let id = sk.fresh(kind.prefix())?;
            if sk.gear(&id).is_some() {
                return Err(SketchError::Duplicate(id));
            }
            let (anchor, centre_pos) = outline.points.first().map(|p| (p.0.clone(), p.1)).ok_or_else(|| missing("centre"))?;
            let axis_end = outline.axis_end;
            let mut batch = sk.batch();
            let centre = batch.add_point(Vec2::new(centre_pos[0], centre_pos[1]), Some(&format!("{id}.{anchor}")))?;
            let end = batch.add_point(Vec2::new(axis_end[0], axis_end[1]), Some(&format!("{id}.axis_end")))?;
            let axis_index = batch.add_curve(CurveKind::Line { a: centre, b: end }, Some(&format!("{id}.axis")))?;
            drop(batch);
            if let Some(axis) = sk.curves.get_mut(axis_index) {
                axis.construction = true;
            }
            let axis = format!("{id}.axis");
            let curves = sk.draw_gear(&id, outline, centre)?;
            let members: Vec<String> = curves.iter().zip(&outline.pieces).filter(|(_, p)| !p.loose).map(|(c, _)| c.clone()).collect();
            let made = sk.make_group_on(&members, &axis, GroupScale::Fixed, name)?;
            sk.gears.push(SketchGear { id: id.clone(), kind, group: made.group.clone(), inputs, values, flipped, span: None });
            Ok(GearMade { gear: id.clone(), group: made.group, centre: format!("{id}.{anchor}"), axis, curves })
        })
    }

    /// Draw gear `id` again from `outline` (worked out for where its axis lies now) with new
    /// inputs and values. Every point and curve whose role the new outline still has keeps its id
    /// and moves, so what is constrained to it (the pitch circle, a tooth) stays constrained; the
    /// curves of teeth that went are removed, with their constraints, and new teeth are added. The
    /// sketch is left as it was if anything fails.
    pub fn replace_gear(&mut self, id: &str, outline: &GearOutline, inputs: BTreeMap<String, String>, values: BTreeMap<String, f64>) -> Result<()> {
        let kind = self.gear(id).map(|g| g.kind).ok_or_else(|| SketchError::Unknown(id.into()))?;
        check_inputs(kind, &inputs)?;
        self.all_or_nothing(|sk| {
            let index = sk.gears.iter().position(|g| g.id == id).ok_or_else(|| SketchError::Unknown(id.into()))?;
            // Out of the list while its group changes, so pruning groups leaves it be.
            let mut gear = sk.gears.remove(index);
            let group = sk.groups.iter().find(|b| b.id == gear.group).cloned().ok_or_else(|| missing("group"))?;
            let axis = sk.curve_index(&group.axis).ok_or_else(|| missing("axis"))?;
            let (centre, end) = sk.curves.get(axis).and_then(|c| c.kind.ends()).ok_or_else(|| missing("axis"))?;
            // Points: move the ones there, add the new ones.
            let by_id: HashMap<String, usize> = sk.points.iter().enumerate().map(|(i, p)| (p.id.clone(), i)).collect();
            let mut index_of: Vec<usize> = Vec::with_capacity(outline.points.len());
            index_of.push(centre);
            let mut moves = Vec::new();
            let mut fresh = Vec::new();
            // The points only loose curves use (a rack's back corners) stay where the constraints
            // on them put them.
            let loose = loose_points(outline);
            for (k, (name, p)) in outline.points.iter().enumerate().skip(1) {
                let pid = format!("{id}.{name}");
                let at = Sketch::check_pos(Vec2::new(p[0], p[1]))?;
                match by_id.get(&pid) {
                    Some(&i) if loose.contains(&k) => index_of.push(i),
                    Some(&i) => {
                        moves.push((i, at));
                        index_of.push(i);
                    }
                    None => {
                        fresh.push((index_of.len(), pid, at));
                        index_of.push(usize::MAX);
                    }
                }
            }
            moves.push((end, Sketch::check_pos(Vec2::new(outline.axis_end[0], outline.axis_end[1]))?));
            for (i, at) in moves {
                if let Some(q) = sk.points.get_mut(i) {
                    q.pos = at;
                }
            }
            {
                let mut batch = sk.batch();
                for (slot, pid, at) in fresh {
                    let i = batch.add_point(at, Some(&pid))?;
                    if let Some(s) = index_of.get_mut(slot) {
                        *s = i;
                    }
                }
            }
            // Curves: keep the ones on the same points, set circles' radii; the others go.
            let wanted: Vec<(String, CurveKind, bool)> = outline
                .pieces
                .iter()
                .map(|piece| Ok((format!("{id}.{}", piece.role), curve_kind(&piece.curve, &index_of)?, piece.construction)))
                .collect::<Result<_>>()?;
            let wanted_ids: HashSet<&str> = wanted.iter().map(|w| w.0.as_str()).collect();
            let mut gone: Vec<String> = group.curves.iter().filter(|c| !wanted_ids.contains(c.as_str())).cloned().collect();
            let mut to_add = Vec::new();
            let curve_by_id: HashMap<String, usize> = sk.curves.iter().enumerate().map(|(i, c)| (c.id.clone(), i)).collect();
            for (cid, kind, construction) in wanted {
                match curve_by_id.get(&cid).copied() {
                    Some(c) if sk.curves.get(c).is_some_and(|curve| same_points(&curve.kind, &kind)) => {
                        if let (Some(CurveKind::Circle { r, .. }), CurveKind::Circle { r: new, .. }) =
                            (sk.curves.get_mut(c).map(|c| &mut c.kind), &kind)
                        {
                            *r = *new;
                        }
                    }
                    Some(c) => {
                        // The role's curve now joins other points: the old one goes under another
                        // name, and a new one takes the role's.
                        let old = sk.fresh(&format!("{id}.old"))?;
                        if let Some(curve) = sk.curves.get_mut(c) {
                            curve.id = old.clone();
                        }
                        gone.push(old);
                        to_add.push((cid, kind, construction));
                    }
                    None => to_add.push((cid, kind, construction)),
                }
            }
            let mut added = Vec::new();
            {
                let mut batch = sk.batch();
                for (cid, kind, construction) in to_add {
                    added.push((batch.add_curve(kind, Some(&cid))?, construction));
                }
            }
            for (c, construction) in added {
                if let Some(curve) = sk.curves.get_mut(c) {
                    curve.construction = construction;
                }
            }
            // Joined to the group first, so removing old members never empties it.
            let members = gear_members(sk, id, outline);
            sk.recapture_group(&group.id, &members)?;
            let by_id: HashMap<&str, usize> = sk.curves.iter().enumerate().map(|(i, c)| (c.id.as_str(), i)).collect();
            let old: Vec<usize> = gone.iter().filter_map(|c| by_id.get(c.as_str()).copied()).collect();
            if !old.is_empty() {
                sk.remove_curves(&old);
            }
            let members = gear_members(sk, id, outline);
            if members.len() != outline.pieces.iter().filter(|p| !p.loose).count() {
                return Err(missing("curve"));
            }
            sk.recapture_group(&group.id, &members)?;
            gear.inputs = inputs;
            gear.values = values;
            sk.gears.insert(index.min(sk.gears.len()), gear);
            Ok(())
        })
    }

    /// Take group `id`'s shape again with `members` as its curves, from where they are now.
    fn recapture_group(&mut self, id: &str, members: &[usize]) -> Result<()> {
        let index = self.groups.iter().position(|b| b.id == id).ok_or_else(|| missing("group"))?;
        let mut group = self.groups.get(index).cloned().ok_or_else(|| missing("group"))?;
        self.capture(&mut group, members, &[])?;
        if let Some(slot) = self.groups.get_mut(index) {
            *slot = group;
        }
        Ok(())
    }

    /// Add `outline`'s points (all but the centre, which is `centre`) and curves for gear `id`.
    /// Returns the curves' ids.
    fn draw_gear(&mut self, id: &str, outline: &GearOutline, centre: usize) -> Result<Vec<String>> {
        let mut batch = self.batch();
        let mut index: Vec<usize> = Vec::with_capacity(outline.points.len());
        index.push(centre);
        for (name, p) in outline.points.iter().skip(1) {
            index.push(batch.add_point(Vec2::new(p[0], p[1]), Some(&format!("{id}.{name}")))?);
        }
        let mut made = Vec::with_capacity(outline.pieces.len());
        for piece in &outline.pieces {
            let kind = curve_kind(&piece.curve, &index)?;
            let curve = batch.add_curve(kind, Some(&format!("{id}.{}", piece.role)))?;
            made.push((curve, piece.construction));
        }
        drop(batch);
        let mut ids = Vec::with_capacity(made.len());
        for (curve, construction) in made {
            if let Some(c) = self.curves.get_mut(curve) {
                c.construction = construction;
                ids.push(c.id.clone());
            }
        }
        Ok(ids)
    }

    /// Forget the gears whose group is gone (ungrouped, or its curves deleted): their curves stay
    /// as plain geometry.
    pub(crate) fn prune_gears(&mut self) {
        if self.gears.is_empty() {
            return;
        }
        let groups: HashSet<&str> = self.groups.iter().map(|b| b.id.as_str()).collect();
        self.gears.retain(|g| groups.contains(g.group.as_str()));
    }

    /// Why group `id` cannot be edited, opened or regrouped by hand: it holds a gear, whose
    /// curves are drawn from the gear's inputs.
    pub fn gear_group_refusal(&self, id: &str) -> Option<String> {
        self.gear_of_group(id).map(|g| format!("group {id} holds gear {}, whose curves are drawn from its inputs: edit the gear instead", g.id))
    }

    /// A design's gears check out: unique ids, their groups there, their inputs in bounds.
    pub fn validate_gears(&self) -> Result<()> {
        let mut seen = HashSet::new();
        for g in &self.gears {
            if !seen.insert(g.id.as_str()) {
                return Err(SketchError::Duplicate(g.id.clone()));
            }
            check_inputs(g.kind, &g.inputs)?;
            if !g.values.values().all(|v| v.is_finite()) {
                return Err(SketchError::Invalid(format!("gear {} has a value that is not a number", g.id)));
            }
        }
        Ok(())
    }
}

/// The curves of gear `id`'s group that `outline` names, by index (its loose curves left out).
fn gear_members(sk: &Sketch, id: &str, outline: &GearOutline) -> Vec<usize> {
    let by_id: HashMap<&str, usize> = sk.curves.iter().enumerate().map(|(i, c)| (c.id.as_str(), i)).collect();
    outline.pieces.iter().filter(|p| !p.loose).filter_map(|p| by_id.get(format!("{id}.{}", p.role).as_str()).copied()).collect()
}

/// The outline's points that only its loose curves use.
fn loose_points(outline: &GearOutline) -> HashSet<usize> {
    let ends = |c: &GearCurve| -> Vec<usize> {
        match *c {
            GearCurve::Line { a, b } => vec![a, b],
            GearCurve::Arc { c, a, b } => vec![c, a, b],
            GearCurve::Bezier { pts } => pts.to_vec(),
            GearCurve::Circle { c, .. } => vec![c],
        }
    };
    let held: HashSet<usize> = outline.pieces.iter().filter(|p| !p.loose).flat_map(|p| ends(&p.curve)).collect();
    outline.pieces.iter().filter(|p| p.loose).flat_map(|p| ends(&p.curve)).filter(|i| !held.contains(i)).collect()
}

/// The sketch curve of an outline curve, its points by `index` (outline point → sketch point).
fn curve_kind(curve: &GearCurve, index: &[usize]) -> Result<CurveKind> {
    let at = |i: usize| index.get(i).copied().filter(|p| *p != usize::MAX).ok_or_else(|| missing("point"));
    Ok(match *curve {
        GearCurve::Line { a, b } => CurveKind::Line { a: at(a)?, b: at(b)? },
        GearCurve::Arc { c, a, b } => CurveKind::Arc { c: at(c)?, a: at(a)?, b: at(b)? },
        GearCurve::Bezier { pts } => CurveKind::Spline {
            pts: pts.iter().map(|p| at(*p)).collect::<Result<Vec<_>>>()?,
            control: true,
            degree: 3,
            periodic: false,
            nurbs: None,
            handles: Vec::new(),
        },
        GearCurve::Circle { c, r } => CurveKind::Circle { c: at(c)?, r },
    })
}

/// Whether two curves are the same kind over the same points (a circle's radius aside).
fn same_points(a: &CurveKind, b: &CurveKind) -> bool {
    std::mem::discriminant(a) == std::mem::discriminant(b) && a.point_ids() == b.point_ids()
}

/// What a gear input sets, as the parameters a sketch uses name it.
fn input_label(key: &str) -> &'static str {
    match key {
        "teeth" => "Gear Teeth",
        "module" => "Gear Module",
        "root_fillet" => "Gear Root Fillet",
        "pressure_angle" => "Gear Pressure Angle",
        "backlash" => "Gear Backlash",
        "back_thickness" => "Gear Back Thickness",
        "back_height" => "Gear Back Height",
        "pitch" => "Gear Pitch",
        "belt_thickness" => "Gear Belt Thickness",
        "thickness" => "Gear Thickness",
        "tooth_height" => "Gear Tooth Height",
        "flank_angle" => "Gear Flank Angle",
        "clearance" => "Gear Clearance",
        _ => "Gear Input",
    }
}

fn missing(what: &str) -> SketchError {
    SketchError::Invalid(format!("the gear's {what} is missing"))
}

/// A gear's inputs are exactly its kind's, each a short non-empty expression.
fn check_inputs(kind: GearKind, inputs: &BTreeMap<String, String>) -> Result<()> {
    let names = kind.inputs();
    if inputs.len() != names.len() || !names.iter().all(|n| inputs.contains_key(*n)) {
        return Err(SketchError::Invalid(format!("a gear needs exactly the inputs {}", names.join(", "))));
    }
    for (name, e) in inputs {
        if e.trim().is_empty() || e.len() > MAX_GEAR_INPUT {
            return Err(SketchError::Invalid(format!("the gear's {name} must be an expression of 1 to {MAX_GEAR_INPUT} characters")));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solver::solve;
    use cad_geom::gear::{SpurGear, spur_outline, toward};
    use solidcraft_geom::prelude::*;

    fn spur(teeth: u32) -> SpurGear {
        SpurGear { teeth, module: 2.0, root_fillet: 0.3, pressure_angle: 20f64.to_radians(), backlash: 0.0 }
    }

    fn inputs(teeth: u32) -> (BTreeMap<String, String>, BTreeMap<String, f64>) {
        let text = [teeth.to_string(), "2 mm".into(), "0.3 mm".into(), "20 deg".into(), "0 mm".into()];
        let values = [f64::from(teeth), 2.0, 0.3, 20.0, 0.0];
        (
            COGWHEEL_INPUTS.iter().zip(text).map(|(k, v)| (k.to_string(), v)).collect(),
            COGWHEEL_INPUTS.iter().zip(values).map(|(k, v)| (k.to_string(), v)).collect(),
        )
    }

    /// A new gear is one rigid piece: it solves with three freedoms (where its centre is and
    /// which way it turns), and its curves are named after their roles.
    #[test]
    fn a_gear_is_a_rigid_group() {
        let mut sk = Sketch::new();
        let outline = spur_outline(&spur(12), [10.0, 5.0], toward([10.0, 5.0], 90f64.to_radians(), 1.0)).unwrap();
        let (text, values) = inputs(12);
        let made = sk.add_gear(&outline, GearKind::Cogwheel, text, values, false, None).unwrap();
        assert_eq!(made.gear, "gear1");
        assert_eq!(made.curves.len(), 9 * 12 + 1);
        assert!(sk.curve_index("gear1.t11.flank_r").is_some() && sk.curve_index("gear1.pitch").is_some_and(|c| sk.curves[c].construction));
        let rep = solve(&mut sk);
        assert!(rep.ok(), "{rep:?}");
        assert_eq!(rep.dof, 3, "{rep:?}");
        assert_eq!(sk.gear_with("gear1.t3.tip").map(|g| g.id.as_str()), Some("gear1"));
        assert_eq!(sk.gear_with("gear1.axis").map(|g| g.id.as_str()), Some("gear1"));
        assert!(sk.open_group(&made.group).is_err(), "a gear's group is not edited by hand");
    }

    /// A new number of teeth keeps the ids of the teeth both have, the pitch circle and the centre,
    /// and the gear stays where its axis is.
    #[test]
    fn more_or_fewer_teeth_keep_the_shared_ids() {
        let mut sk = Sketch::new();
        let at = [0.0, 0.0];
        let outline = spur_outline(&spur(12), at, [0.0, 1.0]).unwrap();
        let (text, values) = inputs(12);
        let made = sk.add_gear(&outline, GearKind::Cogwheel, text, values, false, None).unwrap();
        // Something outside the gear tied to its pitch circle stays tied.
        let other = sk.add_point(Vec2::new(30.0, 0.0), None).unwrap();
        let pitch = sk.curve_index("gear1.pitch").unwrap();
        sk.add_constraint(crate::ConstraintKind::PointOnCurve { p: other, c: pitch }, None).unwrap();
        let centre = sk.point_index(&made.centre).unwrap();
        sk.add_constraint(crate::ConstraintKind::Coincident { p: centre, q: 0 }, None).unwrap();
        assert!(solve(&mut sk).ok());
        for teeth in [20, 9, 12] {
            let (centre, end) = sk.gear_axis("gear1").unwrap();
            let outline = spur_outline(&spur(teeth), [centre.x, centre.y], [end.x, end.y]).unwrap();
            let (text, values) = inputs(teeth);
            sk.replace_gear("gear1", &outline, text, values).unwrap();
            assert_eq!(sk.groups.len(), 1);
            assert_eq!(sk.groups[0].id, made.group);
            assert_eq!(sk.groups[0].curves.len(), 9 * teeth as usize + 1, "{teeth}");
            assert!(sk.curve_index(&format!("gear1.t{}.tip", teeth - 1)).is_some());
            assert!(sk.curve_index(&format!("gear1.t{teeth}.tip")).is_none());
            assert!(sk.point_index(&format!("gear1.t{teeth}.x")).is_none());
            assert!(sk.constraints.iter().any(|c| matches!(c.kind, crate::ConstraintKind::PointOnCurve { .. })), "the pitch circle kept its id");
            let rep = solve(&mut sk);
            assert!(rep.ok(), "{teeth}: {rep:?}");
            assert_eq!(rep.dof, 1 + 1, "{teeth}: the gear turns and the point slides on the pitch circle: {rep:?}");
            let radius = sk.points[sk.point_index("gear1.t0.ql").unwrap()].pos.dist(Vec2::ZERO);
            assert!((radius - (f64::from(teeth) + 2.0)).abs() < 1e-6, "{teeth}: tip radius {radius}");
            let p = sk.points[sk.point_index("gear1.centre").unwrap()].pos;
            assert!(p.dist(Vec2::ZERO) < 1e-9);
        }
        assert_eq!(sk.gears.len(), 1);
    }

    /// Ungrouping a gear leaves its curves as plain geometry and forgets the gear.
    #[test]
    fn ungrouping_forgets_the_gear() {
        let mut sk = Sketch::new();
        let outline = spur_outline(&spur(10), [0.0, 0.0], [0.0, 1.0]).unwrap();
        let (text, values) = inputs(10);
        let made = sk.add_gear(&outline, GearKind::Cogwheel, text, values, false, None).unwrap();
        sk.ungroup(&made.group).unwrap();
        assert!(sk.gears.is_empty());
        assert!(sk.curve_index("gear1.t0.tip").is_some());
    }
}
