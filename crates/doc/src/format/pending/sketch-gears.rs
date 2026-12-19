//! Sketch gears: a sketch saves `gears`, each gear's id, kind (`cogwheel`, `internal`, `rack`,
//! `pulley` or `belt`), the group that holds its curves, its inputs as expressions (the kind's:
//! `teeth`, `module`, `root_fillet`, `pressure_angle`, `backlash`, `back_thickness`, `pitch`,
//! `belt_thickness`, `thickness`, `tooth_height`, `flank_angle`, `clearance`) and the values its
//! curves were last drawn with; a rack whose teeth stand on the right saves `flipped`, and a belt
//! with a length constraint saves `span`: its two pulleys, the line between their centres and the
//! length dimension it sets. The curves, points and group are ordinary sketch geometry, saved
//! as before. An older design has no gears and needs no step. The last release ignores the field:
//! it opens the gear as a plain group of curves that keeps its shape but no longer follows its
//! inputs or the design's parameters.
