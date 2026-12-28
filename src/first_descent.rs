//! X and Y before a mill's tool first comes down.
//!
//! A program is run again for the next part, and finds the machine where the
//! last run left it. An axis no block has named is then wherever that part
//! ended, and a rapid straight down from the start would go in there. So the
//! posts name X and Y first, in a traverse at the height the tool stands at
//! (`PostProcessor._come_down`), and the checker refuses a program without it
//! ([`FirstDescent`]).
//!
//! A word commands its axis through the controller's actual work offset. Where
//! the declared error of that offset could take the axis past the end of its
//! travel the word is not written, and without a declared travel and error
//! (the machine's crash model) neither is: the program then rests on the
//! machine standing where it starts ([`premise`]).
use crate::motion::{Curve, Event, Plane, Vec3, WorkFrame};
use serde_json::Value;

/// The machine axes' travel around where a program puts them
/// (`_start_room`): what takes a position to them, the way each word moves
/// them, their travel and the work offset's declared error.
#[derive(Clone, Debug)]
pub struct StartRoom {
    frame: WorkFrame,
    ways: [Vec3; 2],
    travel: [[f64; 2]; 3],
    error: [Vec3; 2],
}

impl StartRoom {
    /// Of a machine in its JSON form; none without a crash model, which alone
    /// declares both. `place` is where the coordinates to be asked about are,
    /// on a machine with rotary axes: none for the program's own words.
    pub fn new(machine: &Value, place: Option<&WorkFrame>) -> Option<Self> {
        let given = |v: &Value, key: &str| v.get(key).filter(|v| !v.is_null()).cloned();
        let vector = |v: &Value, key: &str| -> Option<Vec3> {
            serde_json::from_value(given(v, key)?).ok()
        };
        let model = given(machine, "crash_model")?;
        let mut error = [
            vector(&model, "work_error_min_mm")?,
            vector(&model, "work_error_max_mm")?,
        ];
        let axes = model.get("axes")?.as_array()?;
        let mut travel = [[0.; 2]; 3];
        for (k, limits) in travel.iter_mut().enumerate() {
            let axis = axes.get(k)?;
            *limits = [
                axis.get("min_mm")?.as_f64()?,
                axis.get("max_mm")?.as_f64()?,
            ];
        }
        let (frame, ways) = match given(machine, "kinematics") {
            None => {
                let frame: WorkFrame =
                    serde_json::from_value(given(&model, "work_to_machine")?).ok()?;
                let ways = [frame.x, frame.y];
                (frame, ways)
            }
            // Explicit joint positions: the words are the machine's own axes,
            // and the offset may turn with the table, so its error is bounded
            // by its length.
            Some(kinematics) => {
                let gauge = vector(&kinematics, "gauge_mm").unwrap_or_default();
                let mut frame: WorkFrame = match place {
                    Some(place) => place.clone(),
                    None => {
                        let part: WorkFrame =
                            serde_json::from_value(given(&kinematics, "part_to_machine")?).ok()?;
                        WorkFrame {
                            origin_mm: part.origin_mm,
                            ..WorkFrame::identity()
                        }
                    }
                };
                for (o, g) in frame.origin_mm.iter_mut().zip(gauge) {
                    *o -= g;
                }
                let reach = (0..3)
                    .map(|k| error[0][k].abs().max(error[1][k].abs()).powi(2))
                    .sum::<f64>()
                    .sqrt();
                error = [[-reach; 3], [reach; 3]];
                (frame, [[1., 0., 0.], [0., 1., 0.]])
            }
        };
        Some(Self {
            frame,
            ways,
            travel,
            error,
        })
    }

    /// Whether a block may name X, and Y, at `position` (`_may_name`): every
    /// machine axis the word commands stays inside its travel, by `margin_mm`,
    /// wherever the declared error puts it.
    pub fn may_name(&self, position: Vec3, margin_mm: f64) -> [bool; 2] {
        let f = &self.frame;
        let inside = |k: usize| {
            let at = f.origin_mm[k]
                + f.x[k] * position[0]
                + f.y[k] * position[1]
                + f.z[k] * position[2];
            self.travel[k][0] + margin_mm <= at + self.error[0][k]
                && at + self.error[1][k] <= self.travel[k][1] - margin_mm
        };
        self.ways
            .map(|way| (0..3).all(|k| way[k] == 0. || inside(k)))
    }

    /// Whether a move from `start` to `end` changes what the X word, and the
    /// Y word, say.
    fn commands(&self, start: Vec3, end: Vec3) -> [bool; 2] {
        let f = &self.frame;
        let by: Vec3 = std::array::from_fn(|k| end[k] - start[k]);
        let went: Vec3 = std::array::from_fn(|k| f.x[k] * by[0] + f.y[k] * by[1] + f.z[k] * by[2]);
        self.ways
            .map(|way| (0..3).map(|k| way[k] * went[k]).sum::<f64>().abs() > 1e-9)
    }
}

/// What a program rests on whose tool comes down over `axes` (0 X, 1 Y) no
/// block has named (`_start_premise`).
pub fn premise(axes: &[usize], position: Vec3, room: Option<&StartRoom>) -> String {
    let number = |v: f64| {
        let text = format!("{v:.3}");
        let text = text.trim_end_matches('0').trim_end_matches('.');
        String::from(if text == "-0" { "0" } else { text })
    };
    let names: Vec<&str> = axes.iter().map(|&i| ["X", "Y"][i]).collect();
    let places: Vec<String> = axes
        .iter()
        .map(|&i| format!("{}{}", ["X", "Y"][i], number(position[i])))
        .collect();
    let why = if room.is_none() {
        "the machine declares no axis travel and work offset error to show that naming them stays inside the travel (Machine.crash_model)"
    } else {
        "the work offset's declared error could take the axis past the end of its travel there"
    };
    format!(
        "the program does not name {} before the tool first comes down: every time it is run the machine must stand at work {} then, where its start or its first tool change leaves it; {why}",
        names.join(" and "),
        places.join(" ")
    )
}

/// Whether a dialect in its JSON form is a lathe's (`_is_lathe`).
fn is_lathe(dialect: &Value) -> bool {
    dialect.get("x_diameter") == Some(&Value::Bool(true))
        || dialect.get("tool_change").and_then(Value::as_str) == Some("lathe_t")
        || dialect
            .get("commands")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|c| c.get("effect")?.as_str())
            .any(|e| e == "lathe_diameter_mode" || e == "lathe_radius_mode")
}

/// The posted program's own first descent, followed in its lines and in what
/// the independent decoder read of them: refused over an X or Y no block has
/// named, where a word would have stayed inside the travel. What the post
/// says it did is not asked.
#[derive(Clone, Debug)]
pub struct FirstDescent {
    room: StartRoom,
    /// The letters of X and Y, and whether parentheses are comments.
    letters: [u8; 2],
    comments: bool,
    /// The codes of a straight move, and the letter of its feed.
    straight: Vec<String>,
    feed: u8,
    named: [bool; 2],
    /// The greatest height the tool has stood at.
    stood: Option<f64>,
}

impl FirstDescent {
    /// None where there is nothing to hold the program to: no declared travel
    /// and error, a lathe (its first tool goes to the start by its words,
    /// which its decoder asks for) or a beam table (its rule is where the beam
    /// fires).
    pub fn new(definition: &Value, place: &WorkFrame, beam: bool) -> Option<Self> {
        let machine = definition.get("machine")?;
        let dialect = machine.get("dialect")?;
        if beam || is_lathe(dialect) {
            return None;
        }
        let axes = dialect.get("axes")?.as_array()?;
        let one = |name: &Value| -> Option<u8> {
            let name = name.as_str()?.as_bytes();
            (name.len() == 1).then(|| name[0].to_ascii_uppercase())
        };
        let letter = |i: usize| one(axes.get(i)?);
        let straight = dialect
            .get("commands")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter(|c| {
                let effect = c.get("effect").and_then(Value::as_str);
                matches!(effect, Some("rapid" | "linear"))
            })
            .filter_map(|c| Some(c.get("code")?.as_str()?.to_ascii_uppercase()))
            .collect();
        Some(Self {
            room: StartRoom::new(machine, Some(place))?,
            letters: [letter(0)?, letter(1)?],
            comments: dialect.get("parentheses_comments") == Some(&Value::Bool(true)),
            straight,
            feed: dialect.get("feed_word").and_then(one).unwrap_or(b'F'),
            named: [false; 2],
            stood: None,
        })
    }

    /// Take the program's opening blocks: a machine position (G53) names its
    /// axes. `held`: the blocks the decoder read as moving no axis.
    pub fn open(&mut self, lines: &[String], held: &[bool]) {
        self.name(lines, held);
    }

    fn name(&mut self, lines: &[String], held: &[bool]) {
        for (i, line) in lines.iter().enumerate() {
            if held.get(i).copied().unwrap_or(false) {
                continue;
            }
            let mut depth = 0usize;
            for b in line.split(';').next().unwrap_or("").bytes() {
                match b {
                    b'(' if self.comments => depth += 1,
                    b')' if self.comments => depth = depth.saturating_sub(1),
                    _ if depth == 0 => {
                        for (named, letter) in self.named.iter_mut().zip(self.letters) {
                            *named |= b.to_ascii_uppercase() == letter;
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    /// Whether a block is a straight move to X and Y alone.
    fn goes_over(&self, line: &str) -> bool {
        let line = line.to_ascii_uppercase();
        let mut words = line.split_whitespace();
        let code = words.next().unwrap_or_default();
        self.straight.iter().any(|c| c == code)
            && words.all(|w| {
                let letter = w.as_bytes()[0];
                self.letters.contains(&letter) || letter == self.feed
            })
    }

    /// One event's blocks and what they were read as. `Ok(true)` once the tool
    /// has come down: there is nothing more to follow.
    pub fn follow(
        &mut self,
        lines: &[String],
        held: &[bool],
        actual: &[Event],
        tolerance_mm: f64,
    ) -> Result<bool, String> {
        let moves = actual.iter().any(|e| matches!(e, Event::Motion { .. }));
        let probes = actual.iter().any(|e| matches!(e, Event::Probe { .. }));
        // A move's own block is its last: what it names, it names on the way.
        // A probing cycle's blocks are its moves, which come after them: only
        // a block that goes over first names X and Y before they begin.
        let before = if probes {
            usize::from(lines.first().is_some_and(|l| self.goes_over(l)))
        } else {
            lines.len() - usize::from(moves && !lines.is_empty())
        };
        self.name(&lines[..before], held);
        for event in actual {
            match event {
                Event::ToolChange { .. } => self.stood = None,
                Event::Motion { motion } => {
                    let (start, end) = (motion.curve.start(), motion.curve.end());
                    let stood = self.stood.map_or(start[2], |z| z.max(start[2]));
                    self.stood = Some(stood);
                    let dips = matches!(motion.curve,
                        Curve::Arc { plane, .. } | Curve::Helix { plane, .. } if plane != Plane::Xy);
                    // The rounding of a word is no descent.
                    if stood - end[2] <= 2. * tolerance_mm && !dips {
                        if lines.is_empty() {
                            // A move of the cycle written before it, whose
                            // block named the axes it moves.
                            let went = self.room.commands(start, end);
                            for (named, went) in self.named.iter_mut().zip(went) {
                                *named |= went;
                            }
                        }
                        continue;
                    }
                    let may = self.room.may_name(start, 1e-6);
                    let missing: Vec<&str> = (0..2)
                        .filter(|&i| may[i] && !self.named[i])
                        .map(|i| ["X", "Y"][i])
                        .collect();
                    if !missing.is_empty() {
                        return Err(format!(
                            "{}: the tool first comes down, from z {} to {} mm, and no block before has named {}: run again for the next part, the program finds the machine where the last run left it, and the tool would come down there. Name {} at the height the tool stands at first",
                            motion.operation,
                            start[2],
                            end[2],
                            missing.join(" and "),
                            missing.join(" and "),
                        ));
                    }
                    return Ok(true);
                }
                _ => {}
            }
        }
        if before < lines.len() && !probes {
            self.name(&lines[before..], held.get(before..).unwrap_or(&[]));
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{Motion, MoveKind};
    use serde_json::json;

    /// A mill whose work zero is 100, 50 and 0 mm from machine zero, X and Y
    /// from 0 to 200 mm, the offset known to 0.02 mm.
    fn definition() -> Value {
        json!({"machine": {
            "dialect": {
                "axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": false,
                "tool_change": "m6", "feed_word": "F",
                "commands": [{"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"}],
            },
            "crash_model": {
                "axes": [
                    {"drive": "table", "min_mm": 0., "max_mm": 200.},
                    {"drive": "table", "min_mm": 0., "max_mm": 200.},
                    {"drive": "head", "min_mm": -300., "max_mm": 0.},
                ],
                "work_error_min_mm": [-0.02, -0.02, -0.02],
                "work_error_max_mm": [0.02, 0.02, 0.02],
                "work_to_machine": {
                    "origin_mm": [100., 50., 0.], "x": [1., 0., 0.], "y": [0., 1., 0.], "z": [0., 0., 1.],
                },
            },
        }})
    }
    fn went(start: Vec3, end: Vec3) -> Event {
        Event::Motion {
            motion: Motion {
                id: 1,
                operation: "holes".into(),
                tool: "drill".into(),
                kind: MoveKind::Rapid,
                curve: Curve::Line { start, end },
                feed_mm_min: None,
                axis: Default::default(),
            },
        }
    }
    fn follow(blocks: &[(&str, Event)]) -> Result<bool, String> {
        let mut descent =
            FirstDescent::new(&definition(), &WorkFrame::identity(), false).unwrap();
        for (text, event) in blocks {
            let lines: Vec<String> = text.lines().map(String::from).collect();
            if descent.follow(&lines, &[], std::slice::from_ref(event), 0.01)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    #[test]
    fn a_word_is_written_where_the_whole_error_stays_inside_the_travel() {
        let room = StartRoom::new(&definition()["machine"], None).unwrap();
        // X 0 is machine 100; X -100 is machine 0, 0.02 mm from outside.
        assert_eq!(room.may_name([0., 0., 5.], 0.), [true, true]);
        assert_eq!(room.may_name([-100., 0., 5.], 0.), [false, true]);
        assert_eq!(room.may_name([-99.97, 150.01, 5.], 0.), [true, false]);
        let mut bare = definition();
        bare["machine"]["crash_model"] = Value::Null;
        assert!(StartRoom::new(&bare["machine"], None).is_none());
        assert!(FirstDescent::new(&bare, &WorkFrame::identity(), false).is_none());
        // A quarter turn between work and machine: the X word moves machine Y.
        let mut turned = definition();
        turned["machine"]["crash_model"]["work_to_machine"]["x"] = json!([0., 1., 0.]);
        turned["machine"]["crash_model"]["work_to_machine"]["y"] = json!([-1., 0., 0.]);
        let room = StartRoom::new(&turned["machine"], None).unwrap();
        assert_eq!(room.may_name([-50., 0., 5.], 0.), [false, true]);
    }

    #[test]
    fn the_tool_comes_down_only_over_an_x_and_y_a_block_has_named() {
        let down = || went([0., 0., 50.], [0., 0., 2.]);
        let refused = follow(&[("G0 Z2", down())]).unwrap_err();
        assert!(refused.contains("named X and Y"), "{refused}");
        // Named on the way down is too late, and one of them is not both.
        let refused = follow(&[("G0 X0 Y0 Z2", down())]).unwrap_err();
        assert!(refused.contains("named X and Y"), "{refused}");
        let refused = follow(&[("G0 X0 (Y0)\nG0 Z2", down())]).unwrap_err();
        assert!(refused.contains("named Y:"), "{refused}");
        assert_eq!(follow(&[("G0 X0 Y0\nG0 Z2", down())]), Ok(true));
        // A traverse at that height names them; going up is no descent.
        let over = went([0., 0., 50.], [9., 9., 50.]);
        assert_eq!(
            follow(&[("G0 X9 Y9", over), ("G0 Z2", went([9., 9., 50.], [9., 9., 2.]))]),
            Ok(true)
        );
        let up = went([0., 0., 50.], [0., 0., 60.]);
        assert_eq!(follow(&[("G0 Z60", up.clone())]), Ok(false));
        let back = went([0., 0., 60.], [0., 0., 50.]);
        assert!(follow(&[("G0 Z60", up), ("G0 Z50", back)]).is_err());
        // Where a word could leave the travel, the start is a premise.
        let edge = went([-100., 0., 50.], [-100., 0., 2.]);
        assert_eq!(follow(&[("G0 Y0\nG0 Z2", edge)]), Ok(true));
    }

    #[test]
    fn a_probe_comes_down_only_over_an_x_and_y_named_before_its_cycle() {
        use crate::probe::{Axis, ProbeCycle, ProbeFeature, ProbeResult};
        let probe = Event::Probe {
            cycle: ProbeCycle {
                feature: ProbeFeature::Surface {
                    start_mm: [9., 0., 5.],
                    axis: Axis::X,
                    surface_mm: 20.,
                },
                retract_z_mm: None,
                search_mm: 2.,
                result: ProbeResult::WorkOffset { number: 1 },
                position_feed_mm_min: None,
                measure_feed_mm_min: 100.,
                return_feed_mm_min: 100.,
            },
            covers: 3,
        };
        // The cycle's blocks, then its moves, which write none.
        let follow = |blocks: &str, moves: &[Event]| {
            let mut descent =
                FirstDescent::new(&definition(), &WorkFrame::identity(), false).unwrap();
            let lines: Vec<String> = blocks.lines().map(String::from).collect();
            assert_eq!(
                descent.follow(&lines, &[], std::slice::from_ref(&probe), 0.01),
                Ok(false)
            );
            moves
                .iter()
                .try_fold(false, |_, e| descent.follow(&[], &[], std::slice::from_ref(e), 0.01))
        };
        let macros = "G65 P9810 Z5. F1000.\nG65 P9811 X20. Y0. S1. Q2.";
        let down = went([0., 0., 50.], [0., 0., 5.]);
        // The macros' own words come after the way down.
        let refused = follow(macros, std::slice::from_ref(&down)).unwrap_err();
        assert!(refused.contains("named X and Y"), "{refused}");
        for over in ["G0 X0 Y0", "G1 X0 Y0 F3000."] {
            let named = format!("{over}\n{macros}");
            assert_eq!(follow(&named, std::slice::from_ref(&down)), Ok(true));
        }
        // A cycle that goes along X first has named X, and not Y.
        let along = [
            went([0., 0., 50.], [9., 0., 50.]),
            went([9., 0., 50.], [9., 0., 5.]),
        ];
        let refused = follow(macros, &along).unwrap_err();
        assert!(refused.contains("named Y:"), "{refused}");
    }

    #[test]
    fn a_held_block_names_no_axis_and_a_machine_position_does() {
        let new = || FirstDescent::new(&definition(), &WorkFrame::identity(), false).unwrap();
        let mut descent = new();
        descent.open(&["G52 X0 Y0 Z0".into()], &[true]);
        assert_eq!(descent.named, [false; 2]);
        descent.open(&["G53 G0 X0 Y0".into()], &[]);
        assert_eq!(descent.named, [true; 2]);
        assert!(FirstDescent::new(&definition(), &WorkFrame::identity(), true).is_none());
        let mut lathe = definition();
        lathe["machine"]["dialect"]["x_diameter"] = json!(true);
        assert!(FirstDescent::new(&lathe, &WorkFrame::identity(), false).is_none());
    }

    #[test]
    fn the_premise_says_where_the_machine_must_stand() {
        let text = premise(&[0, 1], [-0.0001, 12.5, 3.], None);
        assert!(text.contains("name X and Y before"), "{text}");
        assert!(text.contains("work X0 Y12.5 then"), "{text}");
        let room = StartRoom::new(&definition()["machine"], None);
        let text = premise(&[0], [-100., 0., 5.], room.as_ref());
        assert!(text.contains("work X-100 then"), "{text}");
        assert!(text.contains("past the end of its travel"), "{text}");
    }
}
