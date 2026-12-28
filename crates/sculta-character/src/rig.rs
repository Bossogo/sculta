//! A skeleton: named bones with parents, the turns of their joints, and a two-bone reach solver.

use crate::rotation::Rotation;
use sculta_core::math::Vec3;

/// More bones than any hand-written skeleton needs.
const MAX_BONES: usize = 512;

/// A bone starts at its joint, `head`, and turns about it. It runs to the joints of its children,
/// and to `tip` where one is given.
#[derive(Clone, Debug, PartialEq)]
pub struct Bone {
    pub name: String,
    /// Index of the parent, which comes earlier in the list. Only the first bone has none.
    pub parent: Option<usize>,
    /// The joint, in the rest pose.
    pub head: Vec3,
    pub tip: Option<Vec3>,
    /// How far the bone is turned relative to its parent, about the axes of the rest pose.
    pub turn: Rotation,
}

/// A skeleton in its rest pose, with the turns that pose it.
#[derive(Clone, Debug, PartialEq)]
pub struct Rig {
    bones: Vec<Bone>,
    /// How far the pose moves the whole skeleton.
    pub shift: Vec3,
}

/// What [`Rig::reach`] managed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reach {
    Reached,
    /// The target is this much farther away, or closer, than the limb can go.
    Short(f64),
}

impl Default for Rig {
    fn default() -> Self {
        Self { bones: Vec::new(), shift: Vec3::ZERO }
    }
}

impl Rig {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn bones(&self) -> &[Bone] {
        &self.bones
    }

    /// Adds a bone. The first one has no parent; every other names one that is already there.
    pub fn add(&mut self, name: &str, parent: Option<&str>, head: Vec3, tip: Option<Vec3>) -> Result<(), String> {
        if name.trim().is_empty() {
            return Err("a bone needs a name".into());
        }
        if self.bones.iter().any(|b| b.name == name) {
            return Err(format!("bone '{name}' is there twice"));
        }
        if self.bones.len() >= MAX_BONES {
            return Err(format!("a skeleton holds at most {MAX_BONES} bones"));
        }
        if !head.is_finite() || !tip.unwrap_or(head).is_finite() {
            return Err(format!("bone '{name}' needs finite coordinates"));
        }
        let parent = match (parent, self.bones.is_empty()) {
            (None, true) => None,
            (None, false) => return Err(format!("bone '{name}' needs a parent: only the first bone '{}' goes without", self.bones[0].name)),
            (Some(p), true) => return Err(format!("the first bone '{name}' cannot have a parent ('{p}' is not there yet)")),
            (Some(p), false) => Some(self.find(p).map_err(|e| format!("parent of '{name}': {e} (list a bone before its children)"))?),
        };
        self.bones.push(Bone { name: name.to_string(), parent, head, tip, turn: Rotation::IDENTITY });
        Ok(())
    }

    /// The index of a bone, or an error that lists the names there are.
    pub fn find(&self, name: &str) -> Result<usize, String> {
        self.bones.iter().position(|b| b.name == name).ok_or_else(|| {
            let names: Vec<&str> = self.bones.iter().map(|b| b.name.as_str()).collect();
            format!("no bone '{name}'; bones: {}", names.join(", "))
        })
    }

    /// Turns a joint further, about the axes of the rest pose. The turns of its parents carry it along.
    pub fn turn(&mut self, bone: usize, by: Rotation) {
        let b = &mut self.bones[bone];
        b.turn = b.turn.then(by);
    }

    /// Whether `bone` is `root` or anywhere below it.
    pub fn is_below(&self, mut bone: usize, root: usize) -> bool {
        // Parents come first, so the walk can stop early.
        while bone > root {
            match self.bones[bone].parent {
                Some(p) => bone = p,
                None => return false,
            }
        }
        bone == root
    }

    /// Where every joint is in the pose, and how the bone there has turned since the rest pose.
    pub fn posed(&self) -> Vec<(Vec3, Rotation)> {
        let mut out: Vec<(Vec3, Rotation)> = Vec::with_capacity(self.bones.len());
        for b in &self.bones {
            out.push(match b.parent {
                Some(p) => {
                    let (at, turn) = out[p];
                    (at + turn.apply(b.head - self.bones[p].head), b.turn.then(turn))
                }
                None => (b.head + self.shift, b.turn),
            });
        }
        out
    }

    /// Bends the two bones above `end` so that its joint lands on `target`: a hand by elbow and
    /// shoulder, a foot by knee and hip. The middle joint points toward `bend`, or stays on the
    /// side it is on. `end` turns along with the bone above it unless `hold` is set.
    ///
    /// A target out of reach stretches the limb straight toward it, or folds it up as far as the
    /// bones allow.
    pub fn reach(&mut self, end: usize, target: Vec3, bend: Option<Vec3>, hold: bool) -> Result<Reach, String> {
        let name = |i: usize| self.bones[i].name.as_str();
        let (mid, top) = match self.bones[end].parent.map(|m| (m, self.bones[m].parent)) {
            Some((mid, Some(top))) => (mid, top),
            _ => return Err(format!("reach needs two bones above '{}', such as upper arm and forearm above a hand", name(end))),
        };
        let pose = self.posed();
        let [a, b, c] = [top, mid, end].map(|i| pose[i].0);
        let (upper, lower) = ((b - a).len(), (c - b).len());
        let size = upper + lower;
        if upper < 1e-9 || lower < 1e-9 {
            return Err(format!("'{}', '{}' and '{}' must start at different points", name(top), name(mid), name(end)));
        }
        let to = target - a;
        let wanted = to.len();
        if !target.is_finite() || wanted < 1e-9 * size {
            return Err(format!("the target must be away from the joint of '{}'", name(top)));
        }
        let along = to * (1.0 / wanted);
        // Never quite straight, so that the bend keeps its side.
        let dist = wanted.clamp((upper - lower).abs() + 1e-6 * size, size * (1.0 - 1e-9));

        let across = |d: Vec3| {
            let d = d - along * d.dot(along);
            (d.len() > 1e-6).then(|| d.normalized())
        };
        let side = match bend {
            Some(d) if !d.is_finite() || d.len() < 1e-12 => return Err("bend needs a direction such as (0, 1, 0)".into()),
            Some(d) => across(d.normalized()).ok_or_else(|| format!("bend runs along the line from '{}' to the target: point it to the side", name(top)))?,
            None => {
                let line = (c - a).normalized();
                let off = (b - a) - line * (b - a).dot(line);
                (off.len() > 1e-3 * size)
                    .then(|| across(off))
                    .flatten()
                    .ok_or_else(|| format!("'{}' is straight: say which way '{}' bends, e.g. bend=(0, 1, 0)", name(top), name(mid)))?
            }
        };

        let cos = ((upper * upper + dist * dist - lower * lower) / (2.0 * upper * dist)).clamp(-1.0, 1.0);
        let knee = along * (upper * cos) + side * (upper * (1.0 - cos * cos).sqrt());
        let foot = along * dist;
        let above = self.bones[top].parent.map_or(Rotation::IDENTITY, |p| pose[p].1);
        let top_turn = pose[top].1.then(Rotation::between(b - a, knee));
        let mid_turn = self.bones[mid].turn.then(top_turn);
        let shin = mid_turn.apply(self.bones[end].head - self.bones[mid].head);
        let mid_turn = mid_turn.then(Rotation::between(shin, foot - knee));
        self.bones[top].turn = top_turn.then(above.inverse());
        self.bones[mid].turn = mid_turn.then(top_turn.inverse());
        if hold {
            self.bones[end].turn = pose[end].1.then(mid_turn.inverse());
        }
        let off = (wanted - dist).abs();
        Ok(if off <= 1e-5 * size { Reach::Reached } else { Reach::Short(off) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn arm() -> Rig {
        let mut rig = Rig::new();
        rig.add("chest", None, Vec3::new(0.0, 0.0, 120.0), None).expect("chest");
        rig.add("upper", Some("chest"), Vec3::new(18.0, 0.0, 140.0), None).expect("upper");
        rig.add("fore", Some("upper"), Vec3::new(45.0, 0.0, 140.0), None).expect("fore");
        rig.add("hand", Some("fore"), Vec3::new(70.0, 0.0, 140.0), Some(Vec3::new(80.0, 0.0, 140.0))).expect("hand");
        rig
    }

    #[test]
    fn children_follow_the_turns_of_their_parents() {
        let mut rig = arm();
        rig.turn(1, Rotation::from_euler_deg(Vec3::new(0.0, 90.0, 0.0)));
        rig.turn(2, Rotation::from_euler_deg(Vec3::new(0.0, 0.0, -90.0)));
        let pose = rig.posed();
        // The upper arm points down; the forearm, bent to the front at rest, still points there.
        assert!((pose[2].0 - Vec3::new(18.0, 0.0, 113.0)).len() < 1e-9, "{:?}", pose[2]);
        assert!((pose[3].0 - Vec3::new(18.0, -25.0, 113.0)).len() < 1e-9, "{:?}", pose[3]);
    }

    #[test]
    fn reach_lands_on_the_target_with_the_elbow_on_the_right_side() {
        for (turned, target) in [(false, Vec3::new(20.0, -38.0, 135.0)), (true, Vec3::new(-10.0, -25.0, 160.0))] {
            let mut rig = arm();
            if turned {
                rig.turn(0, Rotation::from_euler_deg(Vec3::new(10.0, 5.0, 40.0)));
                rig.shift = Vec3::new(1.0, 2.0, 3.0);
            }
            let hand = rig.posed()[3].1;
            assert_eq!(rig.reach(3, target, Some(Vec3::new(0.0, 0.0, -1.0)), true), Ok(Reach::Reached));
            let pose = rig.posed();
            assert!((pose[3].0 - target).len() < 1e-6, "{:?}", pose[3]);
            assert!(((pose[2].0 - pose[1].0).len() - 27.0).abs() < 1e-9 && ((pose[3].0 - pose[2].0).len() - 25.0).abs() < 1e-9);
            let line = (target - pose[1].0).normalized();
            let elbow = (pose[2].0 - pose[1].0) - line * (pose[2].0 - pose[1].0).dot(line);
            assert!(elbow.z < 0.0, "{elbow:?}");
            // The hand is held.
            let x = Vec3::new(1.0, 0.0, 0.0);
            assert!((pose[3].1.apply(x) - hand.apply(x)).len() < 1e-9);
        }
    }

    #[test]
    fn a_target_out_of_reach_stretches_the_arm_toward_it() {
        let mut rig = arm();
        let target = Vec3::new(18.0, 0.0, 240.0);
        let Ok(Reach::Short(by)) = rig.reach(3, target, Some(Vec3::new(1.0, 0.0, 0.0)), false) else { panic!("{rig:?}") };
        assert!((by - 48.0).abs() < 1e-3, "{by}");
        assert!((rig.posed()[3].0 - Vec3::new(18.0, 0.0, 192.0)).len() < 0.01);
    }

    #[test]
    fn mistakes_say_what_to_change() {
        let mut rig = arm();
        let err = |r: Result<Reach, String>| r.expect_err("must fail");
        assert!(err(rig.reach(3, Vec3::new(20.0, -30.0, 130.0), None, false)).contains("which way 'fore' bends"));
        assert!(err(rig.reach(1, Vec3::new(20.0, -30.0, 130.0), None, false)).contains("two bones above 'upper'"));
        assert!(err(rig.reach(3, Vec3::new(18.0, 0.0, 100.0), Some(Vec3::new(0.0, 0.0, 1.0)), false)).contains("to the side"));
        assert!(rig.find("elbow").expect_err("no elbow").contains("bones: chest, upper, fore, hand"));
        assert!(rig.add("hand", Some("fore"), Vec3::ZERO, None).expect_err("twice").contains("twice"));
        assert!(rig.add("toe", Some("foot"), Vec3::ZERO, None).expect_err("orphan").contains("before its children"));
        assert!(rig.add("other", None, Vec3::ZERO, None).expect_err("root").contains("needs a parent"));
    }
}
