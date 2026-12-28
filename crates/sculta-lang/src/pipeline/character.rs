//! Script side of the opt-in character helpers: `skeleton`, `turn`, `reach`, `joint`, `pose` and
//! `attach`, `hair`, `creases` and `drape`. A skeleton is an ordinary list value, so variables, macros and saved sessions need to
//! know nothing about it.

use super::{check_allowed_kwargs, check_positional_count, Arc, FaceSelector, KwArgs, NamedArgs, Parser, PolyMesh, Val, Vec3};
use sculta_character::cloth::{self, Creases, Drape};
use sculta_character::{skin, Hair, Reach, Rig, Rotation};

/// First item of the list that stands for a skeleton.
const MARK: &str = "skeleton";

fn point(p: Vec3) -> Val {
    Val::Num3([p.x, p.y, p.z])
}

fn to_val(rig: &Rig) -> Val {
    let mut out = vec![Val::Str(MARK.into()), point(rig.shift)];
    out.extend(rig.bones().iter().map(|b| {
        Val::List(vec![
            Val::Str(b.name.clone()),
            b.parent.map_or(Val::Bool(false), |p| Val::Str(rig.bones()[p].name.clone())),
            point(b.head),
            b.tip.map_or(Val::Bool(false), point),
            Val::Num(b.turn.w),
            point(b.turn.v),
        ])
    }));
    Val::List(out)
}

fn is_rig(v: &Val) -> bool {
    matches!(v, Val::List(items) if matches!(items.first(), Some(Val::Str(s)) if s == MARK))
}

fn from_val(v: &Val, ctx: &str) -> Result<Rig, String> {
    let items = match v {
        Val::List(items) if is_rig(v) => items,
        _ => return Err(format!("{ctx}: expected a skeleton made with skeleton([...])")),
    };
    let mut rig = Rig::new();
    let broken = || format!("{ctx}: this skeleton has been changed by hand");
    rig.shift = items.get(1).ok_or_else(broken)?.as_vec3(ctx)?;
    for (i, bone) in items[2..].iter().enumerate() {
        let Val::List(b) = bone else { return Err(broken()) };
        let [name, parent, head, tip, w, v] = b.as_slice() else { return Err(broken()) };
        let some = |v: &Val| !matches!(v, Val::Bool(false));
        let parent = some(parent).then(|| parent.as_str(ctx)).transpose()?;
        let tip = some(tip).then(|| tip.as_vec3(ctx)).transpose()?;
        rig.add(name.as_str(ctx)?, parent, head.as_vec3(ctx)?, tip).map_err(|e| format!("{ctx}: {e}"))?;
        rig.turn(i, Rotation::from_parts(w.as_num(ctx)?, v.as_vec3(ctx)?).ok_or_else(broken)?);
    }
    Ok(rig)
}

/// `skeleton([(name, (x,y,z)), (name, parent, (x,y,z)), (name, parent, (x,y,z), tip), ...])`
fn skeleton(bones: &Val, ctx: &str) -> Result<Rig, String> {
    let shape = || format!("{ctx}: expected a list of bones: the first as (name, (x,y,z)), the others as (name, parent, (x,y,z)) with an optional tip (x,y,z)");
    let Val::List(items) = bones else { return Err(shape()) };
    let mut rig = Rig::new();
    for item in items {
        let Val::List(b) = item else { return Err(shape()) };
        let is_name = |v: &Val| matches!(v, Val::Str(_));
        let (name, parent, rest) = match b.as_slice() {
            [name, parent, rest @ ..] if is_name(name) && is_name(parent) => (name, Some(parent.as_str(ctx)?), rest),
            [name, rest @ ..] if is_name(name) => (name, None, rest),
            _ => return Err(shape()),
        };
        let (head, tip) = match rest {
            [head] => (head, None),
            [head, tip] => (head, Some(tip.as_vec3(ctx)?)),
            _ => return Err(shape()),
        };
        rig.add(name.as_str(ctx)?, parent.filter(|p| !p.is_empty()), head.as_vec3(ctx)?, tip).map_err(|e| format!("{ctx}: {e}"))?;
    }
    if rig.bones().is_empty() {
        return Err(shape());
    }
    Ok(rig)
}

/// The arguments an operation takes, how many of them by position, and what it works on. `None` for
/// names that are not a character helper.
fn signature(name: &str) -> Option<(&'static [&'static str], usize, &'static str)> {
    Some(match name {
        "skeleton" => (&["bones"], 1, ""),
        "joint" => (&["rig", "name", "offset"], 3, ""),
        "turn" => (&["name", "by", "axis", "move"], 2, "skeleton"),
        "reach" => (&["name", "to", "bend", "hold"], 2, "skeleton"),
        "pose" => (&["rig", "bones"], 2, "part"),
        "attach" => (&["rig", "name", "origin"], 2, "part"),
        "hair" => (&["guides", "count", "width", "thickness", "clump", "clumps", "length", "vary", "seed", "closed", "segs"], 1, "scalp"),
        "creases" => (&["limb", "count", "depth", "reach", "seed", "faces"], 1, "part"),
        "drape" => (&["length", "folds", "depth", "flare", "thickness", "over", "gap", "dir", "seed", "closed"], 1, "line of points"),
        _ => return None,
    })
}

/// Runs a character helper written as a call, such as `joint(rig, "hand")` or `pose(body, rig)`.
/// `None` when `name` is something else.
pub(super) fn call(p: &mut Parser<'_>, name: &str, pos: &[Val], kw: &KwArgs, line: usize) -> Option<Result<Val, String>> {
    let (allowed, max, on) = signature(name)?;
    let ctx = format!("line {line}: {name}()");
    if matches!(name, "skeleton" | "joint") {
        let run = || {
            check_allowed_kwargs(kw, allowed, &ctx)?;
            check_positional_count(pos.len(), Some(max), Some(allowed), &ctx)?;
            let arg = |i: usize| kw.get(allowed[i]).or(pos.get(i)).ok_or_else(|| format!("{ctx}: missing '{}'", allowed[i]));
            if name == "skeleton" {
                return Ok(to_val(&skeleton(arg(0)?, &ctx)?));
            }
            let rig = from_val(arg(0)?, &ctx)?;
            let bone = rig.find(arg(1)?.as_str(&ctx)?).map_err(|e| format!("{ctx}: {e}"))?;
            let offset = arg(2).ok().map(|v| v.as_vec3(&ctx)).transpose()?.unwrap_or(Vec3::ZERO);
            let (at, turn) = rig.posed()[bone];
            Ok(point(at + turn.apply(offset)))
        };
        return Some(run());
    }
    let (first, rest) = match pos.split_first() {
        Some((first, rest)) => (first.clone(), rest),
        None => return Some(Err(format!("{ctx}: missing the {on} to work on"))),
    };
    pipe(p, &first, name, rest, kw, line)
}

/// Runs a character helper with `|` in front of it. `None` when `name` is something else.
pub(super) fn pipe(p: &mut Parser<'_>, cur: &Val, name: &str, pos: &[Val], kw: &KwArgs, line: usize) -> Option<Result<Val, String>> {
    let (allowed, max, _) = signature(name)?;
    let ctx = format!("line {line}: | {name}()");
    if matches!(name, "skeleton" | "joint") {
        return Some(Err(format!("{ctx}: call it as {name}(...), not after '|'")));
    }
    if let Err(e) = check_allowed_kwargs(kw, allowed, &ctx).and_then(|()| check_positional_count(pos.len(), Some(max), Some(allowed), &ctx)) {
        return Some(Err(e));
    }
    Some(match name {
        "turn" | "reach" => change(p, cur, name, pos, kw, &ctx),
        "hair" => hair(p, cur, pos, kw, &ctx),
        "creases" => creases(p, cur, pos, kw, &ctx),
        "drape" => drape(p, cur, pos, kw, &ctx),
        _ => follow(p, cur, name, pos, kw, &ctx),
    })
}

/// A whole number that is not negative.
fn whole(v: &Val, name: &str, ctx: &str) -> Result<usize, String> {
    let n = v.as_num(ctx)?;
    if n.fract() != 0.0 || !(0.0..=1e6).contains(&n) {
        return Err(format!("{ctx}: {name} must be a whole number, not {n}"));
    }
    Ok(n as usize)
}

fn number(kw: &KwArgs, name: &str, ctx: &str) -> Result<Option<f64>, String> {
    kw.get(name).map(|v| v.as_num(ctx)).transpose()
}

fn seed(kw: &KwArgs, ctx: &str) -> Result<u64, String> {
    Ok(number(kw, "seed", ctx)?.unwrap_or(0.0).to_bits())
}

/// Refuses a result that is larger than a part may be.
fn part(p: &Parser<'_>, out: PolyMesh, ctx: &str) -> Result<Val, String> {
    let max = p.scene.max_faces_per_part;
    if out.faces.len() > max {
        return Err(format!("{ctx}: the result has {} faces, more than the limit of {max}", out.faces.len()));
    }
    Ok(Val::Mesh(Arc::new(out)))
}

fn shallower(p: &mut Parser<'_>, depth: Option<f64>, ctx: &str) {
    if let Some(depth) = depth {
        p.scene.push_warning(format!("{ctx}: the folds would run into each other, so their depth is {depth:.3} instead"));
    }
}

/// `scalp | hair([guide, ...])`
fn hair(p: &mut Parser<'_>, cur: &Val, pos: &[Val], kw: &KwArgs, ctx: &str) -> Result<Val, String> {
    let scalp = p.mesh_or_union(cur.clone(), ctx)?;
    let shape = || format!("{ctx}: expected a list of guide curves, each a list of points (x,y,z) from root to tip");
    let Some(Val::List(items)) = kw.get("guides").or(pos.first()) else { return Err(shape()) };
    // One guide may come without a list around it.
    let is_curve = |v: &Val| matches!(v, Val::List(points) if points.len() > 1 && points.iter().all(|q| q.as_vec3(ctx).is_ok()));
    let one = is_curve(kw.get("guides").or(pos.first()).ok_or_else(shape)?);
    let guides = if one {
        vec![items.iter().map(|q| q.as_vec3(ctx)).collect::<Result<Vec<_>, _>>()?]
    } else {
        items.iter().map(|g| if is_curve(g) { g.as_vec3_list(ctx) } else { Err(shape()) }).collect::<Result<_, _>>()?
    };
    let mut h = Hair { width: number(kw, "width", ctx)?, thickness: number(kw, "thickness", ctx)?, seed: seed(kw, ctx)?, ..Hair::default() };
    if one {
        h.count = 1;
    }
    for (name, to) in [("count", &mut h.count), ("segs", &mut h.segs)] {
        if let Some(v) = kw.get(name) {
            *to = whole(v, name, ctx)?;
        }
    }
    if h.count > 512 || h.segs > 128 {
        return Err(format!("{ctx}: at most 512 locks of 128 segs at once"));
    }
    h.clumps = kw.get("clumps").map(|v| whole(v, "clumps", ctx)).transpose()?;
    for (name, to) in [("clump", &mut h.clump), ("length", &mut h.length), ("vary", &mut h.vary)] {
        if let Some(v) = number(kw, name, ctx)? {
            *to = v;
        }
    }
    h.closed = kw.get("closed").map(|v| v.as_bool(ctx)).transpose()?.unwrap_or(false);
    let out = sculta_character::hair(&scalp, &guides, &h).map_err(|e| format!("{ctx}: {e}"))?;
    part(p, out, ctx)
}

/// `sleeve | creases([shoulder, elbow, hand])`
fn creases(p: &mut Parser<'_>, cur: &Val, pos: &[Val], kw: &KwArgs, ctx: &str) -> Result<Val, String> {
    let of = |e: String| format!("{ctx}: {e}");
    let mesh = p.mesh_or_union(cur.clone(), ctx)?;
    let limb = kw.get("limb").or(pos.first()).ok_or_else(|| format!("{ctx}: which bend? give [above, bend, below], three points in the middle of the limb"))?.as_vec3_list(ctx)?;
    let limb = <[Vec3; 3]>::try_from(limb).map_err(|_| format!("{ctx}: expected three points: [above, bend, below]"))?;
    let mut c = Creases { depth: number(kw, "depth", ctx)?, reach: number(kw, "reach", ctx)?, seed: seed(kw, ctx)?, ..Creases::default() };
    if let Some(v) = kw.get("count") {
        c.count = whole(v, "count", ctx)?;
    }
    // Only corners with chosen faces all around them move, so that the border of a sleeve stays.
    let mut fixed = vec![false; mesh.verts.len()];
    if let Some(v) = kw.get("faces") {
        let chosen = FaceSelector::parse_simple(v.as_str(ctx)?).map_err(of)?.select(&mesh);
        let mut inside = vec![false; mesh.faces.len()];
        chosen.into_iter().for_each(|f| inside[f] = true);
        for (f, _) in mesh.faces.iter().zip(inside).filter(|(_, inside)| !inside) {
            f.verts.iter().for_each(|&v| fixed[v] = true);
        }
    }
    let (out, depth) = cloth::creases(&mesh, limb, &c, &fixed).map_err(of)?;
    shallower(p, depth, ctx);
    part(p, out, ctx)
}

/// `[(x,y,z), ...] | drape(40)`
fn drape(p: &mut Parser<'_>, cur: &Val, pos: &[Val], kw: &KwArgs, ctx: &str) -> Result<Val, String> {
    let line = match cur {
        Val::List(_) if !is_rig(cur) => cur.as_vec3_list(ctx)?,
        _ => return Err(format!("{ctx}: works on the line the cloth hangs from: [(x,y,z), ...] | drape(length)")),
    };
    // Several bodies stay apart: joining them just to measure distances would be slow.
    let over = match kw.get("over") {
        None => Vec::new(),
        Some(Val::List(parts)) => parts.iter().map(|v| p.mesh_or_union(v.clone(), ctx)).collect::<Result<_, _>>()?,
        Some(v) => vec![p.mesh_or_union(v.clone(), ctx)?],
    };
    let length = kw.get("length").or(pos.first()).ok_or_else(|| format!("{ctx}: how long? drape(length)"))?.as_num(ctx)?;
    let get = |name: &str, or: f64| number(kw, name, ctx).map(|v| v.unwrap_or(or));
    let first_is_last = line.len() > 3 && (line[0] - line[line.len() - 1]).len() < 1e-9;
    let d = Drape {
        length,
        folds: kw.get("folds").map(|v| whole(v, "folds", ctx)).transpose()?.unwrap_or(8),
        depth: number(kw, "depth", ctx)?,
        flare: get("flare", 0.0)?,
        thickness: get("thickness", 0.02 * length)?,
        dir: kw.get("dir").map(|v| v.as_vec3(ctx)).transpose()?.unwrap_or(-Vec3::Z),
        gap: get("gap", 0.0)?,
        seed: seed(kw, ctx)?,
        closed: kw.get("closed").map(|v| v.as_bool(ctx)).transpose()?.unwrap_or(first_is_last),
    };
    let (out, depth) = cloth::drape(&line, &over.iter().map(|m| &**m).collect::<Vec<_>>(), &d).map_err(|e| format!("{ctx}: {e}"))?;
    shallower(p, depth, ctx);
    part(p, out, ctx)
}

/// `turn` and `reach`.
fn change(p: &mut Parser<'_>, cur: &Val, name: &str, pos: &[Val], kw: &KwArgs, ctx: &str) -> Result<Val, String> {
    let mut rig = from_val(cur, ctx)?;
    let of = |e: String| format!("{ctx}: {e}");
    let first = kw.get("name").or(pos.first()).ok_or_else(|| format!("{ctx}: which joint?"))?;
    if name == "reach" {
        let bone = first.as_str(ctx)?;
        let to = kw.get("to").or(pos.get(1)).ok_or_else(|| format!("{ctx}: reach where? give a point (x,y,z)"))?.as_vec3(ctx)?;
        let bend = kw.get("bend").map(|v| v.as_vec3(ctx)).transpose()?;
        let hold = kw.get("hold").map(|v| v.as_bool(ctx)).transpose()?.unwrap_or(false);
        let end = rig.find(bone).map_err(of)?;
        if let Reach::Short(by) = rig.reach(end, to, bend, hold).map_err(of)? {
            p.scene.push_warning(format!("{ctx}: '{bone}' stops {by:.3} short of the target: its limb goes no further"));
        }
    } else {
        // One joint, or a list of (name, (rx, ry, rz)).
        let mut turns: Vec<(&str, Rotation)> = Vec::new();
        let by = kw.get("by").or(pos.get(1));
        let axis = kw.get("axis").map(|v| v.as_vec3(ctx)).transpose()?;
        match (first, by, axis) {
            (Val::List(items), None, None) => {
                for item in items {
                    let Val::List(t) = item else { return Err(format!("{ctx}: expected a list of (name, (rx, ry, rz))")) };
                    let [joint, by] = t.as_slice() else { return Err(format!("{ctx}: expected a list of (name, (rx, ry, rz))")) };
                    turns.push((joint.as_str(ctx)?, Rotation::from_euler_deg(by.as_vec3(ctx)?)));
                }
            }
            (joint, Some(by), Some(axis)) => {
                if !axis.is_finite() || axis.len() < 1e-12 {
                    return Err(format!("{ctx}: axis needs a direction such as (1, 0, 0)"));
                }
                turns.push((joint.as_str(ctx)?, Rotation::about(axis, by.as_num(ctx)?.to_radians())));
            }
            (joint, Some(Val::Num(_)), None) => return Err(format!("{ctx}: an angle needs an axis: turn(\"{}\", 45, axis=(1, 0, 0))", joint.as_str(ctx)?)),
            (joint, Some(by), None) => turns.push((joint.as_str(ctx)?, Rotation::from_euler_deg(by.as_vec3(ctx)?))),
            (joint, None, _) if kw.contains_key("move") => turns.push((joint.as_str(ctx)?, Rotation::IDENTITY)),
            _ => return Err(format!("{ctx}: turn by how much? give degrees about X, Y and Z: turn(\"elbow\", (0, 0, 45))")),
        }
        if let Some(by) = kw.get("move") {
            let by = by.as_vec3(ctx)?;
            if turns.iter().any(|(joint, _)| rig.bones()[0].name != *joint) || !by.is_finite() {
                return Err(format!("{ctx}: only the first bone '{}' can move; the others keep their distance", rig.bones()[0].name));
            }
            rig.shift += by;
        }
        for (joint, by) in turns {
            if !(by.w.is_finite() && by.v.is_finite()) {
                return Err(format!("{ctx}: '{joint}' needs finite angles"));
            }
            let bone = rig.find(joint).map_err(of)?;
            rig.turn(bone, by);
        }
    }
    Ok(to_val(&rig))
}

/// `pose` and `attach`.
fn follow(p: &mut Parser<'_>, cur: &Val, name: &str, pos: &[Val], kw: &KwArgs, ctx: &str) -> Result<Val, String> {
    if is_rig(cur) {
        return Err(format!("{ctx}: works on a part, and gets the skeleton as argument: part | {name}(rig)"));
    }
    let of = |e: String| format!("{ctx}: {e}");
    let mut mesh = p.mesh_or_union(cur.clone(), ctx)?;
    let rig = from_val(kw.get("rig").or(pos.first()).ok_or_else(|| format!("{ctx}: missing the skeleton"))?, ctx)?;
    if name == "attach" {
        let bone = kw.get("name").or(pos.get(1)).ok_or_else(|| format!("{ctx}: attach to which bone?"))?.as_str(ctx)?;
        let origin = kw.get("origin").map(|v| v.as_bool(ctx)).transpose()?.unwrap_or(false);
        skin::attach(Arc::make_mut(&mut mesh), &rig, rig.find(bone).map_err(of)?, origin);
        return Ok(Val::Mesh(mesh));
    }
    let bones = match kw.get_any(&["bones"]).or(pos.get(1)) {
        None => None,
        // A name stands for the bone and everything below it, a list for just those in it.
        Some(Val::Str(root)) => {
            let root = rig.find(root).map_err(of)?;
            Some((0..rig.bones().len()).filter(|&i| rig.is_below(i, root)).collect::<Vec<_>>())
        }
        Some(Val::List(names)) => Some(names.iter().map(|n| rig.find(n.as_str(ctx)?).map_err(of)).collect::<Result<_, _>>()?),
        Some(_) => return Err(format!("{ctx}: bones= takes a name or a list of names")),
    };
    if let Some((joint, deg)) = skin::too_sharp(&rig) {
        p.scene.push_warning(format!("{ctx}: '{joint}' bends by {deg:.0} degrees; beyond {:.0} its inside may run into itself", skin::MAX_BEND_DEG));
    }
    let (out, crossed) = skin::pose(&mesh, &rig, bones.as_deref()).map_err(of)?;
    if let Some(at) = crossed {
        let e = format!(
            "{ctx}: the pose pushes parts of the body through each other near ({:.1}, {:.1}, {:.1}): bend less, or pose the limb as a part of its own and join it with smooth_add",
            at.x, at.y, at.z
        );
        if p.scene.strict_manifold {
            return Err(e);
        }
        p.scene.push_warning(e);
    }
    part(p, out, ctx)
}
