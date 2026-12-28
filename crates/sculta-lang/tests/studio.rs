//! `studio(...)` sets how previews of a scene look.

use sculta_core::render::Look;
use sculta_core::scene::Scene;
use sculta_lang::{eval_script, Dialect};

fn look(code: &str) -> Look {
    let mut s = Scene::new();
    eval_script(&mut s, Dialect::Pipe, code).unwrap_or_else(|e| panic!("{e}\n{code}"));
    s.preview_options().look
}

#[test]
fn sets_the_look_of_previews() {
    assert_eq!(look("a = box(1, 1, 1)"), Look::default());
    assert_eq!(look("studio()"), Look::default());
    assert_eq!(look(r#"studio("soft")"#), Look { soft: true, ..Look::default() });
    let full = Look { soft: true, bloom: 1.5, background: Some([0.1, 0.2, 0.3]), lines: Some(true) };
    assert_eq!(look(r#"studio(light="soft", bloom=1.5, background=(0.1, 0.2, 0.3), lines=true)"#), full);
    assert!(look(r#"studio(background="dark")"#).background.is_some());
    // The last one counts.
    assert_eq!(look("studio(\"soft\", 2)\nstudio(bloom=1)"), Look { bloom: 1.0, ..Look::default() });
}

#[test]
fn names_stay_free_for_scripts() {
    let mut s = Scene::new();
    eval_script(&mut s, Dialect::Pipe, "def studio(x) = box(x, x, x)\na = studio(2)").expect("own macro");
    assert!(s.get_part("a").is_ok());
}

#[test]
fn a_failed_script_leaves_the_look_alone() {
    let mut s = Scene::new();
    eval_script(&mut s, Dialect::Pipe, "studio(bloom=1)").expect("look");
    eval_script(&mut s, Dialect::Pipe, "studio(bloom=3)\na = nothing").expect_err("unknown name");
    assert_eq!(s.preview_options().look.bloom, 1.0);
}

#[test]
fn says_what_is_wrong() {
    for (code, part) in [
        (r#"studio(light="hard")"#, "unknown light \"hard\""),
        ("studio(bloom=-1)", "bloom must be between 0 and 10"),
        (r#"studio(background="blue")"#, "unknown background \"blue\""),
        ("studio(glow=1)", "bloom"),
    ] {
        let e = eval_script(&mut Scene::new(), Dialect::Pipe, code).expect_err(code);
        assert!(e.contains(part), "{e}");
    }
}
