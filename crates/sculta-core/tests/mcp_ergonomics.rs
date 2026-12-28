use sculta_core::math::Vec3;
use sculta_core::{Material, Scene, SceneError};

mod support;
use support::decode_png_rgb;

fn make_two_colored_parts_scene() -> Scene {
    let mut scene = Scene::new();
    scene
        .add_box("part_red", 2.0, 2.0, 2.0, Vec3::new(-3.0, 0.0, 0.0))
        .expect("add part_red");
    let mut red_mesh = (**scene.get_part("part_red").expect("get part_red")).clone();
    red_mesh.assign_material(
        Material {
            name: "red".into(),
            color: [0.95, 0.12, 0.12, 1.0],
            metallic: 0.1,
            roughness: 0.5,
            ..Default::default()
        },
        None,
    );
    scene.set_part("part_red", red_mesh).expect("set part_red");

    scene
        .add_box("part_green", 2.0, 2.0, 2.0, Vec3::new(3.0, 0.0, 0.0))
        .expect("add part_green");
    let mut green_mesh = (**scene.get_part("part_green").expect("get part_green")).clone();
    green_mesh.assign_material(
        Material {
            name: "green".into(),
            color: [0.12, 0.90, 0.18, 1.0],
            metallic: 0.1,
            roughness: 0.5,
            ..Default::default()
        },
        None,
    );
    scene
        .set_part("part_green", green_mesh)
        .expect("set part_green");
    scene
}

#[test]
fn scalar_persistence_and_transactional_restore() {
    let mut scene = Scene::new();
    assert!(scene.scalars().is_empty());
    assert_eq!(scene.get_scalar("r"), None);

    scene.set_scalar("r", 12.5);
    scene.set_scalar("teeth", 24.0);
    assert_eq!(scene.get_scalar("r"), Some(12.5));
    assert_eq!(scene.get_scalar("teeth"), Some(24.0));
    assert_eq!(scene.scalars().len(), 2);

    // Checkpoint saves scalars alongside scene geometry
    scene.checkpoint("v1");

    // Mutate, add, and overwrite scalars after checkpoint
    scene.set_scalar("r", 99.0);
    scene.set_scalar("pitch", 2.0);
    assert_eq!(scene.get_scalar("r"), Some(99.0));
    assert_eq!(scene.get_scalar("pitch"), Some(2.0));

    // Rollback restores exact scalar map from checkpoint
    scene.rollback("v1").unwrap();
    assert_eq!(scene.get_scalar("r"), Some(12.5));
    assert_eq!(scene.get_scalar("teeth"), Some(24.0));
    assert_eq!(scene.get_scalar("pitch"), None);
    assert_eq!(scene.scalars().len(), 2);

    // Undo after rollback restores pre-rollback scalar state
    scene.undo().unwrap();
    assert_eq!(scene.get_scalar("r"), Some(99.0));
    assert_eq!(scene.get_scalar("pitch"), Some(2.0));

    // push_undo + clear_scalars + undo restores scalars
    scene.push_undo();
    scene.clear_scalars();
    assert!(scene.scalars().is_empty());
    assert_eq!(scene.get_scalar("r"), None);

    scene.undo().unwrap();
    assert_eq!(scene.get_scalar("r"), Some(99.0));
    assert_eq!(scene.get_scalar("teeth"), Some(24.0));
    assert_eq!(scene.get_scalar("pitch"), Some(2.0));
}

#[test]
fn merged_scene_mesh_preserves_materials_and_bbox() {
    let empty = Scene::new();
    assert!(matches!(empty.merged_scene_mesh(), Err(SceneError::EmptyScene)));

    let scene = make_two_colored_parts_scene();

    // Default single-part merged_mesh(None) only returns last modified part ("part_green")
    let last_only = scene.merged_mesh(None).unwrap();
    let last_bb = last_only.aabb();
    assert!((last_bb.min.x - 2.0).abs() < 1e-6);
    assert!((last_bb.max.x - 4.0).abs() < 1e-6);

    // merged_scene_mesh() combines both parts and preserves both materials
    let merged = scene.merged_scene_mesh().unwrap();
    let bb = merged.aabb();
    assert!((bb.min.x - (-4.0)).abs() < 1e-6, "min.x={}", bb.min.x);
    assert!((bb.max.x - 4.0).abs() < 1e-6, "max.x={}", bb.max.x);
    assert!((bb.min.y - (-1.0)).abs() < 1e-6);
    assert!((bb.max.y - 1.0).abs() < 1e-6);
    assert!((bb.min.z - (-1.0)).abs() < 1e-6);
    assert!((bb.max.z - 1.0).abs() < 1e-6);

    assert_eq!(merged.materials.len(), 2, "expected 2 distinct materials");
    let red_id = merged.materials.iter().position(|m| m.name == "red").expect("red material missing") as u16;
    let green_id = merged.materials.iter().position(|m| m.name == "green").expect("green material missing") as u16;
    assert_ne!(red_id, green_id);

    let red_faces = merged.faces.iter().filter(|f| f.mat_id == red_id).count();
    let green_faces = merged.faces.iter().filter(|f| f.mat_id == green_id).count();
    assert_eq!(red_faces, 6);
    assert_eq!(green_faces, 6);
}

#[test]
fn render_preview_scene_and_bytes_contain_both_part_colors() {
    let scene = make_two_colored_parts_scene();

    // In-memory bytes API
    let png_bytes = scene.render_preview_scene_bytes(256).unwrap();
    let (w, h, rgb) = decode_png_rgb(&png_bytes);
    assert_eq!((w, h), (256, 256));

    let mut red_pixels = 0usize;
    let mut green_pixels = 0usize;
    for px in rgb.chunks_exact(3) {
        let (r, g, b) = (px[0] as i32, px[1] as i32, px[2] as i32);
        if r - g > 60 && r - b > 60 {
            red_pixels += 1;
        }
        if g - r > 60 && g - b > 60 {
            green_pixels += 1;
        }
    }
    assert!(
        red_pixels > 50,
        "expected red pixels from part_red in scene render, got {red_pixels}"
    );
    assert!(
        green_pixels > 50,
        "expected green pixels from part_green in scene render, got {green_pixels}"
    );

    // File output API writes a valid PNG containing both colors
    let tmp_path = std::env::temp_dir().join(format!(
        "sculta_mcp_ergonomics_scene_{}.png",
        std::process::id()
    ));
    scene.render_preview_scene(&tmp_path, 256).unwrap();
    let disk_bytes = std::fs::read(&tmp_path).unwrap();
    let _ = std::fs::remove_file(&tmp_path);
    let (dw, dh, drgb) = decode_png_rgb(&disk_bytes);
    assert_eq!((dw, dh), (256, 256));
    let disk_red = drgb
        .chunks_exact(3)
        .filter(|px| px[0] as i32 - px[1] as i32 > 60 && px[0] as i32 - px[2] as i32 > 60)
        .count();
    let disk_green = drgb
        .chunks_exact(3)
        .filter(|px| px[1] as i32 - px[0] as i32 > 60 && px[1] as i32 - px[2] as i32 > 60)
        .count();
    assert!(disk_red > 50, "expected red pixels in disk PNG, got {disk_red}");
    assert!(disk_green > 50, "expected green pixels in disk PNG, got {disk_green}");
}

#[test]
fn export_blueprint_svg_scene_spans_all_parts() {
    let scene = make_two_colored_parts_scene();
    let svg = scene.export_blueprint_svg_scene_string().unwrap();
    assert!(svg.starts_with("<svg "), "invalid SVG header");
    assert!(svg.trim_end().ends_with("</svg>"), "missing SVG closing tag");
    assert!(svg.contains("sculta_scene"), "expected scene title in blueprint");
    assert!(svg.contains("SIZE: 8.000 x 2.000 x 2.000 m"), "expected combined bbox in blueprint");
    assert!(svg.contains("VOL:  16.0000 m^3"), "expected combined volume in blueprint");

    let tmp_svg = std::env::temp_dir().join(format!(
        "sculta_mcp_ergonomics_scene_{}.svg",
        std::process::id()
    ));
    scene.export_blueprint_svg_scene(&tmp_svg).unwrap();
    let disk_svg = std::fs::read_to_string(&tmp_svg).unwrap();
    let _ = std::fs::remove_file(&tmp_svg);
    assert!(disk_svg.starts_with("<svg "), "invalid disk SVG header");
    assert!(disk_svg.contains("sculta_scene"), "expected scene title in disk SVG");
    assert!(disk_svg.contains("SIZE: 8.000 x 2.000 x 2.000 m"), "expected combined bbox in disk SVG");
    assert_eq!(disk_svg.len(), svg.len());
}

#[test]
fn scene_revision_staleness_and_view_bytes_helpers() {
    let mut scene = Scene::new();
    assert_eq!(scene.revision(), 0);
    assert!(!scene.is_stale_since_render());
    assert!(!scene.is_stale_since_export());
    assert_eq!(scene.sync_status(true), None);

    scene.add_box("a", 2.0, 2.0, 2.0, Vec3::ZERO).unwrap();
    let rev1 = scene.revision();
    assert!(rev1 > 0);
    scene.mark_rendered();
    scene.mark_exported();
    assert!(!scene.is_stale_since_render());
    assert!(!scene.is_stale_since_export());
    assert_eq!(scene.sync_status(true), None);

    // Aborted transaction restores revision so staleness stays false
    let tx = scene.begin_transaction();
    scene.add_box("b", 1.0, 1.0, 1.0, Vec3::new(3.0, 0.0, 0.0)).unwrap();
    assert!(scene.is_stale_since_render());
    scene.abort_transaction(tx);
    assert_eq!(scene.revision(), rev1);
    assert!(!scene.is_stale_since_render());
    assert!(!scene.is_stale_since_export());

    // Checkpoint + edit + rollback keeps revision monotonic (stale relative to earlier render)
    scene.checkpoint("v1");
    scene.add_box("b", 1.0, 1.0, 1.0, Vec3::new(3.0, 0.0, 0.0)).unwrap();
    let rev2 = scene.revision();
    assert!(rev2 > rev1);
    assert!(scene.is_stale_since_render());
    assert!(scene.is_stale_since_export());
    scene.mark_rendered();
    assert!(!scene.is_stale_since_render());
    scene.rollback("v1").unwrap();
    assert!(scene.revision() > rev2);
    assert!(scene.is_stale_since_render());

    // Single-part drill-down and named view-bytes rendering
    let part_report = scene.observe_part("a").unwrap();
    assert!(part_report.contains("- a:"), "{part_report}");
    assert!(part_report.contains("sync: rev=r"), "{part_report}");
    assert!(matches!(scene.observe_part("nope"), Err(SceneError::UnknownPart(..))));

    for view in ["quad", "front", "back", "right", "left", "top", "iso"] {
        let single_png = scene.render_preview_view_bytes(Some("a"), 128, view).unwrap();
        let (w, h, _) = decode_png_rgb(&single_png);
        assert_eq!((w, h), (128, 128));

        let scene_png = scene.render_preview_scene_view_bytes(128, view).unwrap();
        let (sw, sh, _) = decode_png_rgb(&scene_png);
        assert_eq!((sw, sh), (128, 128));
    }
    assert!(scene.render_preview_view_bytes(Some("a"), 128, "invalid_view").is_err());
}

#[test]
fn observations_keep_small_nonzero_volumes_visible() {
    let mut scene = Scene::new();
    let empty = scene.invariants_map();
    scene.add_box("part", 0.012, 0.010, 0.008, Vec3::ZERO).unwrap();
    let obs = scene.observe(0.0, Some(&empty));
    assert!(scene.observe_part("part").unwrap().contains("vol=9.60e-7 "));
    assert_eq!(obs.diff, "+part (vol=9.60e-7)");

    let small = scene.invariants_map();
    scene.add_box("part", 0.02, 0.1, 0.1, Vec3::ZERO).unwrap();
    let larger = scene.invariants_map();
    assert_eq!(
        scene.observe(0.0, Some(&small)).diff,
        "part: vol +1.99e-4 -> 2.00e-4 | F +0"
    );
    scene.add_box("part", 0.012, 0.010, 0.008, Vec3::ZERO).unwrap();
    assert_eq!(
        scene.observe(0.0, Some(&larger)).diff,
        "part: vol -1.99e-4 -> 9.60e-7 | F +0"
    );

    scene.add_box("part", 1.0, 1.0, 1.0, Vec3::ZERO).unwrap();
    assert!(scene.observe_part("part").unwrap().contains("vol=1.000 "));
}

#[test]
fn volume_diffs_use_the_part_scale() {
    let mut scene = Scene::new();
    scene.add_box("part", 0.1, 0.1, 0.15, Vec3::ZERO).unwrap();
    assert!(scene.observe_part("part").unwrap().contains("vol=0.00150 "));

    let prev = scene.invariants_map();
    scene.add_box("part", 0.1, 0.1, 0.145, Vec3::ZERO).unwrap();
    let diff = scene.observe(0.0, Some(&prev)).diff;
    assert_eq!(diff, "part: vol -5.00e-5 -> 0.00145 | F +0");

    scene.add_box("part", 300.0, 200.0, 100.0, Vec3::ZERO).unwrap();
    let mut prev = scene.invariants_map();
    let part = prev.get_mut("part").unwrap();
    part.volume -= 9.31e-10;
    assert!(scene.observe(0.0, Some(&prev)).diff.is_empty());
    prev.get_mut("part").unwrap().faces -= 1;
    let diff = scene.observe(0.0, Some(&prev)).diff;
    assert_eq!(diff, "part: vol +0.000 -> 6000000.000 | F +1");
}
