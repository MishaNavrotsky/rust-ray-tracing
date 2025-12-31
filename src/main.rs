use std::{
    process::exit,
    time::{Duration, Instant},
};

use glam::{Mat4, Quat, Vec3, Vec3A};
use minifb::{Key, Window, WindowOptions};

use rayon::prelude::*;

mod bvh;

const WIDTH: usize = 800;
const HEIGHT: usize = 600;

fn main() {
    let mut buffer: Vec<u32> = vec![0; WIDTH * HEIGHT];

    let mut window =
        Window::new("Minifb Example", WIDTH, HEIGHT, WindowOptions::default()).unwrap();
    window.set_target_fps(usize::MAX);

    let (models, _) = tobj::load_obj(
        "obj/cube.obj",
        &tobj::LoadOptions {
            triangulate: true,
            ..Default::default()
        },
    )
    .unwrap();

    let mesh = &models[0].mesh;

    let mut scene = bvh::BvhScene::new();
    // scene.add_mesh(bvh::UMesh {
    //     name: "Cube1".to_string(),
    //     mesh: mesh.clone(),
    //     world_transform: Mat4::from_translation(Vec3::new(0.0, 0.0, -10.0)),
    // });

    scene.add_mesh(bvh::UMesh {
        name: "plant".to_string(),
        mesh: mesh.clone(),
        world_transform: Mat4::from_scale_rotation_translation(
            Vec3::new(10.0, 10.0, 10.0),
            Quat::from_euler(
                glam::EulerRot::XYZ,
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
            ),
            Vec3::new(90.0, -20.0, -300.0),
        ),
    });

    scene.add_mesh(bvh::UMesh {
        name: "plant".to_string(),
        mesh: mesh.clone(),
        world_transform: Mat4::from_scale_rotation_translation(
            Vec3::new(10.0, 10.0, 10.0),
            Quat::from_euler(
                glam::EulerRot::XYZ,
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
            ),
            Vec3::new(0.0, 30.0, -300.0),
        ),
    });

    scene.add_mesh(bvh::UMesh {
        name: "plant".to_string(),
        mesh: mesh.clone(),
        world_transform: Mat4::from_scale_rotation_translation(
            Vec3::new(10.0, 10.0, 10.0),
            Quat::from_euler(
                glam::EulerRot::XYZ,
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
                0.0_f32.to_radians(),
            ),
            Vec3::new(0.0, -80.0, -300.0),
        ),
    });

    let fov = 60.0_f32.to_radians();
    let aspect = WIDTH as f32 / HEIGHT as f32;
    let scale = (fov * 0.5).tan();

    while window.is_open() && !window.is_key_down(Key::Escape) {
        let time_start = Instant::now();
        buffer
            .par_chunks_mut(WIDTH)
            .enumerate()
            .for_each(|(y, row)| {
                for x in 0..WIDTH {
                    let px = (2.0 * (x as f32 + 0.5) / WIDTH as f32 - 1.0) * aspect * scale;
                    let py = (1.0 - 2.0 * (y as f32 + 0.5) / HEIGHT as f32) * scale;

                    let direction = Vec3A::new(px, py, -1.0).normalize();
                    let origin = Vec3A::ZERO;

                    let hit = scene.trace_ray(origin, direction);

                    row[x] = if let Some(hits) = hit {
                        match hits.len() {
                            1 => 0xFF_FF_FF,
                            2 => 0xFF_00_00,
                            3 => 0x00_FF_00,
                            _ => 0xFF_FF_FF,
                        }
                    } else {
                        0x00_00_00
                    };
                }
            });
        println!("Time to render: {:?}", Instant::now() - time_start);
        window.update_with_buffer(&buffer, WIDTH, HEIGHT).unwrap();
    }
}
