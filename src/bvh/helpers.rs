use glam::{Mat4, Vec3A};
use obvhs::aabb::Aabb;
use obvhs::rt_triangle::RtTriangle;

pub fn mesh_to_triangles(mesh: &tobj::Mesh) -> Vec<RtTriangle> {
    mesh.indices
        .chunks_exact(3)
        .map(|i| {
            let v0 = Vec3A::new(
                mesh.positions[i[0] as usize * 3],
                mesh.positions[i[0] as usize * 3 + 1],
                mesh.positions[i[0] as usize * 3 + 2],
            );
            let v1 = Vec3A::new(
                mesh.positions[i[1] as usize * 3],
                mesh.positions[i[1] as usize * 3 + 1],
                mesh.positions[i[1] as usize * 3 + 2],
            );
            let v2 = Vec3A::new(
                mesh.positions[i[2] as usize * 3],
                mesh.positions[i[2] as usize * 3 + 1],
                mesh.positions[i[2] as usize * 3 + 2],
            );

            RtTriangle::new(v0, v1, v2)
        })
        .collect()
}

pub fn transform_aabb(local: &Aabb, world_transform: &Mat4) -> Aabb {
    let min = local.min;
    let max = local.max;

    let corners = [
        Vec3A::new(min.x, min.y, min.z),
        Vec3A::new(max.x, min.y, min.z),
        Vec3A::new(min.x, max.y, min.z),
        Vec3A::new(max.x, max.y, min.z),
        Vec3A::new(min.x, min.y, max.z),
        Vec3A::new(max.x, min.y, max.z),
        Vec3A::new(min.x, max.y, max.z),
        Vec3A::new(max.x, max.y, max.z),
    ];

    let transformed: Vec<Vec3A> = corners
        .iter()
        .map(|&c| (world_transform * c.extend(1.0)).truncate().into())
        .collect();

    // Compute new min and max
    let mut world_min = Vec3A::splat(f32::INFINITY);
    let mut world_max = Vec3A::splat(f32::NEG_INFINITY);

    for v in transformed {
        world_min = world_min.min(v);
        world_max = world_max.max(v);
    }

    Aabb::new(world_min, world_max)
}
