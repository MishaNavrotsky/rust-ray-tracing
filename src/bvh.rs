use glam::Mat4;
use obvhs::aabb::Aabb;
use obvhs::cwbvh::CwBvh;
use obvhs::ray::{Ray, RayHit};
use obvhs::rt_triangle::RtTriangle;

use crate::bvh::helpers::transform_aabb;
use obvhs::{Boundable, BvhBuildParams};

mod helpers;

pub struct Blas(pub Vec<RtTriangle>, pub CwBvh);
#[derive(Copy, Clone, PartialEq, Eq, Hash, Debug)]
pub struct BlasId(pub usize);

pub struct BlasInstance {
    pub name: String,
    pub blas_id: BlasId,
    pub world_transform: Mat4,
    pub world_inv_transform: Mat4,
    pub world_aabb: Aabb,
}
#[derive(Copy, Clone, PartialEq, Eq, Hash, Debug)]
pub struct BlasInstanceId(pub usize);

#[derive(Copy, Clone, Debug)]
pub struct TlasPrimitive {
    pub world_aabb: Aabb,
}

impl Boundable for TlasPrimitive {
    fn aabb(&self) -> Aabb {
        self.world_aabb
    }
}

pub struct Tlas {
    pub bvh: Option<CwBvh>,
    pub blas_instances: Vec<BlasInstance>,
}
pub trait TlasTrait {
    fn add_blas_instance(&mut self, instance: BlasInstance) -> BlasInstanceId;
}

impl TlasTrait for Tlas {
    fn add_blas_instance(&mut self, instance: BlasInstance) -> BlasInstanceId {
        let blas_instance_id = BlasInstanceId(self.blas_instances.len());
        self.blas_instances.push(instance);
        blas_instance_id
    }
}

pub struct UMesh {
    pub name: String,
    pub mesh: tobj::Mesh,
    pub world_transform: Mat4,
}

pub struct BvhScene {
    tlas: Tlas,
    tlas_dirty: bool,
    meshes: Vec<Blas>,
}

fn transform_ray(ray: &Ray, inverse: &Mat4) -> Ray {
    let local_origin = inverse.transform_point3a(ray.origin);
    let local_dir = inverse.transform_vector3a(ray.direction);
    Ray::new(local_origin, local_dir, ray.tmin, f32::INFINITY)
}

impl BvhScene {
    pub fn new() -> Self {
        Self {
            tlas: Tlas {
                bvh: None,
                blas_instances: Vec::new(),
            },
            tlas_dirty: false,
            meshes: Vec::new(),
        }
    }
    pub fn add_mesh(&mut self, mesh: UMesh) -> BlasInstanceId {
        let triangles = helpers::mesh_to_triangles(&mesh.mesh);
        let mut duration = std::time::Duration::new(0, 0);
        let internal_cwbvh = obvhs::cwbvh::builder::build_cwbvh(
            &triangles,
            BvhBuildParams::very_slow_build(),
            &mut duration,
        );
        let blas = Blas(triangles, internal_cwbvh);
        let blast_local_aabb = blas.1.total_aabb;
        let blas_id = BlasId(self.meshes.len());
        self.meshes.push(blas);

        let blas_instance = BlasInstance {
            name: mesh.name,
            blas_id: blas_id,
            world_transform: mesh.world_transform,
            world_inv_transform: mesh.world_transform.inverse(),
            world_aabb: transform_aabb(&blast_local_aabb, &mesh.world_transform),
        };
        let blas_instance_id = self.tlas.add_blas_instance(blas_instance);
        self.tlas_dirty = true;
        self.rebuild_tlas_if_needed();

        blas_instance_id
    }
    pub fn trace_ray(
        &self,
        origin: glam::Vec3A,
        direction: glam::Vec3A,
    ) -> Option<Vec<BlasInstanceId>> {
        let ray = Ray::new(origin, direction, 0.0, f32::MAX);

        let mut hit: RayHit = RayHit::none();

        let mut hit_blas_instance_ids: Vec<BlasInstanceId> = Vec::new();
        hit_blas_instance_ids.reserve(8);
        let tlas_bvh = self.tlas.bvh.as_ref()?;
        let mut ray_traversal = tlas_bvh.new_ray_traversal(ray);
        while tlas_bvh.ray_traverse_dynamic(&mut ray_traversal, &mut hit, |ray, id| {
            let blas_instance_id = self.tlas.bvh.as_ref().unwrap().primitive_indices[id];
            hit_blas_instance_ids.push(BlasInstanceId(blas_instance_id as usize));

            f32::MAX
        }) {}

        // println!("{:?}", hit_blas_instance_ids.len());

        // if hit_blas_instance_ids.len() > 0 {
        //     return Some(Vec::new());
        // } else {
        //     return None;
        // } // return Some(BlasInstanceId(0));

        let v: Vec<BlasInstanceId> = hit_blas_instance_ids
            .iter()
            .filter_map(|blas_instance_id: &BlasInstanceId| {
                let inst: &BlasInstance = &self.tlas.blas_instances[blas_instance_id.0];
                let Blas(ref tris, ref blas) = self.meshes[inst.blas_id.0];

                let mut hit_tris = RayHit::none();
                let local_ray = transform_ray(&ray, &inst.world_inv_transform);

                blas.ray_traverse(local_ray, &mut hit_tris, |ray, bvh_idx| {
                    let tri_idx = blas.primitive_indices[bvh_idx as usize];
                    tris[tri_idx as usize].intersect(ray)
                });

                hit_tris.t.is_finite().then_some(*blas_instance_id)
            })
            .collect();

        (!v.is_empty()).then_some(v)
    }

    fn rebuild_tlas_if_needed(&mut self) {
        if self.tlas_dirty {
            let primitives = self
                .tlas
                .blas_instances
                .iter()
                .map(|instance| TlasPrimitive {
                    world_aabb: instance.world_aabb,
                })
                .collect::<Vec<TlasPrimitive>>();

            let mut params = BvhBuildParams::very_slow_build();
            params.max_prims_per_leaf = 1;
            let mut duration = std::time::Duration::new(0, 0);
            self.tlas.bvh = Some(obvhs::cwbvh::builder::build_cwbvh(
                &primitives,
                params,
                &mut duration,
            ));
        }
    }
}
