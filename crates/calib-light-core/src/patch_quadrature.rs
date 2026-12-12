//! Distance- and lobe-adaptive emission quadrature for extended, uniform-radiance station patches.
//!
//! In the far field a [`SurfacePatch`] acts as a point emitter at its representative point. When a
//! receiver comes close, i.e. `element_size / distance > max_size_over_distance`, or when a
//! specular receiver's lobe is narrower than the element (see [`SpecularLobe`]), the patch is split
//! recursively in its own parameterization — exact `(r, phi)` for annular-sector patches, bilinear
//! `(u, v)` over the four quad corners otherwise — and every leaf becomes an [`EmissionNode`]
//! carrying its area share of the patch flux. Splitting is anisotropic: only the parameter axes
//! whose extent violates the threshold are halved. All positions are in the station-local frame (m).

use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};

use crate::annular_geom::{AnnularSectorExtent, SurfacePatch};
use crate::material::TargetMaterial;

/// Maximum number of halvings per parameter axis driven by the near-field criterion.
const MAX_SPLIT_DEPTH: u32 = 6;

/// Maximum number of halvings per parameter axis driven by the specular criterion. Deep enough
/// that a 0.4 m cell is resolved to `< 0.1 mm`, i.e. below a quarter of a glossy (`α ≈ 0.003`)
/// lobe width at 0.1 m.
const MAX_SPECULAR_SPLIT_DEPTH: u32 = 14;

/// One quadrature node of an emitting patch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EmissionNode {
    /// Node position in the station-local frame (m).
    pub pos_local: Point3<f64>,
    /// Share of the patch's emitted flux carried by this node (the shares of a patch sum to 1).
    pub flux_fraction: f64,
    /// Equivalent disk radius of the node's area element (m).
    pub radius_eq_m: f64,
}

/// Specular lobe of one receiver, used to refine emitters around the mirror direction.
///
/// A node of angular size `s = max_extent / distance` whose centre lies at angle `d` from
/// `mirror_dir_local` is split along every axis with `extent / distance > lobe_fraction ·
/// max(width_rad, max(0, d − s))`, up to [`MAX_SPECULAR_SPLIT_DEPTH`] halvings per axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpecularLobe {
    /// Unit direction (station-local) from the receiver along the mirror reflection of the
    /// view ray, i.e. the incident direction of peak specular response.
    pub mirror_dir_local: Vector3<f64>,
    /// Characteristic angular half-width of the lobe (rad, `> 0`).
    pub width_rad: f64,
    /// Allowed node angular size per unit of local lobe variation scale (`> 0`).
    pub lobe_fraction: f64,
}

impl SpecularLobe {
    /// Lobe of `material` at a receiver with unit front normal `normal` viewed along unit `wo`
    /// (toward the camera), both in the frame the emission nodes live in. `None` when the view is
    /// not in front of the surface or the material has no specular lobe.
    pub fn for_receiver(
        material: &TargetMaterial,
        normal: &Vector3<f64>,
        wo: &Vector3<f64>,
        lobe_fraction: f64,
    ) -> Option<Self> {
        let cos_view = normal.dot(wo);
        let width_rad = material.specular_lobe_width_rad(cos_view);
        (cos_view > 0.0 && width_rad > 0.0).then(|| SpecularLobe {
            mirror_dir_local: (2.0 * cos_view * normal - wo).normalize(),
            width_rad,
            lobe_fraction,
        })
    }

    /// Largest admissible node extent (m) for a node at `offset` (receiver → node, m) with
    /// largest extent `max_extent` (m).
    fn extent_limit(&self, offset: &Vector3<f64>, dist: f64, max_extent: f64) -> f64 {
        let s = max_extent / dist;
        let d = offset
            .cross(&self.mirror_dir_local)
            .norm()
            .atan2(offset.dot(&self.mirror_dir_local));
        self.lobe_fraction * self.width_rad.max(d - s) * dist
    }
}

/// Fill `out` (cleared first) with the emission nodes of `patch` as seen from `receiver_local`.
///
/// With neither `max_size_over_distance` nor `specular` given, or when the whole patch already
/// satisfies every criterion, the single node is the patch's own `pos_local` / `radius_eq_m` with
/// fraction 1, i.e. exactly the point-emitter model.
pub fn emission_nodes(
    patch: &SurfacePatch,
    receiver_local: &Point3<f64>,
    max_size_over_distance: Option<f64>,
    specular: Option<&SpecularLobe>,
    out: &mut Vec<EmissionNode>,
) {
    out.clear();
    let root = EmissionNode {
        pos_local: Point3::from(patch.pos_local),
        flux_fraction: 1.0,
        radius_eq_m: patch.radius_eq_m,
    };
    if max_size_over_distance.is_none() && specular.is_none() {
        out.push(root);
        return;
    }
    let surface = PatchSurface::of(patch);
    let rect = surface.root_rect();
    let refiner = Refiner {
        surface: &surface,
        receiver: receiver_local,
        ratio: max_size_over_distance,
        specular,
    };
    let split = refiner.split_axes(&rect, &root.pos_local, 0);
    if split == (false, false) {
        out.push(root);
    } else {
        refiner.subdivide(&rect, 1.0, 0, split, out);
    }
}

/// Parameter-space rectangle `[a0, a1] x [b0, b1]`.
#[derive(Debug, Clone, Copy)]
struct ParamRect {
    a: (f64, f64),
    b: (f64, f64),
}

/// Patch surface parameterization.
enum PatchSurface {
    /// Exact annular sector: `a = r` (m), `b = phi` (rad), plane `z = z_m`.
    Annular { z_m: f64, root: ParamRect },
    /// Bilinear patch over corners `[p00, p10, p11, p01]`, `a = u`, `b = v` in `[0, 1]`.
    Bilinear { corners: [Vector3<f64>; 4] },
}

impl PatchSurface {
    fn of(patch: &SurfacePatch) -> Self {
        match patch.annular_extent {
            Some(AnnularSectorExtent {
                r_inner_m,
                r_outer_m,
                phi_start_rad,
                phi_end_rad,
                z_m,
            }) => PatchSurface::Annular {
                z_m,
                root: ParamRect {
                    a: (r_inner_m, r_outer_m),
                    b: (phi_start_rad, phi_end_rad),
                },
            },
            None => PatchSurface::Bilinear {
                corners: patch.quad_vertices_local.map(Vector3::from),
            },
        }
    }

    fn root_rect(&self) -> ParamRect {
        match self {
            PatchSurface::Annular { root, .. } => *root,
            PatchSurface::Bilinear { .. } => ParamRect {
                a: (0.0, 1.0),
                b: (0.0, 1.0),
            },
        }
    }

    fn annular_extent(z_m: f64, rect: &ParamRect) -> AnnularSectorExtent {
        AnnularSectorExtent {
            r_inner_m: rect.a.0,
            r_outer_m: rect.a.1,
            phi_start_rad: rect.b.0,
            phi_end_rad: rect.b.1,
            z_m,
        }
    }

    fn bilinear(corners: &[Vector3<f64>; 4], u: f64, v: f64) -> Vector3<f64> {
        let [p00, p10, p11, p01] = corners;
        p00 * ((1.0 - u) * (1.0 - v))
            + p10 * (u * (1.0 - v))
            + p11 * (u * v)
            + p01 * ((1.0 - u) * v)
    }

    /// Representative node of `rect` (m).
    fn node(&self, rect: &ParamRect) -> Point3<f64> {
        match self {
            PatchSurface::Annular { z_m, .. } => {
                Self::annular_extent(*z_m, rect).representative_point()
            }
            PatchSurface::Bilinear { corners } => Point3::from(Self::bilinear(
                corners,
                0.5 * (rect.a.0 + rect.a.1),
                0.5 * (rect.b.0 + rect.b.1),
            )),
        }
    }

    /// Area of `rect` on the surface (m^2); bilinear sub-quads use the two-triangle rule.
    fn area(&self, rect: &ParamRect) -> f64 {
        match self {
            PatchSurface::Annular { z_m, .. } => Self::annular_extent(*z_m, rect).area_m2(),
            PatchSurface::Bilinear { corners } => {
                let c00 = Self::bilinear(corners, rect.a.0, rect.b.0);
                let c10 = Self::bilinear(corners, rect.a.1, rect.b.0);
                let c11 = Self::bilinear(corners, rect.a.1, rect.b.1);
                let c01 = Self::bilinear(corners, rect.a.0, rect.b.1);
                let (e0, e1, e2) = (c10 - c00, c11 - c00, c01 - c00);
                0.5 * (e0.cross(&e1).norm() + e1.cross(&e2).norm())
            }
        }
    }

    /// Physical extents (m) of `rect` along the `a` and `b` parameter axes.
    fn extents(&self, rect: &ParamRect) -> (f64, f64) {
        match self {
            PatchSurface::Annular { .. } => (rect.a.1 - rect.a.0, rect.a.1 * (rect.b.1 - rect.b.0)),
            PatchSurface::Bilinear { corners } => {
                let (um, vm) = (0.5 * (rect.a.0 + rect.a.1), 0.5 * (rect.b.0 + rect.b.1));
                let along_u =
                    Self::bilinear(corners, rect.a.1, vm) - Self::bilinear(corners, rect.a.0, vm);
                let along_v =
                    Self::bilinear(corners, um, rect.b.1) - Self::bilinear(corners, um, rect.b.0);
                (along_u.norm(), along_v.norm())
            }
        }
    }
}

/// Recursive refinement of one patch against one receiver point.
struct Refiner<'a> {
    surface: &'a PatchSurface,
    receiver: &'a Point3<f64>,
    ratio: Option<f64>,
    specular: Option<&'a SpecularLobe>,
}

impl Refiner<'_> {
    /// Which axes of `rect` (with node `node`) violate the active criteria at split depth
    /// `depth`; each criterion stops at its own depth cap.
    fn split_axes(&self, rect: &ParamRect, node: &Point3<f64>, depth: u32) -> (bool, bool) {
        let offset = node - self.receiver;
        let dist = offset.norm();
        let (ext_a, ext_b) = self.surface.extents(rect);
        let mut limit = f64::INFINITY;
        if let Some(ratio) = self.ratio.filter(|_| depth < MAX_SPLIT_DEPTH) {
            limit = ratio * dist;
        }
        if let Some(lobe) = self.specular.filter(|_| depth < MAX_SPECULAR_SPLIT_DEPTH)
            && dist > 0.0
        {
            limit = limit.min(lobe.extent_limit(&offset, dist, ext_a.max(ext_b)));
        }
        (ext_a > limit, ext_b > limit)
    }

    /// Split `rect` along the flagged axes, share `fraction` among the children by area, and
    /// recurse until every leaf satisfies the threshold (or the depth cap).
    fn subdivide(
        &self,
        rect: &ParamRect,
        fraction: f64,
        depth: u32,
        (split_a, split_b): (bool, bool),
        out: &mut Vec<EmissionNode>,
    ) {
        let (a_parts, n_a) = halves(rect.a, split_a);
        let (b_parts, n_b) = halves(rect.b, split_b);
        let mut children = [(*rect, 0.0); 4];
        let mut n_children = 0;
        for &a in &a_parts[..n_a] {
            for &b in &b_parts[..n_b] {
                let child = ParamRect { a, b };
                children[n_children] = (child, self.surface.area(&child));
                n_children += 1;
            }
        }
        let children = &children[..n_children];
        let total_area: f64 = children.iter().map(|(_, area)| area).sum();
        if total_area <= 0.0 {
            return;
        }
        for (child, area) in children {
            let child_fraction = fraction * area / total_area;
            let node = self.surface.node(child);
            match self.split_axes(child, &node, depth + 1) {
                (false, false) => out.push(EmissionNode {
                    pos_local: node,
                    flux_fraction: child_fraction,
                    radius_eq_m: (area / PI).sqrt(),
                }),
                split => self.subdivide(child, child_fraction, depth + 1, split, out),
            }
        }
    }
}

/// The interval `(lo, hi)` halved if `split`, else unchanged; returns the parts and their count.
fn halves((lo, hi): (f64, f64), split: bool) -> ([(f64, f64); 2], usize) {
    if split {
        let mid = 0.5 * (lo + hi);
        ([(lo, mid), (mid, hi)], 2)
    } else {
        ([(lo, hi), (lo, hi)], 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::annular_geom::ReflectorMaterial;

    fn annular_patch(ext: AnnularSectorExtent) -> SurfacePatch {
        let p = ext.representative_point();
        SurfacePatch {
            patch_id: "t".into(),
            surface_id: "t".into(),
            sector_idx: 0,
            radial_idx: 0,
            pos_local: [p.x, p.y, p.z],
            normal_local: [0.0, 0.0, 1.0],
            area_m2: ext.area_m2(),
            radius_eq_m: (ext.area_m2() / PI).sqrt(),
            quad_vertices_local: [[0.0; 3]; 4],
            material: ReflectorMaterial::default(),
            is_direct_panel: true,
            ring_idx: 0,
            annular_extent: Some(ext),
        }
    }

    fn extent() -> AnnularSectorExtent {
        AnnularSectorExtent {
            r_inner_m: 0.125,
            r_outer_m: 0.35,
            phi_start_rad: 0.0,
            phi_end_rad: 0.8,
            z_m: 0.0,
        }
    }

    #[test]
    fn disabled_or_far_receiver_yields_the_patch_itself() {
        let patch = annular_patch(extent());
        let mut nodes = Vec::new();
        emission_nodes(&patch, &Point3::new(0.0, 0.0, 0.05), None, None, &mut nodes);
        assert_eq!(nodes.len(), 1);
        assert_eq!(nodes[0].pos_local, Point3::from(patch.pos_local));
        assert_eq!(nodes[0].flux_fraction, 1.0);

        emission_nodes(
            &patch,
            &Point3::new(0.0, 0.0, 100.0),
            Some(0.2),
            None,
            &mut nodes,
        );
        assert_eq!(nodes.len(), 1);
    }

    #[test]
    fn near_receiver_refines_and_conserves_flux_and_area_centroid() {
        let ext = extent();
        let patch = annular_patch(ext);
        let mut nodes = Vec::new();
        emission_nodes(
            &patch,
            &Point3::new(0.2, 0.05, 0.05),
            Some(0.2),
            None,
            &mut nodes,
        );
        assert!(nodes.len() > 16, "expected refinement, got {}", nodes.len());
        let total: f64 = nodes.iter().map(|n| n.flux_fraction).sum();
        assert!((total - 1.0).abs() < 1e-12);
        // Node areas (from equivalent radii) tile the exact sector area.
        let area: f64 = nodes.iter().map(|n| PI * n.radius_eq_m.powi(2)).sum();
        assert!((area - ext.area_m2()).abs() < 1e-12 * ext.area_m2().max(1.0));
        assert!(nodes.iter().all(|n| n.pos_local.z == 0.0));
    }

    #[test]
    fn bilinear_refinement_conserves_flux() {
        let mut patch = annular_patch(extent());
        patch.annular_extent = None;
        patch.quad_vertices_local = [
            [0.1, 0.0, 0.0],
            [0.3, 0.0, 0.05],
            [0.3, 0.2, 0.05],
            [0.1, 0.2, 0.0],
        ];
        let mut nodes = Vec::new();
        emission_nodes(
            &patch,
            &Point3::new(0.2, 0.1, 0.06),
            Some(0.1),
            None,
            &mut nodes,
        );
        assert!(nodes.len() > 4);
        let total: f64 = nodes.iter().map(|n| n.flux_fraction).sum();
        assert!((total - 1.0).abs() < 1e-12);
    }
}
