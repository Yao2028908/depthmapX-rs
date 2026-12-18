//! Minimal 3D triangle mesh with a bounding-volume hierarchy, used by the
//! 3D visibility analyses (three-dimensional isovists and 3D VGA).
//!
//! No external crates: OBJ loading, AABB BVH construction, ray casting and
//! segment occlusion are implemented here with plain `std`.

use std::fs;

/// A point or vector in 3D, metres when used for the building model.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point3f {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Point3f {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Point3f { x, y, z }
    }
    #[inline]
    pub fn add(self, o: Point3f) -> Point3f {
        Point3f::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
    #[inline]
    pub fn sub(self, o: Point3f) -> Point3f {
        Point3f::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
    #[inline]
    pub fn scale(self, s: f64) -> Point3f {
        Point3f::new(self.x * s, self.y * s, self.z * s)
    }
    #[inline]
    pub fn dot(self, o: Point3f) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline]
    pub fn cross(self, o: Point3f) -> Point3f {
        Point3f::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    #[inline]
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
    #[inline]
    pub fn dist(self, o: Point3f) -> f64 {
        self.sub(o).norm()
    }
    #[inline]
    pub fn min(self, o: Point3f) -> Point3f {
        Point3f::new(self.x.min(o.x), self.y.min(o.y), self.z.min(o.z))
    }
    #[inline]
    pub fn max(self, o: Point3f) -> Point3f {
        Point3f::new(self.x.max(o.x), self.y.max(o.y), self.z.max(o.z))
    }
    #[inline]
    pub fn axis(self, i: usize) -> f64 {
        match i {
            0 => self.x,
            1 => self.y,
            _ => self.z,
        }
    }
}

/// An undirected triangle (double-sided for ray tests).
#[derive(Clone, Copy, Debug)]
pub struct Tri {
    pub a: Point3f,
    pub b: Point3f,
    pub c: Point3f,
}

impl Tri {
    pub fn new(a: Point3f, b: Point3f, c: Point3f) -> Self {
        Tri { a, b, c }
    }
    #[inline]
    fn centroid(&self) -> Point3f {
        self.a.add(self.b).add(self.c).scale(1.0 / 3.0)
    }
    #[inline]
    fn bounds(&self) -> (Point3f, Point3f) {
        (self.a.min(self.b).min(self.c), self.a.max(self.b).max(self.c))
    }
}

#[derive(Clone, Copy, Debug)]
struct BvhNode {
    min: Point3f,
    max: Point3f,
    /// Leaf when `left < 0`; otherwise child node indices.
    left: i32,
    right: i32,
    /// Range in `order` for a leaf.
    start: u32,
    count: u32,
}

/// Triangle soup plus BVH. Triangles are treated as double-sided.
#[derive(Clone, Debug, Default)]
pub struct Mesh3d {
    pub tris: Vec<Tri>,
    nodes: Vec<BvhNode>,
    order: Vec<u32>,
}

/// Möller–Trumbore ray/triangle intersection. Returns t in (min_t, max_t).
#[inline]
fn ray_tri(o: Point3f, d: Point3f, tri: &Tri, min_t: f64, max_t: f64) -> Option<f64> {
    let e1 = tri.b.sub(tri.a);
    let e2 = tri.c.sub(tri.a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let tv = o.sub(tri.a);
    let u = tv.dot(p) * inv;
    if u < -1e-9 || u > 1.0 + 1e-9 {
        return None;
    }
    let q = tv.cross(e1);
    let v = d.dot(q) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = e2.dot(q) * inv;
    if t > min_t && t < max_t {
        Some(t)
    } else {
        None
    }
}

/// Slab test of a ray against an AABB restricted to [tmin, tmax].
#[inline]
fn slab_hit(o: Point3f, d: Point3f, min: Point3f, max: Point3f, mut t0: f64, mut t1: f64) -> bool {
    for i in 0..3 {
        let di = d.axis(i);
        let oi = o.axis(i);
        if di.abs() < 1e-15 {
            if oi < min.axis(i) - 1e-12 || oi > max.axis(i) + 1e-12 {
                return false;
            }
        } else {
            let inv = 1.0 / di;
            let mut a = (min.axis(i) - oi) * inv;
            let mut b = (max.axis(i) - oi) * inv;
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            if a > t0 {
                t0 = a;
            }
            if b < t1 {
                t1 = b;
            }
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

fn build_node(nodes: &mut Vec<BvhNode>, order: &mut [u32], tris: &[Tri], start: usize, end: usize) -> usize {
    let mut bmin = Point3f::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bmax = Point3f::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut cmin = bmin;
    let mut cmax = bmax;
    for k in start..end {
        let tri = &tris[order[k] as usize];
        let (tmin, tmax) = tri.bounds();
        bmin = bmin.min(tmin);
        bmax = bmax.max(tmax);
        let cen = tri.centroid();
        cmin = cmin.min(cen);
        cmax = cmax.max(cen);
    }
    let idx = nodes.len();
    nodes.push(BvhNode { min: bmin, max: bmax, left: -1, right: -1, start: start as u32, count: (end - start) as u32 });
    let count = end - start;
    if count <= 4 || count <= 1 {
        return idx;
    }
    let ext = [cmax.x - cmin.x, cmax.y - cmin.y, cmax.z - cmin.z];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };
    if ext[axis] <= 1e-12 {
        // Degenerate cluster of centroids: keep as one leaf.
        return idx;
    }
    let mid = start + count / 2;
    order[start..end].sort_unstable_by(|a, b| {
        tris[*a as usize]
            .centroid()
            .axis(axis)
            .partial_cmp(&tris[*b as usize].centroid().axis(axis))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let left = build_node(nodes, order, tris, start, mid);
    let right = build_node(nodes, order, tris, mid, end);
    nodes[idx].left = left as i32;
    nodes[idx].right = right as i32;
    nodes[idx].start = 0;
    nodes[idx].count = 0;
    idx
}

impl Mesh3d {
    pub fn new(tris: Vec<Tri>) -> Self {
        let n = tris.len();
        let mut mesh = Mesh3d { tris, nodes: Vec::new(), order: (0..n as u32).collect() };
        if n > 0 {
            let mut nodes = Vec::with_capacity(2 * n);
            let mut order = mesh.order.clone();
            build_node(&mut nodes, &mut order, &mesh.tris, 0, n);
            mesh.nodes = nodes;
            mesh.order = order;
        }
        mesh
    }

    pub fn tri_count(&self) -> usize {
        self.tris.len()
    }

    /// Nearest ray hit distance in (1e-5, tmax), if any.
    pub fn raycast(&self, o: Point3f, d: Point3f, tmax: f64) -> Option<f64> {
        if self.nodes.is_empty() {
            return None;
        }
        let limit = tmax;
        let mut best = tmax;
        let mut stack = [0usize; 64];
        let mut sp = 0usize;
        stack[sp] = 0;
        sp += 1;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if !slab_hit(o, d, node.min, node.max, 1e-5, best) {
                continue;
            }
            if node.left < 0 {
                let end = (node.start + node.count) as usize;
                for k in node.start as usize..end {
                    let tri = &self.tris[self.order[k] as usize];
                    if let Some(t) = ray_tri(o, d, tri, 1e-5, best) {
                        if t < best {
                            best = t;
                        }
                    }
                }
            } else {
                if sp + 2 > stack.len() {
                    // BVH depth is log2(n) in practice; grow safely via heap fallback.
                    let mut heap = vec![node.right as usize, node.left as usize];
                    while let Some(ni) = heap.pop() {
                        let nd = &self.nodes[ni];
                        if !slab_hit(o, d, nd.min, nd.max, 1e-5, best) {
                            continue;
                        }
                        if nd.left < 0 {
                            let end = (nd.start + nd.count) as usize;
                            for k in nd.start as usize..end {
                                let tri = &self.tris[self.order[k] as usize];
                                if let Some(t) = ray_tri(o, d, tri, 1e-5, best) {
                                    if t < best {
                                        best = t;
                                    }
                                }
                            }
                        } else {
                            heap.push(nd.right as usize);
                            heap.push(nd.left as usize);
                        }
                    }
                } else {
                    stack[sp] = node.left as usize;
                    stack[sp + 1] = node.right as usize;
                    sp += 2;
                }
            }
        }
        if best < limit {
            Some(best)
        } else {
            None
        }
    }

    /// True when the open segment a→b is blocked by any triangle.
    pub fn occluded(&self, a: Point3f, b: Point3f) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let ab = b.sub(a);
        let len = ab.norm();
        if len < 1e-6 {
            return false;
        }
        let d = ab.scale(1.0 / len);
        let tmin = 1e-4_f64.min(len * 0.25);
        let tmax = len - tmin;
        if tmax <= tmin {
            return false;
        }
        let mut stack = [0usize; 64];
        let mut sp = 0usize;
        stack[sp] = 0;
        sp += 1;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if !slab_hit(a, d, node.min, node.max, tmin, tmax) {
                continue;
            }
            if node.left < 0 {
                let end = (node.start + node.count) as usize;
                for k in node.start as usize..end {
                    let tri = &self.tris[self.order[k] as usize];
                    if ray_tri(a, d, tri, tmin, tmax).is_some() {
                        return true;
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left as usize;
                stack[sp + 1] = node.right as usize;
                sp += 2;
            } else {
                let mut heap = vec![node.right as usize, node.left as usize];
                while let Some(ni) = heap.pop() {
                    let nd = &self.nodes[ni];
                    if !slab_hit(a, d, nd.min, nd.max, tmin, tmax) {
                        continue;
                    }
                    if nd.left < 0 {
                        let end = (nd.start + nd.count) as usize;
                        for k in nd.start as usize..end {
                            let tri = &self.tris[self.order[k] as usize];
                            if ray_tri(a, d, tri, tmin, tmax).is_some() {
                                return true;
                            }
                        }
                    } else {
                        heap.push(nd.right as usize);
                        heap.push(nd.left as usize);
                    }
                }
            }
        }
        false
    }

    /// Load an ASCII Wavefront OBJ file as a triangle mesh (`v` and `f` records).
    pub fn from_obj_file(path: &str) -> Result<Mesh3d, String> {
        let text = fs::read_to_string(path).map_err(|e| format!("cannot read {}: {}", path, e))?;
        Self::from_obj_str(&text)
    }

    pub fn from_obj_str(text: &str) -> Result<Mesh3d, String> {
        let mut verts: Vec<Point3f> = Vec::new();
        let mut tris: Vec<Tri> = Vec::new();
        for (lineno, raw) in text.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let mut it = line.split_whitespace();
            match it.next() {
                Some("v") => {
                    let nums: Vec<f64> = it.filter_map(|t| t.parse::<f64>().ok()).collect();
                    if nums.len() < 3 {
                        return Err(format!("OBJ line {}: vertex needs 3 coordinates", lineno + 1));
                    }
                    verts.push(Point3f::new(nums[0], nums[1], nums[2]));
                }
                Some("f") => {
                    let mut idx: Vec<usize> = Vec::new();
                    for token in it {
                        let first = token.split('/').next().unwrap_or("");
                        let n: i64 = first
                            .parse()
                            .map_err(|_| format!("OBJ line {}: bad face index '{}'", lineno + 1, token))?;
                        let vi = if n > 0 {
                            (n - 1) as usize
                        } else if n < 0 {
                            (verts.len() as i64 + n) as usize
                        } else {
                            return Err(format!("OBJ line {}: face index 0 is invalid", lineno + 1));
                        };
                        if vi >= verts.len() {
                            return Err(format!("OBJ line {}: face index {} out of range", lineno + 1, n));
                        }
                        idx.push(vi);
                    }
                    for k in 1..idx.len().saturating_sub(1) {
                        tris.push(Tri::new(verts[idx[0]], verts[idx[k]], verts[idx[k + 1]]));
                    }
                }
                _ => {}
            }
        }
        if tris.is_empty() {
            return Err("no triangle faces found in OBJ".into());
        }
        Ok(Mesh3d::new(tris))
    }
}

/// Uniform directions on the unit sphere (Fibonacci spiral, equal solid angle
/// weights 4π/N). Same sequence as the Python pilot (`model3d.fibonacci_dirs`,
/// azimuth and height both use the half-step index `i + 0.5`).
pub fn fibonacci_sphere(n: usize) -> Vec<Point3f> {
    let n = n.max(1);
    let mut out = Vec::with_capacity(n);
    let golden = std::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
    for i in 0..n {
        // Half-step indexing matches the Python pilot's `fibonacci_dirs`
        // (both z and the azimuth use i + 0.5), so 2D/3D and Python/Rust
        // flagship results share exactly the same quadrature nodes.
        let k = i as f64 + 0.5;
        let z = 1.0 - 2.0 * k / (n as f64);
        let r = (1.0 - z * z).max(0.0).sqrt();
        let phi = k * golden;
        out.push(Point3f::new(r * phi.cos(), r * phi.sin(), z));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad_mesh() -> Mesh3d {
        // A 4x4x4 closed axis-aligned box made of 12 triangles.
        let p = |x: f64, y: f64, z: f64| Point3f::new(x, y, z);
        let v = [
            p(0., 0., 0.), p(1., 0., 0.), p(1., 1., 0.), p(0., 1., 0.),
            p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.),
        ];
        let faces = [
            [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6], [0, 4, 5], [0, 5, 1],
            [1, 5, 6], [1, 6, 2], [2, 6, 7], [2, 7, 3], [3, 7, 4], [3, 4, 0],
        ];
        Mesh3d::new(faces.iter().map(|f| Tri::new(v[f[0]], v[f[1]], v[f[2]])).collect())
    }

    #[test]
    fn raycast_hits_box_at_expected_distance() {
        let mesh = quad_mesh();
        let o = Point3f::new(0.5, 0.5, 0.5);
        let d = Point3f::new(1.0, 0.0, 0.0);
        let t = mesh.raycast(o, d, 10.0).expect("hit");
        assert!((t - 0.5).abs() < 1e-9, "t = {}", t);
        // Rays from outside hit the near face.
        let t2 = mesh.raycast(Point3f::new(-1.0, 0.5, 0.5), d, 10.0).unwrap();
        assert!((t2 - 1.0).abs() < 1e-9);
        // Diagonal ray inside the box exits through a corner face at 0.5*sqrt(3).
        let t3 = mesh.raycast(o, Point3f::new(0.577350269, 0.577350269, 0.577350269), 10.0).unwrap();
        assert!((t3 - 0.5 * 3.0_f64.sqrt()).abs() < 1e-6, "t3 = {}", t3);
    }

    #[test]
    fn occlusion_inside_box() {
        let mesh = quad_mesh();
        // Two points inside the box see each other.
        let a = Point3f::new(0.2, 0.2, 0.2);
        let b = Point3f::new(0.8, 0.8, 0.8);
        assert!(!mesh.occluded(a, b));
        // A point outside cannot see a point inside across the box wall.
        let out = Point3f::new(-1.0, 0.5, 0.5);
        let inside = Point3f::new(0.5, 0.5, 0.5);
        assert!(mesh.occluded(out, inside));
    }

    #[test]
    fn obj_loader_handles_quads_and_negative_indices() {
        let obj = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\nv 0 0 5\nf -5 -4 -1\n";
        let mesh = Mesh3d::from_obj_str(obj).unwrap();
        // quad -> 2 triangles; second face uses negative indices (v0,v2,v5).
        assert_eq!(mesh.tri_count(), 3);
    }

    #[test]
    fn fibonacci_sphere_is_unit_and_balanced() {
        let d = fibonacci_sphere(512);
        assert_eq!(d.len(), 512);
        for v in &d {
            assert!((v.norm() - 1.0).abs() < 1e-12);
        }
        let sum = d.iter().fold(Point3f::default(), |a, b| a.add(*b));
        // Finite Fibonacci lattices balance to O(1/N), not machine precision.
        assert!(sum.norm() < 0.05, "sum {:?}", sum);
    }
}

#[cfg(test)]
mod bvh_tests {
    use super::*;

    #[test]
    fn bvh_matches_bruteforce_on_random_triangles() {
        // Deterministic pseudo-random triangle soup in a 10 m cube.
        let mut state: u64 = 0x12345678;
        let mut next = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((state >> 11) as f64) / ((1u64 << 53) as f64)
        };
        let mut tris = Vec::new();
        for _ in 0..220 {
            let a = Point3f::new(next() * 10.0, next() * 10.0, next() * 10.0);
            let b = Point3f::new(next() * 10.0, next() * 10.0, next() * 10.0);
            let c = Point3f::new(next() * 10.0, next() * 10.0, next() * 10.0);
            tris.push(Tri::new(a, b, c));
        }
        let mesh = Mesh3d::new(tris.clone());
        let mut bad = 0;
        for _ in 0..400 {
            let o = Point3f::new(next() * 10.0, next() * 10.0, next() * 10.0);
            let mut d = Point3f::new(next() - 0.5, next() - 0.5, next() - 0.5);
            let n = d.norm();
            if n < 1e-6 {
                continue;
            }
            d = d.scale(1.0 / n);
            let got = mesh.raycast(o, d, 100.0);
            let mut want = f64::INFINITY;
            for t in &tris {
                if let Some(x) = ray_tri(o, d, t, 1e-5, want) {
                    want = x;
                }
            }
            let want_opt = if want < 100.0 { Some(want) } else { None };
            match (got, want_opt) {
                (Some(a), Some(b)) if (a - b).abs() < 1e-9 => {}
                (None, None) => {}
                _ => bad += 1,
            }
        }
        assert_eq!(bad, 0, "{} of 400 raycasts disagree with brute force", bad);
    }
}
