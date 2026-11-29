"""Deterministic NumPy obstacle SDF instrument; no MuJoCo distance backend.

All positions and rotations come from mj_forward in world coordinates, in m.
The surface grid has covering radius h*sqrt(2)/2: rectangular face cells,
unrolled cylinder side cells, and radial/arc cap cells have sides <= h.
The obstacle SDF is 1-Lipschitz. Subtract that radius for a conservative
surface clearance. Interior centre/axis samples also detect containment.
Sphere queries are analytic and have zero sampling error.
"""
import functools
import numpy as np

SPHERE, CYLINDER, BOX = 2, 5, 6
SPACING = .0042
BOUND = SPACING * np.sqrt(2.) / 2.


def obstacle_sdf(points, kind, size):
    """Exact oriented-obstacle SDF after transformation to its local frame."""
    if kind == BOX:
        q = np.abs(points) - size
    elif kind == CYLINDER:
        q = np.column_stack((np.hypot(points[:, 0], points[:, 1])-size[0],
                             np.abs(points[:, 2])-size[1]))
    else:
        raise ValueError("obstacle must be a box or finite cylinder")
    outside = np.maximum(q, 0.)
    return np.sqrt(np.sum(outside*outside, axis=1)) + np.minimum(q.max(axis=1), 0.)


@functools.lru_cache(maxsize=None)
def surface_points(kind, dimensions):
    size = np.array(dimensions)
    if kind == BOX:
        axes = [np.linspace(-v, v, int(np.ceil(2*v/SPACING))+1) for v in size]
        faces = []
        for k in range(3):
            i, j = [axis for axis in range(3) if axis != k]
            u, v = np.meshgrid(axes[i], axes[j], indexing="ij")
            for sign in (-1., 1.):
                p = np.empty((u.size, 3))
                p[:, k], p[:, i], p[:, j] = sign*size[k], u.ravel(), v.ravel()
                faces.append(p)
        # Midplanes include interior points as well as the centre.
        for k in range(3):
            p = np.zeros((len(axes[k]), 3))
            p[:, k] = axes[k]
            faces.append(p)
        return np.concatenate(faces)
    if kind == CYLINDER:
        radius, half = size[:2]
        angles = np.arange(max(4, int(np.ceil(2*np.pi*radius/SPACING))))
        angles = angles * (2*np.pi/len(angles))
        zs = np.linspace(-half, half, int(np.ceil(2*half/SPACING))+1)
        theta, z = np.meshgrid(angles, zs, indexing="ij")
        parts = [np.column_stack((radius*np.cos(theta.ravel()),
                                  radius*np.sin(theta.ravel()), z.ravel()))]
        for r in np.linspace(0., radius, int(np.ceil(radius/SPACING))+1):
            # Equal angular divisions at the outer radius bound every ring arc.
            ring = np.column_stack((r*np.cos(angles), r*np.sin(angles)))
            for cap in (-half, 0., half):
                parts.append(np.column_stack((ring, np.full(len(angles), cap))))
        parts.append(np.column_stack((np.zeros((len(zs), 2)), zs)))
        return np.concatenate(parts)
    raise ValueError("robot must be a sphere, box or cylinder")


class Instrument:
    def __init__(self, types, sizes):
        self.types = np.frombuffer(types, dtype=np.int32)
        self.sizes = np.frombuffer(sizes, dtype=np.float64).reshape(-1, 3)
        self.prepared = set()

    def distance(self, positions, rotations, target, robots):
        xyz = np.frombuffer(positions, dtype=np.float64).reshape(-1, 3)
        matrix = np.frombuffer(rotations, dtype=np.float64).reshape(-1, 3, 3)
        ids = np.array(robots, dtype=int)
        kinds = self.types[ids]
        if not np.isin(kinds, (SPHERE, BOX, CYLINDER)).all():
            raise ValueError("robot must be a sphere, box or cylinder")
        # First call is warmed up by the simulator before starting physics.
        for g in ids:
            if g not in self.prepared:
                if self.types[g] in (BOX, CYLINDER):
                    surface_points(int(self.types[g]), tuple(self.sizes[g]))
                self.prepared.add(g)
        world_to_obstacle = matrix[target]
        centres = np.einsum("ij,jk->ik", xyz[ids]-xyz[target], world_to_obstacle)
        centre_sdf = obstacle_sdf(centres, self.types[target], self.sizes[target])
        radius = np.linalg.norm(self.sizes[ids], axis=1)
        cylinders = kinds == CYLINDER
        radius[cylinders] = np.hypot(self.sizes[ids[cylinders], 0],
                                      self.sizes[ids[cylinders], 1])
        spheres = kinds == SPHERE
        radius[spheres] = self.sizes[ids[spheres], 0]
        lower = centre_sdf-radius
        errors = np.where(spheres, 0., BOUND)
        relative = np.einsum("gji,jk->gik", matrix[ids], world_to_obstacle)
        extent = np.einsum("gi,gij->gj", self.sizes[ids], np.abs(relative))
        extent[cylinders] = (self.sizes[ids[cylinders], 0, None] *
            np.hypot(relative[cylinders, 0, :], relative[cylinders, 1, :]) +
            self.sizes[ids[cylinders], 1, None] * np.abs(relative[cylinders, 2, :]))
        extent[spheres] = radius[spheres, None]
        # The obstacle SDF is monotone in absolute local coordinates. Every
        # point of a robot geom has |p| >= max(|centre|-AABB_extent, 0), so
        # its SDF is at least this value. This tight face bound prunes far
        # legs without sampling them; it never supplies a reported distance.
        aabb_lower = obstacle_sdf(np.maximum(np.abs(centres)-extent, 0.),
                                  self.types[target], self.sizes[target])
        lower[~spheres] = np.maximum(lower[~spheres], aabb_lower[~spheres])
        best, nearest, sampled, bound = np.inf, -1, np.inf, 0.
        # Bounding volumes only prune a pair whose conservative lower bound
        # cannot improve the current result; they never replace its distance.
        for i in np.argsort(lower-errors, kind="stable"):
            if lower[i]-errors[i] >= best:
                continue
            g = ids[i]
            if kinds[i] == SPHERE:
                value = lower[i]
            else:
                p = surface_points(int(kinds[i]), tuple(self.sizes[g]))
                relative = matrix[g].T @ world_to_obstacle
                # The small 3-vector contraction does not invoke threaded BLAS.
                local = np.einsum("ij,jk->ik", p, relative) + centres[i]
                value = float(obstacle_sdf(local, self.types[target], self.sizes[target]).min())
                # If an obstacle is entirely inside a robot geom, the robot
                # surface alone cannot reveal overlap. Include the obstacle
                # centre projected into the robot solid as an interior sample.
                inside = (xyz[target]-xyz[g]) @ matrix[g]
                if kinds[i] == BOX:
                    inside = np.clip(inside, -self.sizes[g], self.sizes[g])
                else:
                    length = np.hypot(inside[0], inside[1])
                    if length > self.sizes[g, 0]:
                        inside[:2] *= self.sizes[g, 0]/length
                    inside[2] = np.clip(inside[2], -self.sizes[g, 1], self.sizes[g, 1])
                interior = inside @ relative + centres[i]
                value = min(value, float(obstacle_sdf(
                    interior[None, :], self.types[target], self.sizes[target])[0]))
            conservative = value-errors[i]
            if conservative < best:
                best, nearest, sampled, bound = conservative, int(g), value, float(errors[i])
        return float(best), nearest, float(sampled), bound
