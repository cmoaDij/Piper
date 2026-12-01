"""Piper-X kinematics and collision-checked trajectories for the V4 station."""

from dataclasses import dataclass
from itertools import combinations

import hppfcl as fcl
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from station_geometry import MotionError, apply, transform


STATION = "/World/Workstation"
ARM = STATION + "/Robot"
FLANGE = ARM + "/flange_link/SDKFlange"
WRIST = FLANGE + "/WristCamera/OpticalView"
FINGERS = {ARM + "/gripper_link1", ARM + "/gripper_link2"}
GRIPPER_JOINTS = ("gripper", "gripper_joint1", "gripper_joint2")
AXES = {axis: np.eye(3)[i] for i, axis in enumerate("XYZ")}
DOWN = np.array([0., 0., -1.])


def pose(stage, path, cache=None):
    cache = UsdGeom.XformCache() if cache is None else cache
    return np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T.copy()


def joint_frame(orientation, position):
    matrix = Gf.Matrix4d().SetRotate(orientation.Get())
    matrix.SetTranslateOnly(Gf.Vec3d(position.Get()))
    return np.asarray(matrix).T.copy()


@dataclass
class Joint:
    parent: str
    child: str
    parent_from_joint: np.ndarray
    joint_from_child: np.ndarray
    axis: np.ndarray | None


class Piper:
    def __init__(self, stage, root=ARM):
        self.root = root
        self.base = root + "/base_link"
        self.fingers = {root + "/gripper_link1", root + "/gripper_link2"}
        cache = UsdGeom.XformCache()
        self.world_from_base = pose(stage, self.base, cache)
        self.arm_names = [f"joint{i}" for i in range(1, 7)]
        self.joints = {}
        for name in (*self.arm_names, "flange_joint", "gripper_base_joint",
                     "gripper", "gripper_joint1", "gripper_joint2"):
            prim = stage.GetPrimAtPath(f"{root}/joints/{name}")
            joint = UsdPhysics.Joint(prim)
            axis = AXES.get(prim.GetAttribute("physics:axis").Get())
            self.joints[name] = Joint(
                str(joint.GetBody0Rel().GetTargets()[0]), str(joint.GetBody1Rel().GetTargets()[0]),
                joint_frame(joint.GetLocalRot0Attr(), joint.GetLocalPos0Attr()),
                np.linalg.inv(joint_frame(joint.GetLocalRot1Attr(), joint.GetLocalPos1Attr())), axis)
        self.arm = [self.joints[name] for name in self.arm_names]
        self.limits = np.radians([
            [stage.GetPrimAtPath(f"{root}/joints/{name}").GetAttribute(attr).Get()
             for attr in ("physics:lowerLimit", "physics:upperLimit")] for name in self.arm_names])
        flange = pose(stage, root + "/flange_link/SDKFlange", cache)
        self.end_from_flange = np.linalg.inv(pose(stage, self.arm[-1].child, cache)) @ flange
        self.jaw_axis = (np.linalg.inv(flange) @ pose(stage, self.joints["gripper_joint1"].parent, cache)
                         @ self.joints["gripper_joint1"].parent_from_joint)[:3, :3] @ self.joints["gripper_joint1"].axis
        self.jaw_axis /= np.linalg.norm(self.jaw_axis)
        if not np.allclose(self.jaw_axis, [1., 0., 0.], atol=1e-5):
            raise MotionError("The V4 gripper opening axis differs from the Piper-X SDK frame.")
        gripper = stage.GetPrimAtPath(root + "/joints/gripper")
        opening = gripper.GetAttribute("state:linear:physics:position").Get()
        tips = []
        for number in (1, 2):
            finger = f"{root}/gripper_link{number}"
            cad = UsdGeom.Mesh.Get(stage, finger + "/FingerCAD/Surface")
            if cad and cad.GetPrim().IsActive():
                mesh = cad
            else:
                visuals = stage.GetPrimAtPath(finger + "/visuals")
                (mesh,) = (UsdGeom.Mesh(prim) for prim in Usd.PrimRange(visuals, Usd.TraverseInstanceProxies())
                           if prim.IsA(UsdGeom.Mesh))
            points = apply(np.linalg.inv(flange) @ pose(stage, mesh.GetPath(), cache), np.asarray(mesh.GetPointsAttr().Get()))
            tips.append(points[points[:, 2] >= points[:, 2].max() - .003])
        inside = (tips[0][:, 0].min(), tips[1][:, 0].max())
        vertices = np.concatenate(tips)
        self.grasp_in_flange = np.array([
            np.mean(inside), .5 * (vertices[:, 1].min() + vertices[:, 1].max()), vertices[:, 2].max() - .0005])
        self.closed_gap = inside[0] - inside[1] - opening
        self.limit_opening = float(gripper.GetAttribute("physics:upperLimit").Get())

    def opening(self, gap):
        return float(np.clip(gap - self.closed_gap, 0., self.limit_opening))

    def arm_poses(self, q):
        bodies = {self.base: self.world_from_base}
        for joint, angle in zip(self.arm, q):
            rotation = Rotation.from_rotvec(joint.axis * angle).as_matrix()
            bodies[joint.child] = (bodies[joint.parent] @ joint.parent_from_joint
                                   @ transform(rotation, np.zeros(3)) @ joint.joint_from_child)
        return bodies

    def flange(self, q):
        return self.arm_poses(q)[self.arm[-1].child] @ self.end_from_flange

    def bodies(self, q, opening):
        bodies = self.arm_poses(q)
        values = np.array([opening, opening * .5, opening * -.5]) if np.isscalar(opening) else opening
        for name, value in zip(("flange_joint", "gripper_base_joint", *GRIPPER_JOINTS), (0., 0., *values)):
            joint = self.joints[name]
            translation = np.zeros(3) if joint.axis is None else joint.axis * value
            bodies[joint.child] = (bodies[joint.parent] @ joint.parent_from_joint
                                   @ transform(np.eye(3), translation) @ joint.joint_from_child)
        return bodies

    def solve(self, xyz, attitude, seed):
        def residual(q):
            current = self.flange(q)
            rotation = Rotation.from_matrix(attitude.T @ current[:3, :3]).as_rotvec()
            return np.r_[current[:3, 3] - xyz, .14 * rotation]

        lo = self.limits[:, 0] + 1e-7
        hi = self.limits[:, 1] - 1e-7
        result = least_squares(residual, np.clip(seed, lo, hi), bounds=(lo, hi), max_nfev=45,
                               ftol=1e-9, xtol=1e-9, gtol=1e-9)
        if np.linalg.norm(result.fun[:3]) > .00008 or np.linalg.norm(result.fun[3:]) > .00016:
            raise MotionError(f"No Piper-X inverse kinematics solution at {xyz.round(5)} m.")
        return result.x


@dataclass
class Collider:
    name: str
    owner: str
    geometry: object
    local: np.ndarray


def collision_ancestor(prim):
    while prim:
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            return prim if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() else None
        prim = prim.GetParent()
    return None


def rigid_owner(prim):
    while prim:
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
        prim = prim.GetParent()
    return ""


def mesh_collision(prim, scale, approximation):
    mesh = UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float) * scale
    vertices = fcl.StdVec_Vec3f()
    vertices.extend(list(points))
    if approximation == "convexHull":
        return fcl.Convex.convexHull(vertices, True, "Qt")
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
    triangles = fcl.StdVec_Triangle()
    start = 0
    for count in mesh.GetFaceVertexCountsAttr().Get():
        face = indices[start:start + count]
        for i in range(1, count - 1):
            triangles.append(fcl.Triangle(int(face[0]), int(face[i]), int(face[i + 1])))
        start += count
    model = fcl.BVHModelOBBRSS()
    model.beginModel(len(triangles), len(vertices))
    model.addSubModel(vertices, triangles)
    model.endModel()
    return model


def collider(stage, prim, colliding, cache):
    owner = rigid_owner(prim)
    local = pose(stage, prim.GetPath(), cache)
    if owner:
        local = np.linalg.inv(pose(stage, owner, cache)) @ local
    scale = np.linalg.norm(local[:3, :3], axis=0)
    local[:3, :3] /= scale
    if prim.IsA(UsdGeom.Cube):
        geometry = fcl.Box(*(UsdGeom.Cube(prim).GetSizeAttr().Get() * scale))
    elif prim.IsA(UsdGeom.Cylinder):
        cylinder = UsdGeom.Cylinder(prim)
        if cylinder.GetAxisAttr().Get() != "Z" or abs(scale[0] - scale[1]) > 1e-8:
            raise MotionError(f"Unsupported cylinder dimensions at {prim.GetPath()}.")
        geometry = fcl.Cylinder(cylinder.GetRadiusAttr().Get() * scale[0],
                                cylinder.GetHeightAttr().Get() * scale[2])
    else:
        approximation = colliding.GetAttribute("physics:approximation").Get()
        geometry = mesh_collision(prim, scale, approximation)
    geometry.computeLocalAABB()
    return Collider(str(prim.GetPath()), owner, geometry, local)


class CollisionScene:
    """USD colliders queried at predicted link poses without moving the live stage."""

    def __init__(self, stage, robot, source, source_floor):
        self.robot = robot
        self.source = source
        self.source_floor = source_floor
        self.checked = 0
        self.request = fcl.CollisionRequest()
        self.request.security_margin = .00012
        self.result = fcl.CollisionResult()
        self.moving = []
        self.fixture = []
        self.tubes = []
        cache = UsdGeom.XformCache()
        for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
            if not any(prim.IsA(schema) for schema in (UsdGeom.Cube, UsdGeom.Mesh, UsdGeom.Cylinder)):
                continue
            colliding = collision_ancestor(prim)
            if not colliding:
                continue
            shape = collider(stage, prim, colliding, cache)
            if shape.owner.startswith(robot.root + "/"):
                self.moving.append(shape)
            elif shape.owner.startswith("/World/Tubes/"):
                self.tubes.append(shape)
            else:
                owner_pose = pose(stage, shape.owner, cache) if shape.owner else np.eye(4)
                self.fixture.append(self.placed(shape, owner_pose))
        self.payload = [shape for shape in self.tubes if shape.owner == source]
        self.self_pairs = []
        # The flange, gripper housing and D435 bracket share the wrist assembly.
        wrist_owner = {robot.root + "/" + item for item in ("link6", "flange_link", "gripper_base", "gripper_link",
                                                            "gripper_link1", "gripper_link2")}
        neighbors = {frozenset((j.parent, j.child)) for j in robot.arm}
        neighbors.update(frozenset((robot.root + "/link5", item)) for item in wrist_owner)
        for i, j in combinations(range(len(self.moving)), 2):
            a, b = self.moving[i].owner, self.moving[j].owner
            if a != b and not ({a, b} <= wrist_owner) and frozenset((a, b)) not in neighbors:
                self.self_pairs.append((i, j))
        self.update_tubes({shape.owner: pose(stage, shape.owner, cache) for shape in self.tubes})

    @staticmethod
    def placed(shape, owner_pose):
        matrix = owner_pose @ shape.local
        rotation, translation = matrix[:3, :3], matrix[:3, 3]
        lo, hi = shape.geometry.aabb_local.min_, shape.geometry.aabb_local.max_
        center = rotation @ ((lo + hi) * .5) + translation
        half = np.abs(rotation) @ ((hi - lo) * .5)
        return shape, matrix, center - half, center + half

    def update_tubes(self, world_poses):
        self.obstacles = self.fixture + [self.placed(shape, world_poses[shape.owner]) for shape in self.tubes]
        self.bounds_min = np.array([part[2] for part in self.obstacles])
        self.bounds_max = np.array([part[3] for part in self.obstacles])

    def intersects(self, a, b):
        self.result.clear()
        return bool(fcl.collide(a[0].geometry, fcl.Transform3f(a[1][:3, :3], a[1][:3, 3]),
                                b[0].geometry, fcl.Transform3f(b[1][:3, :3], b[1][:3, 3]),
                                self.request, self.result))

    def first_collision(self, q, opening, *, holding=None, fingers_touch=False):
        self.checked += 1
        bodies = self.robot.bodies(q, opening)
        parts = [self.placed(shape, bodies[shape.owner]) for shape in self.moving]
        margin = self.request.security_margin
        for i, j in self.self_pairs:
            a, b = parts[i], parts[j]
            if np.all(a[2] - margin <= b[3]) and np.all(b[2] - margin <= a[3]) and self.intersects(a, b):
                return a[0].name, b[0].name
        arm_count = len(parts)
        if holding is not None:
            flange = bodies[self.robot.arm[-1].child] @ self.robot.end_from_flange
            parts.extend(self.placed(shape, flange @ holding) for shape in self.payload)
        for index, part in enumerate(parts):
            shape, _, lo, hi = part
            if shape.owner == self.robot.base:
                continue
            candidate = np.flatnonzero(np.all((self.bounds_min <= hi + margin) &
                                               (self.bounds_max >= lo - margin), axis=1))
            for j in candidate:
                other = self.obstacles[j]
                if shape.owner == self.source and other[0].name == self.source_floor:
                    continue  # The first lift starts with the vial on its original seat.
                if other[0].owner == self.source and (holding is not None or
                                                      (fingers_touch and shape.owner in self.robot.fingers)):
                    continue
                if self.intersects(part, other):
                    return shape.name, other[0].name
            if index >= arm_count:
                for arm_part in parts[:arm_count]:
                    if arm_part[0].owner in self.robot.fingers:
                        continue
                    if (np.all(lo - margin <= arm_part[3]) and np.all(arm_part[2] - margin <= hi)
                            and self.intersects(part, arm_part)):
                        return shape.name, arm_part[0].name
        return None

    def require_clear(self, q, opening, **contact):
        pair = self.first_collision(q, opening, **contact)
        if pair:
            raise MotionError(f"Collision predicted between {pair[0]} and {pair[1]}.")


def downward_attitude(closing):
    closing = np.array([closing[0], closing[1], 0.], dtype=float)
    closing /= np.linalg.norm(closing)
    return np.column_stack((closing, np.cross(DOWN, closing), DOWN))


def angle_to_down(axis):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(axis, DOWN)), axis @ DOWN)))


def planar_yaw(first, second):
    """Signed world-Z rotation from the first horizontal direction to the second."""
    a, b = np.asarray(first)[:2], np.asarray(second)[:2]
    return float(np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b))


class Planner:
    def __init__(self, robot, collision):
        self.robot = robot
        self.collision = collision

    def joint(self, start, end, opening, **contact):
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / .007)))
        nodes = np.linspace(start, end, steps + 1)
        for q in nodes:
            self.collision.require_clear(q, opening, **contact)
        return nodes

    def approach(self, start, destination, attitude, opening):
        seeds = [start, np.deg2rad([0., 70., -110., 0., 0., 0.]),
                 np.deg2rad([-20., 50., -130., 0., 20., -85.])]
        error = None
        for seed in seeds:
            try:
                end = self.robot.solve(destination, attitude, seed)
                return self.joint(start, end, opening)
            except MotionError as blocked:
                error = blocked
        raise error

    def cartesian(self, start, destination, attitude, opening, *, fine=False, **contact):
        initial = self.robot.flange(start)[:3, 3]
        spacing = .0007 if fine else .003
        count = max(1, int(np.ceil(np.linalg.norm(destination - initial) / spacing)))
        poses = ((xyz, attitude) for xyz in np.linspace(initial, destination, count + 1)[1:])
        return self.follow(start, poses, opening, **contact)

    def carry(self, start, destination, payload, yaw, opening, *, pivot_in_flange=None):
        """Interpolate vial position and wrist yaw with the tool axis vertical."""
        flange = self.robot.flange(start)
        attitude = downward_attitude(flange[:3, 0])
        pivot = payload[:3, 3] if pivot_in_flange is None else pivot_in_flange
        initial = apply(flange, pivot)
        count = max(1, int(np.ceil(np.linalg.norm(destination - initial) / .003)),
                    int(np.ceil(abs(yaw) / np.deg2rad(1.5))))
        poses = []
        for fraction in np.linspace(0., 1., count + 1)[1:]:
            rotation = Rotation.from_rotvec([0., 0., yaw * fraction]).as_matrix() @ attitude
            position = initial + fraction * (destination - initial) - rotation @ pivot
            poses.append((position, rotation))
        return self.follow(start, poses, opening, holding=payload), poses[-1][1]

    def follow(self, start, poses, opening, **contact):
        q = start
        nodes = [q]
        for xyz, attitude in poses:
            solved = self.robot.solve(xyz, attitude, q)
            nodes.extend(self.joint(q, solved, opening, **contact)[1:])
            q = solved
        return np.array(nodes)
