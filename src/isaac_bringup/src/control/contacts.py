"""PhysX finger contact measurements and joint-load compensation."""
import numpy as np

from .reference import rotate

FINGER_LINKS = ("fr3_leftfinger", "fr3_rightfinger")


def configure_grasp(stage, robot_path):
    """Give finger pads rubber friction and report their physical contacts."""
    from pxr import PhysxSchema, Usd, UsdPhysics, UsdShade

    material = UsdShade.Material.Define(stage, "/FR3GraspMaterial")
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(1.)
    physics.CreateDynamicFrictionAttr(.8)
    physics.CreateRestitutionAttr(0.)
    for name in FINGER_LINKS:
        body = stage.GetPrimAtPath(robot_path + "/" + name)
        PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr(0.)
        for prim in Usd.PrimRange(body):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    material, UsdShade.Tokens.strongerThanDescendants, "physics")


class FingerContacts:
    """Track normal forces on both fingers for each simulated object."""
    def __init__(self, robot_path, objects, clock):
        import omni.physx
        from pxr import PhysicsSchemaTools

        path_id = PhysicsSchemaTools.sdfPathToInt
        self.actor_ids = {path_id(robot_path + "/" + name): i for i, name in enumerate(FINGER_LINKS)}
        self.object_ids = {path_id("/World/" + name): name for name in objects}
        self.clock = clock
        self.dt = .001
        self.samples = {}
        self.active = False
        self.stable = None
        physx = omni.physx.get_physx_simulation_interface()
        self.subscription = physx.subscribe_contact_report_events(self._contact)

    def reset(self, active=False):
        self.samples.clear()
        self.stable = None
        self.active = active

    def _contact(self, headers, data):
        if not self.active:
            return
        now = self.clock()
        current = {}
        for header in headers:
            a, b = header.actor0, header.actor1
            if b in self.actor_ids:
                a, b = b, a
            if a not in self.actor_ids or b not in self.object_ids:
                continue
            offset = header.contact_data_offset
            force = sum(abs(np.dot(data[i].impulse, data[i].normal))
                        for i in range(offset, offset + header.num_contact_data)) / self.dt
            if force > .05:
                key = (self.object_ids[b], self.actor_ids[a])
                current[key] = current.get(key, 0.) + force
        for key, force in current.items():
            self.samples[key] = now, force

    def forces(self, name):
        now = self.clock()
        pair = [self.samples.get((name, i), (-1., 0.)) for i in (0, 1)]
        if all(now - stamp > .1 for stamp, _ in pair):
            return []
        return [float(force) if now - stamp < .025 else 0. for stamp, force in pair]

    def settled(self, reached, width):
        """Require 100 ms at the requested grip with less than 0.5 mm of drift."""
        if not reached:
            self.stable = None
            return False
        now = self.clock()
        if self.stable is None:
            self.stable, self.low, self.high = now, width, width
        self.low, self.high = min(self.low, width), max(self.high, width)
        if self.high - self.low > .0005:
            self.stable, self.low, self.high = now, width, width
        return now - self.stable >= .1


class Payload:
    """Support the held body at its measured TCP-relative centre."""
    def __init__(self, robot_path, tcp_link):
        self.tcp_path = robot_path + "/" + tcp_link
        self.mass = 0.

    def capture(self, name):
        import omni.usd
        from pxr import Usd, UsdGeom, UsdPhysics

        stage = omni.usd.get_context().get_stage()
        root = stage.GetPrimAtPath("/World/" + name)
        masses = [UsdPhysics.MassAPI(p).GetMassAttr().Get() for p in Usd.PrimRange(root)
                  if p.HasAPI(UsdPhysics.MassAPI)]
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        center = bounds.ComputeWorldBound(root).ComputeAlignedRange().GetMidpoint()
        tcp = stage.GetPrimAtPath(self.tcp_path)
        world_to_tcp = UsdGeom.XformCache().GetLocalToWorldTransform(tcp).GetInverse()
        self.offset = np.array(world_to_tcp.Transform(center))
        self.mass = sum(m for m in masses if m and m > 0)

    def torque(self, pose, jacobian):
        offset = rotate(pose[3:], self.offset)
        force = np.array([0., 0., 9.81 * self.mass])
        return jacobian.T @ np.r_[force, np.cross(offset, force)]
