"""HR705 joint coordinates. Live data and UI use MJCF coordinates directly."""

CONVENTION = "hr705-v2"
# The URDF demo uses an extra underscore in the last joint's name.
REVERSED = frozenset({"J1_R_Joint", "J2_R_Joint", "J3_R_Joint",
                      "J5_R_Joint", "J7_R_Joint", "J7_R__Joint"})


def apply_to_source(root):
    """Convert the original CAD/URDF hinge basis once, after generating actuators."""
    joints = list(root.find("worldbody").iter("joint"))
    drives = list(root.find("actuator"))
    changed = [j for j in joints if j.get("name") in REVERSED]
    if len(changed)!=5 or not {j.get("name") for j in changed}.issubset(d.get("joint") for d in drives):
        raise ValueError("HR705 右臂轴或执行器不完整")
    for joint in changed:
        axis = tuple(map(float,joint.get("axis").split()))
        expected = (-1,0,0) if joint.get("name")=="J2_R_Joint" else (0,1,0)
        if axis!=expected:
            raise ValueError(f"{joint.get('name')} 源轴向已变化，禁止重复反转")
        joint.set("axis"," ".join(str(-v) for v in expected))
        lo,hi = map(float,joint.get("range").split())
        joint.set("range",f"{-hi:g} {-lo:g}")
    limits = {j.get("name"):j.get("range") for j in changed}
    for drive in drives:
        if drive.get("joint") in limits:
            drive.set("ctrlrange",limits[drive.get("joint")])
    for key in root.findall("keyframe/key"):
        for attr,items,field in (("qpos",joints,"name"),("ctrl",drives,"joint")):
            values=key.get(attr).split()
            if len(values)!=len(items):
                raise ValueError("HR705 关键帧长度错误")
            for i,item in enumerate(items):
                if item.get(field) in REVERSED and float(values[i]):
                    values[i]=f"{-float(values[i]):g}"
            key.set(attr," ".join(values))
