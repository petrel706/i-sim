"""Generate a local, fixed-base articulation demo, never a hardware configuration."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import sys

import mujoco as mj

if not __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from isim.hr705_axes import apply_to_source

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "local/hsr_hr705"
OUT = ROOT / "models/hr705"


def build():
    dest = OUT / "meshes"
    dest.mkdir(parents=True, exist_ok=True)
    urdf = ET.parse(SOURCE / "urdf/hsr-705.urdf")
    assets = {}
    for mesh in urdf.iter("mesh"):
        name = Path(mesh.get("filename")).name
        mesh.set("filename", name)
        if name not in assets:
            assets[name] = (SOURCE / "meshes" / name).read_bytes()
            (dest / name).write_bytes(assets[name])
    raw = mj.MjModel.from_xml_string(ET.tostring(urdf.getroot(), encoding="unicode"), assets=assets)
    with tempfile.TemporaryDirectory() as tmp:
        xml = str(Path(tmp) / "converted.xml")
        mj.mj_saveLastXML(xml, raw)
        root = ET.parse(xml).getroot()
    root.set("model", "HR705 - articulation demo")
    root.find("compiler").set("meshdir", "meshes")
    root.append(ET.fromstring('<option timestep="0.002" integrator="implicitfast" gravity="0 0 0"/>'))
    root.append(ET.fromstring('<statistic center="0 0 0.77" extent="2.25"/>'))
    root.append(ET.fromstring("""
    <visual>
      <global azimuth="151" elevation="-13" fovy="39"/>
      <quality shadowsize="2048" offsamples="4"/>
      <headlight ambient=".35 .37 .42" diffuse=".36 .36 .37" specular=".18 .18 .18"/>
      <rgba haze=".16 .205 .28 1"/>
      <map fogstart="2" fogend="5" zfar="20"/>
    </visual>"""))
    world = root.find("worldbody")
    for g in world.iter("geom"):
        name = g.get("mesh")
        color = ".74 .8 .87 1"
        if name.startswith(("wheel", "shaft", "car", "L3", "J2", "J4", "J6", "H1")):
            color = ".17 .23 .31 1"
        elif name.startswith(("J7", "L2")):
            color = ".05 .5 .52 1"
        g.attrib.update(contype="0", conaffinity="0", rgba=color)
    asset = root.find("asset")
    ET.SubElement(asset, "texture", type="skybox", builtin="gradient", width="512",
                  height="512", rgb1=".045 .08 .13", rgb2=".22 .28 .36")
    ET.SubElement(asset, "texture", type="2d", name="grid", builtin="checker", mark="edge",
                  width="512", height="512", rgb1=".12 .165 .22", rgb2=".13 .17 .23", markrgb=".25 .33 .42")
    ET.SubElement(asset, "material", name="floor", texture="grid", texrepeat="2 2", texuniform="true", specular=".15")
    ET.SubElement(world, "geom", type="plane", size="0 0 .02", pos="0 0 -.053",
                  material="floor", contype="0", conaffinity="0")
    ET.SubElement(world, "light", pos="1.5 -2 4", dir="-.4 .55 -1", diffuse=".53 .51 .49", cutoff="57")
    ET.SubElement(world, "light", pos="-1 1 3", dir=".4 -.4 -1", diffuse=".25 .38 .55", castshadow="false")
    actuator = ET.SubElement(root, "actuator")
    q, ctrl = [], []
    for j in world.iter("joint"):
        name = j.get("name")
        initial = {"J1": "-0.48", "J2": "-1.23", "J3": "1.57", "J4": "-1.29"}.get(name[:2], "0")
        if name.startswith(("J1_L", "J3_L")):
            initial = str(-float(initial))
        q.append(initial)
        j.attrib.update(damping="1", armature=".055")
        if j.get("range"):
            ctrl.append(initial)
            ET.SubElement(actuator, "position", name=name, joint=name, ctrlrange=j.get("range"),
                          kp="110" if name.startswith(("J","H")) else "500", dampratio="1")
    ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="home", qpos=" ".join(q), ctrl=" ".join(ctrl))
    apply_to_source(root)
    ET.indent(root)
    path = OUT / "hr705_demo.xml"
    ET.ElementTree(root).write(path, encoding="utf-8")
    model = mj.MjModel.from_xml_path(str(path))
    print(path, model.nv, model.nu)


if __name__ == "__main__":
    build()
