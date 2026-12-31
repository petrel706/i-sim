"""Rebuild the fixed-base HR705 simulation from the archived CAD export."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import sys

import mujoco as mj
import numpy as np

if not __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from isim.hr705_axes import apply_to_source

MODELS = Path(__file__).resolve().parents[1] / "models/hr705"
ORIGINAL = MODELS / "hr705_cad_original.xml"
OUTPUT = MODELS / "hr705_cad_photo.xml"

# Joint-side simulation estimates only. Gains in N m/rad. Rates in rad/s
# transcribed from 摇操/705/urdf/hsr-705.urdf, including the slower H2 limit.
GAINS = {"L1":30000, "L2":22000, "L3":14000, "W1":6500, "H1":120, "H2":120,
         "J1":5200, "J2":5200, "J3":2400, "J4":2100, "J5":700, "J6":650, "J7":450}
RATES = {"W1":3.142, "H2":.698}
# Original CAD coordinates, before apply_to_source reverses the right axes.
HOME = {"J1":-.48, "J2":-.85, "J3":1.57, "J4":-1.15}
PASSIVE = {"shaft":.12, "wheel":.06}


def build():
    root = ET.parse(ORIGINAL).getroot()
    root.set("model", "HR705 CAD - estimated fixed-base dynamics")
    root.insert(0, ET.Comment(" Simulation estimates only. See docs/HR705动力学.md. "))
    root.insert(2, ET.Element("option", gravity="0 0 -9.81", timestep="0.001", integrator="implicitfast"))
    root.append(ET.Element("statistic", center="0 0 0.77", extent="2.25"))
    view = ET.SubElement(root,"visual")
    ET.SubElement(view,"global",azimuth="151",elevation="-13",fovy="39")
    ET.SubElement(view,"headlight",ambient=".38 .38 .4",diffuse=".5 .5 .5",specular=".15 .15 .15")
    root.append(ET.Comment(" Exclude six overlapping assemblies. Other collisions remain enabled. "))
    contact = ET.parse(MODELS/"hr705_cad_contact_test.xml").find("contact")
    assert len(contact.findall("exclude")) == 6
    root.append(contact)
    # Compensation is applied through the joint actuation path and included
    # in its total torque limit, not as a passive external lifting force.
    for body in root.findall(".//worldbody//body"):
        joint = body.find("joint")
        if joint is not None and joint.get("actuatorfrcrange"):
            body.set("gravcomp","1")
            joint.set("actuatorgravcomp","true")
    joints = root.findall(".//worldbody//joint")
    assert len(joints)==24
    home = [HOME.get(j.get("name")[:2],0) for j in joints]
    # Include off-axis link masses in the servo damping estimate. Use the
    # larger of the two diagonal mass entries at zero and at the home pose.
    m = mj.MjModel.from_xml_path(str(ORIGINAL))
    d = mj.MjData(m)
    inertia = np.zeros(m.nv)
    for pose in (m.qpos0,home):
        d.qpos[:] = pose
        mj.mj_forward(m,d)
        mass = np.empty((m.nv,m.nv))
        mj.mj_fullM(m,d,mass)
        inertia = np.maximum(inertia,mass.diagonal())
    root.append(ET.Comment(" position.user[0] = reference speed in rad/s for i-Sim. "))
    drives = ET.SubElement(root,"actuator")
    ctrl = []
    for i,j in enumerate(joints):
        name = j.get("name")
        assert m.joint(i).name == name
        kind = name.split("_")[0]
        if kind in PASSIVE:
            j.set("damping",str(PASSIVE[kind]))
            continue
        torque = float(j.get("actuatorfrcrange").split()[1])
        rate = RATES.get(kind,2.094)
        kp = GAINS[kind]
        # Seed viscous drag at 2% of the MJCF effort limit at reference speed.
        damping = round(.02*torque/rate,4)
        kv = round(2*math.sqrt(kp*inertia[i])-damping,3)
        assert kv > 0
        j.set("damping",str(damping))
        ET.SubElement(drives,"position",name=name,joint=name,kp=str(kp),kv=str(kv),
                      ctrlrange=j.get("range"),ctrllimited="true",forcelimited="true",
                      forcerange=j.get("actuatorfrcrange"),user=str(rate))
        ctrl.append(home[i])
    ET.SubElement(ET.SubElement(root,"keyframe"),"key",name="home",
                  qpos=" ".join(map(str,home)),ctrl=" ".join(map(str,ctrl)))
    assert len(ctrl)==20
    apply_to_source(root)
    ET.indent(root)
    xml=ET.tostring(root,encoding="unicode")+"\n"
    mj.MjModel.from_xml_string(xml.replace('file="meshes/',f'file="{MODELS.as_posix()}/meshes/'))
    OUTPUT.write_text(xml,encoding="utf-8")
    print(OUTPUT)


if __name__=="__main__":
    build()
