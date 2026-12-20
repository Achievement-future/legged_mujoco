#!/usr/bin/env python3
"""Minimal URDF -> MJCF converter for primitive-collision legged robots.

Used to turn the Unitree A1/Go1 URDF (from legged_unitree_description) into a
MuJoCo model with a floating base, torque motors and IMU sensors.  Only the
features present in those URDFs are supported: box/cylinder/sphere collisions,
revolute/fixed joints, inertial + origin tags.
"""
import argparse
import math
import xml.etree.ElementTree as ET


def quat_from_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    # URDF rpy: fixed-axis Rz(y) * Ry(p) * Rx(r)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    yv = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return w, x, yv, z


def fmt(v):
    return " ".join(f"{float(x):.6g}" for x in v)


def parse_origin(elem):
    o = elem.find("origin") if elem is not None else None
    if o is None:
        return (0, 0, 0), (0, 0, 0)
    xyz = [float(x) for x in o.get("xyz", "0 0 0").split()]
    rpy = [float(x) for x in o.get("rpy", "0 0 0").split()]
    return xyz, rpy


def inertial_xml(link, pad):
    inert = link.find("inertial")
    if inert is None:
        return None
    xyz, rpy = parse_origin(inert)
    mass = float(inert.find("mass").get("value"))
    ine = inert.find("inertia")
    ixx, iyy, izz = float(ine.get("ixx")), float(ine.get("iyy")), float(ine.get("izz"))
    ixy, ixz, iyz = float(ine.get("ixy", 0)), float(ine.get("ixz", 0)), float(ine.get("iyz", 0))
    return (
        f'{pad}<inertial pos="{fmt(xyz)}" mass="{mass:.6g}" '
        f'fullinertia="{ixx:.6g} {iyy:.6g} {izz:.6g} {ixy:.6g} {ixz:.6g} {iyz:.6g}"/>'
    )


def geoms_xml(link, link_name, pad):
    out = []
    for idx, coll in enumerate(link.findall("collision")):
        xyz, rpy = parse_origin(coll)
        geo = coll.find("geometry")
        if geo is None or len(geo) == 0:
            continue
        shape = geo[0]
        q = quat_from_rpy(*rpy)
        common = f'name="{link_name}_collision_{idx}" pos="{fmt(xyz)}" quat="{fmt(q)}"'
        if shape.tag == "box":
            sx, sy, sz = [float(x) for x in shape.get("size").split()]
            out.append(f'{pad}<geom {common} type="box" size="{fmt([sx / 2, sy / 2, sz / 2])}"/>')
        elif shape.tag == "cylinder":
            out.append(f'{pad}<geom {common} type="cylinder" size="{shape.get("radius")} {float(shape.get("length")) / 2}"/>')
        elif shape.tag == "sphere":
            out.append(f'{pad}<geom {common} type="sphere" size="{shape.get("radius")}"/>')
    return out


def build_mjcf(urdf_path, robot_name, base_height, torque_limit=33.5, timestep=0.002):
    root = ET.parse(urdf_path).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")

    child_joints = {}
    child_links = set()
    for j in joints:
        parent = j.find("parent").get("link")
        child = j.find("child").get("link")
        child_joints.setdefault(parent, []).append(j)
        child_links.add(child)
    roots = [l for l in links if l not in child_links]
    if len(roots) != 1:
        raise RuntimeError(f"expected one root link, got {roots}")
    root_link = roots[0]

    actuator_joints = []
    top = []

    def emit_link(link_name, indent, pos, quat, is_root=False):
        link = links[link_name]
        pad = " " * indent
        pos_attr = f' pos="{fmt(pos)}"'
        quat_attr = "" if is_root else f' quat="{fmt(quat)}"'
        top.append(f'{pad}<body name="{link_name}"{pos_attr}{quat_attr}>')
        if is_root:
            top.append(f'{pad}  <freejoint name="root"/>')
            top.append(f'{pad}  <site name="imu" pos="0 0 0" size="0.02"/>')
        ix = inertial_xml(link, pad + "  ")
        if ix:
            top.append(ix)
        top.extend(geoms_xml(link, link_name, pad + "  "))
        for j in child_joints.get(link_name, []):
            child = j.find("child").get("link")
            xyz, rpy = parse_origin(j)
            q = quat_from_rpy(*rpy)
            jtype = j.get("type")
            jname = j.get("name")
            top.append(f'{pad}  <body name="{child}" pos="{fmt(xyz)}" quat="{fmt(q)}">')
            if jtype in ("revolute", "continuous"):
                axis = j.find("axis").get("xyz") if j.find("axis") is not None else "0 0 1"
                lim = j.find("limit")
                rng = ""
                if lim is not None and jtype == "revolute":
                    rng = f' range="{lim.get("lower")} {lim.get("upper")}"'
                top.append(f'{pad}    <joint name="{jname}" type="hinge" axis="{axis}"{rng}/>')
                actuator_joints.append(jname)
            elif jtype != "fixed":
                raise RuntimeError(f"unsupported joint type {jtype}")
            emit_link_contents(child, indent + 4)
            top.append(f'{pad}  </body>')
        top.append(f'{pad}</body>')

    def emit_link_contents(link_name, indent):
        link = links[link_name]
        pad = " " * indent
        ix = inertial_xml(link, pad)
        if ix:
            top.append(ix)
        top.extend(geoms_xml(link, link_name, pad))
        for j in child_joints.get(link_name, []):
            child = j.find("child").get("link")
            xyz, rpy = parse_origin(j)
            q = quat_from_rpy(*rpy)
            jtype = j.get("type")
            jname = j.get("name")
            top.append(f'{pad}<body name="{child}" pos="{fmt(xyz)}" quat="{fmt(q)}">')
            if jtype in ("revolute", "continuous"):
                axis = j.find("axis").get("xyz") if j.find("axis") is not None else "0 0 1"
                lim = j.find("limit")
                rng = ""
                if lim is not None and jtype == "revolute":
                    rng = f' range="{lim.get("lower")} {lim.get("upper")}"'
                top.append(f'{pad}  <joint name="{jname}" type="hinge" axis="{axis}"{rng}/>')
                actuator_joints.append(jname)
            elif jtype != "fixed":
                raise RuntimeError(f"unsupported joint type {jtype}")
            emit_link_contents(child, indent + 2)
            top.append(f'{pad}</body>')

    emit_link(root_link, 4, (0, 0, base_height), (1, 0, 0, 0), is_root=True)

    actuators = [
        f'    <motor name="{jn}_motor" joint="{jn}" ctrlrange="-{torque_limit} {torque_limit}" gear="1"/>'
        for jn in actuator_joints
    ]

    xml = f"""<mujoco model="{robot_name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{timestep}" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size nconmax="200" njmax="400"/>

  <default>
    <joint armature="0.01" damping="0.0" frictionloss="0.0"/>
    <geom condim="3" friction="0.7 0.005 0.0001" solref="0.02 1" solimp="0.9 0.95 0.001"/>
    <motor ctrllimited="true" gear="1"/>
  </default>

  <worldbody>
    <geom name="floor" type="plane" size="0 0 1" pos="0 0 0" conaffinity="1" condim="3" friction="0.7 0.005 0.0001"/>
{chr(10).join(top)}
  </worldbody>

  <actuator>
{chr(10).join(actuators)}
  </actuator>

  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
  </sensor>
</mujoco>
"""
    return xml, actuator_joints


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("out")
    ap.add_argument("--name", default="a1")
    ap.add_argument("--base-height", type=float, default=0.3208)
    ap.add_argument("--torque-limit", type=float, default=33.5)
    ap.add_argument("--timestep", type=float, default=0.002)
    args = ap.parse_args()
    xml, joints = build_mjcf(args.urdf, args.name, args.base_height, args.torque_limit, args.timestep)
    with open(args.out, "w") as f:
        f.write(xml)
    print(f"wrote {args.out} with {len(joints)} actuated joints")


if __name__ == "__main__":
    main()
