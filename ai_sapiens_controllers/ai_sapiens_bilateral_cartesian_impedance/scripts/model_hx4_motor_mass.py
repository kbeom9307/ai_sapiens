#!/usr/bin/env python3
"""Generate a neutral-finger, motor-only gravity model from an expanded K1 HX4 URDF."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


MOTOR_KG = 0.027  # ROBOTIS XM335-T323-T specification
MARKER = "hx4_d12_motor_mass_model"
TENSOR_FIELDS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")


def origin(element):
    """Homogeneous URDF origin transform, using fixed-axis roll, pitch, yaw."""
    if element is None:
        return np.eye(4)
    xyz = [float(x) for x in element.get("xyz", "0 0 0").split()]
    r, p, y = map(float, element.get("rpy", "0 0 0").split())
    cr, cp, cy = map(math.cos, (r, p, y))
    sr, sp, sy = map(math.sin, (r, p, y))
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, xyz[0]],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, xyz[1]],
                     [-sp, cp*sr, cp*cr, xyz[2]], [0, 0, 0, 1]])


def motor_centres(robot, side, wrist):
    hand = f"hx4_d12_{side}_base"
    children = {}
    for joint in robot.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    mounts = [j for j in children[wrist] if j.find("child").get("link") == hand]
    if len(mounts) != 1 or mounts[0].get("type") != "fixed":
        raise ValueError(f"Expected one fixed HX4 mount on {wrist}")

    centres = {}
    pending = [(hand, origin(mounts[0].find("origin")))]
    while pending:
        link, frame = pending.pop()
        if robot.find(f"link[@name='{link}']/inertial") is not None:
            raise ValueError(f"{link} already has inertia. Check the hand model before adding mass.")
        for joint in children.get(link, []):
            child = joint.find("child").get("link")
            child_frame = frame @ origin(joint.find("origin"))
            if joint.get("type") != "fixed":
                if joint.get("type") != "revolute":
                    raise ValueError(f"Unexpected joint type in {hand}")
                centres[child] = child_frame[:3, 3]
            pending.append((child, child_frame))
    expected = [f"finger_{side[0]}_link{i}" for i in range(1, 13)]
    if set(centres) != set(expected):
        raise ValueError(f"Expected twelve HX4-D12 motor joints below {hand}")
    return np.array([centres[name] for name in expected])


def parallel_axis(mass, offsets):
    return mass * (np.sum(offsets**2) * np.eye(3) - offsets.T @ offsets)


def add_motor_mass(robot, side):
    wrist = f"{side}_wrist_yaw_link"
    inertial = robot.find(f"link[@name='{wrist}']/inertial")
    if inertial is None or MARKER in inertial.attrib:
        raise ValueError(f"Expected an unmodified K1 wrist inertia on {wrist}")
    points = motor_centres(robot, side, wrist)
    mass = inertial.find("mass")
    wrist_mass = float(mass.get("value"))
    pose = inertial.find("origin")
    if pose is None:
        pose = ET.SubElement(inertial, "origin")
    frame = origin(pose)
    old_com = frame[:3, 3]
    motor_mass = len(points) * MOTOR_KG
    total_mass = wrist_mass + motor_mass
    com = (wrist_mass * old_com + MOTOR_KG * points.sum(axis=0)) / total_mass

    # Preserve the original inertial axes and tensor. Shift the wrist and each
    # point motor to their common centre by the parallel-axis theorem.
    tensor = inertial.find("inertia")
    values = [float(tensor.get(field)) for field in TENSOR_FIELDS]
    upper = np.triu_indices(3)
    inertia = np.zeros((3, 3))
    inertia[upper] = values
    inertia[(upper[1], upper[0])] = values
    axes = frame[:3, :3]
    inertia += parallel_axis(wrist_mass, ((old_com - com) @ axes).reshape(1, 3))
    inertia += parallel_axis(MOTOR_KG, (points - com) @ axes)
    for field, value in zip(TENSOR_FIELDS, inertia[upper]):
        tensor.set(field, format(value, ".15g"))
    pose.set("xyz", " ".join(format(x, ".15g") for x in com))
    mass.set("value", format(total_mass, ".15g"))
    inertial.set(MARKER, "12xXM335_neutral_joint_centres")
    print(f"{wrist}: +{motor_mass:.3f} kg, motor CoM in wrist frame [m] {points.mean(axis=0)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_urdf", type=Path)
    parser.add_argument("output_urdf", type=Path)
    args = parser.parse_args()
    if args.input_urdf.resolve() == args.output_urdf.resolve():
        parser.error("Choose a separate output URDF to preserve the original model")
    tree = ET.parse(args.input_urdf, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    for side in ("left", "right"):
        add_motor_mass(tree.getroot(), side)
    tree.write(args.output_urdf, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
