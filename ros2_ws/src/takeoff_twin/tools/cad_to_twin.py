#!/usr/bin/env python3
"""Makes the twin's STL meshes from the team CAD folder ("Takeoff - Revised").

Run it with:
    pip install trimesh cascadio fast-simplification shapely
    python3 tools/cad_to_twin.py /path/to/Takeoff  meshes/

Chassis + wheels come from Chassis.step (real positions). The arm parts come from the
print STLs, so each one gets turned into its link's frame around its pivot hole.
Output meshes are in metres and already in their URDF link frame.
"""
import os
import sys

import cascadio
import numpy as np
import trimesh

MM = 0.001   # mm -> metres


def decimate(mesh, faces):
    # fewer triangles so RViz stays fast
    if len(mesh.faces) <= faces:
        return mesh
    try:
        return mesh.simplify_quadric_decimation(face_count=faces)
    except Exception:   # fast-simplification not installed, keep full detail
        return mesh


def rotate_into(rows, mesh, pivot_mm):
    # rows = 3x3 rotation, each row is a link axis written in the part's print frame
    # moves the pivot to 0, rotates into the link frame, then mm -> metres
    T = np.eye(4)
    R = np.asarray(rows, float)
    assert abs(np.linalg.det(R) - 1) < 1e-6, 'not a proper rotation'
    T[:3, :3] = R
    T[:3, 3] = -R @ np.asarray(pivot_mm, float)
    m = mesh.copy()
    m.apply_transform(T)
    m.apply_scale(MM)
    return m


def save(mesh, out_dir, name, faces):
    mesh = decimate(mesh, faces)
    path = os.path.join(out_dir, name)
    mesh.export(path)
    print('  %-16s %6d faces  extents(mm)=%s' % (name, len(mesh.faces), np.round(mesh.extents * 1000, 1)))
    return mesh


def main(cad_root, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    sw = os.path.join(cad_root, 'Solidworks Files')
    stl = os.path.join(cad_root, 'STL Files')

    # chassis + wheels, from the assembly STEP
    glb = os.path.join(out_dir, '_chassis_tmp.glb')
    cascadio.step_to_glb(os.path.join(sw, 'Chassis', 'Chassis.step'), glb, tol_linear=0.1, tol_angular=0.5)
    scene = trimesh.load(glb)
    os.remove(glb)
    body, wheels = [], {}
    for node in scene.graph.nodes_geometry:
        T, g = scene.graph.get(node)
        m = scene.geometry[g].copy()
        m.apply_transform(T)   # put the part where it sits in the assembly
        if node.startswith('wheel'):
            # group a wheel's parts (tyre + hub) by position, not name
            # (the STEP reader's names change between versions)
            centre = m.bounds.mean(0)
            key = (round(centre[0] * 100), round(centre[1] * 100))   # nearest cm in x and y
            wheels.setdefault(key, []).append(m)
        else:
            body.append(m)
    wheel_meshes = [trimesh.util.concatenate(ms) for ms in wheels.values()]
    centres = np.array([w.bounds.mean(0) for w in wheel_meshes])
    origin = centres.mean(0)   # base_link = middle of the axles, at axle height
    radius = float(np.mean([w.extents[0] for w in wheel_meshes]) / 2)
    width = float(np.mean([w.extents[1] for w in wheel_meshes]))
    print('base_link in CAD (mm):', np.round(origin * 1000, 1), ' wheel radius %.2f mm, width %.1f mm'
          % (radius * 1000, width * 1000))

    chassis = trimesh.util.concatenate(body)
    chassis.apply_translation(-origin)
    save(chassis, out_dir, 'chassis.stl', 40000)
    names = {}
    for w, c in zip(wheel_meshes, centres):
        side = 'l' if c[1] > origin[1] else 'r'
        end = 'f' if c[0] > origin[0] else 'r'
        name = 'wheel_%s%s' % (end, side)
        w = w.copy()
        w.apply_translation(-c)   # wheel centre -> 0, the joint is at the axle
        save(w, out_dir, name + '.stl', 5000)
        names[name] = np.round(c - origin, 5).tolist()
    tray_top = max(m.bounds[1][2] for m in body if m.extents[0] > 0.15) - origin[2]   # top of the big plate

    # turntable = pin + 38 tooth gear + platform (print frame: +y is up)
    # frame sits on the tray floor at the pin axis
    up_y = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]   # print -> link: x->x, z->-y, y->z
    gear = trimesh.load(os.path.join(stl, 'Base', 'Base Pin and Gear - REPRINT.STL'))
    axis_xz = (40.3, 40.3)   # pin centre, measured from the pin hole
    gear_top = gear.bounds[1][1]
    turntable = [rotate_into(up_y, gear, (axis_xz[0], gear.bounds[0][1], axis_xz[1]))]
    plat = trimesh.load(os.path.join(stl, 'Base', 'Base Platform (already printed I think).STL'))
    pc = plat.bounds.mean(0)
    # turn the platform so its shoulder shaft holes line up with the elbow axis (link y)
    plat_rows = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
    p = rotate_into(plat_rows, plat, (pc[0], plat.bounds[0][1], pc[2]))
    p.apply_translation([0, 0, (gear_top - gear.bounds[0][1]) * MM])   # platform sits on the gear
    turntable.append(p)
    save(trimesh.util.concatenate(turntable), out_dir, 'turntable.stl', 12000)
    post_hole = ((79.7 - pc[2]) * MM, 0.0, (gear_top + 15.3) * MM)   # measured shaft holes
    print('  platform top %.4f m, shoulder-shaft holes in the posts at %s (turntable frame)'
          % ((gear_top + 5.0) * MM, np.round(post_hole, 4).tolist()))

    # servo gears (base 19 tooth, shoulder 25 tooth), centred on their own axle
    g19 = trimesh.load(os.path.join(stl, 'Base', 'Base Servo Gear.STL'))
    save(rotate_into([[0, 1, 0], [0, 0, 1], [1, 0, 0]], g19, g19.bounds.mean(0)), out_dir, 'base_servo_gear.stl', 6000)
    g25 = trimesh.load(os.path.join(stl, 'Base', 'Servo to Shoulder Gear.STL'))
    save(rotate_into([[0, 0, 1], [1, 0, 0], [0, 1, 0]], g25, g25.bounds.mean(0)), out_dir, 'shoulder_servo_gear.stl', 6000)

    # upper arm, pivot = the shoulder gear hub
    link = trimesh.load(os.path.join(stl, 'Claw and Arm', 'Parts', 'ArmLinkAssembly.STL'))
    zc = link.bounds.mean(0)[2]
    shoulder = np.array([66.0, 112.1, zc])   # gear hub centre (pivot)
    claw_end = np.array([33.1, 21.4, zc])    # claw mount boss centre
    d = (claw_end - shoulder) / np.linalg.norm(claw_end - shoulder)   # arm direction -> link x
    a = np.array([0.0, 0.0, -1.0])           # pivot axis -> link y (dog leg points down)
    arm = rotate_into([d, a, np.cross(d, a)], link, shoulder)
    save(arm, out_dir, 'upper_arm.stl', 12000)
    arm_len = float(np.linalg.norm(claw_end - shoulder)) * MM

    # claw servo plate, lies flat
    plate = trimesh.load(os.path.join(stl, 'Claw and Arm', 'Parts', 'Base Plate with Servo Mount.STL'))
    bc = plate.bounds.mean(0)
    claw = rotate_into([[0, 0, 1], [1, 0, 0], [0, 1, 0]], plate, bc)   # print z -> forward, x -> left, y -> up
    save(claw, out_dir, 'claw.stl', 8000)

    # gripper jaws, x from the jaw's back (0) to its tip, toothed edge on y = 0
    jaw = trimesh.load(os.path.join(stl, 'Claw and Arm', 'Parts', 'Gripper - Print 2 (already printed).STL'))
    front = jaw.vertices[jaw.vertices[:, 0] < 40]
    teeth_on_max_y = (front[:, 1] > front[:, 1].max() - 2).sum() > (front[:, 1] < front[:, 1].min() + 2).sum()
    yaw = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]    # tip -> +x
    flip = [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]   # tip -> +x, mirrored
    left_rows, right_rows = (yaw, flip) if teeth_on_max_y else (flip, yaw)
    for name, rows, inner in (('jaw_left.stl', left_rows, 'min'), ('jaw_right.stl', right_rows, 'max')):
        m = rotate_into(rows, jaw, jaw.bounds.mean(0))
        b = m.bounds
        m.apply_translation([-b[0][0], -(b[0][1] if inner == 'min' else b[1][1]), -(b[0][2] + b[1][2]) / 2])
        save(m, out_dir, name, 4000)

    # numbers to copy into the URDF joint origins
    print('\nMeasured: wheel_radius=%.5f wheel_width=%.4f track=%.4f wheelbase=%.4f wall_top=%.4f (floor top is 0.0303) arm_len=%.4f'
          % (radius, width, abs(names['wheel_fl'][1] - names['wheel_fr'][1]),
             abs(names['wheel_fl'][0] - names['wheel_rl'][0]), tray_top, arm_len))
    print('  claw-end hub centre is %.4f m out along the arm (claw_xyz x)' % arm_len)
    for k in sorted(names):
        print('  %s_xyz: %s' % (k, names[k]))


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
