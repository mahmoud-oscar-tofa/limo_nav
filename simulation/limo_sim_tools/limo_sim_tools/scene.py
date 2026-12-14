"""Set the scene for a test in the simulation: what a person does by hand before a test on the real
robot (carry it to the start mark, put a box down, take it away).

  ros2 run limo_sim_tools scene start      robot on the start mark (0, 0, facing +x), test objects gone
  ros2 run limo_sim_tools scene safety     robot 2.6 m in front of a wall, facing it (-6.5, -3.0, 180°)
  ros2 run limo_sim_tools scene box        a box (0.4 m, the LiDAR sees it) on the spot (1.5, 0)
  ros2 run limo_sim_tools scene gone       the box taken away
  ros2 run limo_sim_tools scene low        a board 0.06 m high, 0.6 m wide across the way at the spot
                                           (the LiDAR at 0.116 m does not see it; the bumper hits it)
  ros2 run limo_sim_tools scene stick      a stick 0.03 m thick, 0.6 m long across the way at the spot
                                           (only the depth camera sees it: limo_nav2 depth_obstacles)
  ros2 run limo_sim_tools scene elsewhere  robot away from the start mark (-5.0, -2.5, 115°), localization
                                           still guesses the start mark: it must find out by itself
  ros2 run limo_sim_tools scene kidnap     robot carried to (3.0, -1.5, -126°) while localization runs:
                                           its pose is now clearly wrong and must be corrected
  ros2 run limo_sim_tools scene wall       a wall across the way at the spot that nothing sees (collision
                                           only, no visual: not the LiDAR, not the camera): the wheels
                                           push, the robot stays (limo_safety stall_guard)

Moving the robot is like carrying it: the wheels do not turn, so /odom does not jump (the real
robot's /odom does not either). Stop mapping / localization first and start them again afterwards,
as on the real robot. Uses `gz service`: run it with the sim's GZ_PARTITION (the sim connector does).
A lost reply does not count as failure: after each try it looks at the world's models (3 tries).
"""
import math
import subprocess
import sys
import time

WORLD = 'default'
ROBOT = 'limo'
SPOT = (1.5, 0.0)
POSES = {'start': (0.0, 0.0, 0.0), 'safety': (-6.5, -3.0, math.pi),
         'elsewhere': (-5.0, -2.5, math.radians(115)), 'kidnap': (3.0, -1.5, math.radians(-126))}
OBJECTS = ('test_box', 'test_low_board', 'test_stick', 'test_invisible_wall')


def gz(service, reqtype, reptype, req, timeout=5000):
    cmd = ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype, '--reptype', reptype,
           '--timeout', str(timeout), '--req', req]
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout / 1000 + 5)
    return out.returncode == 0 and 'data: true' in out.stdout


def box_sdf(name, size, z, colour):
    """colour None: no visual at all (the LiDAR and the camera render visuals, so they miss it)."""
    sx, sy, sz = size
    geometry = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    visual = '' if colour is None else (
        f"<visual name='v'>{geometry}<material><diffuse>{colour}</diffuse><ambient>{colour}</ambient>"
        f"</material></visual>")
    return (f"<sdf version='1.9'><model name='{name}'><static>true</static><link name='link'>"
            f"<pose>0 0 {z} 0 0 0</pose><collision name='c'>{geometry}</collision>{visual}"
            f"</link></model></sdf>")


def exists(name):
    """Is there a model called name in the world? None if gz did not answer."""
    try:
        out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=20)
    except subprocess.TimeoutExpired:
        return None
    if 'Available models' not in out.stdout:
        return None
    return any(line.strip() == f'- {name}' for line in out.stdout.splitlines())


def until(want, name, action, tries=3):
    """Do action until the model name exists (want True) or is gone (want False). The reply of
    `gz service` can get lost (gz-transport "Host unreachable") while the request went through."""
    for _ in range(tries):
        if exists(name) is want:
            return True
        action()
        time.sleep(1.0)
    return exists(name) is want


def spawn(name, size, x, y, colour):
    sdf = box_sdf(name, size, size[2] / 2, colour).replace('"', '\\"')
    req = f'sdf: "{sdf}" name: "{name}" pose {{position {{x: {x} y: {y} z: 0}}}}'
    return until(True, name, lambda: gz('create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean', req))


def remove(name):
    return until(False, name, lambda: gz('remove', 'gz.msgs.Entity', 'gz.msgs.Boolean', f'name: "{name}" type: MODEL'))


def place_robot(x, y, yaw):
    req = (f'name: "{ROBOT}" position {{x: {x} y: {y} z: 0.02}} '
           f'orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
    ok = any(gz('set_pose', 'gz.msgs.Pose', 'gz.msgs.Boolean', req) for _ in range(3))  # same pose: retrying is safe
    time.sleep(1.5)       # let it settle on its wheels
    return ok


def main():
    names = ('start', 'safety', 'box', 'gone', 'low', 'stick', 'elsewhere', 'kidnap', 'wall')
    name = sys.argv[1] if len(sys.argv) > 1 else ''
    if name not in names:
        print(__doc__)
        return 2
    if name in POSES:
        for obj in OBJECTS if name != 'kidnap' else ():
            remove(obj)
        x, y, yaw = POSES[name]
        ok = place_robot(x, y, yaw)
        print(f'robot {"placed" if ok else "NOT placed"} at ({x}, {y}), heading {math.degrees(yaw):.0f}°', flush=True)
    elif name == 'box':
        ok = spawn('test_box', (0.4, 0.4, 0.4), *SPOT, '0.8 0.5 0.2 1')
        print(f'box {"put" if ok else "NOT put"} on ({SPOT[0]}, {SPOT[1]})', flush=True)
    elif name == 'gone':
        ok = remove('test_box')
        print(f'box {"taken away" if ok else "NOT taken away"}', flush=True)
    else:
        for obj in OBJECTS:
            remove(obj)
        if name == 'wall':
            ok = spawn('test_invisible_wall', (0.05, 1.0, 0.4), *SPOT, None)
            print(f'invisible wall {"put" if ok else "NOT put"} across the way at ({SPOT[0]}, {SPOT[1]})', flush=True)
        elif name == 'low':
            ok = spawn('test_low_board', (0.1, 0.6, 0.06), *SPOT, '0.3 0.3 0.3 1')
            print(f'low board {"put" if ok else "NOT put"} across the way at ({SPOT[0]}, {SPOT[1]})', flush=True)
        else:
            ok = spawn('test_stick', (0.03, 0.6, 0.03), *SPOT, '0.55 0.35 0.15 1')
            print(f'stick {"put" if ok else "NOT put"} across the way at ({SPOT[0]}, {SPOT[1]})', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
