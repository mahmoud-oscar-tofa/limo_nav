#!/usr/bin/env python3
"""Starts the LIMO's depth camera: waits for it on USB, puts it on the robot in TF, runs the driver.

1. Waits until an Orbbec camera (USB vendor 2bc5) is plugged in; checks again every 5 s.
2. TF: base_footprint -> camera_link at CAMERA_POSE ("x y z yaw pitch roll", m and rad), unless the
   robot's own description already has a camera_link (CAMERA_TF=auto; on / off to force it). The
   driver adds camera_link -> camera_depth_optical_frame / camera_color_optical_frame itself.
3. Runs Orbbec's driver (CAMERA_LAUNCH, default dabai.launch.py: the Dabai family; product_id empty,
   so any Orbbec camera it supports) with IR and its point cloud off: limo_nav2 only needs
     /camera/color/image_raw (+ /compressed), /camera/color/camera_info,
     /camera/depth/image_raw, /camera/depth/camera_info.
   CAMERA_ARGS adds launch arguments, e.g. "depth_fps:=15".
Exits with the driver's code, so compose restarts it after a crash or when the camera was unplugged.
"""
import glob
import os
import shlex
import signal
import subprocess
import sys
import time

ORBBEC_VENDOR = '2bc5'
# 15 frames a second, not 30: every frame goes uncompressed from this container to the others, which cost the
# robot's processor as much as SLAM; the detector, depth_obstacles and the page use fewer anyway. CAMERA_ARGS
# comes after these, so color_fps:=30 there still wins.
LAUNCH_ARGS = ['enable_ir:=false', 'enable_point_cloud:=false', 'depth_registration:=false',
               'color_fps:=15', 'depth_fps:=15']


def say(text):
    print(f'[camera] {text}', flush=True)


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


def orbbec_devices():
    """(product id, name) of every Orbbec USB device."""
    return sorted((read(d + '/idProduct'), read(d + '/product'))
                  for d in glob.glob('/sys/bus/usb/devices/*') if read(d + '/idVendor') == ORBBEC_VENDOR)


def wait_for_camera():
    told = 0.0
    while True:
        found = orbbec_devices()
        if found:
            say('Orbbec USB devices: ' + ', '.join(f'2bc5:{pid} {name}'.strip() for pid, name in found))
            return
        if time.time() - told > 60:
            say('no Orbbec camera on USB (lsusb: 2bc5:...): waiting, it starts once one is plugged in')
            told = time.time()
        time.sleep(5)


def has_camera_link(seconds=4.0):
    """Does anything already publish a static transform to camera_link (the robot's URDF)?"""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    children = set()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # keeps main()'s stop handling
    node = rclpy.create_node('camera_tf_check')
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(TFMessage, '/tf_static',
                             lambda m: children.update(t.child_frame_id for t in m.transforms), qos)
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return 'camera_link' in children


def static_tf():
    """The static_transform_publisher command for base_footprint -> camera_link, or None."""
    mode = os.environ.get('CAMERA_TF', 'auto').strip().lower()
    if mode == 'off':
        say('CAMERA_TF=off: camera_link has to come from elsewhere')
        return None
    if mode == 'auto' and has_camera_link():
        say('the robot description already has camera_link: using it')
        return None
    pose = os.environ.get('CAMERA_POSE', '0.170 0 0.190 0 0 0').split()
    if len(pose) != 6:
        sys.exit(f'[camera] CAMERA_POSE needs 6 numbers "x y z yaw pitch roll", got {pose}')
    x, y, z, yaw, pitch, roll = pose
    say(f'TF base_footprint -> camera_link: x={x} y={y} z={z} m, yaw={yaw} pitch={pitch} roll={roll} rad')
    return ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--x', x, '--y', y, '--z', z,
            '--yaw', yaw, '--pitch', pitch, '--roll', roll,
            '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link']


def main():
    stopping = []

    def stop(signum, _frame):
        if not procs:                       # still waiting for the camera: nothing to stop
            raise SystemExit(0)
        stopping.append(signum)
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)

    procs = []
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    wait_for_camera()
    tf = static_tf()
    if tf:
        procs.append(subprocess.Popen(tf))
    launch = os.environ.get('CAMERA_LAUNCH', 'dabai.launch.py')
    cmd = ['ros2', 'launch', 'orbbec_camera', launch] + LAUNCH_ARGS + shlex.split(os.environ.get('CAMERA_ARGS', ''))
    say(' '.join(cmd))
    driver = subprocess.Popen(cmd)
    procs.append(driver)

    code = driver.wait()
    for p in procs:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in procs:
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
    if stopping:
        return 0
    say(f'the driver stopped (code {code}); compose starts it again')
    return code or 1


if __name__ == '__main__':
    sys.exit(main())
