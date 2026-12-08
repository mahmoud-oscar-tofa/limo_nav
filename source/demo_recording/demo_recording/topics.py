"""The demonstration format (project.md, "Demonstration format") and the T11 quality limits."""

TOPICS = [
    '/camera/color/image_raw/compressed',
    '/odom',
    '/tf',
    '/tf_static',
    '/cmd_vel',
    '/detections',
    '/vln/instruction',
]
MIN_RATE = {'/camera/color/image_raw/compressed': 10.0, '/odom': 20.0}
# Streams that must never stop for longer than MAX_GAP. /cmd_vel, /tf_static and vln/instruction
# are left out: they are silent by design while the operator stands still / once published.
GAP_TOPICS = ['/camera/color/image_raw/compressed', '/odom', '/tf', '/detections']
MAX_GAP = 0.5
INDEX_COLUMNS = ['traj_id', 'instruction', 'target_class', 'start_x', 'start_y', 'start_yaw', 'success', 'bag_path']
DEMO_CLASSES = ['bottle', 'cup', 'backpack', 'laptop', 'chair']
INSTRUCTION = 'Go to the {} in front and stop.'


def problems(stamps):
    """List of reasons a bag fails, from {topic: sorted receive times in s}. Empty = passes."""
    out = []
    for topic in TOPICS:
        if not stamps.get(topic):
            out.append(f'{topic}: missing')
    for topic, minimum in MIN_RATE.items():
        t = stamps.get(topic) or []
        if len(t) >= 2:
            rate = (len(t) - 1) / max(t[-1] - t[0], 1e-9)
            if rate < minimum:
                out.append(f'{topic}: {rate:.1f} Hz < {minimum:.0f} Hz')
    for topic in GAP_TOPICS:
        t = stamps.get(topic) or []
        gaps = [(b - a, a) for a, b in zip(t, t[1:])]
        if gaps:
            gap, at = max(gaps)
            if gap > MAX_GAP:
                out.append(f'{topic}: gap of {gap:.2f} s at {at - t[0]:.1f} s')
    return out
