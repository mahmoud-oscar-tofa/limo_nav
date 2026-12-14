"""Accelerated, idealized search in a synthetic hallway. No device or ROS interfaces."""
import base64
import math
import time
from types import SimpleNamespace as NS

import cv2
import numpy as np

from search_course import FreeSpace, distance, start_search, target_from_instruction, wrap


def corridor():
    cells = np.zeros((120, 120), np.int8)
    cells[:, :49] = cells[:49, :] = cells[70:, :77] = 100
    origin = NS(position=NS(x=-3., y=-3.), orientation=NS(x=0., y=0., z=0., w=1.))
    return NS(header=NS(frame_id='map'), data=cells.ravel(),
              info=NS(resolution=.05, width=120, height=120, origin=origin))


def request(text):
    if not isinstance(text, str):
        raise ValueError('Enter an instruction')
    target = target_from_instruction(text)
    if len(target) > 40:
        raise ValueError('Use a shorter target name')
    return target


class Simulator:
    def __init__(self, target, render=None):
        self.map = corridor()
        self.space = FreeSpace(self.map)
        self.target = target
        self.point = {'black box': (1.25, 1.35), 'blue bottle': (1.8, 0.)}.get(target)
        self.current = (0., 0., 0.)
        self.travel = 0.
        self.deadline = time.monotonic()+180
        self.events = []
        self.path = [self.current]
        self.render = render
        self.phase = 'ready'
        self.outcome = None

    def pose(self):
        return self.current

    def state(self, phase, **details):
        self.phase = phase
        self.outcome = details.get('outcome', self.outcome)
        self.events.append(dict(event=phase, **details))
        if self.render:
            self.render(self, 1.6 if phase == 'target_reached' else .25)

    def stationary_tick(self):
        time.sleep(.025)

    def spin(self, angle):
        self.interpolate((*self.current[:2], wrap(self.current[2]+angle)))

    def navigate(self, goal, watch_target):
        self.interpolate(goal, watch_target)

    def interpolate(self, goal, watch_target=False):
        start = self.current
        angle = wrap(goal[2]-start[2])
        length = distance(goal, start)
        n = max(1, math.ceil(max(length/.07, abs(angle)/.17)))
        for i in range(1, n+1):
            t = i/n
            self.current = (start[0]+t*(goal[0]-start[0]), start[1]+t*(goal[1]-start[1]),
                            wrap(start[2]+t*angle))
            self.travel += length/n
            self.path.append(self.current)
            if watch_target and not self.visible():
                raise RuntimeError('simulated target lost')
            if self.render:
                self.render(self, .10)

    def visible(self):
        if self.point is None:
            return False
        x, y, yaw = self.current
        dx, dy = self.point[0]-x, self.point[1]-y
        if abs(wrap(math.atan2(dy, dx)-yaw)) > math.radians(31):
            return False
        for t in np.linspace(0, 1, 150):
            col, row = self.space.index((x+t*dx, y+t*dy))
            if self.space.cells[row, col]:
                return False
        return True

    def observe(self):
        return [[self.point], [self.point]] if self.visible() else [[], []]


def encode(image):
    return base64.b64encode(cv2.imencode('.jpg', image)[1]).decode()


def diagram(robot):
    # Overhead teaching diagram, including the hidden ground truth for the viewer only.
    canvas = np.full((480, 640, 3), (246, 241, 238), np.uint8)
    def xy(p):
        return (round(127+122*p[0]), round(371-122*p[1]))
    for j in range(0, 640, 61):
        cv2.line(canvas, (j, 0), (j, 480), (236, 228, 223))
    for j in range(0, 480, 61):
        cv2.line(canvas, (0, j), (640, j), (236, 228, 223))
    navy, blue, teal = (80, 52, 33), (213, 90, 20), (105, 121, 0)
    def label(text, pos, color=navy):
        cv2.putText(canvas, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .52, color, 1, cv2.LINE_AA)
    x, y, yaw = robot.current
    rays = [xy(robot.current)]
    for a in np.linspace(yaw-.54, yaw+.54, 45):
        for d in np.arange(0., 2.4, .04):
            p = (x+d*math.cos(a), y+d*math.sin(a))
            u, v = robot.space.index(p)
            if not (0 <= u < 120 and 0 <= v < 120) or robot.space.cells[v, u]:
                break
        rays.append(xy(p))
    cv2.fillPoly(canvas, [np.int32(rays)], (250, 220, 187))
    cv2.rectangle(canvas, (0, 0), xy((.85, .5)), (209, 195, 183), -1)
    cv2.rectangle(canvas, xy((-.55, -.55)), (640, 480), (209, 195, 183), -1)
    cv2.rectangle(canvas, (0, 0), xy((-.55, -.55)), (209, 195, 183), -1)
    cv2.rectangle(canvas, xy((3., 3.)), (640, 480), (209, 195, 183), -1)
    label('WALL', (94, 210))
    label('SIMULATION', (505, 32))
    label('HOME', (104, 407))
    cv2.circle(canvas, xy((0, 0)), 15, teal, 2)
    cv2.polylines(canvas, [np.int32([xy(p) for p in robot.path])], False, teal, 3)
    if robot.point:
        u, v = xy(robot.point)
        cv2.rectangle(canvas, (u-12,v-12), (u+12,v+12), (18, 19, 21) if robot.target=='black box' else blue, -1)
        label(robot.target, (u+17,v-5))
        label('in view' if robot.visible() else 'out of view', (u+17,v+15), teal)
    cv2.circle(canvas, xy(robot.current), 11, blue, -1)
    cv2.arrowedLine(canvas, xy(robot.current), xy((x+.23*math.cos(yaw), y+.23*math.sin(yaw))), blue, 4)
    label(robot.phase.replace('_',' ').upper(), (78, 464))
    return encode(canvas)


class Restart(Exception):
    pass


def playback(board):
    board.worker = 'Simulation'
    sim = Simulator(request(board.target))
    board.push('simulation', dict(jpg=diagram(sim), phase='ready', distance=0., outcome=None,
                                  visible=False, gap=None, steps=[]))
    generation = 1
    while not board.closed.wait(.1):
        with board.lock:
            if generation == board.generation:
                continue
            generation, text = board.generation, board.target
            board.channels.clear()
        def render(sim, delay):
            with board.lock:
                if board.closed.is_set() or generation != board.generation:
                    raise Restart
                x, y, yaw = sim.pose()
                board.push('simulation', dict(jpg=diagram(sim), phase=sim.phase, distance=sim.travel,
                                              outcome=sim.outcome, visible=sim.visible(),
                                              gap=distance(sim.point,sim.pose()) if sim.visible() else None,
                                              steps=sim.events[-24:]))
                board.push('odom', dict(x=x, y=y, yaw=yaw, frame='simulation'))
            board.closed.wait(delay)
        try:
            start_search(Simulator(request(text), render), text)
        except Restart:
            continue
