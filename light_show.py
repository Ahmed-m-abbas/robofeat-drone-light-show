"""Drones draw a word, or our logo, with light. Metres, seconds, radians."""
import sys
from colorsys import hsv_to_rgb
from math import atan2, cos, dist

from controller import Supervisor

# ---------- 1. numbers to change ----------
WORD = "ROBOFEAT"     # your name, or "LOGO"
SPEED = 0.7           # how fast they draw
HOLD = 28             # how hard a drone pulls back to its path
CALM = 9              # how hard it stops swinging
BRAKE = True          # slow down at corners
TOGETHER = True       # all drones climb at the same time
WIND = 0.02           # push from the side, in newtons (a drone weighs 0.26)

robot = Supervisor()
dt = int(robot.getBasicTimeStep())
STEP = dt / 1000


# ---------- 2. letters: across 0-4, up 0-6 ----------
FONT = dict(A="00 04 26 44 40 42 02", B="00 06 36 45 44 33 03 33 42 41 30 00",
            C="45 36 16 05 01 10 30 41", D="00 06 26 44 42 20 00", E="40 00 03 33 03 06 46",
            F="00 03 33 03 06 46", G="45 36 16 05 01 10 30 41 43 23", H="00 06 03 43 46 40",
            I="20 26", J="01 10 30 41 46", K="00 06 02 46 13 40", L="06 00 40",
            M="00 06 23 46 40", N="00 06 40 46", O="03 05 16 36 45 41 30 10 01 03",
            P="00 06 36 45 44 33 03", Q="30 10 01 05 16 36 45 41 30 22 40",
            R="00 06 36 45 44 33 03 23 40", S="01 10 30 41 42 33 13 04 05 16 36 45",
            T="20 26 06 46", U="06 01 10 30 41 46", V="06 20 46", W="06 10 23 30 46",
            X="00 46 23 06 40", Y="20 23 06 23 46", Z="06 46 00 40")


def word_lines(word):
    """One drone, one letter, one line."""
    left = -0.95 * len(word) / 2 + 0.17
    return [[(left + 0.95 * k + 0.15 * int(p[0]), 0.7 + 0.15 * int(p[1])) for p in FONT[c].split()]
            for k, c in enumerate(word) if c in FONT]


def logo_lines():
    """Ten drones. We draw the left side. The right side is its mirror."""
    def mirror(line):
        return [(-x, y) for x, y in line]
    top_left = [(-5, 4), (-5, 6), (-4.4, 7.4), (-3, 8), (0, 8)]
    top_right = mirror(top_left)[::-1]
    bottom_right, bottom_left = ([(-x, 8 - y) for x, y in line] for line in (top_left, top_right))
    ear = [(-5.8, 2.7), (-6.4, 2.7), (-6.4, 5.3), (-5.8, 5.3)]
    eye = [(-1.4, 2), (-3.5, 4), (-1.4, 6)]
    stick = [(0, 8.3), (0, 9.4)]
    ball = [(0, 10.9), (-.5, 10.7), (-.7, 10.2), (-.5, 9.7), (0, 9.5),
            (.5, 9.7), (.7, 10.2), (.5, 10.7), (0, 10.9)]
    lines = [ear, top_left, eye, bottom_left, stick,
             ball, top_right, mirror(eye), bottom_right, mirror(ear)]
    return [[(0.25 * x, 0.6 + 0.25 * y) for x, y in line] for line in lines]


LINES = logo_lines() if WORD == "LOGO" else word_lines(WORD.upper())
COUNT = len(LINES)


# ---------- 3. from a line to a flight plan ----------
def cut(line):
    """Cut the line at its sharp corners. The drone brakes there."""
    parts = [[line[0]]]
    for i, p in enumerate(line[1:], 1):
        parts[-1].append(p)
        if BRAKE and i + 1 < len(line):
            before, after = line[i - 1], line[i + 1]
            same = (p[0] - before[0]) * (after[0] - p[0]) + (p[1] - before[1]) * (after[1] - p[1])
            if same < 0.6 * dist(p, before) * dist(p, after):
                parts.append([p])
    return parts


def plan(line, seconds=0):
    """One point for every step: start slowly, end slowly."""
    pieces = [dist(a, b) for a, b in zip(line, line[1:])]
    steps = int(max(0.35, seconds, 1.5 * sum(pieces) / SPEED) / STEP)
    points = []
    for n in range(steps):
        way = sum(pieces) * (n / steps) ** 2 * (3 - 2 * n / steps)
        for a, b, size in zip(line, line[1:], pieces):
            if way <= size:
                break
            way -= size
        points.append([p + (q - p) * way / size for p, q in zip(a, b)])
    return points


def flight(k):
    """Wait, take off, draw, stay. Returns the plan and the steps with light."""
    line = LINES[k]
    behind = -0.35 if WORD == "LOGO" and k == 4 else 0       # the stick is behind the head
    home = (0, 0.45 * (k - (COUNT - 1) / 2), 0.015)
    slowest = 1.5 * max(dist((0, 0), one[0]) for one in LINES) / SPEED + 1
    start = [home] * int(1 / STEP) + plan([home, (behind, *line[0])], slowest if TOGETHER else 0)
    start += [start[-1]] * int(0.5 / STEP)
    drawing = [(behind, *p) for part in cut(line) for p in plan(part)]
    return start + drawing + [(behind, *line[-1])] * 3, len(start), len(start) + len(drawing)


# ---------- 4. the brain of one drone ----------
def fly(k):
    gps, imu, gyro = (robot.getDevice(name) for name in ("gps", "inertial unit", "gyro"))
    motors = [robot.getDevice(f"m{i}") for i in range(1, 5)]
    for sensor in (gps, imu, gyro):
        sensor.enable(dt)
    for motor in motors:
        motor.setPosition(float("inf"))
        motor.setVelocity(0)
    path = flight(k)[0]
    extra = 0
    step = 0
    while robot.step(dt) != -1:
        step += 1
        if step < 1 / STEP:
            continue
        a, b, c = (path[min(step + i, len(path) - 1)] for i in (-1, 0, 1))
        place, speed = gps.getValues(), gps.getSpeedVector()
        push = []
        for i in range(3):                                   # where should I be, and how fast?
            pull = HOLD * (b[i] - place[i])
            calm = CALM * ((c[i] - b[i]) / STEP - speed[i])
            push.append(pull + calm + (c[i] - 2 * b[i] + a[i]) / STEP ** 2)
        extra += 3 * (b[2] - place[2]) * STEP
        roll, pitch, yaw = imu.getRollPitchYaw()
        lift = 0.027 * (9.81 + push[2] + extra) / max(0.6, cos(roll) * cos(pitch))
        want = [max(-0.5, min(0.5, v / 9.81)) for v in (-push[1], push[0])]
        spin = gyro.getValues()                              # to go left, lean left
        lean = [0.0162 * (w - now) - 0.00106 * s for w, now, s in zip(want, (roll, pitch), spin)]
        twist = -0.0008 * yaw - 0.00027 * spin[2]
        for motor, front, left, way in zip(motors, (1, -1, -1, 1), (-1, -1, 1, 1), (1, -1, 1, -1)):
            force = lift / 4 + (left * lean[0] - front * lean[1]) / 0.124 - way * twist / 0.1
            motor.setVelocity(way * min(2040, (max(0, force) / 2.88e-8) ** 0.5))


# ---------- 5. the show: night, drones and light ----------
def add(where, text):
    where.importMFNodeFromString(-1, text)


def build():
    world = robot.getRoot().getField("children")
    middle, wide = (1.95, 5.6) if WORD == "LOGO" else (1.15, max(2.2, 0.95 * COUNT))
    world.getMFNode(2).getField("skyColor").setMFColor(0, [0.01, 0.015, 0.05])     # night
    camera = world.getMFNode(1)
    camera.getField("position").setSFVec3f([1.4 * wide, 0, middle])
    camera.getField("orientation").setSFRotation([0, 0, 1, 3.1416])
    add(world, "DirectionalLight { direction -0.9 0.35 -0.45 intensity 2.2 castShadows TRUE }")
    add(world, """Solid { translation 0 0 -0.05 boundingObject Box { size 40 40 0.1 } children [
        Shape { appearance PBRAppearance { baseColor 0.05 0.07 0.14 roughness 0.4 metalness 0 }
                geometry Box { size 40 40 0.1 } } ] }""")
    for k in range(COUNT):
        add(world, f"""DEF D{k} OpenCrazyflie {{ translation 0 {0.45 * (k - (COUNT - 1) / 2)} 0.015
            name "drone {k}" controller "light_show" controllerArgs [ "{k}" ] }}""")
    add(world, "DEF LIGHT Group { }")
    drones = [robot.getFromDef(f"D{k}") for k in range(COUNT)]
    return drones, robot.getFromDef("LIGHT").getField("children")


def glow(light, a, b, colour):
    """A short bright stick from a to b."""
    middle = "{:.3f} {:.3f} {:.3f}".format(*[(p + q) / 2 for p, q in zip(a, b)])
    turn = -atan2(b[1] - a[1], b[2] - a[2])
    add(light, f"""Pose {{ translation {middle} rotation 1 0 0 {turn} children [ Shape {{
        appearance PBRAppearance {{ baseColor 0 0 0 emissiveColor {colour} emissiveIntensity 5
                                   roughness 1 metalness 0 }}
        geometry Capsule {{ radius 0.012 height {dist(a, b)} subdivision 8 }} castShadows FALSE }} ] }}""")


def show():
    drones, light = build()
    plans = [flight(k) for k in range(COUNT)]
    colours = ["{:.2f} {:.2f} {:.2f}".format(*hsv_to_rgb(k / COUNT, 0.9, 1)) for k in range(COUNT)]
    if WORD == "LOGO":
        colours = ["1 0.7 0.04"] * COUNT
    last, off, near, start = [None] * COUNT, 0, 9, robot.getTime()
    end = max(stop for _, _, stop in plans) + int(1 / STEP)
    for step in range(1, end):
        for drone in drones:
            drone.addForce([0, WIND, 0], False)
        robot.step(dt)
        places = [drone.getPosition() for drone in drones]
        for k, (path, on, stop) in enumerate(plans):
            if on <= step <= stop:
                away = dist(places[k], path[min(step, len(path) - 1)])
                off = max(off, away)
                last[k] = last[k] or places[k]
                if dist(last[k], places[k]) > 0.03:
                    if away < 1.5:
                        glow(light, last[k], places[k], colours[k])
                    last[k] = places[k]
            if step > 1.5 / STEP:
                near = min([near] + [dist(places[k], other) for other in places[:k]])
    lost = sum(dist(p, path[-1]) > 0.3 for p, (path, _, _) in zip(places, plans))
    seconds = robot.getTime() - start
    print(f"{WORD}: {seconds:.0f} seconds, up to {100 * off:.0f} cm off the line, {lost} lost")
    if COUNT > 1:
        print(f"closest drones: {100 * near:.0f} cm")


if len(sys.argv) > 1:
    fly(int(sys.argv[1]))
else:
    show()
