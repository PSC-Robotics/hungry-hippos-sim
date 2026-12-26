"""
Checks that mecanum and omni wheels drive as real ones do, with the arena's own friction. As a
script it writes a world of test robots; Webots runs it again as their controller, which powers
the wheels in the usual patterns and measures where the robot goes.
"""
import math
import re
import sys
from pathlib import Path

RADIUS, HUB, POWER = 0.04, 0.14, 10  # metres, metres and radians a second
SPEED = POWER * RADIUS
MECANUM = {"fl": (0.12, 0.15), "fr": (0.12, -0.15), "bl": (-0.12, 0.15), "br": (-0.12, -0.15)}
KIWI = {"back": math.pi, "left": math.pi / 3, "right": -math.pi / 3}


def wheel(name, x, y, along, material) -> str:
    """A wheel whose shaft (its own +Z) points along (x, y)."""
    sx, sy = along
    return f"""HingeJoint {{ jointParameters HingeJointParameters {{ axis {sx} {sy} 0 anchor {x} {y} {RADIUS} }}
  device [ RotationalMotor {{ name "{name}" maxVelocity 30 maxTorque 1.2 }} ]
  endPoint Solid {{ translation {x} {y} {RADIUS} rotation {-sy} {sx} 0 1.570796 name "{name} wheel" contactMaterial "{material}"
    boundingObject Cylinder {{ height 0.037 radius {RADIUS} }}
    physics Physics {{ density -1 mass 0.11 centerOfMass [ 0 0 0 ] inertiaMatrix [ 6e-05 6e-05 9e-05, 0 0 0 ] }} }} }}
"""


def robot(name, x, y, heading, wheels, *args) -> str:
    return f"""Robot {{ translation {x} {y} 0.0005 rotation 0 0 1 {heading} name "{name}" supervisor TRUE controller "wheels"
  controllerArgs [ {" ".join(f'"{a}"' for a in args)} ] children [ {"".join(wheels)} ]
  boundingObject Pose {{ translation 0 0 0.07 children [ Box {{ size 0.3 0.24 0.06 }} ] }}
  physics Physics {{ density -1 mass 3 centerOfMass [ 0.01 0.005 0.06 ] }} }}
"""


def world(arena: str) -> str:
    contacts = re.search(r"  contactProperties \[.*?\n  \]\n", arena, re.S)
    assert contacts, "The arena has no contactProperties"
    text = f"#VRML_SIM R2025a utf8\nWorldInfo {{ basicTimeStep 16\n{contacts[0]}}}\nViewpoint {{ position 0 -5 5 }}\n"
    for i, (heading, side) in enumerate(((0, 1), (0.7, 1), (2.5, -1), (-2, -1))):
        # side -1: every shaft points in, towards the middle of the robot, instead of out
        mecanum = [wheel(n, px, py, (0, side * math.copysign(1, py)),
                         "mecanum left" if n in ("fl", "br") else "mecanum right") for n, (px, py) in MECANUM.items()]
        omni = [wheel(n, HUB * math.cos(a), HUB * math.sin(a), (math.cos(a), math.sin(a)), "omni")
                for n, a in KIWI.items()]
        text += robot(f"mecanum {i}", i * 4 - 6, -4, heading, mecanum, "mecanum", side)
        text += robot(f"kiwi {i}", i * 4 - 6, 4, heading, omni, "kiwi", 1)
    return text + 'Solid { name "floor" boundingObject Plane { size 40 40 } }\n'


def control() -> None:
    from controller import Supervisor

    kind, side = sys.argv[1], int(sys.argv[2])
    me = Supervisor()
    step, node = int(me.getBasicTimeStep()), me.getSelf()
    motors = {name: me.getDevice(name) for name in (MECANUM if kind == "mecanum" else KIWI)}
    for motor in motors.values():
        motor.setPosition(math.inf)
        motor.setVelocity(0)

    def place():
        x, y, _ = node.getPosition()
        turn = node.getOrientation()
        return x, y, math.atan2(turn[3], turn[0])

    def go(speeds, seconds):
        for name, speed in speeds.items():
            motors[name].setVelocity(speed)
        turned, last = 0.0, place()[2]
        for _ in range(round(seconds * 1000 / step)):
            me.step(step)
            now = place()[2]
            turned += math.remainder(now - last, math.tau)
            last = now
        return turned

    passed = True
    if kind == "mecanum":  # the pattern on every mecanum robot: front left, front right, back left, back right
        arm = sum(MECANUM["fl"])
        tests = {name: (dict(zip(MECANUM, powers)), wanted) for name, powers, wanted in (
            ("forwards", (1, 1, 1, 1), (SPEED, 0, 0)), ("right", (1, -1, -1, 1), (0, -SPEED, 0)),
            ("left", (-1, 1, 1, -1), (0, SPEED, 0)), ("spin", (-1, 1, -1, 1), (0, 0, SPEED / arm)))}
        # Turning a shaft that points left the positive way drives forwards, and one that points right backwards
        tests = {name: ({n: POWER * p * side * math.copysign(1, MECANUM[n][1]) for n, p in powers.items()}, wanted)
                 for name, (powers, wanted) in tests.items()}
    else:
        tests = {name: ({n: (vx * math.sin(a) - vy * math.cos(a) - spin * HUB) / RADIUS for n, a in KIWI.items()},
                        (vx, vy, spin))
                 for name, (vx, vy, spin) in {"forwards": (0.4, 0, 0), "left": (0, 0.4, 0), "spin": (0, 0, 2)}.items()}
    for name, (speeds, wanted) in tests.items():
        go(speeds, 0.5)
        x, y, heading = place()
        turned = go(speeds, 2) / 2
        dx, dy = (place()[0] - x) / 2, (place()[1] - y) / 2
        ahead = dx * math.cos(heading) + dy * math.sin(heading)
        left = dy * math.cos(heading) - dx * math.sin(heading)
        go(dict.fromkeys(motors, 0), 0.4)
        good = all(abs(got - want) < within for got, want, within in zip((ahead, left, turned), wanted, (0.05, 0.05, 0.3)))
        passed = passed and good
        print(f"{me.getName()} {name}: ahead {ahead:+.3f} left {left:+.3f} m/s, turning {turned:+.3f} rad/s "
              f"(wanted {wanted[0]:+.3f} {wanted[1]:+.3f} {wanted[2]:+.3f}){'' if good else ' WRONG'}", flush=True)
    print("WHEELS PASSED" if passed else "ERROR: wheels with rollers drive the wrong way", flush=True)
    if me.getName() == "mecanum 0":
        go({}, 3)
        print("Your code has finished", flush=True)
    while me.step(step) != -1:
        pass


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] in ("mecanum", "kiwi"):
        control()
    else:
        source, target = map(Path, sys.argv[1:])
        target.write_text(world(source.read_text(encoding="utf-8")), encoding="utf-8")
