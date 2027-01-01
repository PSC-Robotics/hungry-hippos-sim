"""
The PROTO of a robot with one of everything a design can have, for robot_check.py here. It follows the same rules as Robot Designer's own files: a motor is called <name>, the sensor on it
<name> sensor, and every sensor but the camera is a DistanceSensor in millimetres. Run it with a file
name to write the PROTO there.
"""
import sys

HEAD = """#VRML_SIM R2025a utf8
# A robot with one of everything Robot Designer has, for the tests, from tests/designed/make_robot.py.
PROTO SimpleRobot [
  field SFVec3f    translation    0 0 0
  field SFRotation rotation       0 0 1 0
  field SFString   name           "robot"
  field SFString   controller     "psc_robot"
  field MFString   controllerArgs [ "0" ]
  field SFColor    flagColor      0.96 0.83 0.24
]
{
  Robot {
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    children [
"""
LEFT, RIGHT, UP, FRONT = (0, 1, 0), (0, -1, 0), (0, 0, 1), (1, 0, 0)
TURN = {LEFT: "-1 0 0 1.570796", RIGHT: "1 0 0 1.570796", UP: "0 0 1 0", FRONT: "0 1 0 1.570796"}


def words(numbers) -> str:
    return " ".join(f"{x:g}" for x in numbers)


def shape(geometry: str, colour: str) -> str:
    return (f"Shape {{ appearance PBRAppearance {{ baseColor {colour} roughness 0.6 metalness 0 }} "
            f"geometry {geometry} }}")


def moving(name, at, axis, geometry, motor, *, slide=False, offset=(0, 0, 0), mass=0.05,
           material="", size=0.03) -> str:
    """A motor, its sensor and what it moves. Its frame has +Z along the shaft."""
    kind, joint, force = (("LinearMotor", "SliderJoint", "maxForce") if slide else
                          ("RotationalMotor", "HingeJoint", "maxTorque"))
    parameters = "JointParameters" if slide else "HingeJointParameters"
    anchor = "minStop -0.001 maxStop 0.151" if slide else f"anchor {words(at)}"
    inertia = mass * size * size / 2
    return f"""      {joint} {{
        jointParameters {parameters} {{ axis {words(axis)} {anchor} }}
        device [
          {kind} {{ name "{name}" {motor.replace("FORCE", force)} }}
          PositionSensor {{ name "{name} sensor" }}
        ]
        endPoint Solid {{
          translation {words(at)}
          rotation {TURN[axis]}
          name "{name} end"
          {f'contactMaterial "{material}"' if material else ""}
          children [ Pose {{ translation {words(offset)} children [ {shape(geometry, "0.8 0.45 0.1")} ] }} ]
          boundingObject Pose {{ translation {words(offset)} children [ {geometry} ] }}
          physics Physics {{
            density -1 mass {mass} centerOfMass [ {words(offset)} ]
            inertiaMatrix [ {inertia:g} {inertia:g} {inertia:g}, 0 0 0 ]
          }}
        }}
      }}
"""


def sensor(name, at, turn, more) -> str:
    return f'      DistanceSensor {{ translation {words(at)} rotation {turn} name "{name}" {more} }}\n'


def robot() -> str:
    wheel = "Cylinder { height 0.026 radius 0.04 }"
    parts = [f"      Pose {{ translation 0 0 0.07 children [ {shape('Box { size 0.3 0.24 0.06 }', '0.2 0.25 0.3')} ] }}\n"]
    dc = "maxVelocity 23 FORCE 1.2"
    parts += [moving("left wheel", (0, 0.14, 0.04), LEFT, wheel, dc, material="rubber", mass=0.06, size=0.04),
              moving("right wheel", (0, -0.14, 0.04), RIGHT, wheel, dc, material="rubber", mass=0.06, size=0.04)]
    # A bar with a weight on it, which a small motor can hold only when it's nearly upright
    parts.append(moving("arm", (0.02, 0.05, 0.25), LEFT, "Box { size 0.02 0.02 0.02 }",
                        "maxVelocity 23 FORCE 0.4", offset=(0.1, 0, 0), mass=0.2))
    parts.append(moving("turntable", (0, 0, 0.12), UP, "Cylinder { height 0.01 radius 0.04 }",
                        "maxVelocity 83 FORCE 0.28 controlPID 60 0 0", mass=0.1))
    parts.append(moving("lift", (-0.1, 0, 0.13), UP, "Box { size 0.03 0.03 0.01 }",
                        "maxVelocity 0.11 FORCE 77 minPosition 0 maxPosition 0.15 controlPID 60 0 0",
                        slide=True, mass=0.1))
    parts.append(moving("DC lift", (-0.13, -0.06, 0.13), UP, "Box { size 0.03 0.03 0.01 }",
                        "maxVelocity 0.12 FORCE 20 minPosition 0 maxPosition 0.1", slide=True, mass=0.5))
    parts.append(moving("tilt servo", (0.05, -0.08, 0.13), UP, "Box { size 0.06 0.01 0.01 }",
                        "maxVelocity 7.7 FORCE 1.08 minPosition -1.572 maxPosition 1.572 controlPID 25 0 0",
                        offset=(0.03, 0, 0), mass=0.03))
    parts.append(moving("pin servo", (0.05, 0.04, 0.13), UP, "Cylinder { height 0.01 radius 0.01 }",
                        "maxVelocity 7.7 FORCE 1.08 minPosition -1.572 maxPosition 1.572 controlPID 25 0 0"))
    parts.append(moving("spinner", (0.1, 0.09, 0.12), UP, "Cylinder { height 0.01 radius 0.02 }",
                        "maxVelocity 7 FORCE 0.95"))
    parts.append(moving("Arduino fan", (0.1, 0, 0.12), UP, "Cylinder { height 0.01 radius 0.02 }",
                        "maxVelocity 23 FORCE 0.7"))
    parts.append(moving("Arduino stepper", (-0.05, 0.09, 0.12), UP, "Cylinder { height 0.01 radius 0.02 }",
                        "maxVelocity 83 FORCE 0.28 controlPID 60 0 0"))
    parts.append(moving("Arduino servo", (-0.05, -0.09, 0.12), UP, "Cylinder { height 0.01 radius 0.02 }",
                        "maxVelocity 11.6 FORCE 0.18 minPosition -1.572 maxPosition 1.572 controlPID 25 0 0"))
    parts.append(moving("28BYJ", (0.1, -0.05, 0.12), UP, "Cylinder { height 0.01 radius 0.01 }",
                        "maxVelocity 2 FORCE 0.024 controlPID 60 0 0"))
    near = "numberOfRays 3 aperture 0.6 lookupTable [ 0 0 0, 0.02 20 0 ]"
    # The lift presses its switch, which looks backwards at it, only at the bottom
    parts += [sensor("lift switch", (-0.082, 0, 0.13), "0 0 1 3.14159", near),
              sensor("bumper", (0.151, 0.05, 0.07), "0 0 1 0", near),
              sensor("ears", (0.152, 0, 0.08), "0 0 1 0",
                     'type "sonar" numberOfRays 5 aperture 0.3 lookupTable [ 0 0 0, 4 4000 0 ]'),
              sensor("side eye", (0.1, 0.122, 0.07), "0 0 1 1.570796", "lookupTable [ 0 0 0, 0.8 800 0 ]"),
              sensor("line eye", (0.13, 0, 0.008), "0 1 0 1.570796",
                     'type "infra-red" lookupTable [ 0 1000 0, 0.008 1000 0, 0.04 0 0 ]')]
    for name, x, y in (("status led", 0.12, 0.1), ("led", 0.12, 0.08)):
        parts.append(f"""      LED {{ translation {x} {y} 0.102 name "{name}" gradual TRUE color []
        children [ Shape {{
          appearance PBRAppearance {{ baseColor 0.9 0.9 0.9 roughness 0.3 metalness 0 emissiveColor 0 0 0 }}
          geometry Cylinder {{ height 0.003 radius 0.004 }}
        }} ] }}\n""")
    parts.append('      Speaker { name "buzzer" }\n')
    for name, x, turn in (("camera", 0.155, "0 0 1 0"), ("second camera", -0.155, "0 0 1 3.14159")):
        parts.append(f'      Camera {{ translation {x} 0 0.2 rotation {turn} name "{name}" fieldOfView 1.1 '
                     "width 640 height 480 near 0.02 }\n")
    parts.append("      Pose { translation -0.12 0.1 0.2 children [ Shape { appearance PBRAppearance "
                 "{ baseColor IS flagColor } geometry Box { size 0.05 0.002 0.05 } } ] }\n")
    casters = [f'      Solid {{ translation {x} 0 0.011 name "caster {x}" contactMaterial "caster"\n'
               f"        children [ {shape('Sphere { radius 0.01 }', '0.7 0.7 0.7')} ] boundingObject Sphere {{ radius 0.01 }}\n"
               "        physics Physics { density -1 mass 0.02 } }\n" for x in (0.1, -0.12)]
    tail = """    ]
    boundingObject Pose { translation 0 0 0.07 children [ Box { size 0.3 0.24 0.06 } ] }
    physics Physics { density -1 mass 2 centerOfMass [ 0 0 0.06 ] }
  }
}
"""
    return HEAD + "".join(parts + casters) + tail


if __name__ == "__main__":
    with open(sys.argv[1], "w", encoding="utf-8") as out:
        out.write(robot())
