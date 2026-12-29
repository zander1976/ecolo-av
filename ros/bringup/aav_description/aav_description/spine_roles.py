"""
What spine_bridge (aav_spine, Rust) does on the CAN bus. No ROS imports.

Its `role`: `spine` drives the car over CAN; `sensors` only reads the wheel nodes, and
sends nothing. car.launch.py picks it from `actuators:=`, the car's wiring
(docs/can-plan.md): `uart`, today's, where the ESP32 is driven through the Motor Pi's
UART and the Orin's CAN bus has only sensors on it; `can`, the KEFC plan's CAN spine.
"""

# spine_bridge's role parameter; the first is the node's own default.
ROLES = ('spine', 'sensors')
# car.launch.py's actuators:=, and the role it gives the CAN bus's spine_bridge.
ACTUATORS = {'uart': 'sensors', 'can': 'spine'}
DEFAULT_ACTUATORS = 'uart'   # the car as it is wired today (Ben, 23 Oct)


def check_role(role: str) -> str:
    """Return role:= if it is spine or sensors; else raise ValueError."""
    if role not in ROLES:
        raise ValueError(f'role:={role}: use one of {list(ROLES)}')
    return role


def role_for(actuators: str) -> str:
    """Return the CAN bridge's role for actuators:=uart|can: sensors, or spine."""
    try:
        return ACTUATORS[actuators.strip().lower()]
    except KeyError:
        raise ValueError(f'actuators:={actuators}: use one of {sorted(ACTUATORS)}') from None
