from enum import IntEnum


class VelocityChangeReason(IntEnum):
    """The `reason` codes of the driver's velocity_changes topic, named after stretch4_body's
    reasons. Clients store these numbers: add new ones at the end, never renumber."""
    UNKNOWN = 0         # A reason this version doesn't know, from a newer stretch4_body
    LIMIT_BRAKE = 1     # Slowed down to stop before the joint limit
    MAX_SPEED = 2       # More than the joint's maximum speed was asked for
    SELF_COLLISION = 3  # Stopped or refused, to avoid a self collision
    TILT = 4            # Stopped because the robot tilts
    RUNSTOP = 5         # Stopped or refused by the runstop
    WATCHDOG = 6        # Wrist only: no command reached the robot for 1 s
    NOT_HOMED = 7       # Refused because the joint isn't homed
    GUARDED_CONTACT = 8 # Wrist only: stopped or refused after a guarded contact


def get_reason(code: float) -> str:
    """The name of a velocity_changes `reason` code: 1.0 -> 'LIMIT_BRAKE'."""
    try:
        return VelocityChangeReason(code).name
    except ValueError:
        return VelocityChangeReason.UNKNOWN.name
