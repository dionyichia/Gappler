"""What to do after the robot has parked and looked at the object with the wrist camera (T12.3). No ROS."""
from enum import Enum
import math

MAX_LOOKS = 3  # the first look and at most two extra ones, from the T12.3 task row. ASSUMED until real looks are counted


class Next(Enum):
    READY = "ready"            # hand over to grasping
    LOOK_AGAIN = "look again"
    NEXT_SPOT = "next spot"


def decide(spare_reach_m, table_found, looks_done):
    """spare_reach_m: how far the object is inside the arm's reach, in metres. Below 0 is out of reach, None is not seen.
    table_found: the table's height and edge were both measured. looks_done: 1 after the first look."""
    # Missing information comes first: without the table the arm could hit it, even when the object is in reach.
    # nan is a failed depth reading. "nan < 0" is False, so without this check it would pass as READY.
    seen = spare_reach_m is not None and not math.isnan(spare_reach_m)
    if not seen or not table_found:
        return Next.LOOK_AGAIN if looks_done < MAX_LOOKS else Next.NEXT_SPOT
    return Next.READY if spare_reach_m >= 0 else Next.NEXT_SPOT
