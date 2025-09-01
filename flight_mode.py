from enum import Enum


class FlightMode(Enum):
    MANUAL = 0
    SURFACE_CHECK = 1
    LEVEL_FLIGHT = 2
    TARGET_FLIGHT = 3
