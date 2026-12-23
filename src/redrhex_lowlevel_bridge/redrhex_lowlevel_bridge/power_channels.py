"""R-Slip current ADC wiring measured on 2026-12-14. Do not reorder raw telemetry."""

LEG_CURRENT_CHANNEL_BY_NAME = {"L1": 2, "L2": 4, "L3": 7, "R1": 3, "R2": 5, "R3": 6}
LEG_CURRENT_CHANNELS = tuple(LEG_CURRENT_CHANNEL_BY_NAME.values())
PENDING_VISUAL = ("L1", "L3")
# V7 remains the voltage reference. I7 belongs to L3. I1 is unassigned.
BUS_CURRENT_STATUS = "unverified"


def current_label(index: int) -> str:
    for leg, channel in LEG_CURRENT_CHANNEL_BY_NAME.items():
        if channel == index:
            return leg + (" (visual pending)" if leg in PENDING_VISUAL else "")
    return "unverified"
