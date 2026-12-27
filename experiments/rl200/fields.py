"""plant.cpp 的零起始轨迹列。物理反馈仅供评分。"""

(
    TIME,
    FORWARD,
    TURN,
    PITCH_EST,
    RATE_EST,
    YAW_EST,
    YAW_RATE_EST,
    ODO,
    SPEED_EST,
    WL,
    WR,
    LEFT,
    RIGHT,
    IQ_L,
    IQ_R,
    DIST_L,
    DIST_R,
    PATH,
    SPEED,
    PITCH,
    YAW_RATE,
    CONTACT,
    ACTIVE,
    BAD,
    TARGET_L,
    TARGET_R,
    ROLL_EST,
    HEADING,
    MISSING_LIFT,
    TILT_EXIT,
    REF,
    YAW_REF,
    VBUS,
) = range(33)
RESPONSE = (SPEED, YAW_RATE)


def response_gain(t, axis):
    x = t[:, FORWARD + axis]
    return x @ t[:, RESPONSE[axis]] / max(0.01, x @ x)
