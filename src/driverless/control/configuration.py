import numpy as np

from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.enums import RouteType
from PythonRobotics.PathTracking.model_predictive_speed_and_steer_control.mpc_config import *

route_type = RouteType.SwitchBack

mpc_config = MpcConfig(
    algorithm=AlgorithmConfig(
        NX=4,
        NU=2,
        T=5,
        R=np.diag([0.01, 0.01]),
        Rd=np.diag([0.01, 1.0]),
        Q=np.diag([1.0, 1.0, 0.5, 0.5]),
        Qf=np.diag([1.0, 1.0, 0.5, 0.5]),
        GOAL_DIS=1.5,
        STOP_SPEED=0.5 / 3.6,
        MAX_TIME=500.0,
        MAX_ITER=3,
        DU_TH=0.1,
        TARGET_SPEED=10.0 / 3.6,
        N_IND_SEARCH=10,
        DT=0.2,
    ),
    vehicle=VehicleConfig(
        LENGTH=4.5,
        WIDTH=2.0,
        BACKTOWHEEL=1.0,
        WHEEL_LEN=0.3,
        WHEEL_WIDTH=0.2,
        TREAD=0.7,
        WB=2.5,
        MAX_STEER=np.deg2rad(45.0),
        MAX_DSTEER=np.deg2rad(30.0),
        MAX_SPEED=55.0 / 3.6,
        MIN_SPEED=-20.0 / 3.6,
        MAX_ACCEL=1.0,
    ),
    simulation=SimulationConfig(
        SHOW_ANIMATION=True,
        SHOW_ERR_STATS=True,
        DETECTION_DISTANCE=20.0,
        COURSE_TICK=2.0,
    ),
)
