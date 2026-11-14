"""Configuration for the Elephant Robotics myCobot 280 Pi arm."""

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

from . import MYCOBOT_RL_CONTROLLER_ASSETS_DIR, MYCOBOT_RL_CONTROLLER_URDF_DIR

MYCOBOT_280_PI_URDF_PATH = MYCOBOT_RL_CONTROLLER_URDF_DIR / "mycobot_280_pi" / "mycobot_280_pi.urdf"
"""Source URDF. Re-run scripts/tools/convert_urdf.py (Isaac Lab) after editing it."""

MYCOBOT_280_PI_USD_PATH = (
    MYCOBOT_RL_CONTROLLER_ASSETS_DIR / "mycobot_280_pi" / "mycobot_280_pi.usd" / "mycobot_280_pi" / "mycobot_280_pi.usda"
)
"""USD converted from :data:`MYCOBOT_280_PI_URDF_PATH`; loads without Kit (Newton / viser)."""

MYCOBOT_280_PI_JOINTS = [
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint6output_to_joint6",
]

MYCOBOT_280_PI_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(MYCOBOT_280_PI_USD_PATH),
        # Link masses/inertias come from the (estimated) <inertial> tags in the URDF.
        activate_contact_sensors=False,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=5.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=0,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.03),  # G_base visual is offset -0.03 m in the URDF
        joint_pos={".*": 0.0},
    ),
    actuators={
        "arm": ImplicitActuatorCfg(
            joint_names_expr=MYCOBOT_280_PI_JOINTS,
            # The URDF declares velocity="0" on every joint, so these must be set explicitly.
            effort_limit_sim=5.0,
            velocity_limit_sim=3.0,
            stiffness=40.0,
            damping=2.0,
            armature=0.01,
        ),
    },
)
"""Configuration of the myCobot 280 Pi arm (no end effector) with implicit position actuators."""


MYCOBOT_280_PI_ADAPTIVE_GRIPPER_URDF_PATH = (
    MYCOBOT_RL_CONTROLLER_URDF_DIR / "mycobot_280_pi" / "mycobot_280_pi_adaptive_gripper.urdf"
)
"""Source URDF: the arm plus the adaptive gripper fixed to ``joint6_flange``."""

MYCOBOT_280_PI_ADAPTIVE_GRIPPER_USD_PATH = (
    MYCOBOT_RL_CONTROLLER_ASSETS_DIR
    / "mycobot_280_pi_adaptive_gripper"
    / "mycobot_280_pi_adaptive_gripper.usd"
    / "mycobot_280_pi_adaptive_gripper"
    / "mycobot_280_pi_adaptive_gripper.usda"
)
"""USD converted from :data:`MYCOBOT_280_PI_ADAPTIVE_GRIPPER_URDF_PATH`."""

GRIPPER_DRIVE_JOINT = "gripper_controller"
"""The single actuated gripper joint; negative closes, positive opens.

URDF range is [-0.7, 0.15] rad, but the finger mimic joints are limited to +-0.5 rad, so the
gripper effectively spans [-0.5 (closed), 0.15 (open)].
"""

GRIPPER_MIMIC_JOINTS = [
    "gripper_base_to_gripper_left2",
    "gripper_left3_to_gripper_left1",
    "gripper_base_to_gripper_right3",
    "gripper_base_to_gripper_right2",
    "gripper_right3_to_gripper_right1",
]
"""Linkage joints that follow :data:`GRIPPER_DRIVE_JOINT` through Newton mimic constraints."""

MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG = MYCOBOT_280_PI_CFG.replace(
    spawn=MYCOBOT_280_PI_CFG.spawn.replace(usd_path=str(MYCOBOT_280_PI_ADAPTIVE_GRIPPER_USD_PATH)),
    actuators={
        **MYCOBOT_280_PI_CFG.actuators,
        "gripper": ImplicitActuatorCfg(
            joint_names_expr=[GRIPPER_DRIVE_JOINT],
            effort_limit_sim=1.0,
            velocity_limit_sim=2.0,
            stiffness=2.0,
            damping=0.1,
            armature=0.001,
        ),
        # The mimic constraints move these; zero gains so their drives don't fight the constraint.
        "gripper_mimic": ImplicitActuatorCfg(
            joint_names_expr=GRIPPER_MIMIC_JOINTS,
            effort_limit_sim=1.0,
            velocity_limit_sim=2.0,
            stiffness=0.0,
            damping=0.0,
            armature=0.001,
        ),
    },
)
"""Configuration of the myCobot 280 Pi arm with the Elephant Robotics adaptive gripper (Newton physics)."""
