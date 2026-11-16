import isaaclab.sim as sim_utils

from isaaclab.utils import configclass
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.scene import InteractiveSceneCfg

from mycobot_rl_controller.assets.mycobot import MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG

TABLE_SIZE = 0.20
PEDESTAL_FROM_TABLE = 0.30
"""Edge length of the cube table (m)."""


@configclass
class PickUpSceneCfg(InteractiveSceneCfg):
    """Configuration for the myCobot pick-up scene."""

    # ground plane
    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(size=(100.0, 100.0)),
    )
    pedestal = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Table",
        spawn=sim_utils.CuboidCfg(
            size=(.2, .2, .2),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.0, 0.32, 0.2)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, TABLE_SIZE / 2)),
    )

    # table: a static collider (collision but no rigid body), so it stays fixed to the floor
    table = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Table",
        spawn=sim_utils.CuboidCfg(
            size=(TABLE_SIZE, TABLE_SIZE, TABLE_SIZE),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.45, 0.32, 0.2)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, TABLE_SIZE / 2)),
    )

    # robot, mounted in the middle of the tabletop; its root_joint fixes the base in place
    robot: ArticulationCfg = MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Robot",
        init_state=MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG.init_state.replace(
            pos=(0.0, 0.0, TABLE_SIZE + MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG.init_state.pos[2]),
        ),
    )

    # lights
    dome_light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.9, 0.9, 0.9), intensity=500.0),
    )
