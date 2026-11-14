import isaaclab.sim as sim_utils

from isaaclab.utils import configclass
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.scene import InteractiveSceneCfg

from mycobot_rl_controller.assets.mycobot import MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG

@configclass
class PickUpSceneCfg(InteractiveSceneCfg):
    """Configuration for the myCobot pick-up scene."""

    # ground plane
    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(size=(100.0, 100.0)),
    )

    # robot
    robot: ArticulationCfg = MYCOBOT_280_PI_ADAPTIVE_GRIPPER_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    # lights
    dome_light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.9, 0.9, 0.9), intensity=500.0),
    )
