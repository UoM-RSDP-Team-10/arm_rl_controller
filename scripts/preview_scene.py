"""Preview the myCobot pick-up scene remotely.

Browser viewer over an SSH tunnel (no Kit; laptop: ``ssh -L 8080:localhost:8080 <remote>``,
then open http://localhost:8080)::

    uv run --extra viser python scripts/preview_scene.py --viz viser

Isaac Sim WebRTC Streaming Client (needs UDP reachability, e.g. Cloudflare WARP)::

    # private network / VPN / SSH-tunnelled: connect the client to the remote's IP
    uv run --extra isaacsim python scripts/preview_scene.py --livestream 2

    # public network: advertise the machine's public IP to the client
    PUBLIC_IP=<public-ip> uv run --extra isaacsim python scripts/preview_scene.py --livestream 1

The client needs UDP/TCP 47998 (stream) and TCP 49100 (signalling) reachable on the remote.
Stop with Ctrl+C.
"""

import argparse

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description="Preview the myCobot pick-up scene.")
parser.add_argument("--num_envs", type=int, default=1, help="Number of scene copies to spawn.")
parser.add_argument("--env_spacing", type=float, default=1.0, help="Distance between scene copies [m].")
parser.add_argument(
    "--physics", type=str, default="newton_mjwarp", help="Physics backend (newton_mjwarp, isaacsim_physx, ...)."
)
add_launcher_args(parser)
args_cli = parser.parse_args()

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.scene import InteractiveScene  # noqa: E402

from mycobot_rl_controller.tasks.pick_up.config.mycobot.env_scene_cfg import PickUpSceneCfg  # noqa: E402

sim_cfg = sim_utils.SimulationCfg(dt=1.0 / 120.0)
if args_cli.physics == "newton_mjwarp":
    from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg  # noqa: E402

    # The myCobot DAE collision meshes include flat (planar) pieces, which MuJoCo's contact
    # generation rejects; let Newton's collision pipeline handle contacts instead.
    sim_cfg.physics = NewtonCfg(solver_cfg=MJWarpSolverCfg(use_mujoco_contacts=False))
    # launch_simulation replaces every physics cfg with a default one when "physics" is set,
    # which would drop the solver settings above.
    args_cli.physics = None
scene_cfg = PickUpSceneCfg(num_envs=args_cli.num_envs, env_spacing=args_cli.env_spacing)

with launch_simulation(sim_cfg, args_cli):
    sim = sim_utils.SimulationContext(sim_cfg)
    sim.set_camera_view(eye=(0.6, 0.6, 0.5), target=(0.0, 0.0, 0.2))
    scene = InteractiveScene(scene_cfg)
    sim.reset()

    robot = scene["robot"]
    print(f"[preview] joints: {robot.joint_names}")
    print(f"[preview] bodies: {robot.body_names}")
    print("[preview] running - open the viewer (viser: http://localhost:8080), Ctrl+C to quit")

    dt = sim.get_physics_dt()
    # hold the default joint pose so the arm doesn't just collapse under gravity
    hold_pose = robot.data.default_joint_pos.torch.clone()
    while sim.is_playing():
        robot.set_joint_position_target_index(target=hold_pose)
        scene.write_data_to_sim()
        sim.step()
        scene.update(dt)
