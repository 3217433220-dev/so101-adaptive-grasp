"""Replay one seeded workspace target using the paired benchmark setup."""

import argparse
from contextlib import ExitStack
from pathlib import Path
import time

from src.evaluation import sample
from src.grasp_fsm import Task
from src.robot_model import mj
from src.simulation import scene
from .task import AdaptiveTask


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=410000)
    parser.add_argument("--vertical", action="store_true", help="Use the original controller")
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--viewer", action="store_true")
    output.add_argument("--gif", type=Path)
    args = parser.parse_args()
    policy = Task if args.vertical else AdaptiveTask
    robot = scene(*sample(args.seed, "edge"))
    frames = []
    with ExitStack() as stack:
        if args.viewer:
            from mujoco import viewer
            window = stack.enter_context(viewer.launch_passive(robot.m, robot.d))
            window.cam.type = mj.mjtCamera.mjCAMERA_FIXED
            window.cam.fixedcamid = robot.m.camera("overview").id
        if args.gif:
            from PIL import Image, ImageDraw, ImageFont
            renderer = stack.enter_context(mj.Renderer(robot.m, 324, 576))
            font = ImageFont.load_default(size=16)
        start = time.perf_counter()

        def show(r, stage):
            if args.viewer and window.is_running():
                window.sync()
                time.sleep(max(0, start + r.d.time - time.perf_counter()))
            if args.gif and round(r.d.time * 100) % 10 == 0:
                renderer.update_scene(r.d, camera="overview")
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rectangle((0, 0, 576, 32), fill="#102433")
                draw.text((12, 6), f"SO-101    /    {stage.upper()}", fill="white", font=font)
                draw.text((562, 6), f"Seed {args.seed}    {r.d.time:.1f} s",
                          anchor="ra", fill="#9ae1cf", font=font)
                frames.append(frame)

        task = policy(robot, callback=show)
        result = task.run()
        print("Pitch adjustments (degrees):", getattr(task, "adjustments", {}))
        print(result)
        if frames:
            args.gif.parent.mkdir(parents=True, exist_ok=True)
            frames[0].save(args.gif, save_all=True, append_images=frames[1:],
                           duration=100, loop=0)


if __name__ == "__main__":
    main()
