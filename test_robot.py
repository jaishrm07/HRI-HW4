import argparse
import os
import time

import numpy as np
import pybullet as p
import pybullet_data

from robot import Panda


CONTROL_DT = 1.0 / 240.0


def get_cube_state(cubes, cube_number):
    values = p.getBasePositionAndOrientation(cubes[cube_number])
    state = {}
    state["position"] = values[0]
    state["quaternion"] = values[1]
    state["euler"] = p.getEulerFromQuaternion(state["quaternion"])
    return state


def reset_cubes(cubes):
    for cube in cubes:
        cube_init_position = np.random.uniform([-0.15, -0.3, 0.025], [0.15, 0.3, 0.025], (3,))
        cube_init_angle = np.random.uniform([0, 0, 0], [0, 0, np.pi / 2], (3,))
        p.resetBasePositionAndOrientation(
            cube, cube_init_position, p.getQuaternionFromEuler(cube_init_angle)
        )


def settle_world(steps):
    for _ in range(steps):
        p.stepSimulation()


def choose_target(cubes, robot, policy):
    if policy == "random":
        return int(np.random.randint(0, len(cubes)))

    base = np.array([-0.7, 0.0]) if robot == 1 else np.array([0.7, 0.0])
    cube_xy = []
    for idx in range(len(cubes)):
        cube = get_cube_state(cubes, idx)
        cube_xy.append(cube["position"][:2])
    cube_xy = np.array(cube_xy)
    dist = np.linalg.norm(cube_xy - base, axis=1)

    if policy == "closest":
        return int(np.argmin(dist))
    return int(np.argmax(dist))


def step_simulation(sleep):
    p.stepSimulation()
    if sleep:
        time.sleep(CONTROL_DT)


def command_gripper(panda, target, gain, force):
    p.setJointMotorControlArray(
        panda.panda,
        [9, 10],
        p.POSITION_CONTROL,
        targetPositions=[target, target],
        positionGains=[gain, gain],
        forces=[force, force],
    )


def get_robot_targets(cubes, action, approach_z_offset, grasp_z_offset, lift_z_offset):
    if action == -1:
        return None

    cube = get_cube_state(cubes, action)
    base = np.array(cube["position"], dtype=float)
    yaw = cube["euler"][2]

    return {
        "yaw": yaw,
        "approach": base + np.array([0.0, 0.0, approach_z_offset]),
        "grasp": base + np.array([0.0, 0.0, grasp_z_offset]),
        "lift": base + np.array([0.0, 0.0, lift_z_offset]),
    }


def command_robot_to_target(panda, target, phase, position_gain):
    if target is None:
        panda.move_to_joint(positionGain=position_gain)
        return

    panda.move_to_pose(
        ee_position=target[phase],
        ee_rotz=target["yaw"],
        positionGain=position_gain,
    )


def move_robots(
    panda1,
    panda2,
    cubes,
    action1,
    action2,
    sleep=False,
    approach_steps=400,
    descend_steps=220,
    grasp_steps=320,
    lift_steps=260,
    return_steps=400,
    release_steps=120,
    position_gain=0.01,
    approach_z_offset=0.12,
    grasp_z_offset=0.01,
    lift_z_offset=0.30,
    gripper_gain=0.08,
    gripper_force=120.0,
):
    target1 = get_robot_targets(cubes, action1, approach_z_offset, grasp_z_offset, lift_z_offset)
    target2 = get_robot_targets(cubes, action2, approach_z_offset, grasp_z_offset, lift_z_offset)

    for _ in range(approach_steps):
        command_robot_to_target(panda1, target1, phase="approach", position_gain=position_gain)
        command_robot_to_target(panda2, target2, phase="approach", position_gain=position_gain)
        step_simulation(sleep)

    for _ in range(descend_steps):
        command_robot_to_target(panda1, target1, phase="grasp", position_gain=position_gain)
        command_robot_to_target(panda2, target2, phase="grasp", position_gain=position_gain)
        step_simulation(sleep)

    for _ in range(grasp_steps):
        command_robot_to_target(panda1, target1, phase="grasp", position_gain=position_gain)
        command_robot_to_target(panda2, target2, phase="grasp", position_gain=position_gain)
        command_gripper(
            panda1, target=0.0, gain=gripper_gain, force=gripper_force
        )
        command_gripper(
            panda2, target=0.0, gain=gripper_gain, force=gripper_force
        )
        step_simulation(sleep)

    for _ in range(lift_steps):
        command_robot_to_target(panda1, target1, phase="lift", position_gain=position_gain)
        command_robot_to_target(panda2, target2, phase="lift", position_gain=position_gain)
        command_gripper(
            panda1, target=0.0, gain=gripper_gain, force=gripper_force
        )
        command_gripper(
            panda2, target=0.0, gain=gripper_gain, force=gripper_force
        )
        step_simulation(sleep)

    for _ in range(return_steps):
        panda1.move_to_joint(positionGain=position_gain)
        panda2.move_to_joint(positionGain=position_gain)
        step_simulation(sleep)

    score = [0, 0]
    if action1 != -1:
        cube1 = get_cube_state(cubes, action1)
        if cube1["position"][2] > 0.3:
            score[0] = 1

    if action2 != -1:
        cube2 = get_cube_state(cubes, action2)
        if cube2["position"][2] > 0.3:
            score[1] = 1

    for _ in range(release_steps):
        command_gripper(
            panda1, target=0.04, gain=gripper_gain, force=gripper_force
        )
        command_gripper(
            panda2, target=0.04, gain=gripper_gain, force=gripper_force
        )
        step_simulation(sleep)

    return score


def setup_world(gui, n_cubes):
    physics_client = p.connect(p.GUI if gui else p.DIRECT)
    p.setGravity(0, 0, -9.81)

    if gui:
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        p.resetDebugVisualizerCamera(
            cameraDistance=1.0,
            cameraYaw=0.0,
            cameraPitch=-40.0,
            cameraTargetPosition=[0.0, 0.0, 0.2],
        )

    urdf_root_path = pybullet_data.getDataPath()
    p.loadURDF(os.path.join(urdf_root_path, "plane.urdf"), basePosition=[0, 0, -0.625])
    p.loadURDF(os.path.join(urdf_root_path, "table/table.urdf"), basePosition=[-0.75, 0, -0.625])
    p.loadURDF(os.path.join(urdf_root_path, "table/table.urdf"), basePosition=[0.75, 0, -0.625])

    cubes = []
    for _ in range(n_cubes):
        cube_init_position = np.random.uniform([-0.15, -0.3, 0.025], [0.15, 0.3, 0.025], (3,))
        cube_init_angle = np.random.uniform([0, 0, 0], [0, 0, np.pi / 2], (3,))
        cube = p.loadURDF(
            os.path.join(urdf_root_path, "cube_small.urdf"),
            basePosition=cube_init_position,
            baseOrientation=p.getQuaternionFromEuler(cube_init_angle),
        )
        cubes.append(cube)

    joint_start_positions = [
        0.0,
        0.0,
        0.0,
        -2 * np.pi / 4,
        0.0,
        np.pi / 2,
        np.pi / 4,
        0.0,
        0.0,
        0.04,
        0.04,
    ]

    panda1 = Panda(
        basePosition=[-0.7, 0, 0],
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
        jointStartPositions=joint_start_positions,
    )
    panda2 = Panda(
        basePosition=[0.7, 0, 0],
        baseOrientation=p.getQuaternionFromEuler([0, 0, np.pi]),
        jointStartPositions=joint_start_positions,
    )

    return physics_client, cubes, panda1, panda2


def main():
    parser = argparse.ArgumentParser(
        description="Evaluate single-robot pickup success rate using move_robots behavior."
    )
    parser.add_argument("--robot", type=int, choices=[1, 2], default=2, help="Active robot index.")
    parser.add_argument("--trials", type=int, default=20, help="Number of pickup trials.")
    parser.add_argument("--n-cubes", type=int, default=5, help="Number of cubes in each trial.")
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducibility.")
    parser.add_argument(
        "--policy",
        choices=["random", "closest", "farthest"],
        default="random",
        help="How the active robot chooses the target cube each trial.",
    )
    parser.add_argument("--gui", action="store_true", help="Run with PyBullet GUI.")
    parser.add_argument("--sleep", action="store_true", help="Sleep at control_dt each sim step.")
    parser.add_argument("--fast", action="store_true", help="Use fewer simulation steps per trial.")
    parser.add_argument("--approach-steps", type=int, default=400, help="Approach-above steps.")
    parser.add_argument("--descend-steps", type=int, default=220, help="Descend-to-grasp steps.")
    parser.add_argument("--grasp-steps", type=int, default=320, help="Gripper close steps.")
    parser.add_argument("--lift-steps", type=int, default=260, help="Lift-after-grasp steps.")
    parser.add_argument("--return-steps", type=int, default=400, help="Return-to-home steps.")
    parser.add_argument("--release-steps", type=int, default=120, help="Gripper open steps.")
    parser.add_argument("--position-gain", type=float, default=0.01, help="Joint position gain.")
    parser.add_argument("--approach-z", type=float, default=0.12, help="Hover height above cube (m).")
    parser.add_argument("--grasp-z", type=float, default=0.01, help="Grasp height above cube center (m).")
    parser.add_argument("--lift-z", type=float, default=0.30, help="Lift height above cube center (m).")
    parser.add_argument("--gripper-gain", type=float, default=0.08, help="Gripper position gain.")
    parser.add_argument("--gripper-force", type=float, default=120.0, help="Gripper finger force.")
    parser.add_argument("--settle-steps", type=int, default=60, help="Physics settle steps after reset.")
    parser.add_argument("--verbose", action="store_true", help="Print each trial result.")
    args = parser.parse_args()

    if args.seed is not None:
        np.random.seed(args.seed)

    _, cubes, panda1, panda2 = setup_world(gui=args.gui, n_cubes=args.n_cubes)

    if args.fast:
        approach_steps = 170
        descend_steps = 95
        grasp_steps = 130
        lift_steps = 140
        return_steps = 200
        release_steps = 80
        position_gain = max(0.02, args.position_gain)
        settle_steps = min(args.settle_steps, 20)
    else:
        approach_steps = args.approach_steps
        descend_steps = args.descend_steps
        grasp_steps = args.grasp_steps
        lift_steps = args.lift_steps
        return_steps = args.return_steps
        release_steps = args.release_steps
        position_gain = args.position_gain
        settle_steps = args.settle_steps

    try:
        settle_world(settle_steps)
        successes = 0
        for trial in range(1, args.trials + 1):
            target = choose_target(cubes=cubes, robot=args.robot, policy=args.policy)

            if args.robot == 1:
                action1, action2 = target, -1
                active_idx = 0
            else:
                action1, action2 = -1, target
                active_idx = 1

            score = move_robots(
                panda1=panda1,
                panda2=panda2,
                cubes=cubes,
                action1=action1,
                action2=action2,
                sleep=args.sleep,
                approach_steps=approach_steps,
                descend_steps=descend_steps,
                grasp_steps=grasp_steps,
                lift_steps=lift_steps,
                return_steps=return_steps,
                release_steps=release_steps,
                position_gain=position_gain,
                approach_z_offset=args.approach_z,
                grasp_z_offset=args.grasp_z,
                lift_z_offset=args.lift_z,
                gripper_gain=args.gripper_gain,
                gripper_force=args.gripper_force,
            )
            successes += score[active_idx]

            if args.verbose:
                print(
                    f"trial={trial:02d} robot={args.robot} policy={args.policy} target={target} "
                    f"success={score[active_idx]}"
                )

            reset_cubes(cubes)
            settle_world(settle_steps)

        rate = successes / args.trials if args.trials > 0 else 0.0
        print(
            f"Robot {args.robot} pickup success rate ({args.policy}): {rate:.2%} "
            f"({successes}/{args.trials})"
        )
    finally:
        p.disconnect()


if __name__ == "__main__":
    main()
