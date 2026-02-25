import pybullet as p
import pybullet_data
import numpy as np
import os
import time
from robot import Panda


# robot 1 will try to pick up the block numbered action1
# robot 2 will try to pick up the block numbered action2
# returns the score for each robot
def move_robots(action1, action2):
    # move to chosen blocks
    for idx in range(800):
        if action1 == -1:
            panda1.move_to_joint(positionGain=0.01)
        else:
            cube1 = get_cube_state(cubes, action1)
            panda1.move_to_pose(ee_position=cube1["position"], ee_rotz=cube1["euler"][2], positionGain=0.01)
        if action2 == -1:
            panda2.move_to_joint(positionGain=0.01)
        else:
            cube2 = get_cube_state(cubes, action2)
            panda2.move_to_pose(ee_position=cube2["position"], ee_rotz=cube2["euler"][2], positionGain=0.01)
        p.stepSimulation()
        time.sleep(control_dt) 
    # grasp blocks
    for idx in range(300):
        panda1.close_gripper()
        panda2.close_gripper()
        p.stepSimulation()
        time.sleep(control_dt)
    # return home
    for idx in range(800):
        panda1.move_to_joint(positionGain=0.01)
        panda2.move_to_joint(positionGain=0.01)
        p.stepSimulation()
        time.sleep(control_dt)
    # check for success
    cube1 = get_cube_state(cubes, action1)
    cube2 = get_cube_state(cubes, action2)
    score = [0, 0]
    if cube1["position"][2] > 0.3:
        score[0] = +1
    if cube2["position"][2] > 0.3:
        score[1] = +1
    # open grippers
    for idx in range(300):
        panda1.open_gripper()
        panda2.open_gripper()
        p.stepSimulation()
        time.sleep(control_dt)
    return score

# returns the position and orientation of a chosen cube
# cubes is the list of all cubes, and cube_number is the one you want
# cube_number is an integer between 0 and n_cubes - 1
def get_cube_state(cubes, cube_number):
    values = p.getBasePositionAndOrientation(cubes[cube_number])
    state = {}
    state["position"] = values[0]
    state["quaternion"] = values[1]
    state["euler"] = p.getEulerFromQuaternion(state["quaternion"])
    return state

# parameters
control_dt = 1. / 240.

# create simulation and place camera
physicsClient = p.connect(p.GUI)
p.setGravity(0, 0, -9.81)
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
p.resetDebugVisualizerCamera(cameraDistance=1.0, 
                                cameraYaw=0.0,
                                cameraPitch=-40.0, 
                                cameraTargetPosition=[0.0, 0.0, 0.2])

# load the objects
urdfRootPath = pybullet_data.getDataPath()
plane = p.loadURDF(os.path.join(urdfRootPath, "plane.urdf"), basePosition=[0, 0, -0.625])
table1 = p.loadURDF(os.path.join(urdfRootPath, "table/table.urdf"), basePosition=[-0.75, 0, -0.625])
table2 = p.loadURDF(os.path.join(urdfRootPath, "table/table.urdf"), basePosition=[+0.75, 0, -0.625])
# initialize n_cubes on the table
# their initial positions and orientations around the z axis are randomized
# cubes is a list of objects, each object is a cube
n_cubes = 5
cubes = []
for cube_number in range(n_cubes):
    cube_init_position = np.random.uniform([-0.15, -0.3, 0.025], [0.15, 0.3, 0.025], (3,))
    cube_init_angle = np.random.uniform([0, 0, 0], [0, 0, np.pi/2], (3,))
    cube = p.loadURDF(os.path.join(urdfRootPath, "cube_small.urdf"), 
                            basePosition=cube_init_position,
                            baseOrientation=p.getQuaternionFromEuler(cube_init_angle))
    cubes.append(cube)

# load the robots
jointStartPositions = [0.0, 0.0, 0.0, -2*np.pi/4, 0.0, np.pi/2, np.pi/4, 0.0, 0.0, 0.04, 0.04]
# load the first robot
panda1 = Panda(basePosition=[-0.7, 0, 0],
                baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
                jointStartPositions=jointStartPositions)
# load the second robot
panda2 = Panda(basePosition=[+0.7, 0, 0],
                baseOrientation=p.getQuaternionFromEuler([0, 0, np.pi]),
                jointStartPositions=jointStartPositions)

# main loop
total_score = [0, 0]


for iteration in range(10):

    # choose which cube each robot should pick up
    # if the action is -1, the robot will sit out that round

    # first we need to read all cube positions
    cube_position = []
    for idx in range(n_cubes):
        cube_state = get_cube_state(cubes, idx)
        cube_position.append(cube_state["position"])
    cube_position = np.array(cube_position)
    print (cube_position)

    # i = robot1 = action1
    # j = robot2 = action2

    valid_pairs = []  # reset each iteration
    for i in range(n_cubes):
        for j in range(i+1, n_cubes):
            if i!=j:
                valid_pairs.append((i, j))
            
    print(valid_pairs)

    safe_dist = 0.3
    safe_pairs = []
    for i, j in valid_pairs:
        cube_dist = np.linalg.norm(cube_position[i] - cube_position[j])
        #print(cube_dist)
        if cube_dist > safe_dist:
            safe_pairs.append((i,j))
    
    print(safe_pairs)

    cube_max_dist = -1.0
    max_dist_pair = None
    
    for i, j in safe_pairs:
        cube_dist = np.linalg.norm(cube_position[i] - cube_position[j])
        if cube_dist > cube_max_dist:
            cube_max_dist = cube_dist
            max_dist_pair = (i, j)
    print(cube_max_dist, max_dist_pair)



    robot1_base = np.array([-0.7, 0.0, 0.0])
    robot2_base = np.array([+0.7, 0.0, 0.0])
    

    if max_dist_pair is None:
        d1 = np.linalg.norm(cube_position[:, :2] - robot1_base[:2], axis=1)
        action1 = int(np.argmin(d1))
        action2 = -1
    else:
        a, b = max_dist_pair
        cost_ab = (np.linalg.norm(cube_position[a, :2] - robot1_base[:2]) + np.linalg.norm(cube_position[b, :2] - robot2_base[:2]))
        cost_ba = (np.linalg.norm(cube_position[b, :2] - robot1_base[:2]) + np.linalg.norm(cube_position[a, :2] - robot2_base[:2]))
        if cost_ab <= cost_ba:
          action1, action2 = a, b
        else:
            action1, action2 = b, a



    


    # print(cube_position[:, 1])
    # min_y = np.argmin(cube_position[:, 1])
    # min_y_value = np.min(cube_position[:, 1])
    # print (min_y, min_y_value)
    #stop


    # max_y = np.argmax(cube_position[:, 1])
    # #max_y_value = np.max(cube_position[:, 1])
    # print(min_y, max_y)
    # #stop
    
    # action2 = np.random.randint(0, n_cubes)

    # if action2 == min_y:
    #     action1 = max_y
    # else:
    #     action1 = min_y

    

    # min_dist = np.inf
    # min_cube = 0

    # for idx, item in enumerate(cube_position):
    #     curr_dist = np.linalg.norm(item - np.array([0.7, 0, 0]))
    #     if curr_dist < min_dist:
    #         min_cube = idx
    #         min_dist = curr_dist


    


    # find the closest block
    # if np.random.rand()


    # print(cube_position)
    # print(min_y, max_y)

   

    

    #action1 = np.random.randint(0, n_cubes)
    # our goal is pick up any many as blocks as possible.
    # check y distance + calculate distance from robot claw
    # search the maximum distance between cubes
    # divide the space into grids. fix the action space for the robots.
    # each robot has an action space, 

    # maximize the number of block you pick and dont collide.
    #action2 = np.random.randint(0, n_cubes)



    # robots try to grasp the chosen cubes and lift them
    iteration_score = move_robots(action1, action2)
    total_score[0] += iteration_score[0]
    total_score[1] += iteration_score[1]
    print("here is the score from that iteration: ", iteration_score)
    print("after", iteration+1, "rounds, the score is: ", total_score)

    # reset cubes to random positions for next round
    for cube in cubes:
        cube_init_position = np.random.uniform([-0.15, -0.3, 0.025], [0.15, 0.3, 0.025], (3,))
        cube_init_angle = np.random.uniform([0, 0, 0], [0, 0, np.pi/2], (3,))
        p.resetBasePositionAndOrientation(cube, cube_init_position, p.getQuaternionFromEuler(cube_init_angle))