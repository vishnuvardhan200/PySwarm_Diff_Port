#!/usr/bin/env python3

import pyswarming.behaviors as pb
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button
from . import locatePosition as lp
import time

from .drone_control import DroneController

ORIGIN = (13.0812758, 80.2734089)   
END_DISTANCE = 10                 
ROBOT_SPEED = 0.5
SIM_SIZE = 100.0                   
SEND_EVERY_N_FRAMES = 1         

ports = [
    'udp:127.0.0.1:14550',   
    'udp:127.0.0.1:14560',   # Drone 1, sysid 2
    'udp:127.0.0.1:14570',   
    'udp:127.0.0.1:14580',   
]

drone_ctrl = DroneController(ports)
drone_ctrl.connect_all()
drone_ctrl.set_mode_all()
time.sleep(3)
drone_ctrl.arm_all()
print("All drones armed")
time.sleep(5)
drone_ctrl.takeoff_all(10)
print("All drones taking off")
time.sleep(15) 

robot_poses = np.asarray([
    [45., 45., 0.],
    [55., 45., 0.],
    [45., 55., 0.],
    [55., 55., 0.]
])

mode = "both"
frame_count = 0

lp.init_csv()

# --- COORDINATE CONVERSION ---
def sim_to_gps(pose, drone_index):
    x = pose[0] - SIM_SIZE / 2
    y = pose[1] - SIM_SIZE / 2

    lat, lon = lp.cartToGeo(ORIGIN, END_DISTANCE, (x, y))

    offsets = [(0, 0), (0.00001, 0), (0, 0.00001), (0.00001, 0.00001)]
    lat += offsets[drone_index][0]
    lon += offsets[drone_index][1]

    return lat, lon

# --- PLOT ---
fig, ax = plt.subplots()
plt.subplots_adjust(bottom=0.25)
ax.set_xlim([0, 100])
ax.set_ylim([0, 100])
ax.set_xlabel('X (m)')
ax.set_ylabel('Y (m)')
ax.grid()
ax.set_aspect('equal')
ax.set_title('Swarm + Real Drone Control')

colors = ['red', 'blue', 'green', 'orange']
robots  = [ax.plot([], [], marker='o', color=colors[i], lw=0)[0] for i in range(4)]
trails  = [ax.plot([], [], color=colors[i], lw=1)[0] for i in range(4)]
history = [[] for _ in range(4)]
labels  = [ax.text(0, 0, f"D{i+1}", fontsize=10) for i in range(4)]

# --- BUTTONS ---
ax_rep  = plt.axes([0.3, 0.05, 0.2, 0.075])
ax_both = plt.axes([0.6, 0.05, 0.2, 0.075])
btn_rep  = Button(ax_rep,  'Repulsion')
btn_both = Button(ax_both, 'Agg + Rep')

def set_repulsion(event):
    global mode
    mode = "repulsion"
    print("Mode: Repulsion")

def set_both(event):
    global mode
    mode = "both"
    print("Mode: Aggregation + Repulsion")

btn_rep.on_clicked(set_repulsion)
btn_both.on_clicked(set_both)

# --- ANIMATION ---
def init():
    for r in robots: r.set_data([], [])
    for t in trails: t.set_data([], [])
    return robots + trails + labels

def animate(frame):
    global robot_poses, mode, frame_count
    frame_count += 1

    # 1. Compute swarm behavior
    for r_ind in range(len(robot_poses)):
        r_i = robot_poses[r_ind]
        r_j = np.delete(robot_poses, r_ind, axis=0)

        if mode == "repulsion":
            movement = pb.repulsion(r_i, r_j, 5.0)
        else:  # "both"
            movement = pb.aggregation(r_i, r_j) + pb.repulsion(r_i, r_j, 5.0)

        robot_poses[r_ind] += ROBOT_SPEED * movement

        # Clamp to simulation bounds [0, SIM_SIZE]
        robot_poses[r_ind][0] = np.clip(robot_poses[r_ind][0], 0, SIM_SIZE)
        robot_poses[r_ind][1] = np.clip(robot_poses[r_ind][1], 0, SIM_SIZE)

    # 2. Send GPS to drones
    if frame_count % SEND_EVERY_N_FRAMES == 0:
        for i, pose in enumerate(robot_poses):
            lat, lon = sim_to_gps(pose, i)
            drone_ctrl.send_position(i, lat, lon, alt=10)

    # 3. Log
    lp.log_positions(robot_poses, lp.cartToGeo, ORIGIN, END_DISTANCE)

    # 4. Update plot
    for i in range(4):
        x, y = robot_poses[i][0], robot_poses[i][1]
        robots[i].set_data([x], [y])
        history[i].append((x, y))
        trails[i].set_data([p[0] for p in history[i]],
                           [p[1] for p in history[i]])
        labels[i].set_position((x + 0.5, y + 0.5))

    return robots + trails + labels

anim = animation.FuncAnimation(
    fig, animate,
    init_func=init,
    frames=1000,
    interval=100,
    blit=False  
)

plt.show()

# RTL on window close
print("Program closing — returning drones to launch")
drone_ctrl.rtl_all()