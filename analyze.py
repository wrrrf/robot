import matplotlib
import os
import pandas as pd
import sys
from labellines import labelLines, labelLine

matplotlib.use('TkAgg') 

import matplotlib.pyplot as plt
fig, ax = plt.subplots()             # Create a figure containing a single Axes.

os.system("mpremote cp :log.txt log.txt")

data = {}

with open("log.txt") as f:
    for line in f.readlines():
        if (line[0] != "#"):
            line = line.replace("\n", "")[:-2].split(", ")
            for pair in line:
                pair = pair.split(":")
                key = pair[0]
                value = pair[1]
                if (key in data):
                    data[key].append(float(value))
                else:
                    data[key] = [float(value)]
                


# ax.plot(data["time"], data["error"], label="error")  # Plot some data on the Axes.
# ax.plot(data["time"], data["distance_since_start"], label = "distance_since_start")
# ax.plot(data["time"], data["target_distance"], label = "target_distance")
# ax.plot(data["x"], data["y"], label = "position")
# ax.plot(data["time"], data["crosstrack_error"], label = "crosstrack_error")
# ax.plot(data["time"], data["steering_strength"], label = "steering_strength")
# ax.plot(data["time"], data["heading_error"], label = "heading_error")
# # ax.plot(data["time"], data["target_heading"], label = "target_heading")
# ax.plot(data["time"], data["angle"], label = "angle")
# ax.plot(data["time"], data["motor1_speed"], label = "speed1")
# ax.plot(data["time"], data["motor1_target_speed"], label = "target_speed1")
# ax.plot(data["time"], data["motor1_raw"], label = "raw1")
ax.plot(data["time"], data["motor2_speed"], label = "speed2")
ax.plot(data["time"], data["motor2_raw"], label = "raw2")
# ax.plot(data["time"], data["motor2_target_speed"], label = "target_speed2")
# ax.plot(data["time"], data["motor1_duty"], label = "motor1_duty")
# ax.plot(data["time"], data["motor2_duty"], label = "motor2_duty")
# ax.plot(data["time"], data["motor1_count"], label = "count1")
# ax.plot(data["time"], data["motor2_count"], label = "count2")
# ax.plot(data["time"], data["speed"], label = "speed")
# ax.plot(data["time"], data["target_speed"], label = "target_speed")

ax.axhline(y=0, color='black')

labelLines(plt.gca().get_lines(), align=True, color='black')

plt.show()                           # Show the figure.
sys.exit(0)