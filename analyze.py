import matplotlib
import os
import pandas as pd
import sys
from labellines import labelLines, labelLine
from matplotlib.widgets import CheckButtons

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
                

# plots = [ax.plot(data["x"], data["y"], label = "position")[0]]
plots = []
labels = []

for key in data:
    plots.append(ax.plot(data["time"], data[key], label = (key))[0])

for plot in plots:
    plot.set_visible(False)
    labels.append(plot.get_label())

plt.subplots_adjust(right=0.75) 

rax = ax.inset_axes([1, 0.2, 0.3, 0.8])
check = CheckButtons(ax=rax, labels=labels)

for text_item in check.labels:
    text_item.set_fontsize(14)        # Increase font size
    text_item.set_weight('bold')

labeled_lines = labelLines(plt.gca().get_lines(), align=True, color='black')

for line in labeled_lines:
    line.set_visible(False)

def toggle_lines(label):
    for plot in plots:
        if plot.get_label() == label:
            plot.set_visible(not plot.get_visible())
            plot.set_in_layout(plot.get_visible())
    for line in labeled_lines:
        if (line.get_text() == label):
            line.set_visible(not line.get_visible())

    ax.relim(visible_only=True)
    ax.autoscale_view()
    plt.draw()

check.on_clicked(toggle_lines)

# ax.plot(data["time"], data["error"], label="error")  # Plot some data on the Axes.
# ax.plot(data["time"], data["distance_since_start"], label = "distance_since_start")
# ax.plot(data["time"], data["target_distance"], label = "target_distance")
# ax.plot(data["time"], data["crosstrack_error"], label = "crosstrack_error")
# ax.plot(data["time"], data["steering_strength"], label = "steering_strength")
# ax.plot(data["time"], data["heading_error"], label = "heading_error")
# # ax.plot(data["time"], data["target_heading"], label = "target_heading")
# ax.plot(data["time"], data["angle"], label = "angle")
# ax.plot(data["time"], data["motor1_speed"], label = "speed1")
# ax.plot(data["time"], data["motor1_target_speed"], label = "target_speed1")
# # ax.plot(data["time"], data["motor1_raw"], label = "raw1")
# ax.plot(data["time"], data["motor2_speed"], label = "speed2")
# ax.plot(data["time"], data["motor2_target_speed"], label = "target_speed2")
# ax.plot(data["time"], data["motor2_raw"], label = "raw2")
# ax.plot(data["time"], data["motor1_duty"], label = "motor1_duty")
# ax.plot(data["time"], data["motor2_duty"], label = "motor2_duty")
# ax.plot(data["time"], data["motor1_count"], label = "count1")
# ax.plot(data["time"], data["motor2_count"], label = "count2")
# ax.plot(data["time"], data["speed"], label = "speed")
# ax.plot(data["time"], data["target_speed"], label = "target_speed")

ax.axhline(y=0, color='black')

plt.show()                           # Show the figure.
sys.exit(0)