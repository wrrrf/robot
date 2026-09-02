import matplotlib
import os
import pandas as pd
import sys

matplotlib.use('TkAgg') 

import matplotlib.pyplot as plt
fig, ax = plt.subplots()             # Create a figure containing a single Axes.

os.system("mpremote cp :log.txt log.txt")

x = []
y = []
y2 = []

with open("log.txt") as f:
    for line in f.readlines():
        if (line[0] != "#"):
            data = line.replace("\n", "").split(",")
            x.append(float(data[1]))
            y.append(float(data[0]))
            y2.append(float(data[2]))


ax.plot(x, y)  # Plot some data on the Axes.
ax.plot(x, y2)
ax.axhline(y=0, color='red')
plt.show()                           # Show the figure.
sys.exit(0)