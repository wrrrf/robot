
from machine import I2C, Pin
from math import sqrt, atan2, pi, copysign, sin, cos
from mpu9250 import MPU9250
import utime
import time

# addresses 
MPU = 0x68
id = 0
sda = Pin(8)
scl = Pin(9)

# 
# create the I2C
i2c = I2C(id=id, scl=scl, sda=sda)

# Scan the bus

print(i2c.scan())
m = MPU9250(i2c)

rot = 0
alpha = 0.98 # a value betwen 0 and 1
last_meas = 0
gyro_v = 0

g = 9.80665

mag_rot = 0

def low_pass(alpha, old, new):
    return alpha * old + (1-alpha) * new

def test_gyro(duration = 10):
    loop_end_time = time.time() + duration
    while loop_end_time > time.time():
        gx, gy, gz = m.gyro
        print(f"uncalibrated: {gx * 180/pi}, {gy * 180/pi}, {gz * 180/pi}")
        print(f"calibrated: {gx * 180/pi + 2.2097594}, {gy * 180/pi - 0.6936808}, {gz * 180/pi - 0.14142397}")
        utime.sleep_ms(200)

def get_point(axis, value, data):
    offset = data[3][axis] - value

    print(offset, axis, data)

    data[axis][0] += value #x_sum
    data[axis][1] += offset #y_sum
    data[axis][2] += value * value #x2_sum
    data[axis][3] += value * offset #xy_sum

def record_accel_raw():
    global m, g
    ax, ay, az = m.acceleration
    return ax/g, ay/g, az/g

def linear_calibration(calibration_time = 10):
    num_points = 0

    cpoints = [[0, 0, 0, 0] for _ in range(3)]

    cpoints.append([0, 0, 0])

    # +z, 0y, 0x

    print("orient z-axis upwards - press enter when ready\n")
    x=input()
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(0, 0, cpoints)
        get_point(1, 0, cpoints)
        get_point(2, 1, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    # +x, 0z 2

    print("face your accelerometer with Z sideways (large holes facing down) (press enter when ready)\n")
    x=input()
    print("hello")
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(0, -1, cpoints)
        get_point(2, 0, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    # -y 3

    print("face your accelerometer with Z sideways (y pointing up) (press enter when ready)\n")
    x=input()
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(1, 1, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    # +z 4

    print("face your accelerometer with Z facing down (press enter when ready)\n")
    x=input()
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(2, -1, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    #+y 5

    print("face your accelerometer with Z sideways (light pointing up) (press enter when ready)\n")
    x=input()
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(1, -1, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    #-x 6
    print("face your accelerometer with Z sideways (large holes) facing up (press enter when ready)\n")
    x=input()
    loop_end_time = time.time() + calibration_time

    while loop_end_time > time.time():
        num_points += 1

        cpoints[3][0], cpoints[3][1], cpoints[3][2] = record_accel_raw()

        get_point(0, 1, cpoints)

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")

    results = []
    print(cpoints)
    for i in cpoints[:-1]:
        m=(num_points * i[3] - (i[0] * i[1])) / ((num_points * i[2]) - (i[0]) ** 2)
        b=(i[1] - (m*i[0])) / num_points
        results.append([m, b])

    return results

def rotational_calibrate(calibration_time = 10):
    offsets = [0, 0, 0]
    num_points = 0

    print("press enter when ready for gyro calibration:")
    x=input()

    time.sleep(4)

    loop_end_time = time.time() + calibration_time
    while loop_end_time > time.time():
        num_points += 1
        (gx, gy, gz) = m.gyro
        offsets[0] += gx * 180/pi
        offsets[1] += gy * 180/pi
        offsets[2] += gz * 180/pi

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")
    print(f"calibration is complete: {num_points} points")
    offsets = [i/num_points for i in offsets]
    return offsets

def get_accel():
    rawx, rawy, rawz = record_accel_raw()
    offsetx = -0.0045950184 * rawx + -0.0026840658
    offsety = 0.00053762424 * rawy + 0.008521807
    offsetz = 0.001900272 * rawz + -0.03157554
    return rawx - offsetx, rawy - offsety, rawz - offsetz

def get_gyro():
        rawx, rawy, rawz = m.gyro
        return rawx * 180/pi + 2.2097594, rawy * 180/pi - 0.6936808, rawz * 180/pi - 0.14142397

def get_accel_tilt():
    accel_vals = get_accel()
    ax = accel_vals[0]
    ay = accel_vals[1]
    az = accel_vals[2]
    rx = atan2(ay, sqrt(ax**2 + az**2))
    ry = atan2(-ax, sqrt(az**2 + ay**2))
    return rx, ry

def get_mag_yaw_raw():
    mx, my, mz = m.magnetic
    rz = atan2(my, mx) * 180/pi
    return rz
    
def get_mag_yaw():
    global mag_rot
    current = get_mag_yaw_raw()
    filtered = low_pass(0.95, mag_rot, current)
    mag_rot = get_mag_yaw_raw()
    if filtered >= 0:
        return filtered
    else:
        return filtered + 360

def get_rot():
    global rot, alpha, last_meas, gyro_v
    time_elapsed = utime.ticks_diff(utime.ticks_us(), last_meas) / 1000000
    gyro = get_gyro()[2]
    new_gyro = rot + gyro * time_elapsed
    if new_gyro < 0:
        new_gyro += 360
    elif new_gyro > 360:
        new_gyro %= 360
    rot = alpha * (new_gyro) + (1 - alpha) * get_mag_yaw()
    last_meas = utime.ticks_us()
    return rot

def main():
    global rot

    m.ak8963.calibrate(count=100)
    print("press enter to continue:")
    input()
    last_meas = utime.ticks_us()
    mag_rot = get_mag_yaw_raw()
    rot = get_mag_yaw_raw()
    while True:
        print("rot: ", get_rot())
        print("gyro accel: ", get_gyro())
        print("mag: ",get_mag_yaw())
        print("accel roll/pitch: ", f"{get_accel_tilt()}")
        utime.sleep_ms(100)