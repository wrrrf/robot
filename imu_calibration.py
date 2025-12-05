import imu
import time
from machine import Pin, I2C

led = Pin(25, Pin.OUT)
led.high()

i2c = I2C(id = 0, sda=Pin(8), scl=Pin(9), freq = 400000)
imu1 = imu.MPU6050(i2c)

data = []

def record_gyro_raw():
    gx = imu1.gyro.x
    gy = imu1.gyro.y
    gz = imu1.gyro.z
    return gx, gy, gz

def record_accel_raw():
    ax = imu1.accel.x
    ay = imu1.accel.y
    az = imu1.accel.z
    return ax, ay, az

def rotational_calibrate(calibration_time = 10):
    offsets = [0, 0, 0]
    num_points = 0

    print("press enter when ready for gyro calibration:")
    x=input()

    time.sleep(4)

    loop_end_time = time.time() + calibration_time
    while loop_end_time > time.time():
        num_points += 1
        (gx, gy, gz) = record_gyro_raw()
        offsets[0] += gx
        offsets[1] += gy
        offsets[2] += gz

        if num_points % 100 == 0:
            print(f"calibrating: {num_points}")
    print(f"calibration is complete: {num_points} points")
    offsets = [i/num_points for i in offsets]
    return offsets

def get_point(axis, value, data):
    offset = data[3][axis] - value

    print(offset, axis, data)

    data[axis][0] += value #x_sum
    data[axis][1] += offset #y_sum
    data[axis][2] += value * value #x2_sum
    data[axis][3] += value * offset #xy_sum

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

    print("face your accelerometer with Z sideways (light pointing down) (press enter when ready)\n")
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
    print("face your accelerometer with Z sideways (large holes) (press enter when ready)\n")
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

def test_values(duration = 5):
    sums = [0, 0, 0, 0, 0, 0]
    count = 0
    loop_end_time = time.time() + duration
    oax, oay, oaz, ogx, ogy, ogz = get_calibration()
    while loop_end_time > time.time():
        count += 1
        ax=imu1.accel.x - (float(oax[0]) * imu1.accel.x + float(oax[1]))
        sums[0] += ax
        ay=imu1.accel.y - (float(oay[0]) * imu1.accel.y + float(oay[1]))
        sums[1] += ay
        az=imu1.accel.z - (float(oaz[0]) * imu1.accel.z + float(oaz[1]))
        sums[2] += az
        gx=imu1.gyro.x - float(ogx)
        sums[3] += gx
        gy=imu1.gyro.y - float(ogy)
        sums[4] += gy
        gz=imu1.gyro.z - float(ogz)
        sums[5] =+ gz
        print(f"ax: {ax}\nay: {ay}\naz: {az}\ngx: {gx}\ngy: {gy}\ngz: {gz}")
        print(f"count: {count}")
        time.sleep(0.2)
    sums = [i/count for i in sums]
    print("averages: ")
    for i in sums:
        print(i)

def get_calibration(file = "calibration_data.txt"):
    data = []
    with open(file, "r") as f:
            for line in f.readlines():
                if line.count(" ") > 0:
                    data.append(line.replace(" \n", "").split(" "))
                else:
                    data.append(line.replace("\n", ""))
    return data

def save_calibration(accel = None, gyro = None, file = "calibration_data.txt"):
    data = get_calibration(file)
    with open(file, "w") as f:
        if accel == None:
            for i in range(3):
                for ii in range(2):
                    f.write(data[i][ii].replace(" ", ""))
                    if ii < 1:
                        f.write(" ")
        else:
            for i in accel[0:3]:
                for value in i:
                    f.write(str(value))
                    f.write(" ")
                f.write("\n")
        if gyro == None:
            for i in range(3):
                f.write(data[i + 3])
                f.write("\n")
        else:
            for i in gyro:
                f.write(str(i))
                f.write("\n")

def main():
    save_calibration(gyro=rotational_calibrate(2))
    print(get_calibration())

if __name__ == "__main__":
    main()