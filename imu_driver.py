from imu_calibration import get_calibration
import imu as imu_lib
from machine import Pin, I2C

class Imu:
    def __init__(self, id = 0, sda = 8, scl = 9, freq = 400000):
        self.i2c = I2C(id = 0, sda=Pin(8), scl=Pin(9), freq = 400000)
        self.imu = imu_lib.MPU6050(self.i2c)

    def get_values(self):
        values = [0] * 6
        calib = get_calibration()
        values[0] = self.imu.accel.x - (self.imu.accel.x * float(calib[0][0]) + float(calib[0][1])) #ax
        values[1] = self.imu.accel.y - (self.imu.accel.y * float(calib[1][0]) + float(calib[1][1])) #ay
        values[2] = self.imu.accel.z - (self.imu.accel.z * float(calib[2][0]) + float(calib[2][1])) #azt
        values[3] = self.imu.gyro.x - float(calib[3]) # gx
        values[4] = self.imu.gyro.y - float(calib[4]) # gy
        values[5] = self.imu.gyro.z - float(calib[5]) # gz
        return values