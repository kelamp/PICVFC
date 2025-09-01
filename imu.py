import adafruit_mpu6050
import board
import math


class IMU:
    def __init__(self):
        # Initializes MPU-6050
        try:
            i2c = board.I2C()
            self.sensor = adafruit_mpu6050.MPU6050(i2c)
        except Exception as e:
            print(f"IMU initialization failed: {e}")
            self.sensor = None

    def get_roll_pitch(self):
        # Returns roll and pitch (degrees)
        if self.sensor is None:
            return None, None
        try:
            accel = self.sensor.acceleration
            ax, ay, az = accel
            roll = math.atan2(ay, az) * 180 / math.pi
            pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2)) * 180 / math.pi
            return roll, pitch
        except Exception as e:
            print(f"IMU read failed: {e}")
            return None, None

    def release(self):
        # Releases IMU
        pass
