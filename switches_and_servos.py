from gpiozero import Servo
import serial
from time import sleep


# Manage SBUS input, decoding channel bits
class TransmitterControl:
    def __init__(self, port="/dev/ttyS0"):
        # Initializes SBUS receiver
        self.serial = serial.Serial(
            port=port,
            baudrate=100000,
            parity=serial.PARITY_EVEN,
            stopbits=serial.STOPBITS_TWO,
            bytesize=serial.EIGHTBITS,
            timeout=0.1,
        )
        self.serial.set_low_latency_mode(True)
        self.channels = [1500] * 16
        # Delay to ensure initialization
        sleep(0.1)

    def read_channels(self):
        # Check that packet has the same or greater number of bytes as SBUS packet
        while self.serial.in_waiting >= 25:
            # Reads SBUS channels
            data = self.serial.read(25)
            # Validates starting and ending bytes
            if (
                len(data) == 25
                and data[0] == 0x0F
                and data[24] in (0x00, 0x04, 0x14, 0x24)
            ):
                channels = [
                    # extracts SBUS bits for usability
                    (data[1] | (data[2] << 8)) & 0x07FF,
                    (data[2] >> 3 | (data[3] << 5)) & 0x07FF,
                    (data[3] >> 6 | (data[4] << 2) | (data[5] << 10)) & 0x07FF,
                    (data[5] >> 1 | (data[6] << 7)) & 0x07FF,
                    (data[6] >> 4 | (data[7] << 4)) & 0x07FF,
                    (data[7] >> 7 | (data[8] << 1) | (data[9] << 9)) & 0x07FF,
                    (data[9] >> 2 | (data[10] << 6)) & 0x07FF,
                    (data[10] >> 5 | (data[11] << 3)) & 0x07FF,
                    (data[12] | (data[13] << 8)) & 0x07FF,
                    (data[13] >> 3 | (data[14] << 5)) & 0x07FF,
                    (data[14] >> 6 | (data[15] << 2) | (data[16] << 10)) & 0x07FF,
                    (data[16] >> 1 | (data[17] << 7)) & 0x07FF,
                    (data[17] >> 4 | (data[18] << 4)) & 0x07FF,
                    (data[18] >> 7 | (data[19] << 1) | (data[20] << 9)) & 0x07FF,
                    (data[20] >> 2 | (data[21] << 6)) & 0x07FF,
                    (data[21] >> 5 | (data[22] << 3)) & 0x07FF,
                ]
                self.channels = channels
        return self.channels

    def release(self):
        # Releases SBUS resources
        self.serial.close()


# Monitors Sbus channel for switch changes
class TransmitterSwitch:
    def __init__(self, sbus_handler, channel, positions):
        # Initializes switch from SBUS channel
        self.sbus_handler = sbus_handler
        self.channel = channel
        self.positions = positions
        pwm_min = 172
        pwm_max = 1811
        increment = (pwm_max - pwm_min) / positions
        self.position_thresholds = [
            pwm_min + (i + 1) * increment for i in range(positions - 1)
        ]
        self.previous_position = self.get_current_position()

    def get_current_position(self):
        # Returns switch position
        channels = self.sbus_handler.read_channels()
        pw = channels[self.channel]
        for n, thresh in enumerate(self.position_thresholds):
            if pw < thresh:
                return n
        return self.positions - 1

    def detect_position_change(self):
        # Returns new position if changed
        current_position = self.get_current_position()
        if current_position != self.previous_position:
            self.previous_position = current_position
            return current_position
        return None

    def release(self):
        # Releases switch
        pass


# Handles GPIO output for servos
class ServoHandler:
    def __init__(
        self, servo_pin, max_deflection, pwm_min=988, pwm_max=2010, increments=None
    ):
        # Initializes servo control
        self.servo = Servo(
            servo_pin, min_pulse_width=pwm_min / 1e6, max_pulse_width=pwm_max / 1e6
        )
        self.max_deflection = max_deflection
        self.pwm_min = pwm_min
        self.pwm_max = pwm_max
        self.pwm_range = pwm_max - pwm_min
        self.incremental_movement = bool(increments)
        self.increment_length = 2.0 / increments if increments else 0
        self.previous_actuated_value = 0

    def pw_to_servo_value(self, pw):
        # Converts SBUS value to servo value
        if pw < self.pwm_min:
            return -1
        if pw > self.pwm_max:
            return 1
        servo_value = (pw - self.pwm_min) / self.pwm_range
        return (servo_value - 0.5) * 2

    def actuate(self, servo_value):
        # Actuates servo
        if self.incremental_movement:
            if abs(servo_value - self.previous_actuated_value) < self.increment_length:
                return self.previous_actuated_value
            self.previous_actuated_value = servo_value
        servo_value = max(min(servo_value * self.max_deflection, 1), -1)
        self.servo.value = servo_value
        return servo_value

    def release(self):
        # Releases servo
        self.servo.close()
