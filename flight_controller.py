from simple_pid import PID
from timeit import default_timer as timer
from global_variables import settings
from flight_mode import FlightMode

try:
    from target_detector import TargetDetector
except ImportError:
    TargetDetector = None

SEPARATOR = "-----------------"


def actuate_servo(pin, value):
    # Simulates servo actuation
    return f"Actuating servo {pin} to {value}"


class ServoHandlerSimulator:
    def __init__(self):
        # Initializes simulator
        self.value = 0

    def update(self, value):
        # Updates value
        self.value = value

    def read(self):
        # Reads value
        return self.value

    def actuate(self, value):
        # Simulates actuation
        return value

    def release(self):
        # Simulates cleanup
        pass


class FlightController:
    def __init__(self, sbus_handler, ail_handler, elev_handler, fps):
        # Initializes flight controller
        self.sbus_handler = sbus_handler
        self.ail_handler = ail_handler
        self.elev_handler = elev_handler
        self.fps = fps
        self.ail_channel = settings.get_value("ail_channel")
        self.elev_channel = settings.get_value("elev_channel")
        self.INTERRUPT_THRESH = 0.25
        self.target_detector = TargetDetector() if TargetDetector else None
        self.select_program(0)
        n = 0.25
        number_of_frames_to_remember = int(round(n * fps))
        self.horizon_detection_list = [0] * number_of_frames_to_remember
        self.roll = 0
        self.pitch = 0
        self.is_good_horizon = False
        self.ail_val = 0
        self.elev_val = 0
        self.max_deflection = settings.get_value("max_deflection")
        self.ail_kp = settings.get_value("ail_kp")
        self.ail_ki = 0
        self.ail_kd = 0
        self.elev_kp = settings.get_value("elev_kp")
        self.elev_ki = 0
        self.elev_kd = 0
        self.ail_trim = 0
        self.elev_trim = 0
        self.servos_reversed = settings.get_value("servos_reversed")
        self.ail_pid = PID(self.ail_kp, self.ail_ki, self.ail_kd, setpoint=0)
        self.elev_pid = PID(self.elev_kp, self.elev_ki, self.elev_kd, setpoint=0)

    def select_program(self, program_id):
        # Selects flight program
        self.program_id = program_id
        if program_id == FlightMode.MANUAL:
            self.flight_program = self.manual_flight
        elif program_id == FlightMode.SURFACE_CHECK:
            self.flight_program = self.surface_check
        elif program_id == FlightMode.LEVEL_FLIGHT:
            self.flight_program = self.level_flight
        elif program_id == FlightMode.TARGET_FLIGHT:
            self.flight_program = self.target_flight
        else:
            self.flight_program = lambda: None

    def run(self, roll, pitch, is_good_horizon):
        # Runs flight program
        self.horizon_detection_list.append(is_good_horizon)
        self.horizon_detection_list.pop(0)
        if is_good_horizon:
            self.roll = roll or 0
            self.pitch = pitch or 0
            self.is_good_horizon = is_good_horizon
        elif not any(self.horizon_detection_list):
            self.roll = 0
            self.pitch = 0
            self.is_good_horizon = False
        self.flight_program()

    def manual_flight(self):
        # Passes SBUS input to servo output
        channels = self.sbus_handler.read_channels()
        self.ail_val = self.ail_handler.pw_to_servo_value(channels[self.ail_channel])
        self.elev_val = self.elev_handler.pw_to_servo_value(channels[self.elev_channel])
        self.ail_handler.actuate(self.ail_val)
        self.elev_handler.actuate(self.elev_val)

    def surface_check(self):
        # Tests control surfaces
        self.ail_val = 0.5 * np.sin(2 * np.pi * timer())
        self.elev_val = 0.5 * np.sin(2 * np.pi * timer())
        self.ail_handler.actuate(self.ail_val)
        self.elev_handler.actuate(self.elev_val)

    def level_flight(self):
        # Stabilizes using PID
        self.ail_pid.setpoint = 0
        self.elev_pid.setpoint = 0
        ail_control = -self.ail_pid(self.roll) if self.is_good_horizon else 0
        elev_control = -self.elev_pid(self.pitch) if self.is_good_horizon else 0
        ail_control = max(min(ail_control, 1), -1)
        elev_control = max(min(elev_control, 1), -1)
        self.ail_val = ail_control + self.ail_trim
        self.elev_val = elev_control + self.elev_trim
        self.ail_handler.actuate(self.ail_val)
        self.elev_handler.actuate(self.elev_val)

    def target_flight(self):
        # Flies toward target using OpenCV-based TargetDetector
        if self.target_detector is None:
            print("TargetDetector not available, reverting to manual flight")
            self.manual_flight()
            return
        try:
            ail_val, elev_val = self.target_detector.get_target_controls()
            self.ail_val = max(min(ail_val * self.max_deflection, 1), -1)
            self.elev_val = max(min(elev_val * self.max_deflection, 1), -1)
            self.ail_handler.actuate(self.ail_val)
            self.elev_handler.actuate(self.elev_val)
        except Exception as e:
            print(f"TargetDetector failed: {e}, reverting to manual flight")
            self.manual_flight()
