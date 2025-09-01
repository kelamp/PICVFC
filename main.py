import platform
from time import sleep
from timeit import default_timer as timer
from flight_controller import FlightController
from flight_mode import FlightMode
from switches_and_servos import TransmitterSwitch, ServoHandler
from global_variables import settings
from imu import IMU


def main():
    # Starts flight controller
    print("----------STARTING FLIGHT CONTROLLER----------")
    if not settings.read():
        print("Failed to read settings.")
        return

    # Initializes constants
    FPS = settings.get_value("fps")
    OPERATING_SYSTEM = platform.system()

    # Initializes components
    if OPERATING_SYSTEM == "Linux":
        # Initializes SBUS GPIO, MPU, and Servo GPIO pins
        sbus_handler = TransmitterControl(port="/dev/ttyS0")
        ail_handler = ServoHandler(
            servo_pin=12,
            max_deflection=settings.get_value("max_deflection"),
            increments=30,
        )
        elev_handler = ServoHandler(
            servo_pin=13,
            max_deflection=settings.get_value("max_deflection"),
            increments=30,
        )
        autopilot_switch = TransmitterSwitch(
            sbus_handler, settings.get_value("autopilot_channel"), positions=2
        )
        mode_switch = TransmitterSwitch(
            sbus_handler, settings.get_value("mode_channel"), positions=3
        )
        imu = IMU()
    else:  # Simulate for non-linux systems
        from flight_controller import ServoHandlerSimulator

        sbus_handler = ServoHandlerSimulator()
        ail_handler = ServoHandlerSimulator()
        elev_handler = ServoHandlerSimulator()
        autopilot_switch = None
        mode_switch = None
        imu = None
    flt_ctrl = FlightController(sbus_handler, ail_handler, elev_handler, FPS)

    # Main loop
    t1 = timer()
    while True:
        # Get data from IMU
        roll, pitch = imu.get_roll_pitch() if imu else (None, None)
        is_good_horizon = roll is not None and pitch is not None
        flt_mode = flt_ctrl.program_id
        # Check switch positions
        if OPERATING_SYSTEM == "Linux":
            autopilot_switch_new_position = (
                autopilot_switch.detect_position_change() if autopilot_switch else None
            )
            mode_switch_new_position = (
                mode_switch.detect_position_change() if mode_switch else None
            )
        else:
            autopilot_switch_new_position = None
            mode_switch_new_position = None
        key = input() if OPERATING_SYSTEM != "Linux" else None
        # Taking user input to determine flight mode
        if key == "q":
            break
        # Switching based on switch position
        elif autopilot_switch_new_position == 1 and flt_mode != 2:
            flt_ctrl.select_program(FlightMode.LEVEL_FLIGHT)
        elif autopilot_switch_new_position == 0 and flt_mode == 2:
            flt_ctrl.select_program(FlightMode.MANUAL)
        elif mode_switch_new_position is not None:
            if mode_switch_new_position == 0 and flt_mode != 0:
                flt_ctrl.select_program(FlightMode.MANUAL)
            elif mode_switch_new_position == 1 and flt_mode != 1:
                flt_ctrl.select_program(FlightMode.SURFACE_CHECK)
            elif mode_switch_new_position == 2 and flt_mode != 3:
                flt_ctrl.select_program(FlightMode.TARGET_FLIGHT)
        flt_ctrl.run(roll, pitch, is_good_horizon)
        t2 = timer()
        addl_time_to_wait = 1 / FPS - (t2 - t1)
        if addl_time_to_wait > 0:
            sleep(addl_time_to_wait)
        t1 = timer()

    # Cleans up
    if OPERATING_SYSTEM == "Linux":
        sbus_handler.release()
        ail_handler.release()
        elev_handler.release()
        autopilot_switch.release()
        mode_switch.release()
        if imu:
            imu.release()
    print("---------------------END---------------------")


if __name__ == "__main__":
    main()
