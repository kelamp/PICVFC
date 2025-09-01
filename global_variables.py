from config import Settings

path = "settings.txt"
settings_dict = {
    "ail_kp": 0.015,
    "elev_kp": 0.0375,
    "max_deflection": 0.4,
    "servos_reversed": 0,
    "fps": 30,
    "ail_channel": 0,
    "elev_channel": 1,
    "autopilot_channel": 4,
    "mode_channel": 5,
}

dtype_dict = {
    "ail_kp": float,
    "elev_kp": float,
    "max_deflection": float,
    "servos_reversed": int,
    "fps": int,
    "ail_channel": int,
    "elev_channel": int,
    "autopilot_channel": int,
    "mode_channel": int,
}

settings = Settings(path, settings_dict, dtype_dict)
