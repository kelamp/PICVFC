import os


class Settings:
    def __init__(self, path, settings_dict, dtype_dict):
        # Initializes settings
        self.path = path
        self.settings_dict = settings_dict
        self.dtype_dict = dtype_dict
        if not os.path.exists(self.path):
            self.write()

    def read(self):
        # Reads settings from file
        with open(self.path, "r") as f:
            lines = f.readlines()
        temp_dict = {}
        for line in lines:
            line = line.strip()
            if line[0] == "#":
                continue
            if ":" not in line:
                continue
            key, value = line.split(":", 1)
            if key not in self.settings_dict:
                continue
            temp_dict[key] = self.dtype_dict[key](value)
        if len(temp_dict) == len(self.settings_dict):
            self.settings_dict = temp_dict
            return True
        return False

    def get_value(self, key):
        # Gets setting value
        try:
            return self.settings_dict[key]
        except KeyError:
            print(f"Key '{key}' not found in settings")

    def update_value(self, key, value):
        # Updates setting value
        self.settings_dict[key] = value

    def write(self):
        # Writes settings to file
        str_to_write = "# Flight Controller Settings"
        for key, value in self.settings_dict.items():
            str_to_write += f"\n{key}:{value}"
        with open(self.path, "w") as f:
            f.write(str_to_write)
