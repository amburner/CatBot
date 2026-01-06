# toggle_registration.py
import json
import os

CONFIG_FILE = "registration_config.json"

def toggle_registration():
    # Default to False if config doesn't exist
    if os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, "r") as f:
            config = json.load(f)
        current_state = config.get("REGISTRATION_OPEN", False)
    else:
        current_state = False

    # Flip the state
    new_state = not current_state
    config = {"REGISTRATION_OPEN": new_state}

    with open(CONFIG_FILE, "w") as f:
        json.dump(config, f)

    print(f"Registration set to {'enabled' if new_state else 'disabled'}.")

if __name__ == "__main__":
    toggle_registration()
