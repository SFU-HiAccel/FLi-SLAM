# power measurement on Pynq for zcu102

import subprocess
import time
import re
from datetime import datetime

# Default polling interval (in seconds)
POLL_INTERVAL = 0.05

# The list of INA226 devices you are interested in
TARGET_DEVICES = ['ina226-i2c-3-40', 'ina226-i2c-3-41', 'ina226-i2c-4-40', 'ina226-i2c-4-41']

# Generate a filename with a timestamp
def get_log_filename():
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    return f"sensors_log_{timestamp}.txt"

# Run the 'sensors' command and capture the output
def get_sensor_data():
    try:
        result = subprocess.run(['sensors'], stdout=subprocess.PIPE, universal_newlines=True)
        return result.stdout
    except subprocess.CalledProcessError as e:
        print(f"Error executing sensors command: {e}")
        return None

# Extract power values for the specific INA226 devices
"""
def extract_power_values(sensor_output):
    power_values = {device: None for device in TARGET_DEVICES}
    
    # Split output into lines and search for power values
    for line in sensor_output.splitlines():
        for device in TARGET_DEVICES:
            if device in line:
                # Look for the 'power1' line, which should follow the device line
                match = re.search(r'power1:\s+(\d+(\.\d+)?)\s*W', sensor_output, re.M)
                if match:
                    power_values[device] = float(match.group(1))
                    
    return power_values
"""
"""
def extract_power_values(sensor_output):
    power_values = {device: None for device in TARGET_DEVICES}
    
    # Split output into lines and process it
    lines = sensor_output.splitlines()
    for i, line in enumerate(lines):
        for device in TARGET_DEVICES:
            if device in line:
                # Look for the 'power1' line that follows this device
                for j in range(i + 1, len(lines)):
                    if 'power1' in lines[j]:
                        match = re.search(r'power1:\s+(\d+(\.\d+)?)\s*W', lines[j])
                        if match:
                            power_values[device] = float(match.group(1))
                        break  # Stop searching after finding the power1 value
    
    return power_values
"""

def extract_power_values(sensor_output):
    power_values = {device: None for device in TARGET_DEVICES}
    
    # Split output into lines and process it
    lines = sensor_output.splitlines()
    for i, line in enumerate(lines):
        for device in TARGET_DEVICES:
            if device in line:
                # Look for the 'power1' line that follows this device
                for j in range(i + 1, len(lines)):
                    if 'power1' in lines[j]:
                        # Match power value with either W (watts) or mW (milliwatts)
                        match = re.search(r'power1:\s+(\d+(\.\d+)?)\s*(mW|W)', lines[j])
                        if match:
                            power_value = float(match.group(1))
                            unit = match.group(3)
                            
                            # Convert mW to W if necessary
                            if unit == 'mW':
                                power_value /= 1000
                            
                            power_values[device] = power_value
                        break  # Stop searching after finding the power1 value
    
    return power_values



# Log the power values to a file with timestamp and sum calculations
def log_power_values(power_values, log_file):
    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    
    # Get individual power values
    power_3_40 = power_values['ina226-i2c-3-40'] or 0.0
    power_3_41 = power_values['ina226-i2c-3-41'] or 0.0
    power_4_40 = power_values['ina226-i2c-4-40'] or 0.0
    power_4_41 = power_values['ina226-i2c-4-41'] or 0.0
    
    # Calculate the sums
    sum_3 = power_3_40 + power_3_41
    sum_4 = power_4_40 + power_4_41
    
    # Format data for logging (single line)
    log_entry = f"{timestamp}, {power_3_40} W, {power_3_41} W, {power_4_40} W, {power_4_41} W, {sum_3} W, {sum_4} W\n"
    
    # Write to log file
    with open(log_file, 'a') as f:
        f.write(log_entry)
    
    # Also print to console
    print(log_entry.strip())

# Main function to poll sensors and log data
def poll_sensors(interval=POLL_INTERVAL):
    # Create the log file with a timestamped filename
    log_file = get_log_filename()
    
    # Write the header to the log file
    with open(log_file, 'w') as f:
        header = "Timestamp, ina226-i2c-3-40 (W), ina226-i2c-3-41 (W), ina226-i2c-4-40 (W), ina226-i2c-4-41 (W), Sum 3-40+3-41 (W), Sum 4-40+4-41 (W)\n"
        f.write(header)
    
    while True:
        # Get sensor data
        sensor_output = get_sensor_data()
        if sensor_output:
            # Extract power values for target devices
            power_values = extract_power_values(sensor_output)
            
            # Log the power values with sum calculations
            log_power_values(power_values, log_file)
        
        # Wait for the next poll
        time.sleep(interval)

if __name__ == "__main__":
    # You can change the polling interval here if needed
    poll_sensors()

