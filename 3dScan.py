import serial
import math
import numpy as np
import matplotlib.pyplot as plt

# --- CONFIGURATION ---
# Change this to match your ESP32's port (e.g., 'COM3' on Windows, '/dev/ttyUSB0' on Linux)
SERIAL_PORT = 'COM3'
BAUD_RATE = 115200

x_data, y_data, z_data = [], [], []

try:
    # Open the serial connection
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    print(f"Connected to {SERIAL_PORT}. Waiting for scan data...")

    # Read data until the ESP32 says it's done
    while True:
        line = ser.readline().decode('utf-8').strip()

        if line == "SCAN_COMPLETE":
            print("Scan complete! Rendering 3D plot...")
            break

        try:
            # Parse the incoming comma-separated string
            pan_deg, tilt_deg, distance = map(float, line.split(','))

            # Ignore the -1.0 "out of range" readings from your C++ code
            # Also ignore readings beyond 400cm (the max reliable range of an HC-SR04)
            if distance < 0 or distance > 400:
                continue

            # Convert degrees to radians for Python's math functions
            pan_rad = math.radians(pan_deg)
            tilt_rad = math.radians(tilt_deg)

            # Convert Spherical to Cartesian (x, y, z)
            x = distance * math.cos(tilt_rad) * math.cos(pan_rad)
            y = distance * math.cos(tilt_rad) * math.sin(pan_rad)
            z = distance * math.sin(tilt_rad)

            x_data.append(x)
            y_data.append(y)
            z_data.append(z)

            # Optional: Print raw coordinates to terminal to verify it's working
            # print(f"Mapped Point: X:{x:.1f}, Y:{y:.1f}, Z:{z:.1f}")

        except ValueError:
            # Catch and ignore lines that aren't our data (like ESP32 boot messages)
            pass

    # --- PLOTTING ---
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # Create a scatter plot. Color-coding by 'Z' height makes the topography pop.
    scatter = ax.scatter(x_data, y_data, z_data, c=z_data, cmap='viridis', marker='.')

    # Add labels and a color bar
    ax.set_xlabel('X Axis (cm)')
    ax.set_ylabel('Y Axis (cm)')
    ax.set_zlabel('Z Axis (cm) [Height]')
    ax.set_title('3D Topographical Point Cloud')
    fig.colorbar(scatter, ax=ax, label='Elevation (cm)')

    # Make the axis scales equal so the shape isn't distorted
    ax.set_box_aspect((np.ptp(x_data), np.ptp(y_data), np.ptp(z_data)))

    plt.show()

except serial.SerialException:
    print(f"Error: Could not open {SERIAL_PORT}. Is the ESP32 plugged in and the port correct?")
    print("Also ensure the Arduino IDE Serial Monitor is CLOSED before running this script.")
