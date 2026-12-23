import math
import serial
import numpy as np
import matplotlib.pyplot as plt

# CONFIGURATION
SERIAL_PORT = 'COM3'
BAUD_RATE = 115200
TILT_CENTER_IS_HORIZON = False  # Set True if Tilt=90 deg points horizontally forward

xData = []
yData = []
zData = []

try:
    with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1) as sr:
        print(f"Connected to {SERIAL_PORT}. Waiting for '# Scan start'...")
        scanning = False

        while True:
            raw = sr.readline()
            if not raw:
                continue
            line = raw.decode('utf-8', errors='ignore').strip()

            if line == "# Scan start":
                scanning = True
                xData.clear()
                yData.clear()
                zData.clear()
                print("Scan started, collecting points...")
                continue

            if not scanning:
                continue

            if line == "# Scan complete. Returning home...":
                print(f"Scan complete ({len(xData)} valid points). Rendering 3D plot...")
                break

            try:
                pan_deg, tilt_deg, dist = map(float, line.split(','))
                if dist < 2.0 or dist > 400.0:
                    continue

                pan_rad = math.radians(pan_deg)
                elev_deg = (tilt_deg - 90.0) if TILT_CENTER_IS_HORIZON else tilt_deg
                tilt_rad = math.radians(elev_deg)

                xData.append(dist * math.cos(tilt_rad) * math.cos(pan_rad))
                yData.append(dist * math.cos(tilt_rad) * math.sin(pan_rad))
                zData.append(dist * math.sin(tilt_rad))
            except ValueError:
                pass

    if not xData:
        print("No valid points captured. Check sensor wiring, power, and range.")
    else:
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')

        scatter = ax.scatter(xData, yData, zData, c=zData, cmap='viridis', marker='.')
        ax.set_xlabel('X Axis (cm)')
        ax.set_ylabel('Y Axis (cm)')
        ax.set_zlabel('Z Axis (cm) [Height]')
        ax.set_title('3D Topographical Point Cloud')
        fig.colorbar(scatter, ax=ax, label='Elevation (cm)')

        # Clamp spans to >0 so flat planes or single points don't crash Matplotlib
        aspect = (
            max(float(np.ptp(xData)), 1.0),
            max(float(np.ptp(yData)), 1.0),
            max(float(np.ptp(zData)), 1.0),
        )
        ax.set_box_aspect(aspect)
        plt.show()

except serial.SerialException as e:
    print(f"Error: Could not open {SERIAL_PORT} ({e})")
