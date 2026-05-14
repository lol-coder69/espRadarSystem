import serial
import math
import numpy as np
import matplotlib.pyplot as plt

# CONFIGURATION
SerialPort = 'COM3'
BaudRate = 115200
xData = []
yData = []
zData = []
try:
    # Open the serial connection
    sr = serial.Serial(SerialPort, BaudRate, timeout=1)
    print(f"connected to {SerialPort}.Waiting for scan Data ... ")

    # Reads data until the ESP32 says it's done
    while True:
        line = sr.readline().decode('utf-8').strip()
        if line == "# Scan complete. Returning home...":
            print("scan is complete , now rendering the 3-d plot")
            break
        try:
            # Parse the incoming comma-separated string
            PanDeg, TiltDeg, Dist = map(float, line.split(','))
            if Dist < 0 or Dist > 400:
                continue

            # Convert degrees to radians for Python's math functions
            PanRad = math.radians(PanDeg)
            TiltRad = math.radians(TiltDeg)

            # Convert Spherical to Cartesian (x, y, z)
            x_axis = Dist * math.cos(TiltRad) * math.cos(PanRad)
            y_axis = Dist * math.cos(TiltRad) * math.sin(PanRad)
            z_axis = Dist * math.sin(TiltRad)
            xData.append(x_axis)
            yData.append(y_axis)
            zData.append(z_axis)
        except ValueError:
            # Catch and ignore lines that aren't required data (like ESP32 boot messages)
            pass

    # PLOTTING
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # Create a scatter plot. Color-coding by 'Z' height makes the topography pop.
    scatter = ax.scatter(xData, yData, zData, c=zData, cmap='viridis', marker='.')

    # Add labels and a color bar
    ax.set_xlabel('X Axis (cm)')
    ax.set_ylabel('Y Axis (cm)')
    ax.set_zlabel('Z Axis (cm) [Height]')
    ax.set_title('3D Topographical Point Cloud')
    fig.colorbar(scatter, ax=ax, label='Elevation (cm)')

    # Make the axis scales equal so the shape isn't distorted
    ax.set_box_aspect((np.ptp(xData), np.ptp(yData), np.ptp(zData)))
    plt.show()
except serial.SerialException:
    print(f"Error: Could not open {SerialPort}")
