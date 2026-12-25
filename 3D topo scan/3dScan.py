import math
import time
import serial
import matplotlib.pyplot as plt
import datetime
import csv

# CONFIGURATION
SilentCount = 0
MaxtimeOut = 10
Comm_retry = 0
Max_CommTimeOut = 10
SERIAL_PORT = 'COM3'
BAUD_RATE = 115200
TILT_CENTER_IS_HORIZON = True  # Set True if Tilt=90 deg points horizontally forward
TILT_INVERT = False  # Set True if the 3D plot appears upside-down
PAN_INVERT = False  # Set True if the lHS and RHS are mirrored
raw_rows = []
xData = []
yData = []
zData = []

try:
    with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2.5) as sr:
        try:
            print(f"Connected to {SERIAL_PORT}.waiting for ESP32 ready ...")
            # wait for 4s for esp32 boot/ready message after serial reset
            time_start = time.time()
            while time.time() - time_start < 4.0:
                line = sr.readline().decode('utf-8', errors='ignore').strip()
                if line.startswith("# Ready"):
                    break
            sr.reset_input_buffer()
            sr.write(b'S\n')
            print(f"Connected to {SERIAL_PORT}. Waiting for '# Scan start'...")
            scanning = False
            while True:
                raw = sr.readline()
                if not raw:
                    if scanning:
                        SilentCount += 1
                        if SilentCount >= MaxtimeOut:
                            print("Timeout: no data received mid-scan. Plotting captured points...")
                            break
                    else:  # to avoid the infinite handshake loop when idle
                        Comm_retry += 1
                        if Comm_retry >= Max_CommTimeOut:
                            print("Timeout : ESP never responded")
                            break
                    if not scanning:
                        sr.write(b'S\n')  # retry if esp32 was still booting
                    continue
                SilentCount = 0
                # Decode before checking the message contents
                line = raw.decode('utf-8', errors='ignore').strip()
                if line.startswith("# Ready"):
                    if scanning:
                        print("ESP32 reset mid-scan(most likely servo brownout)")
                        break
                    else:
                        sr.write(b'S\n')
                        continue
                if line == "# Scan start":
                    scanning = True
                    raw_rows.clear()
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
                    if PAN_INVERT:
                        pan_deg = 180.0 - pan_deg
                    pan_rad = math.radians(pan_deg)
                    elev_deg = (tilt_deg - 90.0) if TILT_CENTER_IS_HORIZON else tilt_deg
                    if TILT_INVERT:
                        elev_deg = -elev_deg
                        tilt_rad = math.radians(elev_deg)
                    x = dist * math.cos(tilt_rad) * math.cos(pan_rad)
                    y = dist * math.cos(tilt_rad) * math.sin(pan_rad)
                    z = dist * math.sin(tilt_rad)
                    xData.append(x)
                    yData.append(y)
                    zData.append(z)
                    raw_rows.append([pan_deg, tilt_deg, dist, round(x, 2), round(y, 2), round(z, 2)])
                    if len(xData) % 50 == 0:
                        print(f"captured {len(xData)} valid points (Tilt = {tilt_deg:.0f}deg)")
                except ValueError:
                    pass
        except KeyboardInterrupt:
            print(f"\nScan interrupted by user.plotting {len(xData)} points .. ")
            if sr.is_open:
                sr.write(b'X\n')
                sr.flush()
except serial.SerialException as e:
    print(f"Error: Could not open {SERIAL_PORT} ({e})")

if not xData:
    print("No valid points captured. Check wiring, voltage divider, power, and range.")
else:
    filename = f"scan_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    with open(filename, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['pan_deg', 'tilt_deg', 'dist_cm', 'x_cm', 'y_cm', 'z_cm'])
        writer.writerows(raw_rows)
    print(f"Saved {len(raw_rows)} points to {filename}")
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    scatter = ax.scatter(xData, yData, zData, c=zData, cmap='viridis', s=12)
    ax.scatter([0], [0], [0], c='red', marker='^', s=80, label='Scanner Origin')
    ax.set_xlabel('X Axis (cm) [Right/Left]')
    ax.set_ylabel('Y Axis (cm) [Depth]')
    ax.set_zlabel('Z Axis (cm) [Height]')
    ax.set_title('3D Topographical Point Cloud')
    ax.legend()
    fig.colorbar(scatter, ax=ax, label='Elevation (cm)')
    aspect = (
        max(max(xData + [0.0]) - min(xData + [0.0]), 1.0),
        max(max(yData + [0.0]) - min(yData + [0.0]), 1.0),
        max(max(zData + [0.0]) - min(zData + [0.0]), 1.0),
    )
    ax.set_box_aspect(aspect)
    plt.show()
