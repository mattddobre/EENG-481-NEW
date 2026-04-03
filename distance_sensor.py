import time
from gpiozero import DistanceSensor

# =========================
# Sensor Setup
# =========================

sensor_front = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_left  = DistanceSensor(echo=22, trigger=27, max_distance=2)
sensor_right = DistanceSensor(echo=20, trigger=21, max_distance=2)

sensor_side_wl = DistanceSensor(echo=19, trigger=26, max_distance=2)
sensor_side_wr = DistanceSensor(echo=16, trigger=25, max_distance=2)

print("Starting sensor test... (CTRL+C to stop)")
print("Values shown in centimeters\n")

# =========================
# Main Loop
# =========================

try:
    while True:
        front = sensor_front.distance * 100
        left  = sensor_left.distance  * 100
        right = sensor_right.distance * 100
        side_l = sensor_side_wl.distance * 100
        side_r = sensor_side_wr.distance * 100

        print(
            f"Front: {front:5.1f} cm | "
            f"Left: {left:5.1f} cm | "
            f"Right: {right:5.1f} cm | "
            f"Side-L: {side_l:5.1f} cm | "
            f"Side-R: {side_r:5.1f} cm"
        )

        time.sleep(0.2)

except KeyboardInterrupt:
    print("\nStopping sensor test.")
