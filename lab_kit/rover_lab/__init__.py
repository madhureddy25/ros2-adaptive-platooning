"""rover_lab - the PLATOON-X runtime for the three Waveshare UGV rovers (P5-P9 + tests T0-T10).

Runs on every Raspberry Pi (rover_main.py) and, with simulated hardware, on any PC (sil/sil_platoon.py).
Pure Python 3.7+; the only third-party package on the rover is pyserial (ESP32 UART and LD19 LiDAR).

    config    per-rover constants (plan E1) + calibration file rover_calib.json
    esp32     ESP32 UART link: T:1001 telemetry in, T:11 PWM out (P3/P4 protocol)
    lidar     LD19 / STL-19P driver (forward + rear cone) or an adapter to the lab's validated LidarModule
    safety    P4 safe_decision() rules ported 1:1 + plan C6 (V2V lost -> ACC on LiDAR) + operator heartbeat
    operator  UDP E-stop (P4 GUI packet format), heartbeat, START / STOP, PING, status to the laptop
    clock     chrony check or software sync to R1 (information age needs one time base)
    heading   P4 gyro heading-hold
    profiles  leader speed profiles and single-rover test profiles (C5, T1, T2, T10)
    node      the 10 Hz loop (leader / follower / solo)
    sim       simulated rover physics, ESP32 and LiDAR for software-in-the-loop runs
"""
