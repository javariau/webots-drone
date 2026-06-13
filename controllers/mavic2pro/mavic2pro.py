"""
Mavic 2 Pro Drone Controller - Python Version
Control drone with keyboard + auto stabilization
"""

from controller import Robot, Keyboard
import math
import sys

# Inisialisasi robot
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# ============================================
# AMBIL SEMUA DEVICE (SENSOR & MOTOR)
# ============================================

# Kamera
camera = robot.getDevice("camera")
camera.enable(timestep)

# LED
front_left_led = robot.getDevice("front left led")
front_right_led = robot.getDevice("front right led")

# Sensor IMU (mengukur kemiringan)
imu = robot.getDevice("inertial unit")
imu.enable(timestep)

# GPS (mengukur posisi & ketinggian)
gps = robot.getDevice("gps")
gps.enable(timestep)

# Kompas
compass = robot.getDevice("compass")
compass.enable(timestep)

# Gyro (mengukur kecepatan putar)
gyro = robot.getDevice("gyro")
gyro.enable(timestep)

# Keyboard
keyboard = robot.getKeyboard()
keyboard.enable(timestep)

# Motor kamera
camera_roll_motor = robot.getDevice("camera roll")
camera_pitch_motor = robot.getDevice("camera pitch")

# ============================================
# MOTOR Baling-baling
# ============================================
front_left_motor = robot.getDevice("front left propeller")
front_right_motor = robot.getDevice("front right propeller")
rear_left_motor = robot.getDevice("rear left propeller")
rear_right_motor = robot.getDevice("rear right propeller")

motors = [front_left_motor, front_right_motor, rear_left_motor, rear_right_motor]

# Set motor ke mode kecepatan (bukan posisi)
for motor in motors:
    motor.setPosition(float('inf'))
    motor.setVelocity(1.0)

# ============================================
# KONSTANTA PID (sama seperti versi C)
# ============================================
k_vertical_thrust = 68.5   # Dengan thrust ini drone bisa terbang
k_vertical_offset = 0.6    # Offset vertikal untuk stabilisasi
k_vertical_p = 3.0         # Konstanta P untuk PID vertikal
k_roll_p = 50.0            # Konstanta P untuk roll
k_pitch_p = 30.0           # Konstanta P untuk pitch

# Variabel
target_altitude = 1.0      # Target ketinggian (meter)

# ============================================
# TAMPILAN AWAL
# ============================================
print("Start the drone...")

# Tunggu 1 detik (biarkan sensor stabil)
start_time = robot.getTime()
while robot.step(timestep) != -1:
    if robot.getTime() > start_time + 1.0:
        break

print("You can control the drone with your computer keyboard:")
print("- 'up': move forward.")
print("- 'down': move backward.")
print("- 'right': turn right.")
print("- 'left': turn left.")
print("- 'shift + up': increase the target altitude.")
print("- 'shift + down': decrease the target altitude.")
print("- 'shift + right': strafe right.")
print("- 'shift + left': strafe left.")

# ============================================
# MAIN LOOP (program utama)
# ============================================
while robot.step(timestep) != -1:
    
    # Waktu saat ini (dalam detik)
    current_time = robot.getTime()
    
    # ========================================
    # BACA SEMUA SENSOR
    # ========================================
    # Baca kemiringan drone (roll = miring kiri/kanan, pitch = miring depan/belakang)
    roll_pitch_yaw = imu.getRollPitchYaw()
    roll = roll_pitch_yaw[0]      # kemiringan kiri/kanan
    pitch = roll_pitch_yaw[1]     # kemiringan depan/belakang
    
    # Baca posisi GPS (x, y, z) - z adalah ketinggian
    gps_values = gps.getValues()
    altitude = gps_values[2]      # ketinggian dalam meter
    
    # Baca kecepatan putar dari gyro
    gyro_values = gyro.getValues()
    roll_velocity = gyro_values[0]   # kecepatan roll
    pitch_velocity = gyro_values[1]  # kecepatan pitch
    
    # ========================================
    # LED BERKEDIP (bergantian kiri-kanan)
    # ========================================
    led_state = int(current_time) % 2  # 0 atau 1, bergantian tiap detik
    front_left_led.set(led_state)
    front_right_led.set(1 - led_state)  # kebalikan dari kiri
    
    # ========================================
    # STABILISASI KAMERA (ikut gerakan drone)
    # ========================================
    camera_roll_motor.setPosition(-0.115 * roll_velocity)
    camera_pitch_motor.setPosition(-0.1 * pitch_velocity)
    
    # ========================================
    # BACA INPUT KEYBOARD
    # ========================================
    roll_disturbance = 0.0
    pitch_disturbance = 0.0
    yaw_disturbance = 0.0
    
    key = keyboard.getKey()
    while key != -1:  # selama ada tombol yang ditekan
        if key == Keyboard.UP:
            pitch_disturbance = -2.0   # maju
        elif key == Keyboard.DOWN:
            pitch_disturbance = 2.0    # mundur
        elif key == Keyboard.RIGHT:
            yaw_disturbance = -1.3     # belok kanan
        elif key == Keyboard.LEFT:
            yaw_disturbance = 1.3      # belok kiri
        elif key == (Keyboard.SHIFT + Keyboard.RIGHT):
            roll_disturbance = -1.0    # strafe kanan
        elif key == (Keyboard.SHIFT + Keyboard.LEFT):
            roll_disturbance = 1.0     # strafe kiri
        elif key == (Keyboard.SHIFT + Keyboard.UP):
            target_altitude += 0.05    # naikkan target ketinggian
            print(f"target altitude: {target_altitude:.2f} [m]")
        elif key == (Keyboard.SHIFT + Keyboard.DOWN):
            target_altitude -= 0.05    # turunkan target ketinggian
            print(f"target altitude: {target_altitude:.2f} [m]")
        
        key = keyboard.getKey()  # cek tombol berikutnya
    
    # ========================================
    # HITUNG INPUT UNTUK MOTOR (PID)
    # ========================================
    
    # Batasi nilai roll dan pitch antara -1 dan 1
    clamped_roll = max(-1.0, min(1.0, roll))
    clamped_pitch = max(-1.0, min(1.0, pitch))
    
    # Hitung input roll, pitch, yaw
    roll_input = k_roll_p * clamped_roll + roll_velocity + roll_disturbance
    pitch_input = k_pitch_p * clamped_pitch + pitch_velocity + pitch_disturbance
    yaw_input = yaw_disturbance
    
    # Hitung selisih ketinggian (error)
    altitude_error = target_altitude - altitude + k_vertical_offset
    clamped_altitude_error = max(-1.0, min(1.0, altitude_error))
    
    # Fungsi kubik untuk kontrol vertikal (lebih halus)
    vertical_input = k_vertical_p * pow(clamped_altitude_error, 3)
    
    # ========================================
    # HITUNG KECEPATAN MASING-MASING MOTOR
    # ========================================
    # Rumus: thrust dasar + input vertikal ± input roll ± input pitch ± input yaw
    front_left_motor_input = k_vertical_thrust + vertical_input - roll_input + pitch_input - yaw_input
    front_right_motor_input = k_vertical_thrust + vertical_input + roll_input + pitch_input + yaw_input
    rear_left_motor_input = k_vertical_thrust + vertical_input - roll_input - pitch_input + yaw_input
    rear_right_motor_input = k_vertical_thrust + vertical_input + roll_input - pitch_input - yaw_input
    
    # ========================================
    # KIRIM PERINTAH KE MOTOR
    # ========================================
    front_left_motor.setVelocity(front_left_motor_input)
    front_right_motor.setVelocity(-front_right_motor_input)   # negatif karena arah putar berlawanan
    rear_left_motor.setVelocity(-rear_left_motor_input)       # negatif karena arah putar berlawanan
    rear_right_motor.setVelocity(rear_right_motor_input)

# ========================================
# BERSIH-BERSIH SAAT PROGRAM TUTUP
# ========================================
print("Drone controller stopped.")