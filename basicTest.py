from djitellopy import Tello
import cv2
import pygame
import numpy as np
import time
import threading
import sys

# --- MEDIA PIPE SETUP ---
try:
    import mediapipe as mp
    from mediapipe.tasks import python
    from mediapipe.tasks.python import vision
    hands_detector = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path='hand_landmarker.task'),
        running_mode=vision.RunningMode.IMAGE, num_hands=1))
    pose_detector = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path='pose_landmarker.task'),
        running_mode=vision.RunningMode.IMAGE, num_poses=1))
except Exception as e:
    print(f"MediaPipe Init Fehler: {e}")
    hands_detector = pose_detector = None

# --- DRONE CONTROL ---
tello = Tello()
tello.connect()
last_command_time = time.time()
is_flying = False

def send_rc(lr, fb, ud, yaw):
    global last_command_time
    tello.send_rc_control(lr, fb, ud, yaw)
    last_command_time = time.time()

def watchdog():
    """Notfall-Watchdog: Landet die Drohne, wenn 2s keine RC-Befehle mehr gesendet wurden."""
    while True:
        if is_flying and (time.time() - last_command_time > 2.0):
            print("WATCHDOG: Timeout - Notlandung!")
            tello.emergency()
            sys.exit(1)
        time.sleep(0.5)

threading.Thread(target=watchdog, daemon=True).start()

# --- SETUP ---
tello.streamon()
pygame.init()
win_w, win_h = 960, 720
window = pygame.display.set_mode((win_w, win_h))
clock = pygame.time.Clock()
mode = "MANUAL"
follow_style = "FOLLOW"  # FOLLOW, PROFILE, FRONT
is_paused = False
flip_triggered = False

try:
    while True:
        # Event Loop
        for event in pygame.event.get():
            if event.type == pygame.QUIT: raise KeyboardInterrupt
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_t and not is_flying:
                    tello.takeoff(); is_flying = True
                elif event.key == pygame.K_l and is_flying:
                    tello.land(); is_flying = False
                elif event.key == pygame.K_p: mode = "POSE"
                elif event.key == pygame.K_h: mode = "HAND"
                elif event.key == pygame.K_m: mode = "MANUAL"
                elif event.key == pygame.K_1: follow_style = "FOLLOW"; print("Style: FOLLOW")
                elif event.key == pygame.K_2: follow_style = "PROFILE"; print("Style: PROFILE")
                elif event.key == pygame.K_3: follow_style = "FRONT"; print("Style: FRONT")
                elif event.key == pygame.K_4: follow_style = "ORBIT"; print("Style: ORBIT")
                elif event.key == pygame.K_SPACE: is_paused = not is_paused; print(f"Paused: {is_paused}")
                elif event.key == pygame.K_s and mode == "POSE":
                    cv2.imwrite(f"photo_{time.time()}.jpg", img)
                    print("Foto gespeichert!")

        img = tello.get_frame_read().frame
        if img is None: continue
        img = cv2.resize(img, (win_w, win_h))
        
        # Logik
        if is_flying:
            if mode == "MANUAL":
                keys = pygame.key.get_pressed()
                send_rc((keys[pygame.K_d]-keys[pygame.K_a])*50, (keys[pygame.K_w]-keys[pygame.K_s])*50, 
                        (keys[pygame.K_SPACE]-keys[pygame.K_LSHIFT])*50, (keys[pygame.K_e]-keys[pygame.K_q])*50)
            elif mode == "POSE" and pose_detector and not is_paused:
                res = pose_detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=img))
                if res.pose_landmarks:
                    landmarks = res.pose_landmarks[0]
                    left_shoulder, right_shoulder = landmarks[11], landmarks[12]
                    left_wrist, right_wrist = landmarks[15], landmarks[16]
                    left_hip, right_hip = landmarks[23], landmarks[24]
                    
                    # Flip check: both wrists are above the shoulders
                    if left_wrist.y < left_shoulder.y and right_wrist.y < right_shoulder.y:
                        if not flip_triggered:
                            print("Flip ausgelöst!")
                            tello.flip_right()
                            flip_triggered = True
                    else:
                        flip_triggered = False
                    
                    mid_x = (left_shoulder.x + right_shoulder.x) / 2
                    mid_y = (left_shoulder.y + right_shoulder.y) / 2
                    mid_hip_y = (left_hip.y + right_hip.y) / 2
                    
                    body_scale = mid_hip_y - mid_y
                    target_scale = 0.45 
                    
                    # Offsets based on style
                    if follow_style == "FOLLOW":
                        x_offset, lr = 0.0, 0
                    elif follow_style == "PROFILE":
                        x_offset, lr = -0.3, 0
                    elif follow_style == "FRONT":
                        x_offset, lr = 0.0, 0
                    elif follow_style == "ORBIT":
                        x_offset, lr = 0.0, 30
                    else:
                        x_offset, lr = 0.0, 0
                    
                    # Yaw (Turn) to center horizontally
                    yaw_sensitivity = 500 if follow_style == "ORBIT" else 150
                    yaw_max = 80 if follow_style == "ORBIT" else 30
                    yaw = max(-yaw_max, min(yaw_max, int((mid_x - 0.5 - x_offset) * yaw_sensitivity)))
                    
                    # Forward/Backward
                    fb = max(-50, min(50, int((target_scale - body_scale) * 400)))
                    # Up/Down
                    ud = max(-30, min(30, int((0.5 - mid_y) * 200)))
                    
                    send_rc(lr, fb if follow_style != "FRONT" else -fb, ud, yaw)
                else: send_rc(0,0,0,30)
            elif is_paused: send_rc(0,0,0,0)
            elif mode == "HAND" and hands_detector:
                res = hands_detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=img))
                if res.hand_landmarks:
                    mid = res.hand_landmarks[0][9]
                    send_rc(max(-30, min(30, int((mid.x - 0.5) * 200))), 0, max(-30, min(30, int((0.5 - mid.y) * 200))), 0)
                else: send_rc(0,0,0,30)
        
        # Display
        cv2.putText(img, f"MODE: {mode} FLYING: {is_flying}", (10, 30), 1, 2, (0,255,0), 2)
        surface = pygame.surfarray.make_surface(np.flipud(np.rot90(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))))
        window.blit(surface, (0, 0))
        pygame.display.flip()
        clock.tick(30)

except KeyboardInterrupt: pass
finally:
    if is_flying: tello.land()
    tello.streamoff(); pygame.quit()
