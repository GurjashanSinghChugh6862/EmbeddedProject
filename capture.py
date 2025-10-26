#!/usr/bin/env python3

import argparse
import time
import signal
import sys
import cv2
import numpy as np
from picamera2 import Picamera2
from datetime import datetime

#from ultralytics import YOLO

import RPi.GPIO as GPIO

# Argument parsing
parser = argparse.ArgumentParser(description="Low-res video capture with lane detection")
parser.add_argument("--width", type=int, default=600, help="frame width (default 400)")
parser.add_argument("--height", type=int, default=400, help="frame height (default 240)")
parser.add_argument("--fps", type=float, default=20.0, help="fps (default 100)")
parser.add_argument("--display", action="store_true", help="show live preview")
parser.add_argument("--save", type=str, default=None, help="save video to file (e.g., out.mp4)")
args = parser.parse_args()

# Graceful exit handler
running = True
def handle_sigint(signum, frame):
    global running
    running = False
signal.signal(signal.SIGINT, handle_sigint)

def setup_gpio():
    GPIO.setmode(GPIO.BOARD)  
    PHYSICAL_PINS = [21, 22, 23, 24]  
    try:
        for pin in PHYSICAL_PINS:
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, GPIO.LOW)
            print(f"Pin {pin} set up as output and initialized LOW")
        return True
    except Exception as e:
        print(f"GPIO setup failed: {e}")
        return False

# Initialize camera
picam2 = Picamera2()
config = picam2.create_preview_configuration(
    main={"size": (args.width, args.height), "format": "RGB888"},
    buffer_count=2
)
picam2.configure(config)
picam2.start()
time.sleep(0.1)  # Warm-up time

print(f"Camera started: {args.width}x{args.height}  Display={'ON' if args.display else 'OFF'}  Save={'YES' if args.save else 'NO'}")

writer = None
if args.save:
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    writer = cv2.VideoWriter(
        args.save, fourcc, args.fps, (args.width, args.height)
    )
    



source_points = np.array([
    [60, 210],  
    [550, 210],   
    [570, 280],    
    [40, 280]    
], dtype=np.float32).reshape((-1, 1, 2))

roi_points_int = source_points.astype(np.int32)

destination_points = np.array([
    [100, 0],     
    [500, 0],     
    [500, 400],   
    [100, 400]    
], dtype=np.float32).reshape((-1, 1, 2))

destination_points_int = destination_points.astype(np.int32)

matrix = cv2.getPerspectiveTransform(source_points, destination_points)

# Global variables
histrogram_lane = []
histrogram_lane_end = []
left_lane_pos = 0
right_lane_pos = 0
lane_center = 0
frame_center = 300  
outstring=""

#model = YOLO("yolov8n.pt")          
CONF_THRESH = 0.45
object_in_path = False
obj_distance = 9999                

stop_distance = 0.30


def capture():
    global frame
    frame = picam2.capture_array()
    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    cv2.polylines(frame, [roi_points_int], isClosed=True, color=(0, 0, 255), thickness=2)
    #cv2.polylines(frame, [destination_points_int], isClosed=True, color=(0, 255, 0), thickness=2)

def perspective():
    global frame_pers
    frame_pers = cv2.warpPerspective(frame, matrix, (args.width, args.height))

def threshold():
    global frame_gray, frame_thresh, frame_edge, frame_final, frame_final_duplicate, frame_final_duplicate1
    frame_gray = cv2.cvtColor(frame_pers, cv2.COLOR_BGR2GRAY)
    _, frame_thresh = cv2.threshold(frame_gray, 170, 250, cv2.THRESH_BINARY)
    frame_edge = cv2.Canny(frame_gray, 400, 500, apertureSize=3, L2gradient=False)
    frame_final = cv2.add(frame_thresh, frame_edge)
    frame_final = cv2.cvtColor(frame_final, cv2.COLOR_GRAY2BGR)
    frame_final_duplicate = frame_final.copy()  # For histogram
    frame_final_duplicate1 = frame_final.copy()  # For histogram

def histogram():
    global histrogram_lane,histrogram_lane_end
    
    histrogram_lane = []
    histrogram_lane_end = []

    lane_end = 0

    for i in range(args.width):
        roi_lane = frame_final_duplicate[100:240, i:i+1]
        
        gray = cv2.cvtColor(roi_lane, cv2.COLOR_BGR2GRAY)
        histrogram_lane.append(int(np.sum(gray)))
        
    y1_end, y2_end = 60, 120  
    for i in range(args.width):
        roi_lane_end = frame_final_duplicate1[y1_end:y2_end, i:i+1]
        gray_e = cv2.cvtColor(roi_lane_end, cv2.COLOR_BGR2GRAY)
        _, thresh_e = cv2.threshold(gray_e, 150, 255, cv2.THRESH_BINARY)
        white_pixels_e = int(np.sum(thresh_e) // 255)
        histrogram_lane_end.append(white_pixels_e)

   
    lane_end = sum(histrogram_lane_end)


    band_height = (y2_end - y1_end)
    max_possible = band_height * args.width   
    lane_end_norm = lane_end / max_possible if max_possible > 0 else 0.0


    print(f"lane_end raw = {lane_end}, normalized = {lane_end_norm:.4f}")


    if lane_end_norm < 0.01:
        print("Lane probably ENDS (very few lane pixels ahead)")
    else:
        print("Lane detected ahead")
    
    return lane_end_norm;
   
        

def lane_finder():
    global left_lane_pos, right_lane_pos
    left_ptr = max(range(250), key=lambda i: histrogram_lane[i])
    right_ptr = max(range(300, args.width), key=lambda i: histrogram_lane[i])
    left_lane_pos = left_ptr
    right_lane_pos = right_ptr
    cv2.line(frame_final, (left_lane_pos, 0), (left_lane_pos, args.height), (0, 255, 0), 2)
    cv2.line(frame_final, (right_lane_pos, 0), (right_lane_pos, args.height), (0, 255, 0), 2)

def find_lane_center():
    global lane_center, result
    lane_center = (right_lane_pos - left_lane_pos) // 2 + left_lane_pos
    result = lane_center - frame_center
    cv2.line(frame_final, (lane_center, 0), (lane_center, args.height), (0, 255, 255), 3)  # Yellow for lane center
    cv2.line(frame_final, (frame_center, 0), (frame_center, args.height), (255, 0, 0), 3)  # Blue for frame center

'''
def object_detection():
    global object_in_path, obj_distance
    # Convert frame to RGB for YOLO
    rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    # Run YOLO detection
    results = model(rgb_frame, verbose=False)

    object_in_path = False
    obj_distance = 9999  # reset each frame

    # Loop over detected objects
    for box in results[0].boxes:
        cls = int(box.cls[0])  # class id
        conf = float(box.conf[0])  # confidence
        x1, y1, x2, y2 = map(int, box.xyxy[0])  # bounding box

        # Only consider confident detections
        if conf < CONF_THRESH:
            continue

        # Compute the object center
        obj_center_x = (x1 + x2) // 2
        obj_center_y = (y1 + y2) // 2

        # Estimate distance (very rough, based on object height)
        height = y2 - y1
        obj_distance = round(500 / height, 2)  # tune factor for real camera

        
        left_bound = args.width // 3
        right_bound = args.width * 2 // 3

        # If the object is roughly in front of the vehicle
        if left_bound < obj_center_x < right_bound:
            object_in_path = True
            color = (0, 0, 255)  # Red for danger
        else:
            color = (255, 255, 0)

        # Draw bounding boxes
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        label = f"{model.names[cls]} {conf:.2f} {obj_distance}m"
        cv2.putText(frame, label, (x1, y1 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    if not object_in_path:
        obj_distance = 9999  # reset if no object ahead
'''

# Main loop
if not setup_gpio():
    sys.exit(1)
try:
    if args.display:
        cv2.namedWindow("Original", cv2.WINDOW_KEEPRATIO)
        cv2.moveWindow("Original", 0, 100)
        cv2.resizeWindow("Original", 640, 480)
        
        cv2.namedWindow("Perspective", cv2.WINDOW_KEEPRATIO)
        cv2.moveWindow("Perspective", 640, 100)
        cv2.resizeWindow("Perspective", 640, 480)
        
        cv2.namedWindow("Final", cv2.WINDOW_KEEPRATIO)
        cv2.moveWindow("Final", 1280, 100)
        cv2.resizeWindow("Final", 640, 480)

    while running:
        start_time = time.time()
        
        

        try:
            capture()
            perspective()
            lane_end_or_not = threshold()
            histogram()
            lane_finder()
            find_lane_center()
            #object_detection() 
        except Exception as e:
            print(f"Processing failed: {e}")
            continue
            
        
        try:
            if object_in_path and obj_distance >= stop_distance:
                GPIO.output(21, GPIO.HIGH)   #decimal 3
                GPIO.output(22, GPIO.HIGH)
                GPIO.output(23, GPIO.LOW)
                GPIO.output(24, GPIO.LOW)
                print("Stop")
            
            elif -20 < result < 9:
                GPIO.output(21, GPIO.LOW)   #decimal 0
                GPIO.output(22, GPIO.LOW)
                GPIO.output(23, GPIO.LOW)
                GPIO.output(24, GPIO.LOW)
                print("Forward")
            elif result <   -20:
                GPIO.output(21, GPIO.HIGH)   #decimal 1
                GPIO.output(22, GPIO.LOW)
                GPIO.output(23, GPIO.LOW)
                GPIO.output(24, GPIO.LOW)
                print("Left")
            elif result > 9:
                GPIO.output(21, GPIO.LOW)  # decimal 2
                GPIO.output(22, GPIO.HIGH)
                GPIO.output(23, GPIO.LOW)
                GPIO.output(24, GPIO.LOW)
                print("Right")
                
        except Exception as e:
            print(f"GPIO control failed: {e}")
        
        if args.display:
            
            if -20 < result <10:
                outstring = "Moving Forward"
            elif result < -20:
                outstring = "Moving Left"
            else:
                outstring = "Moving Right"
            cv2.putText(frame, f"Result = {result}", (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            cv2.putText(frame, outstring, (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
            
            cv2.imshow("Original", frame)
            cv2.imshow("Perspective", frame_pers)
            cv2.imshow("Final",frame_final )
            cv2.imshow("Testing",frame_thresh)
            
            #cv2.imshow("Original", frame)
           
           # cv2.imshow("Final", frame_final)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        # Calculate FPS
        end_time = time.time()
        elapsed_time = end_time - start_time
        fps = 1 / elapsed_time if elapsed_time > 0 else 0
        print(f"FPS = {int(fps)}")

        # Write to disk if requested
        if writer is not None:
            writer.write(frame)

except Exception as e:
    print(f"\nException: {e}")

finally:
    print("\nStopping...")
    if writer is not None:
        writer.release()
    try:
        cv2.destroyAllWindows()
    except:
        pass
    picam2.stop()
    print("Camera stopped. Exiting.")
    sys.exit(0)
