#!/usr/bin/env python3
"""
yolov5n_detect_optimized.py - Optimized camera handling for Jetson Nano
"""

import cv2
import numpy as np
import tensorrt as trt
import pycuda.driver as cuda
import pycuda.autoinit
import threading
import queue
import time
from collections import deque
import warnings
import os
import subprocess
import math
warnings.filterwarnings('ignore')

# Distance sensor imports
try:
    import VL53L0X as vlx_pimoroni
    VL53L0X_AVAILABLE = "pimoroni"
except ImportError:
    try:
        import vl53l0x as vlx_pypi
        VL53L0X_AVAILABLE = "pypi"
    except ImportError:
        VL53L0X_AVAILABLE = None

# Configuration
class Config:
    # Model settings
    ENGINE_PATH = "5n.engine"
    INPUT_SIZE = 480
    
    # Class names
    CLASS_NAMES = [
        'sunflower',
        'daisy', 
        'pomegranate_flower',
        'fruit',
        'flower_core'
    ]
    
    # Detection settings
    CONF_THRESHOLD = 0.45
    NMS_THRESHOLD = 0.50
    MAX_DETECTIONS = 100
    
    # Distance threshold settings
    DISTANCE_THRESHOLD_MM = 100  # Alert threshold in millimeters
    
    # Camera settings
    CAMERA_ID = 0
    CAMERA_WIDTH = 640
    CAMERA_HEIGHT = 480
    CAMERA_FPS = 30
    USE_GSTREAMER = False  # Set to True for CSI camera
    
    # Performance
    USE_THREADING = True
    QUEUE_SIZE = 1
    SKIP_FRAMES = 1
    
    # Colors (BGR) - Professional consistent colors
    COLORS = [
        (100, 150, 255),  # Light blue
        (120, 200, 120),  # Light green  
        (150, 150, 255),  # Light purple
        (100, 200, 255),  # Sky blue
        (120, 180, 150)   # Teal green
    ]

class CameraManager:
    """Optimized camera manager for Jetson Nano"""
    
    @staticmethod
    def get_camera_info():
        """Get available cameras and their capabilities"""
        cameras = []
        for i in range(10):
            cap = cv2.VideoCapture(i, cv2.CAP_V4L2)
            if cap.isOpened():
                ret, _ = cap.read()
                if ret:
                    cameras.append({
                        'id': i,
                        'backend': 'V4L2',
                        'device': f'/dev/video{i}'
                    })
                cap.release()
        return cameras
    
    @staticmethod
    def create_gstreamer_pipeline(
        camera_id=0,
        width=640,
        height=480,
        framerate=30,
        flip_method=0
    ):
        """Create GStreamer pipeline for CSI camera"""
        return (
            f"nvarguscamerasrc sensor-id={camera_id} ! "
            f"video/x-raw(memory:NVMM), "
            f"width=(int){width}, height=(int){height}, "
            f"format=(string)NV12, framerate=(fraction){framerate}/1 ! "
            f"nvvidconv flip-method={flip_method} ! "
            f"video/x-raw, width=(int){width}, height=(int){height}, format=(string)BGRx ! "
            f"videoconvert ! "
            f"video/x-raw, format=(string)BGR ! appsink"
        )
    
    @staticmethod
    def create_usb_camera_pipeline(
        device_id=0,
        width=640,
        height=480,
        framerate=30
    ):
        """Create optimized GStreamer pipeline for USB camera"""
        return (
            f"v4l2src device=/dev/video{device_id} ! "
            f"video/x-raw, width=(int){width}, height=(int){height}, framerate=(fraction){framerate}/1 ! "
            f"videoconvert ! "
            f"video/x-raw, format=(string)BGR ! "
            f"appsink drop=true max-buffers=1"
        )
    
    @staticmethod
    def open_camera(camera_id=0, width=640, height=480, fps=30, use_gstreamer=False):
        """Open camera with optimal settings for Jetson Nano"""
        
        if use_gstreamer:
            # Try GStreamer pipeline
            print("Using GStreamer pipeline...")
            pipeline = CameraManager.create_usb_camera_pipeline(camera_id, width, height, fps)
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            
            if not cap.isOpened():
                print("GStreamer failed, trying CSI camera pipeline...")
                pipeline = CameraManager.create_gstreamer_pipeline(camera_id, width, height, fps)
                cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            # Use V4L2 backend for USB cameras (avoids GStreamer warnings)
            print("Using V4L2 backend for USB camera...")
            cap = cv2.VideoCapture(camera_id, cv2.CAP_V4L2)
            
            if cap.isOpened():
                # Set properties using V4L2
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                cap.set(cv2.CAP_PROP_FPS, fps)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                
                # Verify settings
                actual_width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
                actual_height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
                actual_fps = cap.get(cv2.CAP_PROP_FPS)
                
                print(f"Camera opened: {actual_width}x{actual_height} @ {actual_fps}fps")
        
        if not cap.isOpened():
            # Fallback to default OpenCV
            print("Falling back to default OpenCV VideoCapture...")
            cap = cv2.VideoCapture(camera_id)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
        
        return cap
    
    @staticmethod
    def optimize_camera_settings(cap):
        """Apply optimal settings for the camera"""
        try:
            # Disable auto-exposure for consistent FPS
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)  # manual mode
            cap.set(cv2.CAP_PROP_EXPOSURE, 100)  # fixed exposure
            
            # Set buffer size to minimum
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            
            # Try to set direct mode
            cap.set(cv2.CAP_PROP_MODE, 0)
        except:
            pass
        
        return cap

class DistanceSensor:
    """VL53L0X distance sensor manager"""
    
    def __init__(self, bus=1, address=0x29):
        self.bus = bus
        self.address = address
        self.sensor = None
        self.backend = None
        self.available = False
        self.last_distance = 0
        self.error_count = 0
        self.max_errors = 20  # Increased tolerance
        self.last_success_time = time.time()
        self.error_reset_timeout = 30  # Reset error count after 30 seconds of no attempts
        
        self._initialize()
    
    def _initialize(self):
        """Initialize the distance sensor with available backend"""
        if VL53L0X_AVAILABLE is None:
            print("⚠ Distance sensor: No VL53L0X backend available")
            print("  Install suggestion: pip3 install vl53l0x")
            return
        
        print(f"Attempting to initialize distance sensor with {VL53L0X_AVAILABLE} backend...")
        
        try:
            if VL53L0X_AVAILABLE == "pimoroni":
                self._init_pimoroni()
            elif VL53L0X_AVAILABLE == "pypi":
                self._init_pypi()
            
            if self.sensor:
                self.available = True
                print(f"✓ Distance sensor initialized using {self.backend} backend")
                # Give sensor a moment to settle before test reading
                time.sleep(0.1)
                # Test a reading to make sure it works
                test_distance = self.read_distance()
                if test_distance >= 0:
                    print(f"✓ Distance sensor test reading: {test_distance}mm")
                else:
                    print("⚠ Distance sensor initialized but test reading failed")
                    print("  This may cause N/A readings initially, sensor should recover")
        except Exception as e:
            print(f"⚠ Distance sensor initialization failed: {e}")
            print(f"  Backend: {VL53L0X_AVAILABLE}")
            print(f"  Bus: {self.bus}, Address: 0x{self.address:02x}")
            self.available = False
    
    def _init_pimoroni(self):
        """Initialize Pimoroni VL53L0X backend"""
        # Try multiple constructor signatures like distance_test.py
        sensor = None
        errors = []
        for kwargs in (
            {"i2c_bus": self.bus, "i2c_address": self.address},
            {"bus": self.bus, "address": self.address},
            {"i2c_bus": self.bus},
            {},
        ):
            try:
                sensor = vlx_pimoroni.VL53L0X(**kwargs)
                break
            except Exception as e:
                errors.append(repr(e))
                sensor = None
        
        if sensor is None:
            raise RuntimeError(f"Failed to create Pimoroni VL53L0X sensor instance: {'; '.join(errors)}")
        
        self.sensor = sensor
        self.backend = "Pimoroni"
        
        # Some variants require explicit open()
        if hasattr(self.sensor, 'open'):
            self.sensor.open()
        
        # Start ranging
        try:
            if hasattr(self.sensor, 'start_ranging'):
                self.sensor.start_ranging(1)  # Default mode
        except Exception as e:
            raise RuntimeError(f"Failed to start ranging: {e}")
    
    def _init_pypi(self):
        """Initialize PyPI vl53l0x backend"""
        # Try to find a class or factory named VL53L0X
        cls = getattr(vlx_pypi, 'VL53L0X', None)
        if cls is None:
            raise RuntimeError("vl53l0x module found but no VL53L0X class is exposed")
        
        # Try multiple constructor signatures like distance_test.py
        sensor = None
        errors = []
        for kwargs in (
            {"i2c_bus": self.bus, "i2c_address": self.address},
            {"bus": self.bus, "address": self.address},
            {"address": self.address},
            {},
        ):
            try:
                sensor = cls(**kwargs)
                break
            except Exception as e:
                errors.append(repr(e))
                sensor = None
        
        if sensor is None:
            raise RuntimeError(f"Failed to create PyPI vl53l0x sensor instance: {'; '.join(errors)}")
        
        self.sensor = sensor
        self.backend = "PyPI"
        
        # Start ranging
        try:
            if hasattr(self.sensor, 'start_ranging'):
                self.sensor.start_ranging(1)
            elif hasattr(self.sensor, 'start'):
                self.sensor.start()
        except Exception as e:
            raise RuntimeError(f"Failed to start ranging: {e}")
    
    def read_distance(self):
        """Read distance in millimeters, returns -1 if unavailable"""
        if not self.available or self.sensor is None:
            return -1
        
        # Reset error count if enough time has passed since last success
        current_time = time.time()
        if current_time - self.last_success_time > self.error_reset_timeout:
            if self.error_count > 0:
                print(f"Distance sensor: Resetting error count after {self.error_reset_timeout}s timeout")
                self.error_count = 0
        
        if self.error_count >= self.max_errors:
            # Still try occasionally to see if sensor recovers
            if int(current_time) % 10 == 0:  # Try every 10 seconds
                print("Distance sensor: Attempting recovery after max errors reached...")
            else:
                return -1  # Too many errors, return last known distance or -1
        
        try:
            # Try different method names based on backend, like distance_test.py
            if hasattr(self.sensor, 'get_distance'):
                distance = int(self.sensor.get_distance())
            elif hasattr(self.sensor, 'get_range'):
                distance = int(self.sensor.get_range())
            elif hasattr(self.sensor, 'read_range'):
                distance = int(self.sensor.read_range())
            elif hasattr(self.sensor, 'read'):
                distance = int(self.sensor.read())
            else:
                # If none of the expected methods exist, log this and disable sensor
                print(f"Distance sensor: No known read method found on {self.backend} backend")
                self.available = False
                return -1
            
            # Validate reading (VL53L0X typically returns 0-2000mm range)
            if 0 <= distance <= 3000:  # Extended range for safety
                self.last_distance = distance
                self.error_count = 0  # Reset error count on successful read
                self.last_success_time = current_time  # Update success time
                return distance
            else:
                self.error_count += 1
                if self.error_count <= 5:  # Log more out-of-range errors for debugging
                    print(f"Distance sensor: Out of range reading: {distance}mm (error {self.error_count}/{self.max_errors})")
                return self.last_distance  # Return last good reading
                
        except Exception as e:
            self.error_count += 1
            if self.error_count <= 5:  # Log more errors for debugging
                print(f"Distance sensor error: {e} (error {self.error_count}/{self.max_errors})")
            if self.error_count == self.max_errors:
                print(f"Distance sensor: Reached max errors ({self.max_errors}), will retry periodically")
            return self.last_distance
    
    def reset_errors(self):
        """Manually reset error count for recovery attempts"""
        if self.error_count > 0:
            print(f"Distance sensor: Manually resetting error count from {self.error_count}")
            self.error_count = 0
            self.last_success_time = time.time()
    
    def close(self):
        """Clean up the sensor"""
        if self.sensor:
            try:
                if hasattr(self.sensor, 'stop_ranging'):
                    self.sensor.stop_ranging()
                elif hasattr(self.sensor, 'stop'):
                    self.sensor.stop()
                if hasattr(self.sensor, 'close'):
                    self.sensor.close()
            except:
                pass
        self.available = False

class OptimizedCamera:
    """Optimized threaded camera with proper backend"""
    
    def __init__(self, camera_id=0, width=640, height=480, fps=30):
        self.camera_id = camera_id
        self.width = width
        self.height = height
        self.fps = fps
        
        # Open camera with optimal settings
        self.cap = CameraManager.open_camera(
            camera_id, width, height, fps, 
            use_gstreamer=Config.USE_GSTREAMER
        )
        
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open camera {camera_id}")
        
        # Optimize settings
        self.cap = CameraManager.optimize_camera_settings(self.cap)
        
        self.queue = queue.Queue(maxsize=Config.QUEUE_SIZE)
        self.running = False
        
        # Read a test frame
        ret, frame = self.cap.read()
        if not ret:
            raise RuntimeError("Failed to read from camera")
        
        print(f"✓ Camera initialized: {frame.shape[1]}x{frame.shape[0]}")
    
    def start(self):
        """Start the capture thread"""
        self.running = True
        self.thread = threading.Thread(target=self.update)
        self.thread.daemon = True
        self.thread.start()
        return self
    
    def update(self):
        """Capture thread"""
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                # Keep only latest frame
                if not self.queue.empty():
                    try:
                        self.queue.get_nowait()
                    except:
                        pass
                self.queue.put(frame)
    
    def read(self):
        """Get the latest frame"""
        if not self.queue.empty():
            return self.queue.get()
        return None
    
    def stop(self):
        """Stop capture and cleanup"""
        self.running = False
        if hasattr(self, 'thread'):
            self.thread.join(timeout=1)
        self.cap.release()

# Keep the YOLOv5nTensorRT class from the previous script
class YOLOv5nTensorRT:
    """TensorRT inference engine"""
    
    def __init__(self, engine_path):
        self.logger = trt.Logger(trt.Logger.ERROR)
        self.runtime = trt.Runtime(self.logger)
        
        print(f"Loading engine: {engine_path}")
        with open(engine_path, 'rb') as f:
            self.engine = self.runtime.deserialize_cuda_engine(f.read())
        
        self.context = self.engine.create_execution_context()
        
        # Setup bindings
        self.bindings = []
        for i in range(self.engine.num_bindings):
            name = self.engine.get_binding_name(i)
            dtype = trt.nptype(self.engine.get_binding_dtype(i))
            shape = self.engine.get_binding_shape(i)
            size = trt.volume(shape)
            
            device_mem = cuda.mem_alloc(size * np.dtype(dtype).itemsize)
            self.bindings.append(int(device_mem))
            
            if self.engine.binding_is_input(i):
                self.input_shape = shape
                self.input_dtype = dtype
                self.input_size = size
                self.d_input = device_mem
            else:
                self.output_shape = shape
                self.output_dtype = dtype
                self.output_size = size
                self.d_output = device_mem
        
        self.h_input = cuda.pagelocked_empty(self.input_size, self.input_dtype)
        self.h_output = cuda.pagelocked_empty(self.output_size, self.output_dtype)
        self.stream = cuda.Stream()
        
        print(f"✓ Engine loaded: input {self.input_shape}, output {self.output_shape}")
        self.warmup()
    
    def warmup(self, iterations=5):
        print("Warming up engine...")
        dummy = np.random.randn(*self.input_shape).astype(self.input_dtype)
        for _ in range(iterations):
            self.infer(dummy)
        print("✓ Warmup complete")
    
    def preprocess(self, image):
        """Preprocess image"""
        # Letterbox resize
        img, ratio, (dw, dh) = self.letterbox(image, (Config.INPUT_SIZE, Config.INPUT_SIZE))
        
        # BGR to RGB and normalize
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img = img.astype(np.float32) / 255.0
        
        # HWC to CHW
        img = np.transpose(img, (2, 0, 1))
        img = np.expand_dims(img, 0)
        
        if self.input_dtype == np.float16:
            img = img.astype(np.float16)
        
        return np.ascontiguousarray(img), ratio, (dw, dh), image.shape[:2]
    
    def letterbox(self, img, new_shape=(480, 480), color=(114, 114, 114)):
        shape = img.shape[:2]
        r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
        
        new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
        dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
        dw, dh = dw / 2, dh / 2
        
        if shape[::-1] != new_unpad:
            img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
        
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        img = cv2.copyMakeBorder(img, top, bottom, left, right,
                                 cv2.BORDER_CONSTANT, value=color)
        
        return img, r, (dw, dh)
    
    def infer(self, input_data):
        np.copyto(self.h_input, input_data.ravel())
        cuda.memcpy_htod_async(self.d_input, self.h_input, self.stream)
        self.context.execute_async_v2(self.bindings, self.stream.handle)
        cuda.memcpy_dtoh_async(self.h_output, self.d_output, self.stream)
        self.stream.synchronize()
        return self.h_output.reshape(self.output_shape)
    
    def postprocess(self, output, conf_thresh, nms_thresh, ratio, pad, orig_shape):
        output = output[0].T  # (9, 4725) -> (4725, 9)
        
        boxes = output[:, :4]
        scores = output[:, 4:]
        
        class_ids = np.argmax(scores, axis=1)
        max_scores = np.max(scores, axis=1)
        
        mask = max_scores > conf_thresh
        if not np.any(mask):
            return []
        
        boxes = boxes[mask]
        scores = max_scores[mask]
        class_ids = class_ids[mask]
        
        # Convert to xyxy
        x1 = boxes[:, 0] - boxes[:, 2] / 2
        y1 = boxes[:, 1] - boxes[:, 3] / 2
        x2 = boxes[:, 0] + boxes[:, 2] / 2
        y2 = boxes[:, 1] + boxes[:, 3] / 2
        
        # Scale to original
        x1 = (x1 - pad[0]) / ratio
        x2 = (x2 - pad[0]) / ratio
        y1 = (y1 - pad[1]) / ratio
        y2 = (y2 - pad[1]) / ratio
        
        # Clip
        h, w = orig_shape
        x1 = np.clip(x1, 0, w)
        x2 = np.clip(x2, 0, w)
        y1 = np.clip(y1, 0, h)
        y2 = np.clip(y2, 0, h)
        
        boxes_xyxy = np.stack([x1, y1, x2, y2], axis=1)
        
        # NMS
        indices = self.nms(boxes_xyxy, scores, nms_thresh)
        
        detections = []
        for i in indices[:Config.MAX_DETECTIONS]:
            detections.append({
                'bbox': [int(x) for x in boxes_xyxy[i]],
                'score': float(scores[i]),
                'class_id': int(class_ids[i]),
                'class_name': Config.CLASS_NAMES[class_ids[i]]
            })
        
        return detections
    
    def nms(self, boxes, scores, thresh):
        if len(boxes) == 0:
            return []
        
        indices = np.argsort(scores)[::-1]
        keep = []
        
        while len(indices) > 0:
            i = indices[0]
            keep.append(i)
            
            if len(indices) == 1:
                break
            
            current = boxes[i]
            others = boxes[indices[1:]]
            
            x1 = np.maximum(current[0], others[:, 0])
            y1 = np.maximum(current[1], others[:, 1])
            x2 = np.minimum(current[2], others[:, 2])
            y2 = np.minimum(current[3], others[:, 3])
            
            w = np.maximum(0, x2 - x1)
            h = np.maximum(0, y2 - y1)
            inter = w * h
            
            area_current = (current[2] - current[0]) * (current[3] - current[1])
            area_others = (others[:, 2] - others[:, 0]) * (others[:, 3] - others[:, 1])
            union = area_current + area_others - inter
            
            iou = inter / (union + 1e-6)
            indices = indices[1:][iou <= thresh]
        
        return keep

def draw_detections(image, detections, fps=0, show_overlay_text=True):
    # Only show overlay text if not in fullscreen mode
    if show_overlay_text:
        cv2.putText(image, f"FPS: {fps:.1f}", (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(image, f"Objects: {len(detections)}", (10, 65),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    
    for det in detections:
        x1, y1, x2, y2 = det['bbox']
        if x2 <= x1 or y2 <= y1:
            continue
        
        color = Config.COLORS[det['class_id'] % len(Config.COLORS)]
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        
        # Truncate long class names to prevent overflow
        class_name = det['class_name']
        if len(class_name) > 12:  # Limit to 12 characters to prevent overflow
            class_name = class_name[:10] + '..'
        
        label = f"{class_name}: {det['score']:.2f}"
        label_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        y1_label = max(y1, label_size[1] + 10)
        
        cv2.rectangle(image, (x1, y1_label - label_size[1] - 10),
                     (x1 + label_size[0], y1_label), color, -1)
        cv2.putText(image, label, (x1, y1_label - 5),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    
    return image

def create_fullscreen_layout(frame, detections, fps, conf_value, distance_mm, screen_width, screen_height):
    """Create fullscreen layout with left padding for text and video on the right"""
    
    # Calculate dimensions - ensure text stays within bounds
    padding_width = 320  # Increased width of left padding area for better text containment
    text_margin = 25     # Margin from left edge for text
    max_text_width = padding_width - (text_margin * 2)  # Maximum width for text
    video_margin = 20    # Margin around the video
    video_area_width = screen_width - padding_width - (2 * video_margin)
    video_area_height = screen_height - (2 * video_margin)
    
    # Calculate video scaling to fit in the right area while maintaining aspect ratio
    frame_h, frame_w = frame.shape[:2]
    scale_w = video_area_width / frame_w
    scale_h = video_area_height / frame_h
    scale = min(scale_w, scale_h)
    
    # Calculate new video dimensions
    new_video_w = int(frame_w * scale)
    new_video_h = int(frame_h * scale)
    
    # Resize the video frame
    resized_frame = cv2.resize(frame, (new_video_w, new_video_h))
    
    # Create the fullscreen canvas (white background)
    fullscreen_canvas = np.full((screen_height, screen_width, 3), 255, dtype=np.uint8)
    
    # Calculate position to center video in the right area with margin
    video_start_x = padding_width + video_margin + (video_area_width - new_video_w) // 2
    video_start_y = video_margin + (video_area_height - new_video_h) // 2
    
    # Draw a subtle border around the video area for visual appeal
    border_color = (220, 220, 220)  # Light gray border
    border_thickness = 2
    cv2.rectangle(fullscreen_canvas, 
                 (video_start_x - border_thickness, video_start_y - border_thickness),
                 (video_start_x + new_video_w + border_thickness, video_start_y + new_video_h + border_thickness),
                 border_color, border_thickness)
    
    # Place the video on the right side with margin
    fullscreen_canvas[video_start_y:video_start_y + new_video_h, 
                     video_start_x:video_start_x + new_video_w] = resized_frame
    
    # Draw text information on the left padding area - constrained within bounds
    text_color = (40, 140, 40)  # Modern dark green
    title_color = (30, 100, 200)  # Blue for title
    font = cv2.FONT_HERSHEY_DUPLEX  # More modern font
    
    # Title - "Polli Nova" on first line, "Feed" on second line (reduced size to fit)
    cv2.putText(fullscreen_canvas, "Polli Nova", (text_margin, 55),
               font, 1.2, title_color, 2)  # Reduced from 1.4 and thickness 3
    cv2.putText(fullscreen_canvas, "Feed", (text_margin, 90),
               font, 1.2, title_color, 2)  # Reduced from 1.4 and thickness 3
    
    # Stats section with consistent sizing and spacing - constrained within text area
    stats_start_y = 140
    stats_spacing = 40  # Reduced spacing to fit better
    stats_font_size = 0.8  # Reduced font size to ensure text fits
    stats_thickness = 2
    distance_color = (200, 100, 30)  # Orange color for distance
    
    # FPS
    cv2.putText(fullscreen_canvas, f"FPS: {fps:.1f}", (text_margin, stats_start_y),
               font, stats_font_size, text_color, stats_thickness)
    
    # Confidence threshold  
    cv2.putText(fullscreen_canvas, f"Conf: {conf_value:.2f}", (text_margin, stats_start_y + stats_spacing),
               font, stats_font_size, text_color, stats_thickness)  # Shortened "Confidence" to "Conf"
    
    # Number of objects detected
    cv2.putText(fullscreen_canvas, f"Objects: {len(detections)}", (text_margin, stats_start_y + (2 * stats_spacing)),
               font, stats_font_size, text_color, stats_thickness)
    
    # Distance measurement
    if distance_mm >= 0:
        if distance_mm < 1000:
            distance_text = f"Dist: {distance_mm}mm"  # Shortened "Distance" to "Dist"
        else:
            distance_text = f"Dist: {distance_mm/1000:.2f}m"
    else:
        distance_text = "Dist: N/A"
    
    cv2.putText(fullscreen_canvas, distance_text, (text_margin, stats_start_y + (3 * stats_spacing)),
               font, stats_font_size, distance_color, stats_thickness)
    
    # Distance threshold alert - positioned with its own space and smooth blinking
    if distance_mm >= 0 and distance_mm <= Config.DISTANCE_THRESHOLD_MM:
        alert_text = "Initialize Pollination"
        
        # Create smooth blinking effect using sine wave
        blink_intensity = (math.sin(time.time() * 3) + 1) / 2  # Oscillates between 0 and 1
        green_intensity = int(100 + (155 * blink_intensity))  # Varies from 100 to 255
        
        alert_color = (0, green_intensity, 0)  # Animated green color
        alert_y = stats_start_y + (5 * stats_spacing)  # Lower position with more space
        
        # Draw with increased boldness
        cv2.putText(fullscreen_canvas, alert_text, (text_margin, alert_y),
                   font, 1.0, alert_color, 3)  # Larger font and thicker text
    
    # Controls info at bottom of padding area - constrained within text bounds
    controls_y = screen_height - 120  # Moved up slightly to make room for alert text
    controls_header_color = (50, 50, 50)  # Dark gray for header
    controls_text_color = (80, 80, 80)   # Medium gray for items
    
    cv2.putText(fullscreen_canvas, "CONTROLS:", (text_margin, controls_y),
               font, 0.6, controls_header_color, 2)  # Slightly reduced size
    cv2.putText(fullscreen_canvas, "'q' - Quit", (text_margin, controls_y + 26),
               font, 0.5, controls_text_color, 1)  # Reduced size and spacing
    cv2.putText(fullscreen_canvas, "'c' - Toggle conf", (text_margin, controls_y + 46),
               font, 0.5, controls_text_color, 1)  # Shortened text to fit
    cv2.putText(fullscreen_canvas, "'s' - Screenshot", (text_margin, controls_y + 66),
               font, 0.5, controls_text_color, 1)  # Shortened text to fit  
    cv2.putText(fullscreen_canvas, "'f' - Fullscreen", (text_margin, controls_y + 86),
               font, 0.5, controls_text_color, 1)  # Shortened text to fit
    
    return fullscreen_canvas

def set_auto_exposure(camera_id=0):
    """Set camera to auto exposure mode"""
    try:
        subprocess.run([
            'v4l2-ctl', '-d', f'/dev/video{camera_id}', 
            '--set-ctrl', 'exposure_auto=3',
            '--set-ctrl', 'exposure_absolute=150'
        ], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        print("✓ Auto exposure enabled on startup")
        return True
    except subprocess.CalledProcessError as e:
        print(f"⚠ Failed to set auto exposure: {e}")
        return False
    except FileNotFoundError:
        print("⚠ v4l2-ctl not found - please install v4l-utils")
        return False

def check_camera_devices():
    """Check available camera devices"""
    print("\nChecking camera devices...")
    devices = []
    
    # Check V4L2 devices
    for i in range(10):
        device = f"/dev/video{i}"
        if os.path.exists(device):
            # Try to get device info
            try:
                result = subprocess.run(
                    ['v4l2-ctl', '-d', device, '--info'],
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=1
                )
                if 'usb' in result.stdout.lower():
                    devices.append({'id': i, 'type': 'USB', 'device': device})
                elif 'csi' in result.stdout.lower():
                    devices.append({'id': i, 'type': 'CSI', 'device': device})
                else:
                    devices.append({'id': i, 'type': 'Unknown', 'device': device})
            except:
                devices.append({'id': i, 'type': 'Unknown', 'device': device})
    
    if devices:
        print(f"Found {len(devices)} camera device(s):")
        for dev in devices:
            print(f"  - {dev['device']}: {dev['type']} camera")
    else:
        print("No camera devices found!")
    
    return devices

def main():
    print("\n" + "="*50)
    print("YOLOv5n TensorRT Detection - Jetson Nano")
    print("="*50)
    
    # Check cameras
    devices = check_camera_devices()
    if not devices:
        print("No cameras found! Please check your camera connection.")
        return
    
    # Performance mode commands removed (already enabled on system)
    
    # Load model
    try:
        detector = YOLOv5nTensorRT(Config.ENGINE_PATH)
    except Exception as e:
        print(f"Error loading model: {e}")
        return
    
    # Initialize distance sensor
    print("\nInitializing distance sensor...")
    distance_sensor = DistanceSensor()
    if distance_sensor.available:
        print("✓ Distance sensor ready")
    else:
        print("⚠ Distance sensor unavailable - will show N/A")
        print("  Install suggestion: pip3 install vl53l0x")
    
    # Open camera
    print(f"\nOpening camera {Config.CAMERA_ID}...")
    try:
        if Config.USE_THREADING:
            camera = OptimizedCamera(
                Config.CAMERA_ID, 
                Config.CAMERA_WIDTH, 
                Config.CAMERA_HEIGHT,
                Config.CAMERA_FPS
            )
            camera.start()
            time.sleep(2)
        else:
            cap = CameraManager.open_camera(
                Config.CAMERA_ID,
                Config.CAMERA_WIDTH,
                Config.CAMERA_HEIGHT,
                Config.CAMERA_FPS,
                Config.USE_GSTREAMER
            )
            if not cap.isOpened():
                raise RuntimeError("Failed to open camera")
        
        # Set auto exposure automatically on startup
        print("\nSetting auto exposure...")
        set_auto_exposure(Config.CAMERA_ID)
        
    except Exception as e:
        print(f"Camera error: {e}")
        return
    
    print("\nControls:")
    print("  'q' - Quit")
    print("  'c' - Toggle confidence")
    print("  's' - Save screenshot")
    print("  'm' - Manual auto exposure reset")
    print("  'f' - Toggle fullscreen (video on right, stats on left)")
    print("  'r' - Reset distance sensor errors")
    print(f"\nDistance threshold: {Config.DISTANCE_THRESHOLD_MM}mm (green 'Initialize Pollination' when within range)")
    print("-"*50 + "\n")
    
    fps_history = deque(maxlen=30)
    conf_values = [0.35, 0.45, 0.55, 0.6, 0.7, 0.8]
    conf_idx = 1
    fullscreen = False
    screen_width = 1920  # Default values, will be updated when toggling fullscreen
    screen_height = 1080
    
    # Create the window with proper settings for fullscreen capability
    cv2.namedWindow("YOLOv5n Detection", cv2.WINDOW_NORMAL)
    
    try:
        while True:
            start = time.time()
            
            # Get frame
            if Config.USE_THREADING:
                frame = camera.read()
                if frame is None:
                    continue
            else:
                ret, frame = cap.read()
                if not ret:
                    continue
            
            # Detect
            input_data, ratio, pad, orig_shape = detector.preprocess(frame)
            output = detector.infer(input_data)
            detections = detector.postprocess(
                output, conf_values[conf_idx], 
                Config.NMS_THRESHOLD, ratio, pad, orig_shape
            )
            
            # Read distance sensor
            distance_mm = distance_sensor.read_distance()
            
            # FPS
            fps_history.append(1.0 / (time.time() - start))
            fps = np.mean(fps_history)
            
            # Draw detections and create display frame
            if fullscreen:
                # In fullscreen mode, don't show overlay text on video, use separate layout
                frame_with_detections = draw_detections(frame, detections, fps, show_overlay_text=False)
                display_frame = create_fullscreen_layout(
                    frame_with_detections, detections, fps, conf_values[conf_idx], 
                    distance_mm, screen_width, screen_height
                )
            else:
                # In windowed mode, show overlay text on video as usual
                display_frame = draw_detections(frame, detections, fps, show_overlay_text=True)
                cv2.putText(display_frame, f"Conf: {conf_values[conf_idx]:.2f}",
                       (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                
                # Add distance in windowed mode too
                if distance_mm >= 0:
                    if distance_mm < 1000:
                        distance_text = f"Dist: {distance_mm}mm"
                    else:
                        distance_text = f"Dist: {distance_mm/1000:.2f}m"
                else:
                    distance_text = "Dist: N/A"
                cv2.putText(display_frame, distance_text, (10, 125),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 140, 60), 2)
                
                # Distance threshold alert for windowed mode - positioned lower with blinking
                if distance_mm >= 0 and distance_mm <= Config.DISTANCE_THRESHOLD_MM:
                    # Create smooth blinking effect using sine wave
                    blink_intensity = (math.sin(time.time() * 3) + 1) / 2  # Oscillates between 0 and 1
                    green_intensity = int(100 + (155 * blink_intensity))  # Varies from 100 to 255
                    
                    alert_color = (0, green_intensity, 0)  # Animated green color
                    cv2.putText(display_frame, "Initialize Pollination", (10, 170),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.8, alert_color, 3)  # Larger, bolder text
            
            cv2.imshow("YOLOv5n Detection", display_frame)
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('c'):
                conf_idx = (conf_idx + 1) % len(conf_values)
                print(f"Confidence: {conf_values[conf_idx]:.2f}")
            elif key == ord('s'):
                filename = f"detection_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
                cv2.imwrite(filename, display_frame)
                print(f"Saved: {filename}")
            elif key == ord('f'):
                fullscreen = not fullscreen
                if fullscreen:
                    # Get screen size for fullscreen
                    import tkinter as tk
                    root = tk.Tk()
                    screen_width = root.winfo_screenwidth()
                    screen_height = root.winfo_screenheight()
                    root.destroy()
                    
                    # Set fullscreen
                    cv2.setWindowProperty("YOLOv5n Detection", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
                    cv2.resizeWindow("YOLOv5n Detection", screen_width, screen_height)
                    print("✓ Fullscreen mode enabled - Video positioned on right, controls on left")
                else:
                    # Return to windowed mode
                    cv2.setWindowProperty("YOLOv5n Detection", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow("YOLOv5n Detection", Config.CAMERA_WIDTH, Config.CAMERA_HEIGHT)
                    print("✓ Windowed mode enabled")
            elif key == ord('m'):
                set_auto_exposure(Config.CAMERA_ID)
            elif key == ord('r'):
                distance_sensor.reset_errors()
                print("✓ Distance sensor errors reset")
    
    except KeyboardInterrupt:
        print("\nInterrupted")
    
    finally:
        print("\nCleaning up...")
        if Config.USE_THREADING:
            camera.stop()
        else:
            cap.release()
        distance_sensor.close()
        cv2.destroyAllWindows()
        print("✓ Done\n")

if __name__ == "__main__":
    main()