import pyrealsense2 as rs
import numpy as np
import cv2
import subprocess
import threading
import time

SERIAL = "352122274210"

# ========== 配置：双流持续运行 ==========
pipeline = rs.pipeline()
config = rs.config()
config.enable_device(SERIAL)
config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
pipeline.start(config)

# ========== RGB 推流线程（持续） ==========
def rgb_streamer():
    ffmpeg = subprocess.Popen([
         'ffmpeg', '-y', '-f', 'rawvideo', '-vcodec', 'rawvideo',
    '-pix_fmt', 'bgr24', '-s', '1280x720', '-r', '30', '-i', '-',
    '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-preset', 'ultrafast',
    '-tune', 'zerolatency',
    '-g', '30',
    '-x264opts', 'repeat-headers=1',  # 每个 GOP 重复 SPS/PPS
    '-f', 'mpegts', '-tune', 'zerolatency', 'udp://192.168.1.193:18080/'
    ], stdin=subprocess.PIPE)
    
    while streaming:
        frames = pipeline.wait_for_frames()
        color = frames.get_color_frame()
        if color:
            img = np.asanyarray(color.get_data())
            ffmpeg.stdin.write(img.tobytes())
    
    ffmpeg.stdin.close()
    ffmpeg.wait()

# ========== 深度按需接口 ==========
def get_depth_frame():
    """非阻塞取最新深度帧"""
    frames = pipeline.poll_for_frames()  # 不等待，有就拿
    if frames:
        depth = frames.get_depth_frame()
        if depth:
            return np.asanyarray(depth.get_data())
    return None

def get_depth_blocking():
    """阻塞等待深度帧"""
    frames = pipeline.wait_for_frames()
    depth = frames.get_depth_frame()
    if depth:
        return np.asanyarray(depth.get_data())
    return None

# ========== 主控 ==========
streaming = True
rgb_thread = threading.Thread(target=rgb_streamer)
rgb_thread.start()

print("RGB 推流中... 深度可按需调用")
print("调用 get_depth_frame() 或 get_depth_blocking()")

# 示例：每 5 秒取一次深度
try:
    for i in range(10):
        time.sleep(5)
        d = get_depth_blocking()
        if d is not None:
            center = d[d.shape[0]//2, d.shape[1]//2]
            print(f"[{i+1}] 深度中心距离: {center} mm")
        else:
            print(f"[{i+1}] 未获取深度")
except KeyboardInterrupt:
    pass

streaming = False
rgb_thread.join()
pipeline.stop()
