import numpy as np
import time
import sys
import tty
import termios
import select
import os
import argparse
import threading
from typing import Union, Dict
from datetime import datetime
from pal.products.qcar import QCar, IS_PHYSICAL_QCAR, QCarRealSense, QCarCameras, QCarGPS
from camera_stream import video_stream_loop, save_img
from qcar_communication import connect_to_server, launch_thread, create_server, get_key_remote

def elapsed_time(startTime):
    return time.time() - startTime

def get_key(settings, timeout=0.02):

    tty.setraw(sys.stdin.fileno())

    rlist, _, _ = select.select([sys.stdin], [], [], timeout)

    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''

    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    return key
def instructions():
    print("\n" + "="*60)
    print("  ✅ Ready! Use WASD KEYS")
    print("="*60)
    print("  W/S = Speed up/down")
    print("  A/D = Steer left/right")
    print("  SPACE = Stop")
    print("  R = Readings")
    print("  F = Intel RealSense")
    print("  1 = Right CSI")
    print("  2 = Back CSI")
    print("  3 = Front CSI")
    print("  4 = Left CSI")
    print("  Q = Quit")
    print("  I = Instructions")
    print("="*60)

def read_position(gps:QCarGPS,sampleTime:Union[float,int],running_flag:Dict[str,bool]):
    while running_flag["running"]:
        t_i = time.time()
        gps.readGPS()
        print(f"\r Position: {gps.position}    ",end="")
        
        # print(f"\r Angle: {gps.angles[0]:.2f} Distance: {gps.distances[0]:.2f}    ",end="")
        dt = elapsed_time(t_i)
        
        time.sleep(sampleTime - dt%sampleTime)

def control_loop(myCar:QCar, control:dict, LEDs:list, running_flag:Dict[str,bool]):
    while running_flag["running"]:
        myCar.write(control["throttle"], control["steering"], LEDs)
        time.sleep(0.005)


def main():
    parser = argparse.ArgumentParser(description='Image transmission system')
    parser.add_argument('--fps',type=int,default=30,help='Number of frames sampled by second')
    parser.add_argument('--ip', type=str, default='10.0.5.55', help='IP of the server where the frames will be sent')
    parser.add_argument('--port', type=int, default=18805,help='')
    parser.add_argument('--mode',type=str,default="pc",help='Control device from commands for QCar are sent')
    parser.add_argument('--dirName', type=str,default='session',help='Name of the directory to store the images' )
    args = parser.parse_args()
    if not IS_PHYSICAL_QCAR:
        import qlabs_setup
        qlabs_setup.setup()

    dir_name = args.dirName
    user_home = os.path.expanduser("~")
    DATASET_PATH = os.path.join(user_home,"Downloads",dir_name)
    try:
        os.makedirs(DATASET_PATH)
    except FileExistsError as e:
        pass

    # save terminal settings
    settings = termios.tcgetattr(sys.stdin)
    
    # Initialize
    SERVER = args.ip
    PORT = args.port
    MODE = args.mode
    if MODE == "pc":
        # save terminal settings
        settings = termios.tcgetattr(sys.stdin)
    elif MODE == "cel":
        server = create_server("0.0.0.0",5000)
        print("[LISTENING] Waiting for connection...")
        conn, addr = server.accept()
        print("[CONNECTED] Device connected from: ", addr)

    client = connect_to_server(SERVER,PORT)

    sampleRate = 100
    sampleTime = 1/sampleRate
    fps = args.fps

    # Initialize services
    MAX_THROTTLE = 0.3
    MAX_STEERING = 0.6
    myCar = QCar(readMode=1, frequency=200,pwmLimit=MAX_THROTTLE)
    gps = QCarGPS(calibrate=True)
    myCam = QCarRealSense(mode='RGB, Depth, IR',
        frameWidthRGB=640,
        frameHeightRGB=480,
        frameRateRGB=fps,
        frameWidthDepth=640, # 1280 by default
        frameHeightDepth=480, # 720 by default
        frameRateDepth=fps,
        frameWidthIR=640, # 1280 by default
        frameHeightIR=480, # 720 by default
        frameRateIR=fps,
    )
    cameras = QCarCameras(
        frameWidth=640,
        frameHeight=480,
        frameRate=fps,
        enableBack=True,
        enableFront=True,
        enableLeft=True,
        enableRight=True,
    )

    control = {
        "throttle": 0.0,
        "steering": 0.0,
    }

    threads = {}
    running_flag = {"running": True}
    
    currentCam = {"cam": myCam,"mode":"RGB"}
    launch_thread(video_stream_loop,(currentCam,client,running_flag),threads=threads,thread_name=f"cameras stream")
    launch_thread(read_position,(gps,sampleTime,running_flag),threads=threads)

    running = True
    instructions()

    t0 = time.time()
    
    try:
        LEDs = np.array([0, 0, 0, 0, 0, 0, 1, 1])
        launch_thread(control_loop,(myCar,control,LEDs,running_flag),threads=threads)
        while running:
            start = time.time()
            key = get_key(settings,timeout=0.001)

            if key == "w": # Accelerate
                control["throttle"] = min(control["throttle"] + 0.01, MAX_THROTTLE)
                print(f"\r  Speed: {control['throttle']:.2f}  Turn: {control['steering']:.1f}    ", end="")
            elif key == "s": # Brake
                control["throttle"] = max(control["throttle"] - 0.01, -0.2)
                print(f"\r  Speed: {control['throttle']:.2f}  Turn: {control['steering']:.1f}    ", end="")
            elif key == "d": # Turn right
                control["steering"] = max(control["steering"] - 0.1, - MAX_STEERING)
                print(f"\r  Speed: {control['throttle']:.2f}  Turn: {control['steering']:.1f}    ", end="")
            elif key == "a": # Turn lef
                control["steering"] = min(control["steering"] + 0.1, MAX_STEERING)
                print(f"\r  Speed: {control['throttle']:.2f}  Turn: {control['steering']:.1f}    ", end="") 
            elif key == " ":
                control["throttle"] = 0.0
                control["steering"] = 0.0
                print(f"\r  Speed: {control['throttle']:.2f}  Turn: {control['steering']:.1f}    ", end="")
            elif key == "r":
                myCar.read()
                print(
                    f'time: {elapsed_time(t0):.2f}'
                    + f', Accelerometer: {myCar.accelerometer}'
                    + f', Gyroscope: {myCar.gyroscope}'
                    + f', Linear Speed: {myCar.motorTach}'
                )
            elif key == "e":
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                filename= f"{dir_name}_{timestamp}.jpg"
                filepath = os.path.join(DATASET_PATH, filename)
                save_img(myCam,filepath)
                print(f"Image saved as {filepath}")
            elif key == "f":
                currentCam["cam"] = myCam
                currentCam["mode"] = "RGB"
                print("Streaming Intel RealSense Cam (RGB mode)")
            elif key == "g":
                currentCam["cam"] = myCam
                currentCam["mode"] = "PX"
                print("Streaming Intel RealSense Cam (Depth PX mode)")
            elif key == "h":
                currentCam["cam"] = myCam
                currentCam["mode"] = "M"
                print("Streaming Intel RealSense Cam (Depth M mode)")
            elif key == "j":
                currentCam["cam"] = myCam
                currentCam["mode"] = "R"
            elif key == "k":
                currentCam["cam"] = myCam
                currentCam["mode"] = "L"
            elif key == "1":
                currentCam["cam"] = cameras.csi[0]
                print("Streaming CSI0 Cam")
            elif key == "2":
                currentCam["cam"] = cameras.csi[1]
                print("Streaming CSI1 Cam")
            elif key == "3":
                currentCam["cam"] = cameras.csi[2]
                print("Streaming CSI2 Cam")
            elif key == "4":
                currentCam["cam"] = cameras.csi[3]
                print("Streaming CSI3 Cam")
            elif key == "q":
                running = False
                print(f"\nTest finished at {elapsed_time(t0):.2f} s.")
            elif key == "i":
                instructions()

            if control["steering"] > 0.15:
                LEDs[0] = 1
                LEDs[2] = 1
            elif control["steering"] < -0.15:
                LEDs[1] = 1
                LEDs[3] = 1
            if control["throttle"] < 0:
                LEDs[5] = 1
            dt = elapsed_time(start)
            # time.sleep(sampleTime - dt % sampleTime)
    except KeyboardInterrupt:
        print("\nQCar control finished")
        myCar.terminate()
        gps.terminate()
        myCam.terminate()
        cameras.terminate()
        client.close()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        running_flag["running"] = False
        for t in threads.values():
            t.join()
    myCar.terminate()
    gps.terminate()
    myCam.terminate()
    cameras.terminate()
    client.close()
        
if __name__ == "__main__":
    main()