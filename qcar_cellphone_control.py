import requests
import time
import numpy as np
import argparse
import threading
from typing import Union, Dict
from pal.products.qcar import QCar, IS_PHYSICAL_QCAR, QCarGPS
from qcar_communication import launch_thread

def elapsed_time(startTime):
    return time.time() - startTime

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

def deadzone(x, threshold=1.0):
    if np.abs(x) < threshold:
        return 0.0
    return x

def main():
    parser = argparse.ArgumentParser(description='QCar control by cellphone rotation')
    parser.add_argument('--ip', type=str, default='10.0.5.55', help='Cellphone IP')
    parser.add_argument('--port', type=int, default=8080,help='Port where raw sensors lectures are delivered')
    args = parser.parse_args()
    IP = args.ip
    PORT = args.port

    url = f"http://{IP}:{PORT}/get?accX&accY&accZ&gyrX&gyrY&gyrZ"
    # url = "http://192.168.1.82:8080/get?accX&accY&accZ"
    session = requests.Session()
    sampleRate = 50
    sampleTime = 1/sampleRate

    alpha = 0.98  # suavizado fuerte
    pitch_f = 0.0
    roll_f = 0.0
    yaw_f = 0.0
    v_f = 0.0

    if not IS_PHYSICAL_QCAR:
        import qlabs_setup
        qlabs_setup.setup()
    MAX_THROTTLE = 0.2
    MAX_STEERING = 0.6
    MIN_PITCH = 1 # degrees
    MAX_PITCH = 31 
    k_pitch = MAX_THROTTLE/(MAX_PITCH - MIN_PITCH)
    # MIN_ROLL = 30 # degrees
    # MAX_ROLL = 60 
    # k_roll = MAX_STEERING/(MAX_ROLL - MIN_ROLL)
    MIN_A = 2.0 # m/s**2
    MAX_A = 8.0
    k_a = MAX_STEERING/(MAX_A - MIN_A)

    # Initialize services
    myCar = QCar(readMode=1, frequency=200,pwmLimit=MAX_THROTTLE)
    # gps = QCarGPS(calibrate=False)
    # gps.terminate()
    control = {
        "throttle": 0.0,
        "steering": 0.0,
    }

    threads = {}
    running_flag = {"running": True}

    
    try:
        LEDs = np.array([0, 0, 0, 0, 0, 0, 1, 1])
        launch_thread(control_loop,(myCar,control,LEDs,running_flag),threads=threads)
        while True:
            try:
                t_i = time.time()
                r = session.get(url)
                data = r.json()["buffer"]
                accX = data["accX"]["buffer"][0]
                accY = data["accY"]["buffer"][0]
                accZ = data["accZ"]["buffer"][0]
                gyrX = data["gyrX"]["buffer"][0]
                gyrY = data["gyrY"]["buffer"][0]
                gyrZ = data["gyrZ"]["buffer"][0]

                pitch_acc = np.degrees(np.arctan2(accY, np.sqrt(accX**2 + accZ**2)))
                roll_acc  = np.degrees(np.arctan2(accX, np.sqrt(accY**2 + accZ**2)))
                pitch_gyr = pitch_f + np.degrees(gyrX) * sampleTime
                roll_gyr = roll_f + np.degrees(gyrZ) * sampleTime

                pitch_f = alpha * pitch_gyr + (1 - alpha) * pitch_acc
                roll_f  = alpha * roll_gyr  + (1 - alpha) * roll_acc
                a_f = accX
                
                print(f"\r{v_f}",end="")
                pitch_f = deadzone(pitch_f,MIN_PITCH)
                # roll_f = deadzone(roll_f,MIN_ROLL)
                a_f = deadzone(a_f,MIN_A)
                throttle = np.clip(- k_pitch * (np.clip(pitch_f,-MAX_PITCH,MAX_PITCH) - np.sign(pitch_f) * MIN_PITCH),-MAX_THROTTLE,MAX_THROTTLE)
                control["throttle"] = throttle
                steering = np.clip(k_a * (np.clip(a_f,-MAX_A,MAX_A) - np.sign(a_f) * MIN_A),-MAX_STEERING,MAX_STEERING)
                control["steering"] = steering

                print(f"\rPitch: {pitch_f:.2f}\tAcceleration X: {a_f:.2f}\tThrottle: {throttle:.2f}\tSteering: {steering:.2f}",end="")
                dt = time.time() - t_i
                time.sleep(sampleTime - dt % sampleTime)
            # except requests.exceptions.Timeout:
            #     print("Timeout")
            #     # myCar.terminate()

            except requests.exceptions.ConnectionError:
                print("Connection lost")
                # myCar.terminate()
    except KeyboardInterrupt:
        print("\nQCar control finished")
    finally:
        running_flag["running"] = False
        for t in threads.values():
            t.join()
        myCar.terminate()
        # gps.terminate()

if __name__ == "__main__":
    main()