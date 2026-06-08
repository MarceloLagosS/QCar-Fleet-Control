import requests
import time
import numpy as np
import argparse
import threading
from typing import Union, Dict
from pal.products.qcar import QCar, IS_PHYSICAL_QCAR, QCarGPS
from hal.utilities.control import PID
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
        myCar.read_write_std(control["throttle"], control["steering"], LEDs)
        print(f"\rThrottle: {control['throttle']:.2f}\tSteering: {control['steering']:.2f}\tLinear Velocity: {myCar.motorTach:.2f}",end="")
        time.sleep(0.005)

def deadzone(x, threshold=1.0):
    if np.abs(x) < threshold:
        return 0.0
    return x

def static_control(accX,accY,accZ,gyrX,pitch,alpha,sampleTime,MIN_PITCH,MIN_A):
    pitch_acc = np.degrees(np.arctan2(accY, np.sqrt(accX**2 + accZ**2)))
    pitch_gyr = pitch + np.degrees(gyrX) * sampleTime

    pitch_f = alpha * pitch_gyr + (1 - alpha) * pitch_acc
    a_f = accX
    
    pitch_f = deadzone(pitch_f,MIN_PITCH)
    a_f = deadzone(a_f,MIN_A)

    return pitch_f,a_f

def hamilton_prod(q1:np.array,q2:np.array):
    """
    Calculates the Hamilton product of 2 quaternions
    """
    prod = np.array([
       q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3],
       q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2],
       q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1],
       q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0],
    ])
    return prod

def error_function(q,d,S_s):
    """
    f(q,d,S_s) = q* d q - S_s
    where:
    - q: orientation of the sensor
    - q*: conjugate of q
    - d: reference in the Earth frame
    - S_s: measured direction in the sensor frame
    """
    f = np.array([
        0,
        2*d[1]*(0.5-q[2]**2-q[3]**2)+2*d[2]*(q[0]*q[3]+q[1]*q[2])+2*d[3]*(q[1]*q[3]-q[0]*q[2])-S_s[1],
        2*d[1]*(q[1]*q[2]-q[0]*q[3])+2*d[2]*(0.5-q[1]**2-q[3]**2)+2*d[3]*(q[0]*q[1]-q[2]*q[3])-S_s[2],
        2*d[1]*(q[0]*q[2]-q[1]*q[3])+2*d[2]*(q[2]*q[3]+q[0]*q[1])+2*d[3]*(0.5-q[1]**2-q[2]**2)-S_s[3],
    ])
    return f

# def J_error_function(q:np.array,d:np.array):
#     J = np.array([
#         [2*d[2]*q[3]-2*d[3]*q[2], 2*d[2]*q[2]+2*d[3]*q[3], -4*d[1]*q[2]+2*d[2]*q[1]-2*d[3]*q[0],-4*d[1]*q[3]+2*d[2]*q[0]+2*d[3]*q[1]],
#         [-2*d[1]*q[3]+2*d[3]*q[1], 2*d[1]*q[2]-4*d[2]*q[1]+2*d[3]*q[0], 2*d[1]*q[1]+2*d[3]*q[3]],
#         [2*d[1]*q[2]-2*d[2]*q[1]],
#     ])

def madgwick_filter(data,q:np.array):
    """
    WORK IN PROGRESS
    """
    accX = data["accX"]["buffer"][0]
    accY = data["accY"]["buffer"][0]
    accZ = data["accZ"]["buffer"][0]
    gyrX = data["gyrX"]["buffer"][0]
    gyrY = data["gyrY"]["buffer"][0]
    gyrZ = data["gyrZ"]["buffer"][0]
    magX = data["magX"]["buffer"][0]
    magY = data["magY"]["buffer"][0]
    magZ = data["magZ"]["buffer"][0]

    w = np.array([0,gyrX,gyrY,gyrZ])
    a = np.array([0,accX,accY,accZ])
    m = np.array([0,magX,magY,magZ])

    a_norm = a / np.linalg.norm(a)
    m_norm = m / np.linalg.norm(m)

    d_quaternion = np


def control_by_movement():
    pid = PID(Kp=1,Ki=1,Kd=1)

def main():
    parser = argparse.ArgumentParser(description='QCar control by cellphone rotation')
    parser.add_argument('--ip', type=str, default='10.0.5.55', help='Cellphone IP')
    parser.add_argument('--port', type=int, default=8080,help='Port where raw sensors lectures are delivered')
    args = parser.parse_args()
    IP = args.ip
    PORT = args.port

    url = f"http://{IP}:{PORT}/get?accX&accY&accZ&gyrX&gyrY&gyrZ"
    session = requests.Session()
    sampleRate = 100
    sampleTime = 1/sampleRate

    alpha = 0.98  # suavizado fuerte
    pitch_f = 0.0
    roll_f = 0.0
    yaw_f = 0.0

    if not IS_PHYSICAL_QCAR:
        import qlabs_setup
        qlabs_setup.setup()

    # Movement calibration 
    MAX_THROTTLE = 0.2
    MAX_STEERING = 0.6

    MIN_PITCH = 1 # degrees
    MAX_PITCH = 31 
    k_pitch = MAX_THROTTLE/(MAX_PITCH - MIN_PITCH)

    MIN_ROLL = 10 # degrees
    MAX_ROLL = 40 
    k_roll = MAX_STEERING/(MAX_ROLL - MIN_ROLL)

    MIN_A = 4.0 # m/s**2
    MAX_A = 9.0
    k_a = MAX_STEERING/(MAX_A - MIN_A)

    MIN_V = 0.01 # m/s
    MAX_V = 0.2
    k_v = MAX_THROTTLE/(MAX_V - MIN_V)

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
        v_cel = 0
        a = 0.1
        acc_cel_y = 0
        acc_cel_z = 0

        samples = []
        sign = 0
        backlash = False 
        while True:
            try:
                t_i = time.time()
                r = session.get(url,timeout=1)
                if r.status_code != 200:
                    print("HTTP error:", r.status_code)
                    continue

                if not r.text.strip():
                    print("Empty response")
                    continue

                data = r.json()["buffer"]
                accX = data["accX"]["buffer"][0]
                accY = data["accY"]["buffer"][0]
                accZ = data["accZ"]["buffer"][0]
                gyrX = data["gyrX"]["buffer"][0]
                gyrY = data["gyrY"]["buffer"][0]
                gyrZ = data["gyrZ"]["buffer"][0]
                pitch_acc = np.degrees(np.arctan2(accY, np.sqrt(accX**2 + accZ**2)))
                pitch_gyr = pitch_f + np.degrees(gyrX) * sampleTime

                roll_acc = np.degrees(np.arctan2(accX, np.sqrt(accY**2 + accZ**2)))
                roll_gyr = roll_f + np.degrees(gyrZ) * sampleTime

                # yaw_acc = np.degrees(np.arctan2(accZ, np.sqrt(accX**2 + accY**2)))
                # yaw_gyr = yaw_f + np.degrees(gyrY) * sampleTime
                
                # Apply complementary filter
                pitch_f = alpha * pitch_gyr + (1 - alpha) * pitch_acc
                roll_f = alpha * roll_gyr + (1 - alpha) * roll_acc
                # yaw_f = alpha * yaw_gyr + (1 - alpha) * yaw_acc
                
                # print(f"\rPitch: {pitch_f:.4f}",end="")
                # print(f"\rRoll: {roll_f:.4f}",end="")
                # print(f"\rYaw: {yaw_f:.4f}",end="")
                # print(f"\rPitch: {pitch_f:.4f}\tRoll: {roll_gyr:.4f}",end="")

    
                gravity_y = 9.81 * np.sin(np.radians(pitch_f))
                # gravity_z = np.sqrt(9.81 ** 2 - gravity_y ** 2) #* np.cos(np.degrees(roll_f))

                linear_acc_y = accY - gravity_y
                # linear_acc_z = accZ - gravity_z
                # print(f"\rY: {accY:.4f}\t{gravity_y:.4f}\t{linear_acc_y:.4f}\t{pitch_f:.4f}",end="")

                acc_cel_y = a * linear_acc_y + (1 - a) * acc_cel_y
                # acc_cel_z = a * linear_acc_z + (1 - a) * acc_cel_z
                
                acc_cel_y = deadzone(acc_cel_y,0.05)
                # acc_cel_z = deadzone(acc_cel_z,0.3)

                samples.append(acc_cel_y)

                if acc_cel_y != 0 and np.abs(sign - np.sign(acc_cel_y)) == 1: # Backlash detected
                    backlash = True
                if - np.sign(acc_cel_y) == sign and sign != 0: # Movement starts
                    backlash = False

                if backlash and acc_cel_y != 0:
                    sign = np.sign(acc_cel_y)

                # if not backlash and acc_cel_y == 0: # QCar stops
                #     sign = np.sign(acc_cel_y)
                    # print("Stopped")

            
                if not backlash:    
                    # print(f"[{len(samples)}] Linear acceleration: {acc_cel_y:.5f}")
                    if acc_cel_y == 0:
                        v_cel = 0
                    else:
                        v_cel -= acc_cel_y * sampleTime
                    sign = np.sign(acc_cel_y)

                v_cel *= 0.95 # damping
                a_f = accX
                a_f = deadzone(a_f,MIN_A)

                throttle = np.clip(k_v * (np.clip(v_cel,-MAX_V,MAX_V) - np.sign(v_cel) * MIN_V) + np.sign(v_cel) * 0.08,-MAX_THROTTLE,MAX_THROTTLE)
                steering = np.clip(k_a * (np.clip(a_f,-MAX_A,MAX_A) - np.sign(a_f) * MIN_A),-MAX_STEERING,MAX_STEERING)
                # steering = np.clip(k_roll * (np.clip(roll_f,-MAX_ROLL,MAX_ROLL) - np.sign(roll_f) * MIN_ROLL),-MAX_STEERING,MAX_STEERING)
                control["throttle"] = 0.8 * control["throttle"] + 0.2 * throttle
                control["steering"] = steering
                c = control["throttle"]
                # print(f"\rLinear velocity: {v_cel:.5f}\tAccY: {acc_cel_y:.4f}\tAccZ: {acc_cel_z:.4f}",end="")

                # pitch_f, a_f = static_control(accX,accY,accZ,alpha,sampleTime,MIN_PITCH,MIN_A)

                dt = elapsed_time(t_i)
                time.sleep(sampleTime - dt % sampleTime)
            except requests.exceptions.ReadTimeout:
                print("\nTimeout")
            #     # myCar.terminate()

            except requests.exceptions.ConnectionError:
                print("Connection lost")
                continue
                # myCar.terminate()
            # except requests.exceptions.ConnectTimeout:
            #     continue

            except ValueError:
                print("Invalid JSON:", r.text[:100])
                continue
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