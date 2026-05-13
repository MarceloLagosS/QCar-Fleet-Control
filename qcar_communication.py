"""qcar_communications.py
This code provides diverse functions to create servers, connect
sockets and launching threads to manage sevreal processes.
Run as a script, this code enables a remote computer to receive
video streamings from QCar robot as a server using 
TCP/IP protocol from the socket library. The script 
allows to receive video frames from QCar units without 
needing the native Quanser libraries. 
"""

import socket
import numpy as np
import cv2
import struct
import threading
import pickle
import os
import argparse

def launch_thread(function:callable,args:tuple,threads:dict,thread_name:str=""):
    thread = threading.Thread(
        target=function,
        args=args,
        daemon=True
    )
    thread.start()
    if thread_name != "":
        print(f"[THREAD] Launching thread {thread_name}")
    threads[thread_name] = thread

def connect_to_server(SERVER:str,PORT:int):
    """
    A socket object is created, connecting to a given Server IP
    and a port. It returns the connected socket.
    """
    client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

    print("[WAITING] Connecting to server...")

    client.connect((SERVER, PORT))
    # except ConnectionResetError as c: 
    print(f"[ONLINE] Connected to server with IP {SERVER}!")

    return client


def create_server(SERVER:str,PORT:int):
    """
    This function creates socket object and binds
    it to a given Host IP and a port, creating a server.
    """
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    name = socket.gethostname()
    ip = socket.gethostbyname(name)
    server.bind((SERVER, PORT))
    server.listen()
    print("="*30)
    print(f"Server name: {name}")
    print(f"Server IP: {ip}")
    print("="*30)
    return server

def get_key_remote(conn:socket.socket,buffer):
    data = conn.recv(1024).decode()
    buffer += data
    print(data)
    while "\n" in buffer:
        line, buffer = buffer.split("\n", 1)

        cmd = line.strip()
        print(cmd)
    return buffer,cmd

def main():
    parser = argparse.ArgumentParser(description='Image reception system')
    parser.add_argument('--sessionName',type=str,default='session',help='Name of the footage session')
    parser.add_argument('--sampleRate',type=int,default=30,help='Number of frames sampled by second')
    # parser.add_argument('--ipHost', type=str, default='0.0.0.0', help='')
    parser.add_argument('--port', type=int, default=18805,help='')
    args = parser.parse_args()
    session_name = args.sessionName
    
    user_home = os.path.expanduser("~")
    os.chdir(os.path.join(user_home,"Downloads"))
    print(f"Current directory: {os.getcwd()}")
    # create a directory to store the frames
    try:
        os.mkdir(session_name)
    except FileExistsError as e:
        pass
    current_dir = os.path.join(os.getcwd(),session_name)
    os.chdir(current_dir)
    
    SERVER = socket.gethostbyname(socket.gethostname())
    PORT = args.port
    server = create_server(SERVER,PORT)
    server.settimeout(1)

    print("Awaiting connection...")

    try:
        running = True
        while running:
            try:
                conn, addr = server.accept()
                print("QCar connected from:", addr)

                try:
                    counter = 0
                    data = b''
                    while True:
                        size = struct.calcsize("Q")
                        while len(data) < size:
                            packet = conn.recv(4*1024)
                            if not packet:
                                break
                            data += packet
                        packed_msg_size = data[:size]
                        data = data[size:]
                        msg_size = struct.unpack("Q",packed_msg_size)[0]

                        while len(data) < msg_size:
                            data += conn.recv(4*1024)
                        frame_data = data[:msg_size]
                        data = data[msg_size:]
                        # frame = pickle.loads(frame_data)
                        img_array = np.frombuffer(frame_data, dtype=np.uint8)
                        frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)

                        # path = session_name+f"_{counter}"+".jpg"
                        # cv2.imwrite(path,frame)
                        # counter += 1
                        # print(f"Image saved at {current_dir}")

                        cv2.imshow("Qcar RealSense Cam",frame)
                        key = cv2.waitKey(1) & 0XFF
                        if key == ord('q'):
                            break
                except struct.error:
                    print("Connection lost. Awaiting for a new connection...")

                finally:
                    conn.close()
                    print("Client disconnected")
                    cv2.destroyAllWindows()

            except socket.timeout:
                continue
                # running = False 
                # print("Maximum timeout exceeded")

    except KeyboardInterrupt:
        print("\nServer stopped manually")
        running = False

    finally:
        server.close()
        cv2.destroyAllWindows()

# print(help(cv2.waitKey))
if __name__ == "__main__":
    main()