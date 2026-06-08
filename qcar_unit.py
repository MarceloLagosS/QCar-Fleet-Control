import socket
import threading
import argparse 
import os
import json
import uuid
import time
import asyncio
from typing import Union, qqqqDict
# from qcar_control import get_key
from qcar_communication import connect_to_server, create_server, launch_thread
from pal.products.qcar import QCar, IS_PHYSICAL_QCAR, QCarRealSense, QCarCameras, QCarGPS

def get_robot_id():
    """
    Return a ID stored on a txt file. If the files does not exist,
    generates a random ID and creates a txt file to save it.
    """
    if os.path.exists("robot_id.txt"):
        with open("robot_id.txt", "r") as f:
            return f.read().strip()
    else:
        rid = str(uuid.uuid4())
        with open("robot_id.txt", "w") as f:
            f.write(rid)
        return rid

def send_robot_id(client:socket.socket,port:int,name:str):
    """
    Send the ID, name and port of the QCar to a server connected to a given 
    client. The QCar's IP is identified by the server once it accepts the
    connection.
    """
    id = get_robot_id()
    robot_data = {
            "id": id,
            "name": name,
            "port": port
    }

    msg = json.dumps({
        "type": "register",
        "msg": robot_data
    })

    client.sendall((msg + "\n").encode())
    print("[SENDED] Robot ID sended")

def receive_peer_list(client:socket.socket,peers:dict,lock:threading.Lock):
    """
    The QCar receives bits from a server, which are decoded
    as JSON texts. Information is retrieved according to the
    message "type" attribute.
    """
    buffer = ""
    while True:
        chunk = client.recv(1024).decode()
        if not chunk:
            break

        buffer += chunk
        
        while "\n" in buffer:
            message, buffer = buffer.split("\n", 1)
            msg = json.loads(message)

            if msg["type"] == "peer_list":
                peer_list = msg["peers"]
                for i in range(len(peer_list)):
                    id = peer_list[i]["id"]
                    robot_id = get_robot_id()
                    with lock:
                        # if the peer is not registered and it is not the robot itself
                        if id not in peers and id != robot_id: 
                            IP = peer_list[i]["ip"]
                            PORT = peer_list[i]["port"]
                            peer = connect_to_peer(IP,PORT)
                            peers[id] = {
                                "conn": peer,
                                "ip": IP,
                                "port": PORT
                            }

                print(f"\n[UPDATE] Peer list updated")
                for peer in list(peers.keys()):
                    print(peer)
            elif msg["type"] == "text":
                text = msg["msg"]
                print(f"[MAIN SERVER]: {text}")


def accept_peers(server:socket.socket,peers:dict,threads:dict,lock:threading.Lock):
    """
    A function that receives a server, accepts connections from 
    QCar clients and launches a thread for each to manage communications
    tasks.
    """
    print("[LISTENING] QCar is listening for peers...")
    while True:
        conn, addr = server.accept()
        print(f"[NEW CONNECTION] Peer connected from {addr}")
        
        launch_thread(handle_peer, (conn, addr, peers, lock),threads)

def connect_to_peer(IP:str,PORT:int):
    """
    Establish communication to a peer server binded to a given
    IP and PORT. Return the client socket.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((IP, PORT))

    # launch_thread(handle_server, (sock, peer["ip"]))
    return sock

def handle_peer(conn:socket.socket,addr:tuple,peers:dict,lock:threading.Lock):
    buffer = ""

    reading = True
    while reading:
        try:
            chunk = conn.recv(1024).decode()
            if not chunk:
                break

            buffer += chunk

            while "\n" in buffer:
                message, buffer = buffer.split("\n", 1)

                msg = json.loads(message)
                if msg["type"] == "text":
                    text = msg["msg"]
                    print(f"[{addr[0]}]: {text}")
                    if text == "DISCONNECTED":
                        reading = False
                # process_peer_message(msg, conn)

        except:
            print("The boss of this family told you you're gonna be Santa Claus!")
            break
        finally:
            print("Oh, oh...")
            remove_peer(conn,peers,lock)
            conn.close()

def remove_peer(conn:socket.socket,peers:dict,lock:threading.Lock):
    with lock:
        for rid, info in list(peers.items()):
            if info["conn"] == conn:
                print(f"[DISCONNECTED] {rid} disconnected")
                del peers[rid]
                break
            
def handle_server():
    pass
def send_message(client:socket.socket):
    """
    Receives a manual input, generate a JSON texts and send it.
    """
    msg = input("Send message:")
    msg = json.dumps({
        "type": "text",
        "msg": msg
    })
    client.sendall((msg+"\n").encode())

def elapsed_time(startTime):
    return time.time() - startTime

def read_position(gps:QCarGPS,sampleTime:Union[float,int],running_flag:Dict[str,bool]):
    while running_flag["running"]:
        t_i = time.time()
        gps.readGPS()
        print(f"\r Position: {gps.position}    ",end="")
        dt = elapsed_time(t_i)
        time.sleep(sampleTime - dt % sampleTime)
def main():
    parser = argparse.ArgumentParser(description='Multiagent System QCar Unit')
    parser.add_argument('--ipServer',type=str,default='10.0.5.55',help='Sever IP adress')
    parser.add_argument('--port',type=int,default=5000,help='')
    parser.add_argument('--robotName',type=str,default="QCar",help='')
    parser.add_argument('--sampleRate',type=int,default=100,help='GPS sample rate')
    args = parser.parse_args()
    
    # if not IS_PHYSICAL_QCAR:
    #     import qlabs_setup
    #     qlabs_setup.setup()

    sampleRate = 200
    # fps = args.sampleRate
    # myCar = QCar(readMode=1, frequency=sampleRate)
    gps = QCarGPS(calibrate=True)
    SERVER = args.ipServer
    PORT = args.port
    NAME = args.robotName
    sampleRate = args.sampleRate
    sampleTime = 1/sampleRate

    # Create its own server
    server = create_server('0.0.0.0',PORT)

    # Connect to main server
    client = connect_to_server(SERVER,5000)

    peers = {}
    threads = {}
    lock = threading.Lock()
    running_flag = {"running":True}

    # Manage thread with Main Server
    launch_thread(receive_peer_list,(client,peers,lock),threads,"main_server")
    launch_thread(read_position,(gps,sampleTime,running_flag),threads=threads)
    
    send_robot_id(client,PORT,NAME)
    
    try:
        accept_peers(server,peers,threads,lock)
        # read_position(gps,sampleTime)
        
        

            # msg = input("Send message:")
            # if msg.lower() == "za warudo":
            #     break
            # else:
            #     msg = json.dumps({
            #         "type": "text",
            #         "msg": msg
            #     })
            #     client.sendall((msg+"\n").encode())
    except KeyboardInterrupt:
        print("[DISCONNECTED] Connection with server has been mannually terminated")
    
    except ConnectionResetError:
        pass

    finally:
        # Terminate the GPS client
        gps.terminate()
        msg = json.dumps({
                    "type": "text",
                    "msg": "DISCONNECTED"
                })
        for peer in peers.values():
            peer["conn"].sendall((msg+ "\n").encode())
            peer["conn"].close()

if __name__ == "__main__":
    main()