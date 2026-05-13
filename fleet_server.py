import os
import argparse
import struct
import socket
import threading
import json
from typing import Dict, Union

def create_server(args:argparse.Namespace):
    SERVER = socket.gethostbyname(socket.gethostname())
    PORT = args.port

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

def launch_thread(function:callable,args:tuple,thread_name:str=""):
    thread = threading.Thread(
        target=function,
        args=args,
        daemon=True
    )
    thread.start()
    if str != "":
        print(f"[THREAD] Launching thread {thread_name}")

def handle_robot(conn:socket.socket, addr:tuple,robots:dict,lock:threading.Lock):
    try:
        reading = True
        buffer = ""
        while reading:
            chunk = conn.recv(1024).decode()
            if not chunk:
                break

            buffer += chunk

            while "\n" in buffer:
                message, buffer = buffer.split("\n", 1)
                msg = json.loads(message)

                if msg["type"] == "register":
                    robot_id = msg["msg"]["id"]
                    robot_port = msg["msg"]["port"]
                    robot_name = msg["msg"]["name"]

                    with lock:
                        robots[robot_id] = {
                            "conn": conn,
                            "addr": addr,
                            "name": robot_name,
                            "ip": addr[0],
                            "port": robot_port
                        }

                    print(f"[QCAR REGISTERED] {robot_name}")

                    broadcast_peer_list(robots,lock)
                    n_connections = threading.active_count()
                    print(f"Current connections: {n_connections-1}")
                
                elif msg["type"] == "text":
                    text = msg["msg"]
                    print(f"[{addr[0]}]: {text}")
                    if text == "DISCONNECTED":
                        reading = False
                        
                    

        # Loop para mantener conexión

        

    except Exception as e:
        print(f"Error: {e}")

    finally:
        remove_robot(conn,robots,lock)
        conn.close()
        broadcast_peer_list(robots,lock)

def send_peer_list(conn:socket.socket,robots:dict):
    peer_list = [
        {
            "id": rid,
            "ip": info["ip"],
            "port": info["port"]
        }
        for rid, info in robots.items()
    ]

    msg = json.dumps({
        "type": "peer_list",
        "peers": peer_list
    })

    conn.sendall((msg + "\n").encode())

def broadcast_peer_list(robots:dict,lock:threading.Lock):
    with lock:
        for info in robots.values():
            try:
                send_peer_list(info["conn"], robots)
            except:
                pass

def remove_robot(conn:socket.socket,robots:Dict,lock:threading.Lock):
    with lock:
        for rid, info in list(robots.items()):
            if info["conn"] == conn:
                print(f"[DISCONNECTED] {info["name"]} disconnected")
                del robots[rid]
                break

def start_server(server:socket.socket):
    print("[LISTENING] Server is listening for connections...")
    
    robots = {}
    lock = threading.Lock()
    while True:
        try:
            conn, addr = server.accept()
            print(f"[NEW CONNECTION]  {addr}")

            launch_thread(handle_robot,(conn,addr,robots,lock),addr[0])
        except socket.timeout:
            continue

def send_message(client:socket.socket):
    msg = input("Send message:")
    msg = json.dumps({
        "type": "text",
        "msg": msg
    })
    client.sendall((msg+"\n").encode())

def main():
    print("[STARTING] Server is starting...")
    parser = argparse.ArgumentParser(description='QCar Swarm Coordination Server')
    # parser.add_argument('--ipHost',type=str,default='0.0.0.0',help='')
    parser.add_argument('--port',type=int,default=5000,help='')
    args = parser.parse_args()
    server = create_server(args)
    server.settimeout(1)
    try:
        start_server(server)
    except KeyboardInterrupt:
        print("\n[TERMINATED] Server stopped manually")
    finally:
        server.close()

if __name__ == "__main__":
    main()