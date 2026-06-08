Files:
- fleet_server.py: runs a server instance used to coordinate and establish P2P connections between several QCar units.
- qcar_unit.py: manages QCar movement, sensors reading and communications with other units. 
- qcar_communication:.py provides several funcions to create server and client instances and launching threads for any needed task.
- qcar_control.py: allows remote control of the QCar using keys on the terminal while transmitting video from the frontal camera.
- qcar_cellphone_control.py: controls QCar movement based on the linear velocity and inclinetion of a linked cellphone device.
