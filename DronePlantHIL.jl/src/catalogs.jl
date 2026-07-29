const THRUST_CMD_MESSAGES = CP.CanMessage[
    CP.CanMessage(
        "DroneThrustCmd",
        CP.CanId(3, 0xFF, 0x01, 0x10),
        CP.Signal[
            CP.Signal("T1", 1, 1, 16, 0.01, 0.0),
            CP.Signal("T2", 3, 1, 16, 0.01, 0.0),
        ],
    ),
]

const STATE_OUTPUT_MESSAGES = CP.CanMessage[
    CP.CanMessage(
        "DroneState1",
        CP.CanId(3, 0xFF, 0x02, 0x10),
        CP.Signal[
            CP.Signal("Y", 1, 1, 16, 0.01, -300.0),
            CP.Signal("Z", 3, 1, 16, 0.01, -300.0),
            CP.Signal("Theta", 5, 1, 16, 0.001, -30.0),
            CP.Signal("Vy", 7, 1, 16, 0.01, -300.0),
        ],
    ),
    CP.CanMessage(
        "DroneState2",
        CP.CanId(3, 0xFF, 0x03, 0x10),
        CP.Signal[
            CP.Signal("Vz", 1, 1, 16, 0.01, -300.0),
            CP.Signal("Omega", 3, 1, 16, 0.01, -300.0),
        ],
    ),
]
