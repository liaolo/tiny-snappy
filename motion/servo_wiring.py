"""Which plug each servo goes in, and which way it turns. (board, channel, direction): board 0 = PCA9685, board 1 = one
of the six pins in config.h's DIRECT_PINS. Direction +1: a longer pulse turns the joint in Snappy's positive sense."""
WIRING = {
    "LM_J0_joint": (0, 0, +1), "LM_J1_joint": (0, 1, +1), "LM_J2_joint": (0, 2, +1),
    "LR_J0_joint": (0, 3, +1), "LR_J1_joint": (0, 4, +1), "LR_J2_joint": (0, 5, +1),
    "LF_J0_joint": (0, 6, +1), "LF_J1_joint": (0, 7, +1),
    "RM_J0_joint": (0, 8, +1), "RM_J1_joint": (0, 9, +1), "RM_J2_joint": (0, 10, +1),
    "RR_J0_joint": (0, 11, +1), "RR_J1_joint": (0, 12, +1), "RR_J2_joint": (0, 13, +1),
    "RF_J0_joint": (0, 14, +1), "RF_J1_joint": (0, 15, +1),
    "LF_J2_joint": (1, 0, +1), "LF_J3_joint": (1, 1, +1), "LF_J4_joint": (1, 2, +1),
    "RF_J2_joint": (1, 3, +1), "RF_J3_joint": (1, 4, +1), "RF_J4_joint": (1, 5, +1),
}
