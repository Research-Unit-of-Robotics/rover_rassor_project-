# Fixed-size arrays aligned to the MCU's robot_joints[] index
int32[8] step_frequency   # Target step frequency (PWM frequency) in Hz; sign indicates direction (+: fwd, -: rev)
bool[8] enable            # True = drive, False = lock/disable
