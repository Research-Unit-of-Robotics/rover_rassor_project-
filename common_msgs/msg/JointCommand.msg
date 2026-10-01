uint8 joint_id # index in the mcu's robot_joints[] array
int32 step_frequency # target step frequency (PWM frequency) in Hz; sign indicates direction (+: fwd, -: rev)
uint32 steps # target displacement in number of steps (magnitude only, direction relies on step_frequency sign)
bool enable # true = drive, false = lock/disable