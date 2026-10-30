#linear movement
float32 surge
float32 sway
float32 heave

#angular movement
float32 roll
float32 pitch
float32 yaw

#gripper: -1.0 open (PWM 1000), +1.0 close (PWM 2000)
float32 grip

#command
bool arm
bool alt_hold

#raw hardware input (sender -> receiver -> failsafe_node)
bool joystick_present
bool keyboard_present
bool arm_button
bool alt_hold_button
bool grip_button
