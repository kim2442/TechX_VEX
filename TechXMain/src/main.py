# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       wawa                                                         #
# 	Created:      15/10/2026, 10:06:34                                         #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

from vex import *
#import urandom
import math

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")

#endregion VEXcode Generated Robot Configuration

# --- Robot and Motor Configuration ---

brain = Brain()

Arm_motor_a = Motor(Ports.PORT12, GearSetting.RATIO_36_1, True)
Arm_motor_b = Motor(Ports.PORT20, GearSetting.RATIO_36_1, False)
Arm = MotorGroup(Arm_motor_a, Arm_motor_b)

Claw = Motor(Ports.PORT13, GearSetting.RATIO_18_1, False)

RightMotors_motor_a = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False) #this should be true, but too lazy to swap everything
RightMotors_motor_b = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False) #this should be true, but too lazy to swap everything
RightMotors = MotorGroup(RightMotors_motor_a, RightMotors_motor_b)

LeftMotors_motor_a = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
LeftMotors_motor_b = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
LeftMotors = MotorGroup(LeftMotors_motor_a, LeftMotors_motor_b)

arm_sensor = Rotation(Ports.PORT10, False) #unused
claw_sensor = Rotation(Ports.PORT14, False) 
inertial_sensor = Inertial(Ports.PORT5)
controller_1 = Controller(PRIMARY)

# wait for rotation sensor to fully initialize
wait(30, MSEC)

# Display precision settings
screen_precision = 0
console_precision = 0
controller_precision = 0


# --- Utility Functions  ---

# def initialize_random_seed():
#     wait(100, MSEC)
#     # Use voltage and current to create a unique seed
#     seed_value = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
#     urandom.seed(int(seed_value))
#     print("Random seed initialized.")

def console_format(variable):
    """Formats a variable for printing with specified decimal precision."""
    if isinstance(variable, str):
        return variable
    
    # Determine precision
    precision = 6 if console_precision is None else console_precision
    
    # Format the number
    return "{0:.{1}f}".format(variable, precision)


# --- Drive logic ---

forwardback = 0.0
turning = 0.0
leftspeed = 0.0
rightspeed = 0.0
#claw_state: int = 1 
is_claw_open = True #experimental

slow_mode = False
#Claw.set_timeout(1.3, SECONDS)
#Claw.set_stopping(HOLD)
Claw.set_velocity(70,PERCENT)
arm_sensor.set_position(0, DEGREES)
Arm.set_position(0, DEGREES)
Arm.set_stopping(HOLD) 

fb_filtered = 0.0 #for exponentional moving average
turn_filtered = 0.0 #for exponentional moving average

def update_drive():
    """Reads the joysticks and recomputes left/right drive speeds (deadzone, slow mode, and ratio-preserving scaling applied)."""
    global forwardback, turning, leftspeed, rightspeed, slow_mode
    global fb_filtered, turn_filtered


    fb_raw  = controller_1.axis3.position() / 100.0
    turn_raw = controller_1.axis4.position() / 100.0

    EMA_SIGMA = 0.3 #for exponentional moving averag (lower = more smoothing)
    
    fb_filtered += (fb_raw - fb_filtered) * EMA_SIGMA 
    turn_filtered += (turn_raw - turn_filtered) * EMA_SIGMA

    # deadzone 
    DRIVE_DEADZONE = 0.02  
    
    if abs(fb_filtered) < DRIVE_DEADZONE:
        forwardback = 0
    else:
        forwardback = -math.copysign((2**abs(fb_filtered) - 1) * 100, fb_filtered) #TODO: need update notebook

    if abs(turn_filtered) < DRIVE_DEADZONE:
        turning = 0
    else:
        turning = -((3/4 * turn_filtered * abs(turn_filtered)) + (1/4 * turn_filtered)) * 100 #TODO: need update notebook

    # Slow mode: scale inputs down for finer control
    if slow_mode:
        turning  *= 0.5
        forwardback *= 0.7

    leftspeed = forwardback + turning
    rightspeed = turning - forwardback

    # Keep the ratio between the two sides
    max_speed = max(abs(leftspeed), abs(rightspeed))

    if max_speed > 100:
        leftspeed = leftspeed / max_speed * 100
        rightspeed = rightspeed / max_speed * 100

# --- Claw logic ---

CLAW_HOLD_DELAY_MS = 250      # hold A this long before the claw reverses
CLAW_X_SPIN_MS = 1500         # how long X spins the claw forward

claw_prev_a = False
claw_prev_x = False
claw_a_pressed_at = None
claw_reversing = False
claw_reverse_started_at = 0

def update_claw():
    """X: spin claw forward for 1.5 s, then hold. A: stop; hold A for 250 ms to spin in reverse."""
    global claw_prev_a, claw_prev_x, claw_a_pressed_at, claw_reversing, claw_reverse_started_at

    a_pressed = controller_1.buttonA.pressing()
    x_pressed = controller_1.buttonX.pressing()
    now = brain.timer.time(MSEC)

    if x_pressed and not claw_prev_x:
        Claw.spin(FORWARD, 100, PERCENT)
        claw_reversing = True
        claw_reverse_started_at = now
        claw_a_pressed_at = None

    if a_pressed and not claw_prev_a:
        claw_reversing = False
        Claw.stop(COAST)
        claw_a_pressed_at = now
    elif a_pressed and claw_a_pressed_at is not None and not claw_reversing:
        if now - claw_a_pressed_at >= CLAW_HOLD_DELAY_MS:
            Claw.spin(REVERSE, 100, PERCENT)

    if claw_prev_a and not a_pressed:
        Claw.stop(COAST)
        claw_a_pressed_at = None

    if claw_reversing and now - claw_reverse_started_at >= CLAW_X_SPIN_MS:
        Claw.stop(HOLD)
        claw_reversing = False

    claw_prev_a = a_pressed
    claw_prev_x = x_pressed

# --- Arm logic --- 

ARM_MAX_DEG = 400   # max height is 405 (here, 5 deg margin)

# PID constants - tune these for your arm
ARM_KP = 0.15
ARM_KD = 0.02
ARM_UP_MAX_VOLT = 8.5
ARM_DOWN_MAX_VOLT = 4

arm_direction = None
arm_prev_error = 0.0
'''
def update_arm():
    """R1: raise arm. R2: lower arm. Uses PID position control for smooth movement."""
    global arm_prev_error

    r1_pressed = controller_1.buttonR1.pressing()
    r2_pressed = controller_1.buttonR2.pressing()
    current_pos = Arm.position(DEGREES)

    if r1_pressed and current_pos < ARM_MAX_DEG:
        target_pos = ARM_MAX_DEG
    elif r2_pressed:
        target_pos = 0
    else:
        Arm.stop()
        arm_prev_error = 0.0
        return

    error = target_pos - current_pos
    derivative = error - arm_prev_error
    arm_prev_error = error

    output = ARM_KP * error + ARM_KD * derivative

    if output > 0:
        output = min(output, ARM_UP_MAX_VOLT)
        Arm.spin(FORWARD, output, VOLT)
    else:
        output = max(output, -ARM_DOWN_MAX_VOLT)
        Arm.spin(REVERSE, -output, VOLT)
'''
def update_arm():
    """R1: raise arm. R2: lower arm."""
    global arm_direction

    if controller_1.buttonR1.pressing() and Arm.position(DEGREES) < ARM_MAX_DEG: #to avoid overextension
        target_direction = "up"
    elif controller_1.buttonR2.pressing():
        target_direction = "down"
    else: 
        target_direction = None

    if target_direction == arm_direction:
        return #only send motor commands when direction of the arm changes
    arm_direction = target_direction

    if target_direction == "up":
        Arm.spin(FORWARD, ARM_UP_MAX_VOLT, VOLT)
    elif target_direction == "down":
        Arm.spin(REVERSE, ARM_DOWN_MAX_VOLT, VOLT)
    else:
        Arm.stop(BRAKE)
        wait(100, MSEC)
        Arm.stop(HOLD)

   
# --- Autonomous side selector ---

auton_side = "left" #as in the direction of the colored goal
side_selector_locked = False #D-pad shoudln't change it mid-match

def draw_side_selector():
    """Shows the selected auton side on the controller screen and the brain screen."""
    controller_1.screen.clear_screen()
    controller_1.screen.set_cursor(1, 1)
    controller_1.screen.print("AUTON: " + auton_side.upper())
    controller_1.screen.set_cursor(2, 1)
    controller_1.screen.print("D-pad L/R to change")

    brain.screen.clear_screen()
    brain.screen.set_font(FontType.MONO20)
    brain.screen.set_pen_color(Color.WHITE)
    brain.screen.set_fill_color(Color.BLACK)

    brain.screen.set_font(FontType.MONO40)
    for side, x in (("left", 10), ("right", 250)):
        fill = Color.GREEN if side == auton_side else Color.BLACK
        brain.screen.set_pen_color(Color.WHITE)
        brain.screen.set_fill_color(fill)
        brain.screen.draw_rectangle(x, 45, 220, 180)
        brain.screen.set_pen_color(Color.BLACK if side == auton_side else Color.WHITE)
        brain.screen.print_at(side.upper(), x=x + 65, y=145)

def select_auton_side(side):
    """Sets the auton side (ignored once the match has started)."""
    global auton_side
    if side_selector_locked or side == auton_side:
        return
    auton_side = side
    draw_side_selector()

def controller_left_pressed_callback():
    select_auton_side("left")

def controller_right_pressed_callback():
    select_auton_side("right")

draw_side_selector()

# --- PID Constants for Autonomous ---

# Drive PID (using motor encoders for distance)
DRIVE_KP = 0.8
DRIVE_KI = 0.0
DRIVE_KD = 0.15

# Turn PID (using inertial sensor)
TURN_KP = 1.2
TURN_KI = 0.02
TURN_KD = 0.4

# PID timing
PID_LOOP_DELAY = 10  # msec

# Wheel circumference (inches) - adjust for your wheels
WHEEL_DIAMETER = 4.0  # inches
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi
GEAR_RATIO = 72 / 48  # 48t driving 72t = 1.5 motor revs per wheel rev

def inches_to_degrees(inches):
    """Convert inches to motor degrees."""
    return (inches / WHEEL_CIRCUMFERENCE) * 360 * GEAR_RATIO

class PIDController:
    """Simple PID controller."""
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.prev_error = 0.0
    
    def compute(self, error, dt):
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative
    
    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


def move_bot(inches, seconds):
    """Drives straight for specified inches in specified seconds using PID.
    Automatically calculates required speed. Negative inches = backward."""
    if seconds <= 0:
        return
    
    MAX_IPS = (600 / 60) * WHEEL_CIRCUMFERENCE / GEAR_RATIO  # ~83.77 in/sec at 100%
    required_ips = abs(inches) / seconds
    speed_pct = min(100, max(10, (required_ips / MAX_IPS) * 100))  # clamp 10-100%
    direction = FORWARD if inches >= 0 else REVERSE

    LeftMotors.set_position(0, DEGREES)
    RightMotors.set_position(0, DEGREES)

    pid = PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD)
    target_deg = inches_to_degrees(abs(inches))
    start_time = brain.timer.time(MSEC)
    timeout = seconds + 1.0

    LeftMotors.set_velocity(speed_pct, PERCENT)
    RightMotors.set_velocity(speed_pct, PERCENT)
    LeftMotors.spin(direction)
    RightMotors.spin(direction)

    while True:
        current_time = brain.timer.time(MSEC)
        dt = (current_time - start_time) / 1000.0
        start_time = current_time

        avg_pos = (abs(LeftMotors.position(DEGREES)) + abs(RightMotors.position(DEGREES))) / 2
        error = target_deg - avg_pos

        if abs(error) < 50 or dt * 1000 > timeout * 1000:
            break

        output = pid.compute(error, dt)
        output = max(min(output, 100), -100)

        LeftMotors.set_velocity(abs(output), PERCENT)
        RightMotors.set_velocity(abs(output), PERCENT)

        wait(PID_LOOP_DELAY, MSEC)

    LeftMotors.stop(BRAKE)
    RightMotors.stop(BRAKE)
    wait(50, MSEC)


def move_bot_pid(inches, speed_pct=60, timeout=3.0):
    """Drives straight for specified inches using PID control on motor encoders.
    Positive inches = forward, negative = backward."""
    target_deg = inches_to_degrees(abs(inches))
    direction = FORWARD if inches >= 0 else REVERSE
    
    LeftMotors.set_position(0, DEGREES)
    RightMotors.set_position(0, DEGREES)
    
    pid = PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD)
    start_time = brain.timer.time(MSEC)
    
    LeftMotors.set_velocity(speed_pct, PERCENT)
    RightMotors.set_velocity(speed_pct, PERCENT)
    LeftMotors.spin(direction)
    RightMotors.spin(direction)
    
    while True:
        current_time = brain.timer.time(MSEC)
        dt = (current_time - start_time) / 1000.0
        start_time = current_time
        
        avg_pos = (abs(LeftMotors.position(DEGREES)) + abs(RightMotors.position(DEGREES))) / 2
        error = target_deg - avg_pos
        
        if abs(error) < 50 or dt * 1000 > timeout * 1000:
            break
        
        output = pid.compute(error, dt)
        output = max(min(output, 100), -100)
        
        LeftMotors.set_velocity(abs(output), PERCENT)
        RightMotors.set_velocity(abs(output), PERCENT)
        
        wait(PID_LOOP_DELAY, MSEC)
    
    LeftMotors.stop(BRAKE)
    RightMotors.stop(BRAKE)
    wait(50, MSEC)


def turn_in_place(deg, speed_pct=50, timeout=3.0):
    """Turns the robot in place by deg degrees using PID on inertial sensor.
    Negative = left, positive = right. Mirrored automatically for right auton side."""
    if auton_side == "right":
        deg = -deg
    
    target = inertial_sensor.rotation(DEGREES) + deg
    pid = PIDController(TURN_KP, TURN_KI, TURN_KD)
    start_time = brain.timer.time(MSEC)
    
    LeftMotors.set_velocity(speed_pct, PERCENT)
    RightMotors.set_velocity(speed_pct, PERCENT)
    
    while True:
        current_time = brain.timer.time(MSEC)
        dt = (current_time - start_time) / 1000.0
        start_time = current_time
        
        current_rot = inertial_sensor.rotation(DEGREES)
        error = target - current_rot
        
        if abs(error) < 1.5 or dt * 1000 > timeout * 1000:
            break
        
        output = pid.compute(error, dt)
        output = max(min(output, speed_pct), -speed_pct)
        
        if output > 0:
            LeftMotors.spin(REVERSE)
            RightMotors.spin(REVERSE)
        else:
            LeftMotors.spin(FORWARD)
            RightMotors.spin(FORWARD)
        
        LeftMotors.set_velocity(abs(output), PERCENT)
        RightMotors.set_velocity(abs(output), PERCENT)
        
        wait(PID_LOOP_DELAY, MSEC)
    
    LeftMotors.stop(BRAKE)
    RightMotors.stop(BRAKE)
    wait(50, MSEC)
    
def control_arm(raise_pct, velocity = 60):
    """Moves the arm to raise_pct percent of its maximum height (405 degrees) at the given velocity percent."""
    #Maximum rotation of arm_sensor is 105 degrees
    #Maximum rotation of Arm is 405 degrees
    goal_rotation = (raise_pct/100) * 405
    Arm.spin_to_position(goal_rotation, DEGREES, velocity, PERCENT)

# --- Event Callbacks (Input Handling) ---

# Drive callbacks
# def controller_axis_changed_callback():
#     """Recomputes drive speeds whenever a joystick axis changes."""
#     update_drive()

def controller_b_pressed_callback():
    """Toggles slow mode for finer control."""
    global slow_mode
    slow_mode = not slow_mode
    
    controller_1.screen.clear_row(1)
    controller_1.screen.set_cursor(1,1)
    if (slow_mode):
        controller_1.screen.print("SLOW MODE")
    else:
        controller_1.screen.print("FAST MODE")

def controller_down_pressed_callback(): #workaround for firmware bug where motors lock up after program termination
    Arm.set_stopping(BRAKE)
    #TODO: use brain.program_stop()

# --- Driver Control (Main Loop) ---

def driver_control():
    global forwardback, leftspeed, rightspeed, side_selector_locked
    side_selector_locked = True
    claw_sensor.set_position(0, DEGREES) #reset claw sensor to 0 at start of driver control
    controller_1.screen.clear_screen()
    controller_1.screen.print("driver control!!")

    while True:
        update_drive()
        update_claw()
        update_arm()

        # --- DEBUG ---
        #oldRotation = "0" #debug
        #oldClaw = "0" #debug

        # newRotation = str(claw_sensor.position(DEGREES)) #debug
        # if (oldRotation != newRotation):

        #     controller_1.screen.clear_row(1)
        #     controller_1.screen.set_cursor(1,1)
        #     controller_1.screen.print(newRotation)
            
        #     controller_1.screen.clear_row(2)
        #     controller_1.screen.set_cursor(2,1)
        #     controller_1.screen.print(claw_sensor.position(DEGREES))
        #     #print(str(arm_sensor.position(DEGREES)) + " " + str(newRotation))

        # oldRotation = str(claw_sensor.position(DEGREES))
        
        
        # newClaw = str(claw_sensor.position(DEGREES)) #debug
        # if (oldClaw != newClaw):
        #     brain.screen.clear_row(1)
        #     brain.screen.set_cursor(1,1)
        #     brain.screen.print(newClaw)
            
        #     controller_1.screen.clear_row(1)
        #     controller_1.screen.set_cursor(1,1)
        #     controller_1.screen.print(newClaw)
        # oldClaw = str(claw_sensor.position(DEGREES)) #debug
        
        #print(Claw.current(CurrentUnits.AMP))
        
        # --- END DEBUG ---

        # Slow the drive slightly as the arm is raised (up to 35% slower at full height)
        arm_height = max(0, min(405, Arm.position(DEGREES)))
        arm_speed_factor = 1 - 0.35 * (arm_height / 405)

        LeftMotors.set_velocity(leftspeed * arm_speed_factor, PERCENT)
        RightMotors.set_velocity(rightspeed * arm_speed_factor, PERCENT)
        
        # Drive Movement
        LeftMotors.spin(FORWARD)
        RightMotors.spin(FORWARD)
        
        wait(5, MSEC) # Small delay for stability

# --- Setup and Main Execution ---

# Set random seed once
#initialize_random_seed()

# Clear console output buffer before starting main loop
print("\033[2J")
wait(200, MSEC)


# --- Event Binding ---
# controller_1.axis4.changed(controller_axis_changed_callback)
# controller_1.axis3.changed(controller_axis_changed_callback)
#controller_1.buttonA.pressed(controller_a_pressed_callback)
controller_1.buttonB.pressed(controller_b_pressed_callback)
#controller_1.buttonX.pressed(controller_x_pressed_callback)
controller_1.buttonDown.pressed(controller_down_pressed_callback)
controller_1.buttonLeft.pressed(controller_left_pressed_callback)
controller_1.buttonRight.pressed(controller_right_pressed_callback)


# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")


# --- Main autonomous routine ---
def autonomous(): #(robot should be placed right in the center with pin held)
    global side_selector_locked
    side_selector_locked = True

    # NOTE: move_bot now takes (inches, seconds). Values converted from original time/speed.
    # MAX_IPS ≈ 83.77 in/sec at 100%. inch = speed_pct/100 * MAX_IPS * time_sec

    #Free toggle mechanism (initially tied down by rubber bands for space)
    move_bot(20.1, 0.3)      # was 0.3s @ 80%
    wait(0.1, SECONDS)
    control_arm(50, 70)
    wait(0.1, SECONDS)
    control_arm(0, 80) #Set to 0

    move_bot(-12.6, 0.25)    # was 0.25s @ -60%
    wait(0.1, SECONDS)
    control_arm(25, 45) # Lift 1st toggle
    wait(0.1, SECONDS)
    control_arm(5, 50)  # set low
    wait(0.1, SECONDS)
    move_bot(-5.0, 0.15)     # was 0.15s @ -40%
    control_arm(25, 45) #second toggle

    wait(0.1, SECONDS)
    move_bot(21.6, 0.43)     # was 0.43s @ 60%
    wait(0.1, SECONDS)
    turn_in_place(47.5) # Turn to 1st goal
    wait(0.1, SECONDS)
    move_bot(58.6, 1.4)      # was 1.4s @ 50%
    wait(0.1, SECONDS)
    move_bot(-23.5, 0.7)     # was 0.7s @ -40%
    wait(0.2, SECONDS)
    control_arm(4, 70) #Set pin in goal
    wait(0.1, SECONDS)
    Claw.spin(FORWARD, 100, PERCENT) # Open Claw
    move_bot(-10.1, 0.2)     # was 0.2s @ -60% 
    wait(0.2, SECONDS)
    move_bot(-8.4, 0.15)     # was 0.15s @ -66.6%
    Claw.stop()

    wait(0.2, SECONDS)
    move_bot(-8.4, 0.1)      # was 0.1s @ -100%
    turn_in_place(-37) #Turn to face forward
    wait(0.2, SECONDS)
    move_bot(41.9, 1.0)      # was 1s @ 50%
    turn_in_place(35) #Turn to face pin
    Claw.spin(REVERSE, 100, PERCENT)
    wait(0.2, SECONDS)
    move_bot(6.7, 0.4)       # was 0.4s @ 20%
    wait(0.3, SECONDS)
    Claw.stop()



# Clear console output buffer before starting main loop
print("\033[2J")
wait(200, MSEC)

competition = Competition(driver_control, autonomous)
