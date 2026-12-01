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

RightMotors_motor_a = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
RightMotors_motor_b = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
RightMotors = MotorGroup(RightMotors_motor_a, RightMotors_motor_b)

# Left side reversed so FORWARD on both groups drives the robot forward (required by SmartDrive)
LeftMotors_motor_a = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
LeftMotors_motor_b = Motor(Ports.PORT4, GearSetting.RATIO_18_1, True)
LeftMotors = MotorGroup(LeftMotors_motor_a, LeftMotors_motor_b)

arm_sensor = Rotation(Ports.PORT10, False) #unused
claw_sensor = Rotation(Ports.PORT14, False)
inertial_sensor = Inertial(Ports.PORT5)
controller_1 = Controller(PRIMARY)

# Calibrate inertial sensor 
# (takes a few seconds, make sure robot is still)
inertial_sensor.calibrate()
while inertial_sensor.is_calibrating():
    wait(50, MSEC)

# wait for sensors to initialize & calibrate
wait(100, MSEC)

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
        forwardback = math.copysign((2**abs(fb_filtered) - 1) * 100, fb_filtered) #TODO: need update notebook

    if abs(turn_filtered) < DRIVE_DEADZONE:
        turning = 0
    else:
        turning = ((3/4 * turn_filtered * abs(turn_filtered)) + (1/4 * turn_filtered)) * 100 #TODO: need update notebook

    # Slow mode: scale inputs down for finer control
    if slow_mode:
        turning  *= 0.5
        forwardback *= 0.7

    leftspeed = forwardback + turning
    rightspeed = forwardback - turning

    # Keep the ratio between the two sides
    max_speed = max(abs(leftspeed), abs(rightspeed))

    if max_speed > 100:
        leftspeed = leftspeed / max_speed * 100
        rightspeed = rightspeed / max_speed * 100

    # Slow the drive slightly as the arm is raised (up to 35% slower at full height)
    arm_height = max(0, min(405, Arm.position(DEGREES)))
    arm_speed_factor = 1 - 0.35 * (arm_height / 405)
    leftspeed *= arm_speed_factor
    rightspeed *= arm_speed_factor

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
ARM_UP_MAX_VOLT = 8.5
ARM_DOWN_MAX_VOLT = 4
ARM_HOLD_DELAY_MS = 100

arm_direction = None
arm_brake_started_at = None

def update_arm():
    """R1: raise arm. R2: lower arm."""
    global arm_direction, arm_brake_started_at

    if controller_1.buttonR1.pressing() and Arm.position(DEGREES) < ARM_MAX_DEG:
        target_direction = "up"
    elif controller_1.buttonR2.pressing():
        target_direction = "down"
    else:
        target_direction = None

    if target_direction != arm_direction:
        arm_direction = target_direction
        if target_direction == "up":
            arm_brake_started_at = None
            Arm.spin(FORWARD, ARM_UP_MAX_VOLT, VOLT)
        elif target_direction == "down":
            arm_brake_started_at = None
            Arm.spin(REVERSE, ARM_DOWN_MAX_VOLT, VOLT)
        else:
            Arm.stop(BRAKE)
            arm_brake_started_at = brain.timer.time(MSEC)
    elif arm_brake_started_at is not None:
        if brain.timer.time(MSEC) - arm_brake_started_at >= ARM_HOLD_DELAY_MS:
            Arm.stop(HOLD)
            arm_brake_started_at = None
   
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

# --- Autonomous period ---

WHEEL_DIAMETER = 10.4  # cm
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi
EXT_GEAR_RATIO = 48 / 72 
MOTOR_REVS_PER_WHEEL_REV = 72 / 48  # 48t (motor) driving 72t (wheel) = 1.5 motor revs per wheel rev
MAX_CMPS = (200 / 60) * WHEEL_CIRCUMFERENCE / MOTOR_REVS_PER_WHEEL_REV  #maximum speed; ~213 cm/sec at 100% (blue 600 RPM cartridges)
MIN_DRIVE_PCT = 4  # slowest move_bot speed (~6 cm/s); raise if slow moves stall or creep

drivetrain = SmartDrive(
    LeftMotors, RightMotors, inertial_sensor,
    WHEEL_CIRCUMFERENCE * 10,
    320, #width
    217, #length
    MM,
    EXT_GEAR_RATIO,  # TODO: verify with a 60 cm drive_for test; if it goes ~40 cm or ~90 cm, use 1 / GEAR_RATIO
)
drivetrain.set_stopping(BRAKE)
drivetrain.set_turn_velocity(40, PERCENT)
drivetrain.set_turn_threshold(1.5)  # degrees; default is 1
drivetrain.set_turn_constant(1.0)   # turn kp (0.1 - 4.0); raise if turns stop short, lower if they overshoot

def move_bot(cm, seconds, stop=True):
    """Drives centimeter (negative is backward). Reduce seconds to make it faster.
    stop=False keeps driving at speed when the distance is reached, so the next move_bot takes over
    without stopping."""
    if seconds <= 0 or cm == 0:
        return
    speed_pct = max(MIN_DRIVE_PCT, min(100, abs(cm) / seconds / MAX_CMPS * 100))
    direction = FORWARD if cm > 0 else REVERSE

    if stop:
        drivetrain.set_timeout(seconds + 1, SECONDS)  # DEBUG: timeout disabled
        drivetrain.drive_for(direction, abs(cm) * 10, MM, speed_pct, PERCENT)
        return

    # Rolling handoff: drive at speed until the encoders show the distance, then return without stopping
    target_deg = abs(cm) / WHEEL_CIRCUMFERENCE * 360 * MOTOR_REVS_PER_WHEEL_REV
    LeftMotors.set_position(0, DEGREES)
    RightMotors.set_position(0, DEGREES)
    start_time = brain.timer.time(MSEC)
    drivetrain.drive(direction, speed_pct, PERCENT)
    while (abs(LeftMotors.position(DEGREES)) + abs(RightMotors.position(DEGREES))) / 2 < target_deg:
        if brain.timer.time(MSEC) - start_time > (seconds + 1) * 1000:  # DEBUG: timeout disabled
             break
        wait(10, MSEC)

def turn_to(heading_deg, timeout=1.5):
    """PD turn to an absolute heading in degrees (0 = forward at auton start; positive = right).
    Mirrored automatically for the right auton side."""
    if auton_side == "right":
        heading_deg = -heading_deg

    target = heading_deg % 360

    kP = 0.26          # turning strength
    kD = 1.05         # damping / braking
    MAX_VOLTS = 8.0    # cap turn speed
    MIN_VOLTS = 3    # minimum voltage to overcome friction when stopped short
    TOLERANCE = 2.0    # degrees
    SETTLE_MS = 50     # must stay within tolerance this long to finish

    prev_error = (target - inertial_sensor.heading(DEGREES) + 540) % 360 - 180
    settled_at = None
    start_time = brain.timer.time(MSEC)

    while True:
        now = brain.timer.time(MSEC)
        if now - start_time > timeout * 1000:
            break

        error = (target - inertial_sensor.heading(DEGREES) + 540) % 360 - 180
        derivative = error - prev_error
        prev_error = error

        if abs(error) <= TOLERANCE:
            LeftMotors.stop(BRAKE)
            RightMotors.stop(BRAKE)
            if settled_at is None:
                settled_at = now
            elif now - settled_at >= SETTLE_MS:
                break
        else:
            settled_at = None
            output = kP * error + kD * derivative
            if abs(output) < MIN_VOLTS and abs(derivative) < 0.25:
                output = math.copysign(MIN_VOLTS, error)
            output = max(-MAX_VOLTS, min(MAX_VOLTS, output))

            LeftMotors.spin(FORWARD, output, VOLT)
            RightMotors.spin(REVERSE, output, VOLT)

        wait(10, MSEC)

    LeftMotors.stop(BRAKE)
    RightMotors.stop(BRAKE)
def control_arm(raise_pct, velocity=60, timeout=2.0):
    """Moves the arm to raise_pct percent of its maximum height (405 degrees) at the given velocity percent.
"""
    goal_rotation = (raise_pct / 100) * 405
    Arm.set_timeout(timeout, SECONDS)
    Arm.spin_to_position(goal_rotation, DEGREES, velocity, PERCENT, wait=True)

# --- Event Callbacks (Input Handling) ---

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
    
    claw_sensor.set_position(0, DEGREES) 
    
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

        LeftMotors.set_velocity(leftspeed, PERCENT)
        RightMotors.set_velocity(rightspeed, PERCENT)
        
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


# idk what this does, came with the template
wait(200, MSEC)
print("\033[2J")


# --- Main autonomous routine ---
def autonomous(): 
    #IMPORTANT -- robot should be placed right in the center with pin held -- IMPORTANT
    global side_selector_locked
    side_selector_locked = True 
    drivetrain.set_heading(0, DEGREES) #calibrate

    # move_bot(cm, seconds): speed = distance / time (max 70 cm/s)

    # move_bot(20,5)

    #Free toggle mechanism (initially tied down by rubber bands for space)
    move_bot(20.3, 0.3)
    wait(0.05, SECONDS)
    control_arm(50, 70)
    wait(0.05, SECONDS)
    control_arm(0, 80) 

    #Do toggle
    move_bot(-8.4, 0.2)
    control_arm(17.5, 27) # Lift 1st toggle
    control_arm(10, 50)  # set low
    move_bot(-1.5, 0.15)
    control_arm(17.5, 27) #second toggle
    control_arm(25, 27)
    wait(0.05, SECONDS)
    move_bot(5.1, 0.43)
    wait(0.05, SECONDS)
    turn_to(-60) # Turn to 1st goal
    move_bot(52, 1.5)
    wait(0.05, SECONDS)
    move_bot(-5, 0.3)
    wait(0.05, SECONDS)
    control_arm(4, 35) #Set pin in goal
    wait(0.1, SECONDS)
    Claw.spin(FORWARD, 100, PERCENT) # Open Claw
    wait(0.05, SECONDS)
    move_bot(-20.3, 0.4)
    Claw.stop()

    wait(0.03, SECONDS)
    control_arm(0, 35)
    turn_to(-34) # Turn to face forward (was 58 then -37 relative)
    Claw.spin(REVERSE, 100, PERCENT)
    move_bot(36, 0.7, stop=False)
    move_bot(30, 1.5)
    wait(0.3, SECONDS)
    Claw.stop()

# Clear console output buffer before starting main loop
print("\033[2J")
wait(200, MSEC)

competition = Competition(driver_control, autonomous)
