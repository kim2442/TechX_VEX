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

Claw = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)

RightMotors_motor_a = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
RightMotors_motor_b = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
RightMotors = MotorGroup(RightMotors_motor_a, RightMotors_motor_b)

# Left side reversed so FORWARD on both groups drives the robot forward (required by SmartDrive)
LeftMotors_motor_a = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
LeftMotors_motor_b = Motor(Ports.PORT4, GearSetting.RATIO_18_1, True)
LeftMotors = MotorGroup(LeftMotors_motor_a, LeftMotors_motor_b)

arm_sensor = Rotation(Ports.PORT10, False) #unused
claw_sensor = Rotation(Ports.PORT13, False)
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
is_claw_open = True #experimental

slow_mode = False
Claw.set_velocity(70, PERCENT)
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
        forwardback = math.copysign((2**abs(fb_filtered) - 1) * 100, fb_filtered)

    if abs(turn_filtered) < DRIVE_DEADZONE:
        turning = 0
    else:
        turning = ((3/4 * turn_filtered * abs(turn_filtered)) + (1/4 * turn_filtered)) * 100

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
MAX_CMPS = (200 / 60) * WHEEL_CIRCUMFERENCE / MOTOR_REVS_PER_WHEEL_REV  # ~72.6 cm/s at 100% (green 200 RPM cartridges)
MIN_DRIVE_PCT = 4  # slowest move_bot speed (~3 cm/s); raise if slow moves stall or creep

drivetrain = SmartDrive(
    LeftMotors, RightMotors, inertial_sensor,
    WHEEL_CIRCUMFERENCE * 10,
    320, #width
    217, #length
    MM,
    EXT_GEAR_RATIO,
)
drivetrain.set_stopping(BRAKE)
drivetrain.set_turn_velocity(40, PERCENT)
drivetrain.set_turn_threshold(1.5)  # degrees; default is 1
drivetrain.set_turn_constant(1.0)   # turn kp (0.1 - 4.0); raise if turns stop short, lower if they overshoot

_rolling_move = False  # tracks whether the previous move ended without stopping
_auton_start_ms = 0

def auton_log(label):
    """Prints elapsed autonomous time in ms for quick delay debugging."""
    print("[{:>5d} ms] {}".format(brain.timer.time(MSEC) - _auton_start_ms, label))

def move_bot(cm, seconds, stop=True, heading=None):
    """Drives centimeter (negative is backward). Reduce seconds to make it faster.
    stop=False uses COAST mode and keeps driving at speed when the distance is reached.
    heading (optional, degrees) smoothly arcs toward an absolute heading while driving
    (mirrored automatically for the right auton side)."""
    global _rolling_move
    if seconds <= 0 or cm == 0:
        return

    speed_pct = max(MIN_DRIVE_PCT, min(100, abs(cm) / seconds / MAX_CMPS * 100))
    direction = FORWARD if cm > 0 else REVERSE

    stop_mode = BRAKE if stop else COAST
    drivetrain.set_stopping(stop_mode)
    LeftMotors.set_stopping(stop_mode)
    RightMotors.set_stopping(stop_mode)

    target_deg = abs(cm) / WHEEL_CIRCUMFERENCE * 360 * MOTOR_REVS_PER_WHEEL_REV
    start_left = LeftMotors.position(DEGREES)
    start_right = RightMotors.position(DEGREES)
    start_time = brain.timer.time(MSEC)
    timeout_ms = (seconds + 0.35) * 1000

    # Smoothly taper speed over the last 4 cm on stop=True moves (no SmartDrive settle lag)
    DECEL_DEG = 4.0 / WHEEL_CIRCUMFERENCE * 360 * MOTOR_REVS_PER_WHEEL_REV
    MIN_STOP_PCT = 14.0

    last_progress_deg = 0.0
    last_progress_at = start_time

    if heading is not None:
        if auton_side == "right":
            heading = -heading
        target_heading = heading % 360
        kP_steer = 2.0
        kD_steer = 6.0
        prev_error = (target_heading - inertial_sensor.heading(DEGREES) + 540) % 360 - 180

    while True:
        now = brain.timer.time(MSEC)
        elapsed = now - start_time

        traveled_deg = (
            abs(LeftMotors.position(DEGREES) - start_left)
            + abs(RightMotors.position(DEGREES) - start_right)
        ) / 2
        remaining_deg = target_deg - traveled_deg

        if remaining_deg <= 0 or elapsed > timeout_ms:
            break

        # Exit early if blocked against a goal/toggle instead of waiting for full timeout
        if abs(traveled_deg - last_progress_deg) >= 2.0:
            last_progress_deg = traveled_deg
            last_progress_at = now
        elif stop and elapsed > 200 and now - last_progress_at >= 140:
            break

        cur_pct = speed_pct
        if stop and remaining_deg < DECEL_DEG and speed_pct > MIN_STOP_PCT:
            cur_pct = MIN_STOP_PCT + (speed_pct - MIN_STOP_PCT) * (remaining_deg / DECEL_DEG)

        if heading is not None:
            base_pct = cur_pct if cm > 0 else -cur_pct
            error = (target_heading - inertial_sensor.heading(DEGREES) + 540) % 360 - 180
            derivative = error - prev_error
            prev_error = error
            steer = kP_steer * error + kD_steer * derivative

            left_pct = max(-100, min(100, base_pct + steer))
            right_pct = max(-100, min(100, base_pct - steer))

            LeftMotors.spin(FORWARD if left_pct >= 0 else REVERSE, abs(left_pct), PERCENT)
            RightMotors.spin(FORWARD if right_pct >= 0 else REVERSE, abs(right_pct), PERCENT)
        else:
            LeftMotors.spin(direction, cur_pct, PERCENT)
            RightMotors.spin(direction, cur_pct, PERCENT)

        wait(10, MSEC)

    if stop:
        LeftMotors.stop(BRAKE)
        RightMotors.stop(BRAKE)
        _rolling_move = False
    else:
        _rolling_move = True

def turn_to(heading_deg, timeout=1.0, stop=True, forward_pct=0):
    """PD turn to an absolute heading in degrees (0 = forward at auton start; positive = right).
    Mirrored automatically for the right auton side.
    Set stop=False (and optional forward_pct) for a rolling arc turn in COAST mode."""
    global _rolling_move
    if auton_side == "right":
        heading_deg = -heading_deg

    target = heading_deg % 360

    kP = 0.26          # turning strength
    kD = 1.05          # damping / braking
    MAX_VOLTS = 8.0    # cap turn speed
    MIN_VOLTS = 2.0    # lower min voltage prevents hunting past +/-2 deg tolerance
    TOLERANCE = 2.0    # degrees
    SETTLE_MS = 20     # brief settle inside tolerance

    stop_mode = BRAKE if stop else COAST
    LeftMotors.set_stopping(stop_mode)
    RightMotors.set_stopping(stop_mode)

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
            if not stop:
                break
            LeftMotors.stop(BRAKE)
            RightMotors.stop(BRAKE)
            if abs(derivative) < 0.35:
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

            if forward_pct != 0:
                base_volts = (forward_pct / 100.0) * 12.0
                left_v = max(-12.0, min(12.0, base_volts + output))
                right_v = max(-12.0, min(12.0, base_volts - output))
                LeftMotors.spin(FORWARD, left_v, VOLT)
                RightMotors.spin(FORWARD, right_v, VOLT)
            else:
                LeftMotors.spin(FORWARD, output, VOLT)
                RightMotors.spin(REVERSE, output, VOLT)

        wait(10, MSEC)

    if stop:
        LeftMotors.stop(BRAKE)
        RightMotors.stop(BRAKE)
        _rolling_move = False
    else:
        _rolling_move = True

def control_arm(raise_pct, velocity=60, timeout=None, wait_done=True):
    """Moves the arm to raise_pct percent of its maximum height (405 degrees).
    Automatically estimates timeout and exits early if against a hardstop.
    Set wait_done=False to overlap arm motion with driving/turning."""
    goal_rotation = (raise_pct / 100) * 405
    current_pos = Arm.position(DEGREES)
    delta_deg = abs(goal_rotation - current_pos)

    if delta_deg <= 2.0:
        return

    if timeout is None:
        est_sec = delta_deg / max(10.0, 6.0 * velocity)  # 36:1 motor = 600 deg/s at 100%
        timeout = max(0.35, est_sec + 0.25)

    Arm.set_timeout(timeout, SECONDS)
    Arm.spin_to_position(goal_rotation, DEGREES, velocity, PERCENT, wait=False)

    if not wait_done:
        return

    start_time = brain.timer.time(MSEC)
    last_pos = current_pos
    last_progress_at = start_time

    while True:
        now = brain.timer.time(MSEC)
        pos = Arm.position(DEGREES)

        if abs(goal_rotation - pos) <= 3.0 or now - start_time >= timeout * 1000:
            break

        if abs(pos - last_pos) >= 1.5:
            last_pos = pos
            last_progress_at = now
        elif now - start_time > 120 and now - last_progress_at >= 100:
            break  # hardstop / stall exit instead of waiting full timeout

        wait(10, MSEC)

    Arm.stop(HOLD)

# --- Event Callbacks (Input Handling) ---

def controller_b_pressed_callback():
    """Toggles slow mode for finer control."""
    global slow_mode
    slow_mode = not slow_mode
    
    controller_1.screen.clear_row(1)
    controller_1.screen.set_cursor(1, 1)
    if slow_mode:
        controller_1.screen.print("SLOW MODE")
    else:
        controller_1.screen.print("FAST MODE")

def controller_down_pressed_callback(): #workaround for firmware bug where motors lock up after program termination
    Arm.set_stopping(BRAKE)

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

        LeftMotors.set_velocity(leftspeed, PERCENT)
        RightMotors.set_velocity(rightspeed, PERCENT)
        
        # Drive Movement
        LeftMotors.spin(FORWARD)
        RightMotors.spin(FORWARD)
        
        wait(5, MSEC) # Small delay for stability

# --- Setup and Main Execution ---

print("\033[2J")
wait(200, MSEC)

# --- Event Binding ---
controller_1.buttonB.pressed(controller_b_pressed_callback)
controller_1.buttonDown.pressed(controller_down_pressed_callback)
controller_1.buttonLeft.pressed(controller_left_pressed_callback)
controller_1.buttonRight.pressed(controller_right_pressed_callback)

wait(200, MSEC)
print("\033[2J")

# --- Main autonomous routine ---
def autonomous(): 
    #IMPORTANT -- robot should be placed right in the center with pin held -- IMPORTANT
    global side_selector_locked, _auton_start_ms
    side_selector_locked = True 
    drivetrain.set_heading(0, DEGREES) #calibrate
    _auton_start_ms = brain.timer.time(MSEC)

    #Free toggle mechanism (initially tied down by rubber bands for space)
    control_arm(8, 30)
    move_bot(18, 0.3)
    control_arm(45, 70)
    control_arm(5, 80) 
    auton_log("freed toggle")

    #Do toggle
    move_bot(-8.4, 0.2)
    control_arm(17.5, 27) # Lift 1st toggle
    control_arm(10, 50)   # set low
    move_bot(-2.65, 0.15)
    control_arm(25, 27)   # second toggle (combined 20->25 into one smooth lift)
    move_bot(5.1, 0.43)
    auton_log("done toggles")

    turn_to(-60) # Turn to 1st goal
    move_bot(49, 1.5)
    move_bot(-5, 0.3)
    control_arm(4, 35) #Set pin in goal
    Claw.spin(FORWARD, 100, PERCENT) # Open Claw
    wait(0.08, SECONDS)
    move_bot(-22, 0.4)
    Claw.stop()
    auton_log("scored 1st goal")

    control_arm(0, 35, wait_done=False) # lower arm while turning
    turn_to(-28)
    Claw.spin(REVERSE, 100, PERCENT)
    move_bot(36, 0.7, stop=False)
    move_bot(30, 1.5, heading=-32)  # smoothly curve to -35 deg while rolling, then brake
    wait(0.1, SECONDS)
    Claw.stop()
    control_arm(30, 35, wait_done=False)
    move_bot(30, 2, heading=-180)  # smoothly curve to -170 deg while rolling, then brake
    auton_log("auton complete")

print("\033[2J")
wait(200, MSEC)

competition = Competition(driver_control, autonomous)