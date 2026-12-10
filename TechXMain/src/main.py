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
Claw.set_velocity(70, PERCENT)
arm_sensor.set_position(0, DEGREES)
Arm.set_position(0, DEGREES)
Arm.set_stopping(HOLD) 

fb_filtered = 0.0 #for exponentional moving average
turn_filtered = 0.0 #for exponentional moving average
turn_small_filtered = 0.0 #for exponentional moving average
fb_small_filtered = 0.0 #for exponentional moving average
def update_drive():
    """Reads the joysticks and recomputes left/right drive speeds (deadzone, slow mode, and ratio-preserving scaling applied)."""
    global forwardback, turning, leftspeed, rightspeed, slow_mode
    global fb_filtered, turn_filtered, fb_small_filtered, turn_small_filtered

    fb_raw  = controller_1.axis3.position() / 100.0
    turn_raw = controller_1.axis4.position() / 100.0
    fb_small_raw  = controller_1.axis2.position() / 100.0
    turn_small_raw = controller_1.axis1.position() / 100.0
    EMA_SIGMA = 0.3 #for exponentional moving averag (lower = more smoothing)
    
    fb_filtered += (fb_raw - fb_filtered) * EMA_SIGMA 
    turn_filtered += (turn_raw - turn_filtered) * EMA_SIGMA
    fb_small_filtered += (fb_small_raw - fb_small_filtered) * EMA_SIGMA 
    turn_small_filtered += (turn_small_raw - turn_small_filtered) * EMA_SIGMA

    # deadzone 
    DRIVE_DEADZONE = 0.02  
    DRIVE_SMALL_DEADZONE = 0.05  

    if abs(fb_filtered) >= DRIVE_DEADZONE:
        forwardback = math.copysign((2**abs(fb_filtered) - 1) * 100, fb_filtered)
    elif abs(fb_small_filtered) >= DRIVE_SMALL_DEADZONE:
        forwardback = math.copysign(abs(fb_small_filtered) * 10, fb_small_filtered)
    else:
        forwardback = 0

    if abs(turn_filtered) >= DRIVE_DEADZONE:
        turning = ((3/4 * turn_filtered * abs(turn_filtered)) + (1/4 * turn_filtered)) * 100
    elif abs(turn_small_filtered) >= DRIVE_SMALL_DEADZONE:
        turning = math.copysign(abs(turn_small_filtered) * 10, turn_small_filtered)
    else:
        turning = 0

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

CLAW_HOLD_DELAY_MS = 150      # hold A this long before the claw reverses
CLAW_X_SPIN_MS = 1500         # how long X spins the claw forward

claw_prev_a = False
claw_prev_x = False
claw_a_pressed_at = None
claw_reversing = False
claw_x_active = False
claw_x_started_at = 0

def update_claw():
    """X: spin claw forward for 1.5 s, then hold. A: stop; hold A for 250 ms to spin in reverse."""
    global claw_prev_a, claw_prev_x, claw_a_pressed_at, claw_reversing, claw_reverse_started_at
    global claw_x_active, claw_x_started_at
    
    a_pressed = controller_1.buttonA.pressing()
    x_pressed = controller_1.buttonX.pressing()
    now = brain.timer.time(MSEC)

    if x_pressed and not claw_prev_x:
        Claw.spin(FORWARD, 100, PERCENT)
        claw_x_active = True
        claw_x_started_at = now
        claw_reversing = False
        claw_a_pressed_at = None

    if a_pressed and not claw_prev_a:
        claw_x_active = False
        claw_reversing = False
        Claw.stop(COAST)
        claw_a_pressed_at = now
    elif a_pressed and claw_a_pressed_at is not None and not claw_reversing:
        if now - claw_a_pressed_at >= CLAW_HOLD_DELAY_MS:
            Claw.spin(REVERSE, 100, PERCENT)
            claw_reversing = True

    if claw_prev_a and not a_pressed and claw_a_pressed_at is not None:
        Claw.stop(COAST)
        claw_a_pressed_at = None
        claw_reversing = False

    if claw_x_active and now - claw_x_started_at >= CLAW_X_SPIN_MS:
        Claw.stop(HOLD)
        claw_x_active = False

    claw_prev_a = a_pressed
    claw_prev_x = x_pressed

# --- Arm logic --- 

ARM_MAX_DEG = 400   # max height is 405 (here, 5 deg margin)
ARM_UP_MAX_VOLT = 8.5
ARM_DOWN_MAX_VOLT = 4
ARM_HOLD_DELAY_MS = 100

arm_direction = None
arm_brake_started_at = None
arm_at_top = False

def update_arm():
    """R1: raise arm. R2: lower arm."""
    global arm_direction, arm_brake_started_at
    global arm_at_top
    pos = Arm.position(DEGREES)
    if pos >= ARM_MAX_DEG:
        arm_at_top = True
    elif pos <= ARM_MAX_DEG - 10 or not controller_1.buttonR1.pressing():
        arm_at_top = False
        
    if controller_1.buttonR1.pressing() and not arm_at_top:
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
MIN_DRIVE_PCT = 5  # slowest move_bot speed (~3 cm/s); raise if slow moves stall or creep

drivetrain = SmartDrive(
    LeftMotors, RightMotors, inertial_sensor,
    WHEEL_CIRCUMFERENCE * 10,
    320, #width
    217, #length
    MM,
    EXT_GEAR_RATIO,  # TODO: verify with a 60 cm drive_for test; if it goes ~40 cm or ~90 cm, use 1 / GEAR_RATIO
)
drivetrain.set_stopping(BRAKE)
drivetrain.set_turn_velocity(70, PERCENT)
drivetrain.set_turn_threshold(1.5)  # degrees; default is 1
drivetrain.set_turn_constant(1.0)   # turn kp (0.1 - 4.0); raise if turns stop short, lower if they overshoot

_rolling_move = False  # tracks whether the previous move ended without stopping
_auton_start_ms = 0

def auton_log(label):
    """Prints elapsed autonomous time in ms for quick delay debugging."""
    print("[{:>5d} ms] {}".format(brain.timer.time(MSEC) - _auton_start_ms, label))

def stall_alert(label):
    """Buzzes the controller and logs when a motion gives up because the robot is stuck."""
    controller_1.rumble("--")
    auton_log("STALL: " + label)

def move_bot(cm, seconds, stop=True, LeftPercent=100, RightPercent=100, heading=None):
    """Drives cm (negative = backward) using Distance PID + optional Heading PID.
    stop=False runs at speed without braking (no distance ramp) and exits once distance is reached.
    heading (optional, degrees) drives along an absolute heading (mirrored for right auton)."""
    global _rolling_move
    if seconds <= 0 or cm == 0:
        return

    max_pct = max(MIN_DRIVE_PCT, min(100.0, abs(cm) / seconds / MAX_CMPS * 100.0))

    stop_mode = BRAKE if stop else COAST
    drivetrain.set_stopping(stop_mode)
    LeftMotors.set_stopping(stop_mode)
    RightMotors.set_stopping(stop_mode)

    deg_to_cm = WHEEL_CIRCUMFERENCE / (360.0 * MOTOR_REVS_PER_WHEEL_REV)
    start_left = LeftMotors.position(DEGREES)
    start_right = RightMotors.position(DEGREES)
    start_time = brain.timer.time(MSEC)

    # --- Distance PID gains (tune on robot) ---
    kP = 14.0          # % power per cm of error (higher = snappier short moves)
    kI = 0.08          # % per cm*tick (helps finish the last 1-2 cm against friction)
    kD = 22.0          # damping (raise if it overshoots, lower if sluggish)
    I_ZONE_CM = 5.0    # only accumulate I inside this distance (prevents windup)
    I_MAX = 15.0       # max I contribution (%)
    TOLERANCE_CM = 0.5 # acceptable distance error
    SETTLE_MS = 40     # time inside tolerance before stopping

    # --- Heading PID gains (straightening) ---
    use_heading = (heading is not None) or (LeftPercent == RightPercent)
    if heading is not None:
        target_heading = (-heading if auton_side == "right" else heading) % 360
    else:
        target_heading = drivetrain.heading(DEGREES)

    kP_h = 1.5         # % turn correction per degree of drift
    kD_h = 2.0
    MAX_TURN_PCT = 30.0

    prev_error_cm = float(cm)
    integral_cm = 0.0
    prev_h_error = (target_heading - drivetrain.heading(DEGREES) + 540) % 360 - 180
    settled_at = None

    last_progress_cm = 0.0
    last_progress_at = start_time
    max_ms = max(seconds * 2.5, seconds + 0.6) * 1000.0

    while True:
        now = brain.timer.time(MSEC)
        elapsed = now - start_time

        traveled_cm = (
            (LeftMotors.position(DEGREES) - start_left)
            + (RightMotors.position(DEGREES) - start_right)
        ) / 2.0 * deg_to_cm
        error_cm = cm - traveled_cm

        # Exit condition for rolling (stop=False) moves
        if not stop:
            if (cm > 0 and error_cm <= 0) or (cm < 0 and error_cm >= 0):
                break
            drive_output = max_pct if cm > 0 else -max_pct
        else:
            derivative_cm = error_cm - prev_error_cm
            prev_error_cm = error_cm

            if abs(error_cm) <= TOLERANCE_CM:
                drivetrain.stop(BRAKE)
                last_progress_at = now
                if abs(derivative_cm) < 0.05:
                    if settled_at is None:
                        settled_at = now
                    elif now - settled_at >= SETTLE_MS:
                        break
                if elapsed >= max_ms:
                    stall_alert("move_bot({}) timeout".format(cm))
                    break
                wait(10, MSEC)
                continue
            else:
                settled_at = None

            if abs(error_cm) <= I_ZONE_CM:
                integral_cm = max(-I_MAX / kI, min(I_MAX / kI, integral_cm + error_cm))
            else:
                integral_cm = 0.0

            drive_output = kP * error_cm + kI * integral_cm + kD * derivative_cm
            drive_output = max(-max_pct, min(max_pct, drive_output))

        # Safety stall + timeout exit
        if abs(traveled_cm - last_progress_cm) >= 0.2:
            last_progress_cm = traveled_cm
            last_progress_at = now
        elif stop and elapsed > 200 and now - last_progress_at >= 140:
            stall_alert("move_bot({}) stuck, {:.1f} cm short".format(cm, error_cm))
            break
        if elapsed >= max_ms:
            stall_alert("move_bot({}) timeout".format(cm))
            break
        

        # Heading correction (keeps robot straight without fighting curved moves)
        turn_output = 0.0
        if use_heading:
            h_error = (target_heading - drivetrain.heading(DEGREES) + 540) % 360 - 180
            h_deriv = (h_error - prev_h_error + 540) % 360 - 180
            prev_h_error = h_error
            turn_output = max(-MAX_TURN_PCT, min(MAX_TURN_PCT, kP_h * h_error + kD_h * h_deriv))

        if auton_side == "left":
            left_scale, right_scale = LeftPercent / 100.0, RightPercent / 100.0
        else:
            left_scale, right_scale = RightPercent / 100.0, LeftPercent / 100.0

        left_cmd = drive_output * left_scale + turn_output
        right_cmd = drive_output * right_scale - turn_output

        # Preserve ratio if heading correction pushes past 100%
        peak = max(abs(left_cmd), abs(right_cmd))
        if peak > 100.0:
            left_cmd = left_cmd / peak * 100.0
            right_cmd = right_cmd / peak * 100.0

        LeftMotors.spin(FORWARD if left_cmd >= 0 else REVERSE, abs(left_cmd), PERCENT)
        RightMotors.spin(FORWARD if right_cmd >= 0 else REVERSE, abs(right_cmd), PERCENT)
        wait(10, MSEC)

    if stop:
        drivetrain.stop(BRAKE)
        LeftMotors.stop(BRAKE)
        RightMotors.stop(BRAKE)
        _rolling_move = False
    else:
        _rolling_move = True

def turn_to(heading_deg, stop=True):
    """PD turn to an absolute heading in degrees (0 = forward at auton start; positive = right).
    Set stop=False to finish without braking (COAST) so the next move starts without a full stop.
    For curved paths, use move_bot(cm, seconds, heading=...) instead."""
    global _rolling_move
    if auton_side == "right": #flip for right auton
        heading_deg = -heading_deg

    target = heading_deg % 360

    # Velocity (PERCENT) control: the motor's internal PID adds power as needed, so small
    # commands still move the robot instead of stalling against friction like low VOLT did.
    # Gains converted from the old volt tuning (12 V = 100%); retune on the robot.
    kP = 1           # turning strength (% per degree)
    kD = 3          # damping / braking
    MAX_PCT = 80.0     # cap turn speed (was 8 V)
    MIN_PCT = 10.0      # minimum speed when stopped short of the target
    TOLERANCE = 2.0    # degrees
    SETTLE_MS = 20     # brief settle inside tolerance

    # Stall exit: give up if heading barely changes while power is applied (blocked robot)
    STALL_DEG = 0.5
    STALL_MS = 150
    STALL_GRACE_MS = 200

    stop_mode = BRAKE if stop else COAST
    drivetrain.set_stopping(stop_mode)

    prev_error = (target - drivetrain.heading(DEGREES) + 540) % 360 - 180
    settled_at = None
    start_time = brain.timer.time(MSEC)
    last_progress_heading = drivetrain.heading(DEGREES)
    last_progress_at = start_time

    while True:
        now = brain.timer.time(MSEC)
        current_heading = drivetrain.heading(DEGREES)

        error = (target - current_heading + 540) % 360 - 180
        derivative = (error - prev_error + 540) % 360 - 180
        prev_error = error

        if abs(error) <= TOLERANCE:
            if not stop:
                break
            drivetrain.stop(BRAKE)
            last_progress_at = now  # not pushing, so not stalled
            if abs(derivative) < 0.35:
                if settled_at is None:
                    settled_at = now
                elif now - settled_at >= SETTLE_MS:
                    break
        else:
            settled_at = None

            moved = abs((current_heading - last_progress_heading + 540) % 360 - 180)
            if moved >= STALL_DEG:
                last_progress_heading = current_heading
                last_progress_at = now
            elif now - start_time > STALL_GRACE_MS and now - last_progress_at >= STALL_MS:
                stall_alert("turn_to({}) stuck at {:.1f} deg".format(heading_deg, current_heading))
                break
            elif now - start_time > STALL_GRACE_MS and now - last_progress_at >= STALL_MS:
                stall_alert("turn_to({}) stuck at {:.1f} deg".format(heading_deg, current_heading))
                break
        if now - start_time >= 2500:
            stall_alert("turn_to({}) timeout".format(heading_deg))
            break

            output = kP * error + kD * derivative
            if abs(output) < MIN_PCT and abs(derivative) < 0.25:
                output = math.copysign(MIN_PCT, error)
            output = max(-MAX_PCT, min(MAX_PCT, output))

            drivetrain.turn(RIGHT if output > 0 else LEFT, abs(output), PERCENT)

        wait(10, MSEC)

    if stop:
        drivetrain.stop(BRAKE)
        _rolling_move = False
    else:
        _rolling_move = True

def control_arm(raise_pct, velocity=60, wait_done=True):
    """Moves the arm to raise_pct percent of its maximum height (405 degrees).
    Exits early if against a hardstop.
    Set wait_done=False to overlap arm motion with driving/turning."""
    goal_rotation = (raise_pct / 100) * 405
    current_pos = Arm.position(DEGREES)
    delta_deg = abs(goal_rotation - current_pos)

    if delta_deg <= 2.0:
        return

    Arm.spin_to_position(goal_rotation, DEGREES, velocity, PERCENT, wait=False)

    if not wait_done:
        return

    start_time = brain.timer.time(MSEC)
    last_pos = current_pos
    last_progress_at = start_time

    while True:
        now = brain.timer.time(MSEC)
        pos = Arm.position(DEGREES)

        if abs(goal_rotation - pos) <= 3.0:
            break

        if abs(pos - last_pos) >= 1.5:
            last_pos = pos
            last_progress_at = now
        elif now - start_time > 120 and now - last_progress_at >= 100:
            stall_alert("control_arm({}) stuck at {:.0f}%".format(raise_pct, pos / 405 * 100))
            break  # hardstop / stall exit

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
    #TODO: use brain.program_stop()

# --- Driver Control (Main Loop) ---

def driver_control():
    global forwardback, leftspeed, rightspeed, side_selector_locked
    side_selector_locked = True 
    
    claw_sensor.set_position(0, DEGREES) 
    
    controller_1.screen.clear_screen()
    controller_1.screen.set_cursor(1, 1)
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

def PD_controller_test():
    turn_to(-90)    
    auton_log("Turn 1")
    wait(0.2, SECONDS)
    turn_to(90)
    auton_log("Turn 2")
    wait(0.2, SECONDS)
    turn_to(-60)
    auton_log("Turn 3")
    wait(0.2, SECONDS)
    turn_to(60)
    auton_log("Turn 4")
    wait(0.2, SECONDS)
    turn_to(30)
    auton_log("Turn 5")
    wait(0.2, SECONDS)
    turn_to(-30)

# --- Main autonomous routine ---
def autonomous(): 
    #IMPORTANT -- robot should be placed right in the center with pin held -- IMPORTANT
    global side_selector_locked, _auton_start_ms
    side_selector_locked = True 
    drivetrain.set_heading(0, DEGREES) #calibrate
    _auton_start_ms = brain.timer.time(MSEC)

    #move_bot(cm, seconds): speed = distance / time (max 70 cm/s)

 #   move_bot(20,5) #testing
   
    #Free toggle mechanism (initially tied down by rubber bands for space)
    control_arm(10, 80)
    move_bot(18, 0.28)
    control_arm(45, 100) #raise arm to free toggle
     # Small delay for stability
    control_arm(5, 60) 
    auton_log("freed toggle")

    #Do toggle
    move_bot(-13, 0.23) #move back to toggle
    control_arm(35, 100)  
    move_bot(4, 0.06)
    auton_log("done toggles")
    control_arm(25, 55, wait_done=False) #lower arm while turning

    turn_to(-59) # Turn to 1st goal
    move_bot(35, 0.6)
    move_bot(-2, 0.08)
    wait(0.1, SECONDS) # Small delay for stability
    control_arm(0, 35) #Set pin in goal
    Claw.spin(FORWARD, 100, PERCENT) 
    wait(0.1, SECONDS) #wait for pin to stabilize in goal
    move_bot(-22, 0.3)
    Claw.stop()
    auton_log("scored 1st goal")

    control_arm(0, 35, wait_done=False) # lower arm while turning
    turn_to(-22)
    move_bot(40, 0.57, stop=False, LeftPercent=77, RightPercent=100)
    Claw.spin(REVERSE, 100, PERCENT)
    move_bot(6, 0.2, stop=False, LeftPercent=87, RightPercent=95)
    wait(0.7, SECONDS) 
    Claw.stop()
    control_arm(30, 35, wait_done=False)
    turn_to(-166)
    auton_log("Turn to Goal 2")
    move_bot(22, 0.5)
    control_arm(10, 35)
    Claw.spin(FORWARD, 100, PERCENT)
    wait(0.3, SECONDS) #wait for pin to stabilize in goal
    move_bot(-10, 0.2)
    Claw.stop()
    auton_log("Scored Pin 2")


# --- Overheat Warning ---
# V5 motors start cutting power around 55 C, so warn a bit before that.
OVERHEAT_WARN_C = 50   # warn at or above this
OVERHEAT_CLEAR_C = 45  # stop warning once it cools below this (prevents flicker)
OVERHEAT_ROW = 3       # controller screen row (rows 1-2 are used by side selector / slow mode)

MONITORED_MOTORS = [
    ("ArmA", Arm_motor_a),
    ("ArmB", Arm_motor_b),
    ("Claw", Claw),
    ("RightA", RightMotors_motor_a),
    ("RightB", RightMotors_motor_b),
    ("LeftA", LeftMotors_motor_a),
    ("LeftB", LeftMotors_motor_b),
]

def overheat_monitor():
    """Background loop: buzzes (three short) and shows the hottest motor on the controller."""
    hot = set()
    shown = ""
    while True:
        hottest_name = None
        hottest_temp = 0
        for name, motor in MONITORED_MOTORS:
            if not motor.installed():
                continue
            temp = motor.temperature(TemperatureUnits.CELSIUS)
            if temp >= OVERHEAT_WARN_C and name not in hot:
                hot.add(name)
                controller_1.rumble("...")
                print("OVERHEAT: {} at {:.0f} C".format(name, temp))
            elif temp < OVERHEAT_CLEAR_C and name in hot:
                hot.discard(name)
                print("cooled: {} at {:.0f} C".format(name, temp))
            if name in hot and temp > hottest_temp:
                hottest_name = name
                hottest_temp = temp

        text = "HOT {} {:.0f}C".format(hottest_name, hottest_temp) if hottest_name else ""
        # Redraw every loop while hot, since other code may clear the controller screen
        if text or text != shown:
            controller_1.screen.clear_row(OVERHEAT_ROW)
            if text:
                controller_1.screen.set_cursor(OVERHEAT_ROW, 1)
                controller_1.screen.print(text)
            shown = text

        wait(1, SECONDS)

overheat_thread = Thread(overheat_monitor)

# Clear console output buffer before starting main loop
print("\033[2J")
wait(200, MSEC)

competition = Competition(driver_control, autonomous)