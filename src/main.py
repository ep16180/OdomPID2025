# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       szhu                                                         #
# 	Created:      4/5/2025, 2:51:53 PM                                         #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *

brain=Brain()
controller = Controller()

DriveLU = Motor(Ports.PORT20, True)
DriveLD = Motor(Ports.PORT11, True)
DriveRU = Motor(Ports.PORT10, True)
DriveRD = Motor(Ports.PORT1, True)
DriveLeft = MotorGroup(DriveLD,DriveLU)
DriveRight = MotorGroup(DriveRD,DriveRU)
intakeL = Motor(Ports.PORT2, True)
intakeR = Motor(Ports.PORT5)
intake = MotorGroup(intakeL, intakeR)
armR = Motor(Ports.PORT12, True)
armL = Motor(Ports.PORT9)
arm = MotorGroup(armR, armL)
dunker = Motor(Ports.PORT18)

clamp = DigitalOut(brain.three_wire_port.g)
doinker = DigitalOut(brain.three_wire_port.h)

color = Optical(Ports.PORT6)
distance = Distance(Ports.PORT19)
color2 = Optical(Ports.PORT7)
inertial = Inertial(Ports.PORT18)
rotation = Rotation(Ports.PORT21)
lowerSwitch = DigitalIn(brain.three_wire_port.f)
# upperSwitch = DigitalIn(brain.three_wire_port.a)

Err_th = 5
targetX = 0
odom = Rotation(Ports.PORT13)

inertial_starting_deg = 0.0
# odom_location = [0.0, -70.0, 0.0, 0.0] #abs x in, abs y in, abs rotation deg, odom_reading_deg
odom_location = [0.0, -60.0, inertial_starting_deg, 0.0] #test

INTAKE_V_PC = 100

def debug():
    global odom_location
    while True:
        controller.screen.clear_screen()
        controller.screen.set_cursor(1,1)
        controller.screen.print("x:{0:.1f}".format(odom_location[0]))
        controller.screen.set_cursor(2,1)
        controller.screen.print("y:{0:.1f}".format(odom_location[1]))
        controller.screen.set_cursor(3,1)
        controller.screen.print("dir:{0:.1f}".format(odom_location[2]))

        # brain.screen.clear_screen()
        # brain.screen.set_cursor(1,1)
        # brain.screen.print("x:{}".format(odom_location[0]))
        # brain.screen.set_cursor(2,1)
        # brain.screen.print("y:{}".format(odom_location[1]))

        # print("{0:.1f},{1:.1f},{2:.1f}".format(brain.timer.time(MSEC), odom_location[3], DriveLeft.position(DEGREES)))
        wait(100)

def sinc(x):
    if x == 0:
        return 1
    else:
        return math.sin(x) / x

def odometry_calc(odom_location):
   
    pre_x = odom_location[0]
    pre_y = odom_location[1]
    pre_dir_deg = odom_location[2]
    pre_odom_reading_deg = odom_location[3]

    current_odom_reading_deg = odom.position(DEGREES)
    current_direction_deg = inertial.rotation(DEGREES)

    piover180 = math.pi / 180

    d_odom_length_in = (current_odom_reading_deg - pre_odom_reading_deg) * 8.66/360
    d_direction_rad = (current_direction_deg - pre_dir_deg) * piover180

    relative_y = d_odom_length_in * sinc(d_direction_rad)
    sinc2 = sinc(d_direction_rad/2)
    relative_x = d_odom_length_in * d_direction_rad / 2 * sinc2 * sinc2
    
    pre_dir_rad = pre_dir_deg * piover180
    s = math.sin(pre_dir_rad)
    c = math.cos(pre_dir_rad)
    absolute_x = pre_x + (relative_x * c + relative_y * s)
    absolute_y = pre_y + (relative_y * c - relative_x * s)

    return [absolute_x, absolute_y, current_direction_deg, current_odom_reading_deg]

def odometry_update():
    global odom_location
    absolute_x = 0
    absolute_y = 0

    while True:
        pre_x = odom_location[0]
        pre_y = odom_location[1]
        pre_dir_deg = odom_location[2]
        pre_odom_reading_deg = odom_location[3]

        current_odom_reading_deg = odom.position(DEGREES)
        current_direction_deg = inertial.rotation(DEGREES)

        d_odom_length_in = (current_odom_reading_deg - pre_odom_reading_deg) * 8.66/360
        d_direction_rad = (current_direction_deg - pre_dir_deg) * math.pi / 180

        relative_y = d_odom_length_in * sinc(d_direction_rad)
        sinc2 = sinc(d_direction_rad/2)
        relative_x = d_odom_length_in * d_direction_rad / 2 * sinc2 * sinc2
        
        pre_dir_rad = pre_dir_deg * math.pi / 180
        s = math.sin(pre_dir_rad)
        c = math.cos(pre_dir_rad)
        absolute_x = pre_x + (relative_x * c + relative_y * s)
        absolute_y = pre_y + (relative_y * c - relative_x * s)

        odom_location = [absolute_x, absolute_y, current_direction_deg, current_odom_reading_deg]

        wait(5)

def oPID_Drive(tx, ty, direction=1, V_MX_MAG=60, kp=0.25, kd=0.1, ki=0.001, timeout_flag=True, timeout=10000, tkp=0.4, tkd=0.1, tki=0.01, motor_stopping=BrakeType.BRAKE, Err_th=20): #0.8 tkp old
    global Distance_DEG, error, velocity, sign, odom_location
    loop = 0
    deadband_in = 2
    targetX = tx
    Distance_DEG = 0
    DriveLeft.stop()
    DriveRight.stop()
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    # setRot()
    # inches = math.sqrt(tx*tx + ty*ty)
    # turngoal = math.atan(ty/tx)
    if timeout_flag == True:
        timeout_MSEC= timeout
    V_TH = 2
    velocity = 9999 #preset value so that the loop can begin
    error = 9999#0
    Ierror = 0
    Derror = 0
    pre_error = 0
    # y_error_in = 9999
    # x_error_in = 9999
    I_th = 0
    # Distance_DEG = ((inches) * 720) / 39.37007 #GR=1/2.5
    # Distance_DEG = ((inches) * 900) / 39.37007 #GR=1/2
    # Distance_DEG = ((inches) * 830.7692308) / 39.37007 #GR=3/5
    initial_relX = tx - odom_location[0]
    initial_relY = ty - odom_location[1]
    error_dist_in = math.sqrt((tx - odom_location[0]) * (tx - odom_location[0]) + (ty - odom_location[1]) * (ty - odom_location[1]))
    target_dist_in = error_dist_in
    I_th = error_dist_in * 0.1
    CONV_DEG_TO_PCT = 100/180
    initial_angle = odom_location[2]
    turnError = 9999
    IturnError = 0
    DturnError = 0
    current_dir_DEG = 0
    preTurnError = 0
    # x_err_th_in = 2
    # y_err_th_in = 2
    DriveLeft.spin(FORWARD)
    DriveRight.spin(FORWARD)
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    brain.timer.clear()
    kv = 0
    oerror = 9999
    oErrTH = error_dist_in * 0.2

    curr_rot_deg_in_360 = initial_angle % 360
    if curr_rot_deg_in_360 > 180:
        curr_rot_deg_in_360 -= 360
    
    x_error_in = tx - odom_location[0]
    y_error_in = ty - odom_location[1]
    raw_turngoal = coordinate_to_rot_angle_deg(x_error_in, y_error_in)
    if raw_turngoal >= 0:
        turngoal = raw_turngoal + initial_angle - curr_rot_deg_in_360
    else:
        turngoal = 180+ (raw_turngoal) + initial_angle - curr_rot_deg_in_360
    # print(x_error_in)
    # print(y_error_in)
    # print(curr_rot_deg_in_360)
    # print(raw_turngoal)
    # print(turngoal)
    # print(initial_angle)
    turngoal_initial = turngoal
    # return
    angle_adjustment_th = 5
    while (abs(oerror) > Err_th) and brain.timer.time(MSEC) < timeout_MSEC : #and x_error_in < x_err_th_in and y_error_in < y_err_th_in:
        #adjusting angle
        # odom_location = odometry_calc(odom_location)
        curr_x = odom_location[0]
        curr_y = odom_location[1]
        current_dir_DEG = odom_location[2]
        x_error_in = tx - curr_x
        y_error_in = ty - curr_y
        curr_rot_deg_in_360 = current_dir_DEG % 360
        if curr_rot_deg_in_360 > 180:
            curr_rot_deg_in_360 -= 360
        raw_turngoal = coordinate_to_rot_angle_deg(x_error_in, y_error_in)
        if raw_turngoal >= 0:
            turngoal = raw_turngoal # + initial_angle - curr_rot_deg_in_360
        else:
            turngoal = 180 + raw_turngoal# + initial_angle - curr_rot_deg_in_360
        # turnError = -turngoal +current_dir_DEG
        turnError = turngoal_initial - turngoal
        IturnError = IturnError + turnError
        if abs(turnError) > I_th:
            IturnError = 0
        DturnError = turnError - preTurnError
        turnV = turnError * tkp + DturnError * tkd + IturnError * tki
        turnVPCT = turnV * CONV_DEG_TO_PCT
        turnVPCT = min(100, max(-100, turnVPCT))
        lv = turnVPCT 
        rv = -1 * turnVPCT
        preTurnError = turnError

        #driving forward
        error_dist_in = math.sqrt(x_error_in * x_error_in + y_error_in * y_error_in)
        oerror = direction*((error_dist_in) * 830.7692308) / 39.37007

        if abs(x_error_in) < deadband_in and abs(y_error_in) > deadband_in and initial_relY * y_error_in < 0:
            oerror = -oerror

        elif abs(y_error_in) < deadband_in and abs(x_error_in) > deadband_in and initial_relX * x_error_in < 0:
            oerror = -oerror

        elif abs(y_error_in) >= deadband_in and abs(x_error_in) >= deadband_in:
            if initial_relX * x_error_in < deadband_in and initial_relY * y_error_in < deadband_in:
                oerror = -oerror
        
        Ierror = Ierror + oerror
        if abs(oerror) > I_th:
            Ierror = 0
        
        Derror = oerror - pre_error

        velocity = oerror * kp + Derror * kd + Ierror * ki
        velocity = min(V_MX_MAG, max(-V_MX_MAG, velocity))

        pre_error = oerror
        if error_dist_in < angle_adjustment_th:
            lv = 0
            rv = 0
        final_lv = velocity + lv
        final_rv = velocity + rv
        # if final_lv > 100:
        #     final_lv = 100
        # if final_lv < -100:
        #     final_lv = -100
        # if final_rv > 100:
        #     final_rv = 100
        # if final_rv < -100:
        #     final_rv = -100

        #s-curve start
        kv = loop*0.15
        if kv > 1:
            kv = 1
        x=1
        if error_dist_in < target_dist_in * 0.8:
            x = error_dist_in/(target_dist_in*0.8) - 1
            kv = 1-(x * x)*0.5
        # DriveLeft.set_velocity(-final_lv*kv, PERCENT)
        # DriveRight.set_velocity(final_rv*kv, PERCENT)
        speed_volts_l = final_lv * kv * 0.12
        speed_volts_r = final_rv * kv * 0.12
        # if speed_volts < 0:
        #     speed_volts = abs(speed_volts)
        #     DriveLeft.spin(FORWARD, speed_volts, VOLT)
        #     DriveRight.spin(REVERSE, speed_volts, VOLT)
        # else:
        #     speed_volts = abs(speed_volts)
        #     DriveLeft.spin(REVERSE, speed_volts, VOLT)
        #     DriveRight.spin(FORWARD, speed_volts, VOLT)
        DriveLeft.spin(FORWARD, -speed_volts_l, VOLT)
        DriveRight.spin(FORWARD, speed_volts_r, VOLT)

        print("{0:.1f},{1:.0f},{2:.0f}".format(error_dist_in, oerror,turngoal))
        # print("{0:.1f},{1:.1f},{2:.1f},{3:.1f},{4:.1f}".format(odom_location[0], odom_location[1],x_error_in,y_error_in,turngoal))
        # print("{0:.1f},{1:.1f},{2:.1f},{3:.1f},{4:.1f}".format(x_error_in,y_error_in,raw_turngoal,turngoal,turnError))
        # print("{0:.1f},{1:.1f},{2:.1f}".format(raw_turngoal,turngoal,turnError))
        
        # print("{0:.1f},{1:.1f},{2:.1f},{3:.1f}".format(brain.timer.time(MSEC), y_error_in, odom_location[1], oerror))
        loop = loop + 0.1
        wait(5, MSEC)
    brain.timer.clear()
    DriveLeft.stop(motor_stopping)
    DriveRight.stop(motor_stopping)
    print("-=-=End Drive=-=-")

def oPID_Drive_ocilation_fix(tx, ty, direction=1, V_MX_MAG=60, kp=0.25, kd=0.1, ki=0.001, timeout_flag=True, timeout=6000, tkp=0.4, tkd=0.1, tki=0.01, motor_stopping=BrakeType.BRAKE, Err_th=20): #0.8 tkp old
    global Distance_DEG, error, velocity, sign, odom_location
    loop = 0
    deadband_in = 2
    targetX = tx
    Distance_DEG = 0
    DriveLeft.stop()
    DriveRight.stop()
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    # setRot()
    # inches = math.sqrt(tx*tx + ty*ty)
    # turngoal = math.atan(ty/tx)
    if timeout_flag == True:
        timeout_MSEC= timeout
    V_TH = 2
    velocity = 9999 #preset value so that the loop can begin
    error = 9999#0
    Ierror = 0
    Derror = 0
    pre_error = 0
    y_error_in = 9999
    x_error_in = 9999
    I_th = 0
    # Distance_DEG = ((inches) * 720) / 39.37007 #GR=1/2.5
    # Distance_DEG = ((inches) * 900) / 39.37007 #GR=1/2
    # Distance_DEG = ((inches) * 830.7692308) / 39.37007 #GR=3/5
    initial_relX = tx - odom_location[0]
    initial_relY = ty - odom_location[1]
    error_dist_in = math.sqrt((tx - odom_location[0]) * (tx - odom_location[0]) + (ty - odom_location[1]) * (ty - odom_location[1]))
    target_dist_in = error_dist_in
    I_th = error_dist_in * 0.1
    CONV_DEG_TO_PCT = 100/180
    initial_angle = odom_location[2]
    turnError = 9999
    IturnError = 0
    DturnError = 0
    current_dir_DEG = 0
    preTurnError = 0
    x_err_th_in = 2
    y_err_th_in = 2
    DriveLeft.spin(FORWARD)
    DriveRight.spin(FORWARD)
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    brain.timer.clear()
    kv = 0
    oerror = 9999
    oErrTH = error_dist_in * 0.2
    while (abs(oerror) > Err_th) and brain.timer.time(MSEC) < timeout_MSEC : #and x_error_in < x_err_th_in and y_error_in < y_err_th_in:
        #adjusting angle
        # odom_location = odometry_calc(odom_location)
        curr_x = odom_location[0]
        curr_y = odom_location[1]
        current_dir_DEG = odom_location[2]
        x_error_in = tx - curr_x
        y_error_in = ty - curr_y
        IturnError = IturnError + turnError
        DturnError = turnError - preTurnError
        turnV = turnError * tkp + DturnError * tkd + IturnError * tki
        turnVPCT = turnV * CONV_DEG_TO_PCT
        turnVPCT = min(100, max(-100, turnVPCT))
        lv = turnVPCT
        rv = -1 * turnVPCT
        preTurnError = turnError

        #driving forward
        error_dist_in = math.sqrt(x_error_in * x_error_in + y_error_in * y_error_in)
        oerror = direction*((error_dist_in) * 830.7692308) / 39.37007

        if abs(x_error_in) < deadband_in and abs(y_error_in) > deadband_in and initial_relY * y_error_in < 0:
            oerror = -oerror

        elif abs(y_error_in) < deadband_in and abs(x_error_in) > deadband_in and initial_relX * x_error_in < 0:
            oerror = -oerror

        elif abs(y_error_in) >= deadband_in and abs(x_error_in) >= deadband_in:
            if initial_relX * x_error_in < deadband_in and initial_relY * y_error_in < deadband_in:
                oerror = -oerror
        
        Ierror = Ierror + oerror
        if oerror > I_th:
            Ierror = 0
        
        Derror = oerror - pre_error

        velocity = oerror * kp + Derror * kd + Ierror * ki
        velocity = min(V_MX_MAG, max(-V_MX_MAG, velocity))

        pre_error = oerror
        final_lv = velocity
        final_rv = velocity
        if final_lv > 100:
            final_lv = 100
        if final_lv < -100:
            final_lv = -100
        if final_rv > 100:
            final_rv = 100
        if final_rv < -100:
            final_rv = -100

        #s-curve start
        kv = loop*0.15
        if kv > 1:
            kv = 1
        x=1
        if error_dist_in < target_dist_in * 0.8:
            x = error_dist_in/(target_dist_in*0.8) - 1
            kv = 1-(x * x)*0.5
        DriveLeft.set_velocity(-final_lv*kv, PERCENT)
        DriveRight.set_velocity(final_rv*kv, PERCENT)

        print("{0:.1f},{1:.1f},{2:.1f}".format(final_lv*kv+rv, -final_rv*kv+lv, odom_location[2]))
        
        # print("{0:.1f},{1:.1f},{2:.1f},{3:.1f}".format(brain.timer.time(MSEC), y_error_in, odom_location[1], oerror))
        loop = loop + 0.1
        wait(10, MSEC)
    brain.timer.clear()
    DriveLeft.stop(motor_stopping)
    DriveRight.stop(motor_stopping)
    print("-=-=End Drive=-=-")

def coordinate_to_rot_angle_deg(x, y):
    if y != 0:
        angle = math.atan(x/y) *180 / math.pi
    elif x >= 0:
        angle = 90
    else:
        angle = -90
    return angle

def convert_atan_to_rotation(theta, relX):
    if (relX) >= 0:
        out = 90- theta
    else:
        out = -(90+theta)
    return out

def oPID_Turn(tx, ty, kp=0.85, kd=0.9, ki=0.01, runtime=5, err_th=2, V_TH=3):
    brain.timer.clear()
    DriveLeft.stop()
    DriveRight.stop()
    DriveLeft.set_position(0, DEGREES)
    DriveRight.set_position(0, DEGREES)
    curr_X = odom_location[0]
    curr_Y = odom_location[1]
    curr_rot_deg = odom_location[2]
    curr_rot_deg_in_360 = curr_rot_deg % 360
    if curr_rot_deg_in_360 > 180:
        curr_rot_deg_in_360 -= 360
    
    x_error_in = tx - curr_X
    y_error_in = ty - curr_Y
    turngoal = coordinate_to_rot_angle_deg(x_error_in, y_error_in)
    if (x_error_in > 0 and y_error_in < 0) or (x_error_in < 0 and y_error_in > 0):
        turngoal = 180 + turngoal
    turngoal = turngoal + curr_rot_deg - curr_rot_deg_in_360
    print(turngoal)
    print(curr_rot_deg_in_360)
    print(curr_rot_deg)
    # return
    CONV_DEG_TO_PCT = 100/180
    vPCT = 9999
    error = 9999
    Ierror = 0
    pre_error = 0
    Derror = 0
    I_th = turngoal * 0.1
    V_TH = 2
    err_th = 1#5
    DriveLeft.spin(FORWARD)
    DriveRight.spin(REVERSE)
    brain.screen.clear_screen() 
    brain.timer.clear()
    while ((math.fabs(vPCT) > V_TH) or (math.fabs(error) > err_th)) and (brain.timer.time(SECONDS) < runtime):
        # current_dir_DEG = brain_inertial.rotation(DEGREES)
        current_dir_DEG = inertial.rotation(DEGREES)
        error = turngoal - current_dir_DEG
        Ierror = Ierror + error
        if error <= err_th or error > I_th:
            Ierror = 0
        Derror = error - pre_error
        velocity = error * kp + Derror * kd + Ierror * ki
        vPCT = velocity * CONV_DEG_TO_PCT
        vPCT = min(100, max(-100, vPCT))
        lv = vPCT 
        rv = vPCT
        pre_error = error
        DriveLeft.set_velocity(lv, PERCENT)
        DriveRight.set_velocity(rv, PERCENT)
        # print("===========")
        # print("d:{0:.1f},c:{1:.1f}".format(degrees,current_dir_DEG))
        # print("P:{0:.1f},D:{1:.1f}".format(error, Derror))
        # print("I:{0:.1f},V:{1:.1f}".format(Ierror, vPCT))
        # print("t:{0:.1f}".format(brain.timer.time(SECONDS)))
        # brain.screen.set_cursor(1, 1)
        # brain.screen.print("d:{0:.1f},c:{1:.1f}".format(degrees,current_dir_DEG))
        # brain.screen.set_cursor(2, 1)
        # brain.screen.print("P:{0:.1f},D:{1:.1f}".format(error, Derror))
        # brain.screen.set_cursor(3,1)
        # brain.screen.print("I:{0:.1f}".format(Ierror))
        # brain.screen.set_cursor(4,1)
        # brain.screen.print("t:{0:.1f}".format(brain.timer.time(SECONDS)))
        wait(20)
    DriveLeft.stop()
    DriveRight.stop()
    brain.timer.clear()
    print("-=-=End Turn=-=-")

def oPID_Arc(tx, ty, direction=1, V_MX_MAG=60, kp=0.25, kd=0.1, ki=0.001, timeout_flag=True, timeout=6000, tkp=0.4, tkd=0.1, tki=0.01, motor_stopping=BrakeType.BRAKE, Err_th=20): #0.8 tkp old
    global current_pos_DEG, Distance_DEG, error, velocity, sign, odom_location
    loop = 0
    curr_x = odom_location[0]
    curr_y = odom_location[1]
    x_error_in = tx - curr_x
    y_error_in = ty - curr_y

    curr_rot_deg = odom_location[2]
    curr_rot_deg_in_360 = curr_rot_deg % 360
    if curr_rot_deg_in_360 > 180:
        curr_rot_deg_in_360 -= 360
    angle = coordinate_to_rot_angle_deg(x_error_in, y_error_in) + curr_rot_deg - curr_rot_deg_in_360

    d = math.sqrt(x_error_in * x_error_in + y_error_in * y_error_in)
    DeltaL_in = 12.26/2
    theta = angle * math.pi/180
    Vcenter = d/(2*sinc(theta))
    Vr = Vcenter * (1- (2*DeltaL_in/d) * math.sin(theta))
    Vl = Vcenter * (1+ (2*DeltaL_in/d) * math.sin(theta))
    DriveLeft.stop()
    DriveRight.stop()
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    if timeout_flag == True:
        timeout_MSEC= timeout
    V_TH = 2
    velocity = 9999 #preset value so that the loop can begin
    error = 9999#0
    Ierror = 0
    Derror = 0
    pre_error = 0
    y_error_in = 9999
    x_error_in = 9999
    I_th = 0
    # Distance_DEG = ((inches) * 720) / 39.37007 #GR=1/2.5
    # Distance_DEG = ((inches) * 900) / 39.37007 #GR=1/2
    # Distance_DEG = ((inches) * 830.7692308) / 39.37007 #GR=3/5
    initial_relX = tx - odom_location[0]
    initial_relY = ty - odom_location[1]
    error_dist_in = math.sqrt((tx - odom_location[0]) * (tx - odom_location[0]) + (ty - odom_location[1]) * (ty - odom_location[1]))
    target_dist_in = error_dist_in
    I_th = error_dist_in * 0.1
    CONV_DEG_TO_PCT = 100/180
    initial_angle = odom_location[2]
    turnError = 9999
    IturnError = 0
    DturnError = 0
    current_dir_DEG = 0
    preTurnError = 0
    x_err_th_in = 2
    y_err_th_in = 2
    DriveLeft.spin(FORWARD)
    DriveRight.spin(FORWARD)
    DriveLeft.set_position(0, DEGREES)    
    DriveRight.set_position(0, DEGREES)
    brain.timer.clear()
    kv = 0
    oerror = 9999
    oErrTH = error_dist_in * 0.2
    while (abs(oerror) > Err_th) and brain.timer.time(MSEC) < timeout_MSEC : #and x_error_in < x_err_th_in and y_error_in < y_err_th_in:
        #adjusting arc
        curr_x = odom_location[0]
        curr_y = odom_location[1]
        x_error_in = tx - curr_x
        y_error_in = ty - curr_y
        curr_rot_deg = odom_location[2]
        curr_rot_deg_in_360 = curr_rot_deg % 360
        if curr_rot_deg_in_360 > 180:
            curr_rot_deg_in_360 -= 360
        angle = coordinate_to_rot_angle_deg(x_error_in, y_error_in) + curr_rot_deg - curr_rot_deg_in_360

        d = math.sqrt(x_error_in * x_error_in + y_error_in * y_error_in)
        
        theta = angle * math.pi/180
        Vcenter = d/(2*sinc(theta))
        Vr = Vcenter * (1- (2*DeltaL_in/d) * math.sin(theta))
        Vl = Vcenter * (1+ (2*DeltaL_in/d) * math.sin(theta))

        #driving forward
        error_dist_in = math.sqrt(x_error_in * x_error_in + y_error_in * y_error_in)
        oerror = direction*((error_dist_in) * 830.7692308) / 39.37007
        if initial_relX * x_error_in < 0 or initial_relY * y_error_in < 0:
            oerror = -oerror
        
        Ierror = Ierror + oerror
        if oerror > I_th:
            Ierror = 0
        
        Derror = oerror - pre_error

        velocity = oerror * kp + Derror * kd + Ierror * ki
        velocity = min(V_MX_MAG, max(-V_MX_MAG, velocity))

        pre_error = oerror
        final_lv = velocity# + lv
        final_rv = velocity# + rv
        if final_lv > 100:
            final_lv = 100
        if final_lv < -100:
            final_lv = -100
        if final_rv > 100:
            final_rv = 100
        if final_rv < -100:
            final_rv = -100

        #s-curve start
        kv = loop*0.15
        if kv > 1:
            kv = 1
        x=1
        if error_dist_in < target_dist_in * 0.8:
            x = error_dist_in/(target_dist_in*0.8) - 1
            kv = 1-(x * x)*0.5
        # DriveLeft.set_velocity(final_lv*kv, PERCENT)
        # DriveRight.set_velocity(-final_rv*kv, PERCENT)
        DriveLeft.set_velocity(Vl, PERCENT)
        DriveRight.set_velocity(-Vr, PERCENT)

        print("{0:.1f},{1:.1f}".format(Vl, Vr))
        
        # print("{0:.1f},{1:.1f},{2:.1f},{3:.1f}".format(brain.timer.time(MSEC), y_error_in, odom_location[1], oerror))
        loop = loop + 0.1
        wait(10, MSEC)
    brain.timer.clear()
    DriveLeft.stop(motor_stopping)
    DriveRight.stop(motor_stopping)
    print("-=-=End Drive=-=-")

def Wait_for_stopping(th=5):
    while abs(DriveLeft.velocity(PERCENT)) >= th:
        wait(5)

def report_odm_to_term():
    print("{0:0.1f},{1:0.1f},{2:0.1f},{3:0.0f}".format(odom_location[0],odom_location[1],odom_location[2],DriveLeft.velocity(PERCENT)))
    wait(5,MSEC)

def main():
    ou = Thread(odometry_update)
    wait(100)
    dbg = Thread( debug )
    # example for oPID_Drive():
    # oPID_Drive(0,48, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, Err_th=8, motor_stopping=BrakeType.COAST) # works

    # oPID_Drive(0,25.0, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, Err_th=345, motor_stopping=BrakeType.COAST) # works

    #right turn with simulated turn err
    if False:
        oPID_Turn(50.0, -50.0)
        Wait_for_stopping()
        report_odm_to_term()
        # oPID_Drive(-72.0, -60.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        # oPID_Drive(-72.0, -62.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        # oPID_Drive(-48.0, -60.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        oPID_Drive(-24.0, -60.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=35, motor_stopping=BrakeType.COAST) # working
        Wait_for_stopping(5)
        report_odm_to_term()

    #diagnal run
    if True:
        oPID_Turn(30.0, -84.0)
        Wait_for_stopping()
        report_odm_to_term()
        # # oPID_Drive(-72.0, -60.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        # # oPID_Drive(-72.0, -62.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        # # oPID_Drive(-48.0, -60.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        oPID_Drive(-24.0, -36.0, 1, V_MX_MAG= 60, kp=0.25, ki=0.001, kd=0.1, tkp=0.9, tkd = 0.0,tki = 0.0,Err_th=65, motor_stopping=BrakeType.COAST) # working
        Wait_for_stopping(5)
        report_odm_to_term()
    # oPID_Drive_Turn_Integrated()
    # oPID_Arc(24,24)

def autonomous():
    brain.screen.clear_screen()
    brain.screen.print("autonomous code")
    # place automonous code here
    main()

def user_control():
    brain.screen.clear_screen()
    brain.screen.print("driver control")
    # place driver control in this while loop
    # main()

def motorInit():
    # global ambience
    print("=====NEW=RUN=====")
    brain.screen.set_font(FontType.PROP60)
    brain.screen.clear_screen()
    brain.screen.draw_rectangle(0,0,479,239,Color.RED)
    brain.screen.set_cursor(1,1)
    brain.screen.print("motor init")

    DriveLeft.set_max_torque(100, PERCENT)
    DriveRight.set_max_torque(100, PERCENT)
    DriveLD.set_max_torque(100, PERCENT)
    DriveLU.set_max_torque(100, PERCENT)
    DriveRD.set_max_torque(100, PERCENT)
    DriveRU.set_max_torque(100, PERCENT)

    DriveLeft.set_velocity(100, PERCENT)
    DriveRight.set_velocity(100, PERCENT)
    DriveLD.set_velocity(100, PERCENT)
    DriveLU.set_velocity(100, PERCENT)
    DriveRD.set_velocity(100, PERCENT)
    DriveRU.set_velocity(100, PERCENT)

    intakeL.set_max_torque(100, PERCENT)
    intakeR.set_max_torque(100, PERCENT)
    intake.set_max_torque(100, PERCENT)
    intakeL.set_velocity(INTAKE_V_PC, PERCENT)
    intakeR.set_velocity(INTAKE_V_PC, PERCENT)
    intake.set_velocity(INTAKE_V_PC, PERCENT)

    arm.set_max_torque(100, PERCENT)
    arm.set_velocity(100, PERCENT)
    arm.set_position(0, DEGREES)
    arm.set_timeout(1, SECONDS)
    arm.set_stopping(COAST)

    dunker.set_max_torque(100, PERCENT)
    dunker.set_velocity(100, PERCENT)
    dunker.set_position(0, DEGREES)
    dunker.set_stopping(HOLD)

    rotation.set_position(0)
    odom.set_position(0)

    color.set_light(LedStateType.OFF)
    color2.set_light(LedStateType.OFF)

    # getAmbientLight()
    if False:
        pass#exit()
    elif True:
        brain.screen.clear_screen()
        brain.screen.draw_rectangle(0,0,479,239,Color.GREEN)
        brain.screen.print("MOTORINIT done")

def calibrateInertial():
    wait(5)
    inertial.calibrate()
    print("start cal")
    while inertial.is_calibrating():
        sleep(5)
    wait(20)
    inertial.set_rotation(inertial_starting_deg)
    print("setRot")
    brain.screen.clear_screen()
    brain.screen.draw_rectangle(0,0,479,239,Color.RED)
    brain.screen.set_cursor(1,1)
    brain.screen.print("waiting for auton")    

# create competition instance
# comp = Competition(user_control, autonomous)

# actions to do when the program starts
motorInit()
calibrateInertial()
main()