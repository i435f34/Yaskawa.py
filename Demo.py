from underautomation.yaskawa.connect_parameters import ConnectParameters
from underautomation.yaskawa.yaskawa_robot import YaskawaRobot
from underautomation.yaskawa import high_speed_e_server as server

"""
Yaskawa Robot control Demo
---------------------------
This script connects to a Yaskawa robot via Ethernet using the UnderAutomation SDK 
and demonstrates a list of functions to test and operate the robot.

It includes examples for:
    - Connecting to the robot
    - Reading status, positions, and job info
    - Resetting alarms and enabling servos
    - Executing joint and Cartesian movements
    - Selecting jobs and retrieving alarms

Use this as a reference or verification tool for robot connectivity and functionality.
Ensure the robot is in a safe state before running motion commands.
"""

ROBOT_IP = "192.168.1.12"
JOB_NAME = "TEST-PEN-TRAJ"
PERFORM_JOB = False

try:
    # Initialize and connect
    robot = YaskawaRobot()
    parameters = ConnectParameters(ROBOT_IP)
    parameters.ping_before_connect = True
    robot.connect(parameters)

    if robot.high_speed_e_server.connected:
        print("Connected to robot.")

    # Read robot status
    status = robot.high_speed_e_server.get_status_information()
    print(f"Servo ON: {status.servo_on}")

    # Read Job information
    job_info = robot.high_speed_e_server.get_executing_job_information()
    print(f"Active Job: {job_info.name}")

    # Read Cartesian position
    pos = robot.high_speed_e_server.get_robot_cartesian_position()
    print(f"Cartesian Coordinates [mm]: X={pos.x}, Y={pos.y}, Z={pos.z}")
    print(f"Orientation [deg] RX={pos.rx}, RY={pos.ry}, RZ={pos.rz}")

    # Read Joint position
    joints = robot.high_speed_e_server.get_robot_joint_position()
    print("Joint Positions (Pulse):")
    for i, axis in enumerate(
        [
            joints.axis1,
            joints.axis2,
            joints.axis3,
            joints.axis4,
            joints.axis5,
            joints.axis6,
        ],
        start=1,
    ):
        print(f"  Axis {i}: {axis}")

    # Read Axis error
    group = server.RobotControlGroup(server.ControlGroup.RobotPulseValue, 1)
    error = robot.high_speed_e_server.get_position_error(group)
    print(f"S axis error: {error.axis1}")

    # Robot runtime stats
    management_time = robot.high_speed_e_server.get_management_time(
        server.ManagementTimeType.ControlPowerOnTime
    )
    print(f"Elapsed Time (Power On): {management_time.ellapse_time}")

    # Read active alarms
    alarm_info = robot.high_speed_e_server.get_alarm_extended(
        server.RobotRecentAlarm.Latest
    )
    print(f"Latest Alarm: {alarm_info.text}")

    # Reset alarms
    robot.high_speed_e_server.alarm_reset(server.AlarmResetType.Reset)

    # Turn on servos
    input("Press Enter to turn on servos.")
    robot.high_speed_e_server.servo_command(server.OnOffCommandType.Servo, True)

    if PERFORM_JOB:
        # Select and confirm job
        robot.high_speed_e_server.select_job(JOB_NAME, 1)
        job_info = robot.high_speed_e_server.get_executing_job_information()
        print(f"Selected Job: {job_info.name}")

        # Start selected job
        if job_info.name == JOB_NAME:
            input("Press Enter to start job.")
            start_result = robot.high_speed_e_server.start_job()
    else:
        # Absolute joint movements to home position
        joints_target = [0, 0, 0, 0, 0, 0]  # [pulse]
        input(f"Press Enter to move to home position: {joints_target}")
        robot.high_speed_e_server.move_joints(
            joints_target,
            classification=server.PositionCommandClassification.LinkPercent,
            speed=5.0,
        )

        # Relative Cartesian movements along X
        step_mm = 10.0
        for i in range(3):
            input(f"Press Enter to move X axis by {step_mm} mm (Step {i+1}/3)")
            robot.high_speed_e_server.move_cartesian(
                x=step_mm,
                y=0.0,
                z=0.0,
                rx=0.0,
                ry=0.0,
                rz=0.0,
                speed=20.0,
                classification=server.PositionCommandClassification.Cartesian_MM_S,
                commandtype=server.PositionCommandType.StraightIncrement,
                coordinate=server.PositionCommandOperationCoordinate.Base,
            )

    # Turn off servos
    input("Press Enter to turn off servos.")
    robot.high_speed_e_server.servo_command(server.OnOffCommandType.Servo, False)

except Exception as e:
    print(f"[ERROR] {e}")

finally:
    robot.high_speed_e_server.servo_command(server.OnOffCommandType.Servo, False)
