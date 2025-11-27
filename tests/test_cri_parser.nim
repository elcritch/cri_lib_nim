import std/[sequtils, tables, unittest]

import ../cri_lib

proc approxEqualSeq(a, b: seq[float]; tol = 1e-6): bool =
  if a.len != b.len:
    return false
  for i in 0 ..< a.len:
    if abs(a[i] - b[i]) > tol:
      return false
  true

suite "CRI protocol parser":
  test "parse state":
    let testMessage = """
CRISTART 1234 STATUS MODE joint 
POSJOINTSETPOINT 1.00 2.00 3.00 4.00 5.00 6.00 7.00 8.00 9.00 10.00 11.00 12.00 13.00 14.00 15.00 16.00
POSJOINTCURRENT 1.00 2.00 3.00 4.00 5.00 6.00 7.00 8.00 9.00 10.00 11.00 12.00 13.00 14.00 15.00 16.00
POSCARTROBOT 10.0 20.0 30.0 0.00 90.00 0.00 
POSCARTPLATFORM 10.0 20.0 180.00
OVERRIDE 80.0 
DIN 0000000000000FF00 DOUT 0000000000000FF00
ESTOP 3 SUPPLY 23000 CURRENTALL 2600
CURRENTJOINTS 10 20 30 40 50 60 70 80 90 100 110 120 130 140 150 160
ERROR no_error 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255
KINSTATE 30
OPMODE -1
CARTSPEED 123.4
GSIG 00ff00ff00ff
FRAMEROBOT MyFrame 1.0 2.0 3.0 4.0 5.0 6.0
UNKNOWNSEGMENT 1 2 3 4
CRIEND
    """

    var expected = initRobotState()
    expected.mode = RobotMode.JOINT
    expected.joints_set_point = JointsState(
      A1: 1.0,
      A2: 2.0,
      A3: 3.0,
      A4: 4.0,
      A5: 5.0,
      A6: 6.0,
      E1: 7.0,
      E2: 8.0,
      E3: 9.0,
      G1: 10.0,
      G2: 11.0,
      G3: 12.0,
      P1: 13.0,
      P2: 14.0,
      P3: 15.0,
      P4: 16.0,
    )
    expected.joints_current = expected.joints_set_point
    expected.position_robot = RobotCartesianPosition(
      X: 10.0,
      Y: 20.0,
      Z: 30.0,
      A: 0.0,
      B: 90.0,
      C: 0.0,
    )
    expected.position_platform = PlatformCartesianPosition(X: 10.0, Y: 20.0, RZ: 180.0)
    expected.override = 80.0
    expected.din = newSeq[bool](64)
    expected.dout = newSeq[bool](64)
    for i in 8 .. 15:
      expected.din[i] = true
      expected.dout[i] = true
    expected.emergency_stop_ok = true
    expected.main_relay = true
    expected.supply_voltage = 23.0
    expected.current_total = 2.6
    expected.current_joints = (1 .. 16).toSeq().mapIt(float(it) / 100.0)
    let errorAllTrue = ErrorStates(
      over_temp: true,
      estop_lowv: true,
      motor_not_enabled: true,
      com: true,
      position_lag: true,
      ENC: true,
      overcurrent: true,
      driver: true,
    )
    expected.error_states = newSeqWith(16, errorAllTrue)
    expected.kinematics_state = KinematicsState(30)
    expected.operation_mode = OperationMode(-1)
    expected.cart_speed_mm_per_s = 123.4
    expected.global_signals = newSeq[bool](128)
    for i in 0 .. 7:
      expected.global_signals[i] = true
    for i in 16 .. 23:
      expected.global_signals[i] = true
    for i in 32 .. 39:
      expected.global_signals[i] = true
    expected.frame_name = "MyFrame"
    expected.frame_position_current = RobotCartesianPosition(
      X: 1.0,
      Y: 2.0,
      Z: 3.0,
      A: 4.0,
      B: 5.0,
      C: 6.0,
    )
    expected.combined_axes_error = "no_error"

    var controller = initCRIController()
    parseMessage(controller, testMessage)

    check controller.robot_state == expected

  test "parse runstate main":
    let testMessage = "CRISTART 1234 RUNSTATE MAIN testmotion.xml pickpart.xml 12 3 0 2 CRIEND"
    var expected = initRobotState()
    expected.main_main_program = "testmotion.xml"
    expected.main_current_program = "pickpart.xml"
    expected.main_commands_count = 12
    expected.main_current_command = 3
    expected.main_runstate = RunState(0)
    expected.main_replay_mode = ReplayMode(2)

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse runstate logic":
    let testMessage = "CRISTART 1234 RUNSTATE LOGIC testlogic.xml testlogic.xml 11 4 0 3 CRIEND"
    var expected = initRobotState()
    expected.logic_main_program = "testlogic.xml"
    expected.logic_current_program = "testlogic.xml"
    expected.logic_commands_count = 11
    expected.logic_current_command = 4
    expected.logic_runstate = RunState(0)
    expected.logic_replay_mode = ReplayMode(3)

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "regression POSCARTPLATTFORM":
    let testMessage = "CRISTART 1234 STATUS POSCARTPLATTFORM 10.0 20.0 180.00 CRIEND"
    var expected = initRobotState()
    expected.position_platform = PlatformCartesianPosition(X: 10.0, Y: 20.0, RZ: 180.0)

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse cyclestat":
    let testMessage = "CRISTART 1234 CYCLESTAT 9.5 12.3 CRIEND"
    var expected = initRobotState()
    expected.cycle_time = 9.5
    expected.workload = 12.3

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse gripperstate":
    let testMessage = "CRISTART 1234 GRIPPERSTATE 0.7 CRIEND"
    var expected = initRobotState()
    expected.gripper_state = 0.7

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse unknown message type":
    let testMessage = "CRISTART 1234 UNKNOWN 1 2 3 4 5 CRIEND"
    let expected = initRobotState()

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse variables":
    let testMessage = """CRISTART 7 VARIABLES 
    ValuePosVariable #position 217.395 0 350.155 180 3.57994e-05 180 0 -20 110 0 90 0 0 0 0 
    ValueNrVariable #programrunning 0 
    ValueNrVariable #logicprogramrunning 0 
    ValueNrVariable #parts-good 0 
    ValueNrVariable #parts-bad 0 
    ValuePosVariable #userframe-a 1.0 2.0 3.0 4.0 5.0 6.0 7.0 8.0 9.0 10.0 11.0 12.0 13.0 14.0 15.0 
    ValuePosVariable #userframe-b 2.0 3.0 4.0 5.0 6.0 7.0 8.0 9.0 10.0 11.0 12.0 13.0 14.0 15.0 16.0 
    ValuePosVariable #userframe-c 3.0 4.0 5.0 6.0 7.0 8.0 9.0 10.0 11.0 12.0 13.0 14.0 15.0 16.0 17.0 
    ValuePosVariable #position-userframe 4.0 5.0 6.0 7.0 8.0 9.0 10.0 11.0 12.0 13.0 14.0 15.0 16.0 17.0 18.0 
    FooVariableType sdgsdsd 1 2 3 4 CRIEND"""

    var variables = initTable[string, VariableValue]()
    variables["#position"] = positionVariable(
      PosVariable(
        X: 217.395,
        Y: 0,
        Z: 350.155,
        A: 180,
        B: 3.57994e-05,
        C: 180,
        A1: 0,
        A2: -20,
        A3: 110,
        A4: 0,
        A5: 90,
        A6: 0,
        E1: 0,
        E2: 0,
        E3: 0,
      ),
    )
    for key in ["#programrunning", "#logicprogramrunning", "#parts-good", "#parts-bad"]:
      variables[key] = numberVariable(0.0)
    variables["#userframe-a"] = positionVariable(
      PosVariable(
        X: 1.0,
        Y: 2.0,
        Z: 3.0,
        A: 4.0,
        B: 5.0,
        C: 6.0,
        A1: 7.0,
        A2: 8.0,
        A3: 9.0,
        A4: 10.0,
        A5: 11.0,
        A6: 12.0,
        E1: 13.0,
        E2: 14.0,
        E3: 15.0,
      ),
    )
    variables["#userframe-b"] = positionVariable(
      PosVariable(
        X: 2.0,
        Y: 3.0,
        Z: 4.0,
        A: 5.0,
        B: 6.0,
        C: 7.0,
        A1: 8.0,
        A2: 9.0,
        A3: 10.0,
        A4: 11.0,
        A5: 12.0,
        A6: 13.0,
        E1: 14.0,
        E2: 15.0,
        E3: 16.0,
      ),
    )
    variables["#userframe-c"] = positionVariable(
      PosVariable(
        X: 3.0,
        Y: 4.0,
        Z: 5.0,
        A: 6.0,
        B: 7.0,
        C: 8.0,
        A1: 9.0,
        A2: 10.0,
        A3: 11.0,
        A4: 12.0,
        A5: 13.0,
        A6: 14.0,
        E1: 15.0,
        E2: 16.0,
        E3: 17.0,
      ),
    )
    variables["#position-userframe"] = positionVariable(
      PosVariable(
        X: 4.0,
        Y: 5.0,
        Z: 6.0,
        A: 7.0,
        B: 8.0,
        C: 9.0,
        A1: 10.0,
        A2: 11.0,
        A3: 12.0,
        A4: 13.0,
        A5: 14.0,
        A6: 15.0,
        E1: 16.0,
        E2: 17.0,
        E3: 18.0,
      ),
    )

    var expected = initRobotState()
    expected.variabels = variables

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse opinfo":
    let testMessage = "CRISTART 6 OPINFO 0 235 235 114 5 0 0 CRIEND"
    var expected = initRobotState()
    expected.operation_info = OperationInfo(
      program_starts_total: 0,
      up_time_complete: 235.0,
      up_time_enabled: 235.0,
      up_time_motion: 114.0,
      up_time_last: 5.0,
      last_programm_duration: 0,
      num_program_starts_since_startup: 0,
    )

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse cmd active":
    var controller = initCRIController()
    var expected = initRobotState()

    parseMessage(controller, "CRISTART 4 CMD Active false CRIEND")
    expected.active_control = false
    check controller.robot_state == expected

    parseMessage(controller, "CRISTART 4 CMD Active true CRIEND")
    expected.active_control = true
    check controller.robot_state == expected

    parseMessage(controller, "CRISTART 4 CMD Active foo CRIEND")
    check controller.robot_state == expected

  test "parse message RobotControl version":
    let testMessage = "CRISTART 1 MESSAGE RobotControl Version V980-14-002-3 CRIEND"
    var expected = initRobotState()
    expected.robot_control_version = "V980-14-002-3"

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "split quotes aware":
    let testString = "Configuration: \"igus REBEL-6DOF\" Type: \"igus-REBEL/REBEL-6DOF-02\" Gripper: \"\"test"
    let correctSplit = @[
      "Configuration:",
      "igus REBEL-6DOF",
      "Type:",
      "igus-REBEL/REBEL-6DOF-02",
      "Gripper:",
      "",
      "test",
    ]

    let testSplit = splitQuotesAware(testString)
    check testSplit == correctSplit

  test "parse message configuration":
    var controller = initCRIController()
    var expected = initRobotState()

    parseMessage(controller, "CRISTART 2 MESSAGE Configuration: \"igus REBEL-6DOF\" Type: \"igus-REBEL/REBEL-6DOF-02\" Gripper: \"Multigrip\" CRIEND")
    expected.robot_configuration = "igus REBEL-6DOF"
    expected.robot_type = "igus-REBEL/REBEL-6DOF-02"
    expected.gripper_type = "Multigrip"
    check controller.robot_state == expected

    parseMessage(controller, "CRISTART 2 MESSAGE Type: \"igus-REBEL/REBEL-6DOF-02test1\" Gripper: \"Multigriptest1\" CRIEND")
    expected.robot_type = "igus-REBEL/REBEL-6DOF-02test1"
    expected.gripper_type = "Multigriptest1"
    check controller.robot_state == expected

  test "parse config":
    let testMessage = "CRISTART 1234 CONFIG ProjectFile robotprj.xml CRIEND"
    var expected = initRobotState()
    expected.project_file = "robotprj.xml"

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state == expected

  test "parse cmdack":
    let testMessage = "CRISTART 1234 CMDACK 123 CRIEND"
    var controller = initCRIController()
    controller.answer_events["123"] = newEvent()
    parseMessage(controller, testMessage)
    check controller.answer_events["123"].isSet()

  test "parse cmderror":
    let testMessage = "CRISTART 1234 CMDERROR 123 There was an exception CRIEND"
    var controller = initCRIController()
    controller.answer_events["123"] = newEvent()
    parseMessage(controller, testMessage)

    check controller.answer_events["123"].isSet()
    check controller.error_messages["123"] == "There was an exception"

  test "info referencinginfo":
    let testMessage = "CRISTART 1234 INFO ReferencingInfo 1 Joints 1 1 1 1 2 0 0 0 0 0 0 0 Mandatory 1 RefWithProg 1 1 CRIEND"
    let refState = ReferencingState(
      global_state: ReferencingAxisState.REFERENCED,
      A1: ReferencingAxisState.REFERENCED,
      A2: ReferencingAxisState.REFERENCED,
      A3: ReferencingAxisState.REFERENCED,
      A4: ReferencingAxisState.REFERENCED,
      A5: ReferencingAxisState.REFERENCING,
      A6: ReferencingAxisState.NOT_REFERENCED,
      E1: ReferencingAxisState.NOT_REFERENCED,
      E2: ReferencingAxisState.NOT_REFERENCED,
      E3: ReferencingAxisState.NOT_REFERENCED,
      E4: ReferencingAxisState.NOT_REFERENCED,
      E5: ReferencingAxisState.NOT_REFERENCED,
      E6: ReferencingAxisState.NOT_REFERENCED,
      mandatory: true,
      ref_prog_enabled: true,
      ref_prog_running: true,
    )

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state.referencing_state == refState

  test "regression referencinginfo missing space before mandatory":
    let testMessage = "CRISTART 1234 INFO ReferencingInfo 1 Joints 1 1 1 1 2 0 0 0 0 0 0 0Mandatory 1 RefWithProg 1 1 CRIEND"
    let refState = ReferencingState(
      global_state: ReferencingAxisState.REFERENCED,
      A1: ReferencingAxisState.REFERENCED,
      A2: ReferencingAxisState.REFERENCED,
      A3: ReferencingAxisState.REFERENCED,
      A4: ReferencingAxisState.REFERENCED,
      A5: ReferencingAxisState.REFERENCING,
      A6: ReferencingAxisState.NOT_REFERENCED,
      E1: ReferencingAxisState.NOT_REFERENCED,
      E2: ReferencingAxisState.NOT_REFERENCED,
      E3: ReferencingAxisState.NOT_REFERENCED,
      E4: ReferencingAxisState.NOT_REFERENCED,
      E5: ReferencingAxisState.NOT_REFERENCED,
      E6: ReferencingAxisState.NOT_REFERENCED,
      mandatory: true,
      ref_prog_enabled: true,
      ref_prog_running: true,
    )

    var controller = initCRIController()
    parseMessage(controller, testMessage)
    check controller.robot_state.referencing_state == refState

  test "parse execend":
    let testMessage = "CRISTART 1234 EXECEND 0 0 CRIEND"
    var controller = initCRIController()
    controller.answer_events["EXECEND"] = newEvent()
    parseMessage(controller, testMessage)
    check controller.answer_events["EXECEND"].isSet()

  test "parse execerror":
    let testMessage = "CRISTART 67 EXECERROR 0 0 PGLinear exception: 'Out of reach' CRIEND"
    var controller = initCRIController()
    controller.answer_events["EXECEND"] = newEvent()
    parseMessage(controller, testMessage)

    check controller.answer_events["EXECEND"].isSet()
    check controller.error_messages["EXECEND"] == "0 0 PGLinear exception: 'Out of reach'"

  test "parse can bridge":
    let testMessage = "CRISTART 123 CANBridge Msg ID 32 Len 5 Data 0 1 2 3 4 5 6 7 Time 0 SystemTime 456789 CRIEND"
    let expected = CanMessage(
      id: 32,
      length: 5,
      data: @[(byte)0, (byte)1, (byte)2, (byte)3, (byte)4, (byte)5, (byte)6, (byte)7],
      time: 0,
      system_time: 456789,
    )

    var controller = initCRIController()
    controller.answer_events["CAN"] = newEvent()
    parseMessage(controller, testMessage)

    check controller.answer_events["CAN"].isSet()
    check controller.can_queue.get_nowait() == expected

  test "info boardtemps":
    let testMessage = "CRISTART 6789 INFO BoardTemp 21.1 22.2 23.3 24.4 25.5 26.6 27.7 28.8 29.9 30.0 31.1 32.2 33.3 34.4 35.5 36.6 CRIEND"
    let boardTemps = @[
      21.1, 22.2, 23.3, 24.4, 25.5, 26.6, 27.7, 28.8, 29.9, 30.0, 31.1, 32.2, 33.3,
      34.4, 35.5, 36.6,
    ]

    var controller = initCRIController()
    controller.answer_events["info_boardtemp"] = newEvent()
    parseMessage(controller, testMessage)

    check controller.answer_events["info_boardtemp"].isSet()
    check approxEqualSeq(controller.robot_state.board_temps, boardTemps)

  test "info motortemps":
    let testMessage = "CRISTART 6789 INFO MotorTemp 21.1 22.2 23.3 24.4 25.5 26.6 27.7 28.8 29.9 30.0 31.1 32.2 33.3 34.4 35.5 36.6 CRIEND"
    let motorTemps = @[
      21.1, 22.2, 23.3, 24.4, 25.5, 26.6, 27.7, 28.8, 29.9, 30.0, 31.1, 32.2, 33.3,
      34.4, 35.5, 36.6,
    ]

    var controller = initCRIController()
    controller.answer_events["info_motortemp"] = newEvent()
    parseMessage(controller, testMessage)

    check controller.answer_events["info_motortemp"].isSet()
    check approxEqualSeq(controller.robot_state.motor_temps, motorTemps)
