## Nim port of the Python `cri_lib` package initializer.
## Exposes the same surface objects and parser/controller helpers used by the tests.

import std/[deques, locks, options, strutils, tables]

import cri_lib/robot_state
export robot_state


proc parseRobotMode(value: string): RobotMode =
  case value.toLowerAscii()
  of "joint":
    RobotMode.JOINT
  of "cartbase":
    RobotMode.CARTBASE
  of "carttool":
    RobotMode.CARTTOOL
  of "platform":
    RobotMode.PLATFORM
  of "fsm":
    RobotMode.FSM
  else:
    RobotMode.JOINT

proc splitQuotesAware*(msg: string): seq[string] =
  var parts: seq[string] = @[]
  var currentPart = ""
  var lastWasWhitespace = true
  var inQuotes = false
  for ch in msg:
    if ch.isSpaceAscii:
      if (not lastWasWhitespace) and (not inQuotes):
        parts.add(currentPart)
        currentPart = ""
      elif inQuotes:
        currentPart.add(ch)
      lastWasWhitespace = true
    elif ch == '"':
      if inQuotes:
        parts.add(currentPart)
        currentPart = ""
      inQuotes = not inQuotes
      lastWasWhitespace = true
    else:
      currentPart.add(ch)
      lastWasWhitespace = false
  parts.add(currentPart)
  parts

proc parseStatus(parser: var CRIProtocolParser; parameters: seq[string]) =
  var segmentStartIdx = 0
  while segmentStartIdx < parameters.len:
    case parameters[segmentStartIdx]
    of "MODE":
      withLock(parser.robot_state_lock):
        parser.robot_state[].mode = parseRobotMode(parameters[segmentStartIdx + 1])
      segmentStartIdx += 2
    of "POSJOINTSETPOINT":
      var joints: array[16, float]
      for i in 0 ..< 16:
        joints[i] = parameters[segmentStartIdx + 1 + i].parseFloat()
      withLock(parser.robot_state_lock):
        parser.robot_state[].joints_set_point = JointsState(
          A1: joints[0],
          A2: joints[1],
          A3: joints[2],
          A4: joints[3],
          A5: joints[4],
          A6: joints[5],
          E1: joints[6],
          E2: joints[7],
          E3: joints[8],
          G1: joints[9],
          G2: joints[10],
          G3: joints[11],
          P1: joints[12],
          P2: joints[13],
          P3: joints[14],
          P4: joints[15],
        )
      segmentStartIdx += 17
    of "POSJOINTCURRENT":
      var joints: array[16, float]
      for i in 0 ..< 16:
        joints[i] = parameters[segmentStartIdx + 1 + i].parseFloat()
      withLock(parser.robot_state_lock):
        parser.robot_state[].joints_current = JointsState(
          A1: joints[0],
          A2: joints[1],
          A3: joints[2],
          A4: joints[3],
          A5: joints[4],
          A6: joints[5],
          E1: joints[6],
          E2: joints[7],
          E3: joints[8],
          G1: joints[9],
          G2: joints[10],
          G3: joints[11],
          P1: joints[12],
          P2: joints[13],
          P3: joints[14],
          P4: joints[15],
        )
      segmentStartIdx += 17
    of "POSCARTROBOT":
      var coords: array[6, float]
      for i in 0 ..< 6:
        coords[i] = parameters[segmentStartIdx + 1 + i].parseFloat()
      withLock(parser.robot_state_lock):
        parser.robot_state[].position_robot = RobotCartesianPosition(
          X: coords[0],
          Y: coords[1],
          Z: coords[2],
          A: coords[3],
          B: coords[4],
          C: coords[5],
        )
      segmentStartIdx += 7
    of "POSCARTPLATFORM", "POSCARTPLATTFORM":
      var coords: array[3, float]
      for i in 0 ..< 3:
        coords[i] = parameters[segmentStartIdx + 1 + i].parseFloat()
      withLock(parser.robot_state_lock):
        parser.robot_state[].position_platform = PlatformCartesianPosition(
          X: coords[0],
          Y: coords[1],
          RZ: coords[2],
        )
      segmentStartIdx += 4
    of "OVERRIDE":
      withLock(parser.robot_state_lock):
        parser.robot_state[].override = parameters[segmentStartIdx + 1].parseFloat()
      segmentStartIdx += 2
    of "DIN":
      let valueInt = parseHexInt(parameters[segmentStartIdx + 1])
      withLock(parser.robot_state_lock):
        for i in 0 ..< 64:
          parser.robot_state[].din[i] = (valueInt and (1 shl i)) != 0
      segmentStartIdx += 2
    of "DOUT":
      let valueInt = parseHexInt(parameters[segmentStartIdx + 1])
      withLock(parser.robot_state_lock):
        for i in 0 ..< 64:
          parser.robot_state[].dout[i] = (valueInt and (1 shl i)) != 0
      segmentStartIdx += 2
    of "ESTOP":
      let val = parameters[segmentStartIdx + 1].parseInt()
      withLock(parser.robot_state_lock):
        parser.robot_state[].emergency_stop_ok = val == 1 or val == 3
        parser.robot_state[].main_relay = val == 2 or val == 3
      segmentStartIdx += 2
    of "SUPPLY":
      let val = parameters[segmentStartIdx + 1].parseInt()
      withLock(parser.robot_state_lock):
        parser.robot_state[].supply_voltage = float(val) / 1000.0
      segmentStartIdx += 2
    of "CURRENTALL":
      let val = parameters[segmentStartIdx + 1].parseInt()
      withLock(parser.robot_state_lock):
        parser.robot_state[].current_total = float(val) / 1000.0
      segmentStartIdx += 2
    of "CURRENTJOINTS":
      var currents: array[16, float]
      for i in 0 ..< 16:
        currents[i] =
          float(parameters[segmentStartIdx + 1 + i].parseInt()) / 1000.0
      withLock(parser.robot_state_lock):
        parser.robot_state[].current_joints = @currents
      segmentStartIdx += 17
    of "ERROR":
      var errors: seq[ErrorStates] = @[]
      withLock(parser.robot_state_lock):
        parser.robot_state[].combined_axes_error =
          parameters[segmentStartIdx + 1]
      for axisIdx in 0 ..< 16:
        let valueInt = parameters[segmentStartIdx + 2 + axisIdx].parseInt()
        var bits: array[8, bool]
        for i in 0 ..< 8:
          bits[i] = (valueInt and (1 shl i)) != 0
        errors.add(
          ErrorStates(
            over_temp: bits[0],
            estop_lowv: bits[1],
            motor_not_enabled: bits[2],
            com: bits[3],
            position_lag: bits[4],
            ENC: bits[5],
            overcurrent: bits[6],
            driver: bits[7],
          ),
        )
      withLock(parser.robot_state_lock):
        parser.robot_state[].error_states = errors
      segmentStartIdx += 18
    of "KINSTATE":
      withLock(parser.robot_state_lock):
        parser.robot_state[].kinematics_state =
          KinematicsState(parameters[segmentStartIdx + 1].parseInt())
      segmentStartIdx += 2
    of "OPMODE":
      withLock(parser.robot_state_lock):
        parser.robot_state[].operation_mode =
          OperationMode(parameters[segmentStartIdx + 1].parseInt())
      segmentStartIdx += 2
    of "CARTSPEED":
      withLock(parser.robot_state_lock):
        parser.robot_state[].cart_speed_mm_per_s =
          parameters[segmentStartIdx + 1].parseFloat()
      segmentStartIdx += 2
    of "GSIG":
      let hexStr = parameters[segmentStartIdx + 1]
      let valueInt = parseHexInt(hexStr)
      let bitLimit = min(hexStr.len * 4, parser.robot_state[].global_signals.len)
      withLock(parser.robot_state_lock):
        for i in 0 ..< parser.robot_state[].global_signals.len:
          if i < bitLimit and i < (sizeof(valueInt) * 8):
            parser.robot_state[].global_signals[i] =
              (valueInt and (1 shl i)) != 0
          else:
            parser.robot_state[].global_signals[i] = false
      segmentStartIdx += 2
    of "FRAMEROBOT":
      withLock(parser.robot_state_lock):
        parser.robot_state[].frame_name = parameters[segmentStartIdx + 1]
        var coords: array[6, float]
        for i in 0 ..< 6:
          coords[i] = parameters[segmentStartIdx + 2 + i].parseFloat()
        parser.robot_state[].frame_position_current = RobotCartesianPosition(
          X: coords[0],
          Y: coords[1],
          Z: coords[2],
          A: coords[3],
          B: coords[4],
          C: coords[5],
        )
      segmentStartIdx += 8
    else:
      segmentStartIdx += 1

proc parseRunstate(parser: var CRIProtocolParser; parameters: seq[string]) =
  withLock(parser.robot_state_lock):
    if parameters[0] == "MAIN":
      parser.robot_state[].main_main_program = parameters[1]
      parser.robot_state[].main_current_program = parameters[2]
      parser.robot_state[].main_commands_count = parameters[3].parseInt()
      parser.robot_state[].main_current_command = parameters[4].parseInt()
      parser.robot_state[].main_runstate = RunState(parameters[5].parseInt())
      parser.robot_state[].main_replay_mode = ReplayMode(parameters[6].parseInt())
    elif parameters[0] == "LOGIC":
      parser.robot_state[].logic_main_program = parameters[1]
      parser.robot_state[].logic_current_program = parameters[2]
      parser.robot_state[].logic_commands_count = parameters[3].parseInt()
      parser.robot_state[].logic_current_command = parameters[4].parseInt()
      parser.robot_state[].logic_runstate = RunState(parameters[5].parseInt())
      parser.robot_state[].logic_replay_mode = ReplayMode(parameters[6].parseInt())

proc parseCyclestat(parser: var CRIProtocolParser; parameters: seq[string]) =
  withLock(parser.robot_state_lock):
    parser.robot_state[].cycle_time = parameters[0].parseFloat()
    parser.robot_state[].workload = parameters[1].parseFloat()

proc parseGripperstate(parser: var CRIProtocolParser; parameters: seq[string]) =
  withLock(parser.robot_state_lock):
    parser.robot_state[].gripper_state = parameters[0].parseFloat()

proc parseVariables(parser: var CRIProtocolParser; parameters: seq[string]) =
  var variables = initTable[string, VariableValue]()
  var idx = 0
  while idx < parameters.len:
    if parameters[idx] == "ValueNrVariable":
      variables[parameters[idx + 1]] = numberVariable(parameters[idx + 2].parseFloat())
      idx += 3
    elif parameters[idx] == "ValuePosVariable":
      var values: array[15, float]
      for i in 0 ..< 15:
        values[i] = parameters[idx + 2 + i].parseFloat()
      variables[parameters[idx + 1]] = positionVariable(
        PosVariable(
          X: values[0],
          Y: values[1],
          Z: values[2],
          A: values[3],
          B: values[4],
          C: values[5],
          A1: values[6],
          A2: values[7],
          A3: values[8],
          A4: values[9],
          A5: values[10],
          A6: values[11],
          E1: values[12],
          E2: values[13],
          E3: values[14],
        ),
      )
      idx += 17
    else:
      idx += 1

  withLock(parser.robot_state_lock):
    parser.robot_state[].variabels = variables

proc parseOpinfo(parser: var CRIProtocolParser; parameters: seq[string]) =
  var values: array[7, int]
  for i in 0 ..< 7:
    values[i] = parameters[i].parseInt()
  withLock(parser.robot_state_lock):
    parser.robot_state[].operation_info = OperationInfo(
      program_starts_total: values[0],
      up_time_complete: float(values[1]),
      up_time_enabled: float(values[2]),
      up_time_motion: float(values[3]),
      up_time_last: float(values[4]),
      last_programm_duration: values[5],
      num_program_starts_since_startup: values[6],
    )

proc parseCmd(parser: var CRIProtocolParser; parameters: seq[string]): Option[string] =
  if parameters.len >= 2 and parameters[0] == "Active":
    let state = parameters[1].toLowerAscii()
    if state == "true":
      withLock(parser.robot_state_lock):
        parser.robot_state[].active_control = true
      return some("Active_true")
    elif state == "false":
      withLock(parser.robot_state_lock):
        parser.robot_state[].active_control = false
      return some("Active_false")
  none(string)

proc parseMessageMessage(parser: var CRIProtocolParser; parameters: seq[string]) =
  if parameters.len >= 3 and parameters[0] == "RobotControl" and
      parameters[1] == "Version":
    withLock(parser.robot_state_lock):
      parser.robot_state[].robot_control_version = parameters[2]
  elif parameters.len >= 2 and
      (parameters[0] == "Configuration:" or parameters[0] == "Type:" or
      parameters[0] == "Gripper:"):
    let joined = parameters.join(" ")
    let parts = splitQuotesAware(joined)
    var config: Option[string]
    var rType: Option[string]
    var gripper: Option[string]
    var idx = 0
    while idx < parts.len:
      if parts[idx] == "Configuration:":
        config = some(parts[idx + 1])
        idx += 2
      elif parts[idx] == "Type:":
        rType = some(parts[idx + 1])
        idx += 2
      elif parts[idx] == "Gripper:":
        gripper = some(parts[idx + 1])
        idx += 2
      else:
        idx += 1
    withLock(parser.robot_state_lock):
      if config.isSome:
        parser.robot_state[].robot_configuration = config.get()
      if rType.isSome:
        parser.robot_state[].robot_type = rType.get()
      if gripper.isSome:
        parser.robot_state[].gripper_type = gripper.get()

proc parseCanBridge(parser: var CRIProtocolParser; parameters: seq[string]): Option[ParseResult] =
  if parameters.len < 18:
    return none(ParseResult)
  if parameters[0] != "Msg" or parameters[1] != "ID":
    return none(ParseResult)
  let idVal = parameters[2].parseInt()
  if parameters[3] != "Len":
    return none(ParseResult)
  let lengthVal = parameters[4].parseInt()
  if parameters[5] != "Data":
    return none(ParseResult)
  var dataVals: seq[byte] = @[]
  for i in 0 ..< 8:
    dataVals.add(byte(parameters[6 + i].parseInt()))
  if parameters[14] != "Time":
    return none(ParseResult)
  let timeVal = parameters[15].parseInt()
  if parameters[16] != "SystemTime":
    return none(ParseResult)
  let systemTimeVal = parameters[17].parseInt()
  some(
    ParseResult(
      answer: "CAN",
      hasError: false,
      error: "",
      hasCan: true,
      can: CanMessage(
        id: idVal,
        length: lengthVal,
        data: dataVals,
        time: timeVal,
        system_time: systemTimeVal,
      ),
    ),
  )

proc parseConfig(parser: var CRIProtocolParser; parameters: seq[string]) =
  if parameters.len >= 2 and parameters[0] == "ProjectFile":
    withLock(parser.robot_state_lock):
      parser.robot_state[].project_file = parameters[1]

proc parseCmderror(parameters: seq[string]): ParseResult =
  ParseResult(
    answer: parameters[0],
    hasError: true,
    error: parameters[1 ..< parameters.len].join(" "),
    hasCan: false,
  )

proc parseInfo(parser: var CRIProtocolParser; parameters: seq[string]): Option[ParseResult] =
  if parameters.len == 0:
    return none(ParseResult)
  if parameters[0] == "ReferencingInfo":
    var params = parameters
    if params.len < 20:
      params.insert($params[14][0], 14)
    let refState = ReferencingState(
      global_state: ReferencingAxisState(params[1].parseInt()),
      A1: ReferencingAxisState(params[3].parseInt()),
      A2: ReferencingAxisState(params[4].parseInt()),
      A3: ReferencingAxisState(params[5].parseInt()),
      A4: ReferencingAxisState(params[6].parseInt()),
      A5: ReferencingAxisState(params[7].parseInt()),
      A6: ReferencingAxisState(params[8].parseInt()),
      E1: ReferencingAxisState(params[9].parseInt()),
      E2: ReferencingAxisState(params[10].parseInt()),
      E3: ReferencingAxisState(params[11].parseInt()),
      E4: ReferencingAxisState(params[12].parseInt()),
      E5: ReferencingAxisState(params[13].parseInt()),
      E6: ReferencingAxisState(params[14].parseInt()),
      mandatory: params[16] == "1",
      ref_prog_enabled: params[18] == "1",
      ref_prog_running: params[19] == "1",
    )
    withLock(parser.robot_state_lock):
      parser.robot_state[].referencing_state = refState
    return some(ParseResult(answer: "info_referencing", hasError: false, error: "", hasCan: false))
  elif parameters[0] == "BoardTemp":
    var temps: seq[float] = @[]
    for p in parameters[1 ..< parameters.len]:
      temps.add(p.parseFloat())
    withLock(parser.robot_state_lock):
      parser.robot_state[].board_temps = temps
    return some(ParseResult(answer: "info_boardtemp", hasError: false, error: "", hasCan: false))
  elif parameters[0] == "MotorTemp":
    var temps: seq[float] = @[]
    for p in parameters[1 ..< parameters.len]:
      temps.add(p.parseFloat())
    withLock(parser.robot_state_lock):
      parser.robot_state[].motor_temps = temps
    return some(ParseResult(answer: "info_motortemp", hasError: false, error: "", hasCan: false))
  else:
    return none(ParseResult)

proc parseExecerror(parameters: seq[string]): ParseResult =
  ParseResult(
    answer: "EXECEND",
    hasError: true,
    error: parameters.join(" "),
    hasCan: false,
  )

proc parseMessage*(parser: var CRIProtocolParser; message: string): Option[ParseResult] =
  let parts = message.splitWhitespace()
  if parts.len < 3:
    return none(ParseResult)
  case parts[2]
  of "STATUS":
    parser.parseStatus(parts[3 ..< parts.len - 1])
    some(ParseResult(answer: "status", hasError: false, error: "", hasCan: false))
  of "RUNSTATE":
    parser.parseRunstate(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "CYCLESTAT":
    parser.parseCyclestat(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "GRIPPERSTATE":
    parser.parseGripperstate(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "VARIABLES":
    parser.parseVariables(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "OPINFO":
    parser.parseOpinfo(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "CMD":
    if (let answer = parser.parseCmd(parts[3 ..< parts.len - 1]); answer.isSome):
      some(ParseResult(answer: answer.get(), hasError: false, error: "", hasCan: false))
    else:
      none(ParseResult)
  of "MESSAGE":
    parser.parseMessageMessage(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "CONFIG":
    parser.parseConfig(parts[3 ..< parts.len - 1])
    none(ParseResult)
  of "CANBridge":
    parser.parseCanBridge(parts[3 ..< parts.len - 1])
  of "CMDACK":
    some(ParseResult(answer: parts[3], hasError: false, error: "", hasCan: false))
  of "CMDERROR":
    some(parseCmderror(parts[3 ..< parts.len - 1]))
  of "INFO":
    parser.parseInfo(parts[3 ..< parts.len - 1])
  of "EXECEND":
    some(ParseResult(answer: "EXECEND", hasError: false, error: "", hasCan: false))
  of "EXECERROR":
    some(parseExecerror(parts[3 ..< parts.len - 1]))
  else:
    none(ParseResult)

proc parseMessage*(controller: var CRIController; message: string) =
  controller.parser.robot_state = controller.robot_state
  controller.parser.robot_state_lock = controller.robot_state_lock.addr
  if message.contains("STATUS") == false:
    discard
  if (let notification = controller.parser.parseMessage(message); notification.isSome):
    let n = notification.get()
    if n.answer == "status" and controller.status_callback != nil:
      controller.status_callback(controller.robot_state)
    if n.answer == "CAN" and n.hasCan:
      controller.can_queue.put_nowait(n.can)
    if controller.answer_events.hasKey(n.answer):
      if n.hasError:
        controller.error_messages[n.answer] = n.error
      controller.answer_events[n.answer].set()

proc registerStatusCallback*(controller: var CRIController; cb: proc (state: RobotState) {.closure.}) =
  controller.status_callback = cb
