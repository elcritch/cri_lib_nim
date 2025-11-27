import std/[locks, net, options, os, sequtils, strformat, strutils, tables, typedthreads, times]

import ./robot_state
import ./cri_protocol_parser

const
  ALIVE_JOG_INTERVAL_SEC* = 0.2
  ACTIVE_JOG_INTERVAL_SEC* = 0.02
  RECEIVE_TIMEOUT_SEC* = 5
  DEFAULT_ANSWER_TIMEOUT* = 10.0

type
  MotionType* = enum
    MotionTypeJoint = "Joint"
    MotionTypeCartBase = "CartBase"
    MotionTypeCartTool = "CartTool"
    MotionTypePlatform = "Platform"

  CRIController* = ref object
    robot_state*: RobotState
    robot_state_lock*: Lock
    parser*: CRIProtocolParser
    connected*: bool
    sock: Socket
    socket_write_lock: Lock
    can_mode*: bool
    can_queue*: CanQueue
    jog_thread: Thread[CRIController]
    receive_thread: Thread[CRIController]
    jog_thread_started: bool
    receive_thread_started: bool
    sent_command_counter_lock: Lock
    sent_command_counter: int
    answer_events_lock: Lock
    answer_events*: Table[string, Event]
    error_messages*: Table[string, string]
    status_callback*: proc (state: RobotState) {.closure, gcsafe.}
    live_jog_active*: bool
    jog_interval*: float
    jog_speeds*: Table[string, float]
    jog_speeds_lock: Lock

proc initJogSpeeds(): Table[string, float] =
  result = initTable[string, float]()
  for key in ["A1", "A2", "A3", "A4", "A5", "A6", "E1", "E2", "E3"]:
    result[key] = 0.0

proc waitForEvent(ev: Event; timeoutSeconds: float): bool =
  let infinite = timeoutSeconds < 0
  let startTime = epochTime()
  while true:
    if ev.isSet():
      return true
    if (not infinite) and (epochTime() - startTime >= timeoutSeconds):
      return false
    sleep(10)

proc motionTypeToString(mt: MotionType): string =
  case mt
  of MotionTypeJoint:
    "Joint"
  of MotionTypeCartBase:
    "CartBase"
  of MotionTypeCartTool:
    "CartTool"
  of MotionTypePlatform:
    "Platform"

proc initCRIController*(): CRIController =
  new(result)
  initLock(result.robot_state_lock)
  initLock(result.socket_write_lock)
  initLock(result.sent_command_counter_lock)
  initLock(result.answer_events_lock)
  initLock(result.jog_speeds_lock)
  result.robot_state = initRobotState()
  result.parser = initCRIProtocolParser(result.robot_state, result.robot_state_lock.addr)
  result.connected = false
  result.sock = newSocket()
  result.can_mode = false
  result.can_queue = newCanQueue()
  result.jog_thread_started = false
  result.receive_thread_started = false
  result.sent_command_counter = 0
  result.answer_events = initTable[string, Event]()
  result.error_messages = initTable[string, string]()
  result.status_callback = nil
  result.live_jog_active = false
  result.jog_interval = ALIVE_JOG_INTERVAL_SEC
  result.jog_speeds = initJogSpeeds()

proc registerAnswer(controller: CRIController; answerId: string) =
  withLock(controller.answer_events_lock.addr):
    controller.answer_events[answerId] = newEvent()

proc sendCommand(controller: CRIController; command: string; registerAnswer = false;
    fixedAnswerName: string = ""): Option[int] =
  if not controller.connected:
    raise newException(CRIConnectionError,
        "Not connected. Use connect() to establish a connection.")
  var commandCounter: int
  withLock(controller.sent_command_counter_lock.addr):
    commandCounter = controller.sent_command_counter
    if controller.sent_command_counter >= 9999:
      controller.sent_command_counter = 1
    else:
      controller.sent_command_counter.inc
  let message = fmt"CRISTART {commandCounter} {command} CRIEND"
  if registerAnswer:
    withLock(controller.answer_events_lock.addr):
      let key = if fixedAnswerName.len > 0: fixedAnswerName else: $commandCounter
      controller.answer_events[key] = newEvent()
  try:
    withLock(controller.socket_write_lock.addr):
      send(controller.sock, message)
    some(commandCounter)
  except CatchableError:
    if registerAnswer:
      withLock(controller.answer_events_lock.addr):
        let key = if fixedAnswerName.len > 0: fixedAnswerName else: $commandCounter
        if controller.answer_events.hasKey(key):
          controller.answer_events.del(key)
    controller.connected = false
    raise newException(CRIConnectionError, "ConnectionLost")

proc waitForAnswer(controller: CRIController; messageId: string;
    timeoutSeconds: float = DEFAULT_ANSWER_TIMEOUT): Option[string] =
  var waitEvent: Event
  withLock(controller.answer_events_lock.addr):
    if not controller.answer_events.hasKey(messageId):
      return none(string)
    waitEvent = controller.answer_events[messageId]
  let success = waitForEvent(waitEvent, timeoutSeconds)
  withLock(controller.answer_events_lock.addr):
    if controller.answer_events.hasKey(messageId):
      controller.answer_events.del(messageId)
    if not success:
      raise newException(CRICommandTimeOutError,
          "Time out waiting for command response.")
    if controller.error_messages.hasKey(messageId):
      let errMsg = controller.error_messages[messageId]
      controller.error_messages.del(messageId)
      return some(errMsg)
  none(string)

proc parseMessage*(controller: CRIController; message: string) {.gcsafe.} =
  #controller.parser.robot_state = controller.robot_state
  #controller.parser.robot_state_lock = controller.robot_state_lock.addr
  if (let notification = controller.parser.parseMessage(message); notification.isSome):
    let n = notification.get()
    if n.answer == "status" and controller.status_callback != nil:
      controller.status_callback(controller.robot_state)
    if n.answer == "CAN" and n.hasCan:
      controller.can_queue.put_nowait(n.can)
    withLock(controller.answer_events_lock.addr):
      if controller.answer_events.hasKey(n.answer):
        if n.hasError:
          controller.error_messages[n.answer] = n.error
        controller.answer_events[n.answer].set()

proc bgAliveJogThread(controller: CRIController) {.thread, gcsafe.} =
  if controller.isNil:
    return
  while controller.connected:
    var command: string
    if controller.live_jog_active:
      withLock(controller.jog_speeds_lock.addr):
        let a1 = controller.jog_speeds["A1"]
        let a2 = controller.jog_speeds["A2"]
        let a3 = controller.jog_speeds["A3"]
        let a4 = controller.jog_speeds["A4"]
        let a5 = controller.jog_speeds["A5"]
        let a6 = controller.jog_speeds["A6"]
        let e1 = controller.jog_speeds["E1"]
        let e2 = controller.jog_speeds["E2"]
        let e3 = controller.jog_speeds["E3"]
        command = fmt"ALIVEJOG {a1} {a2} {a3} {a4} {a5} {a6} {e1} {e2} {e3}"
    else:
      command = "ALIVEJOG 0 0 0 0 0 0 0 0 0"
    try:
      discard controller.sendCommand(command)
    except CatchableError:
      controller.connected = false
      break
    sleep(int(controller.jog_interval * 1000))

proc bgReceiveThread(controller: CRIController) {.thread, gcsafe.} =
  if controller.isNil:
    return
  var messageBuffer = ""
  while controller.connected:
    try:
      let recvBuffer = controller.sock.recv(4096)
      if recvBuffer.len == 0:
        controller.connected = false
        break
      messageBuffer.add(recvBuffer)
    except CatchableError:
      controller.connected = false
      break

    var continueParsing = true
    while continueParsing:
      let endIdx = messageBuffer.find("CRIEND")
      if endIdx != -1:
        let startIdx = messageBuffer.find("CRISTART")
        if startIdx != -1 and startIdx <= endIdx:
          let message = messageBuffer[startIdx .. endIdx + 5]
          controller.parseMessage(message)
        if messageBuffer.len > endIdx + 6:
          messageBuffer = messageBuffer[endIdx + 6 .. ^1]
        else:
          messageBuffer.setLen(0)
      else:
        continueParsing = false

proc connect*(controller: CRIController; host: string; port: int = 3920): bool =
  try:
    controller.sock.close()
  except CatchableError:
    discard
  controller.sock = newSocket()
  try:
    controller.sock.connect(host, Port(port))
    controller.connected = true
    controller.sent_command_counter = 0
    createThread(controller.receive_thread, bgReceiveThread, controller)
    controller.receive_thread_started = true
    createThread(controller.jog_thread, bgAliveJogThread, controller)
    controller.jog_thread_started = true
    true
  except CatchableError:
    controller.connected = false
    false

proc close*(controller: CRIController) =
  if not controller.connected:
    return
  try:
    discard controller.sendCommand("QUIT")
  except CatchableError:
    discard
  controller.connected = false
  controller.live_jog_active = false
  try:
    controller.sock.close()
  except CatchableError:
    discard
  if controller.jog_thread_started:
    joinThread(controller.jog_thread)
  if controller.receive_thread_started:
    joinThread(controller.receive_thread)

proc waitForStatusUpdate*(controller: CRIController; timeout: float = DEFAULT_ANSWER_TIMEOUT) =
  controller.registerAnswer("status")
  discard controller.waitForAnswer("status", timeout)

proc registerStatusCallback*(controller: CRIController;
    cb: proc (state: RobotState) {.closure.}) =
  if cb == nil:
    controller.status_callback = nil
  else:
    controller.status_callback = cast[proc (state: RobotState) {.closure, gcsafe.}](cb)

proc sendWithAck(controller: CRIController; command: string;
    timeout: float = DEFAULT_ANSWER_TIMEOUT; answerName: string = ""): bool =
  let msgIdOpt = controller.sendCommand(command, true, answerName)
  if msgIdOpt.isNone:
    return false
  let key = if answerName.len > 0: answerName else: $msgIdOpt.get()
  if (let err = controller.waitForAnswer(key, timeout); err.isSome):
    return false
  true

proc reset*(controller: CRIController): bool =
  controller.sendWithAck("CMD Reset", DEFAULT_ANSWER_TIMEOUT)

proc enable*(controller: CRIController): bool =
  controller.sendWithAck("CMD Enable", DEFAULT_ANSWER_TIMEOUT)

proc disable*(controller: CRIController): bool =
  controller.sendWithAck("CMD Disable", DEFAULT_ANSWER_TIMEOUT)

proc setActiveControl*(controller: CRIController; active: bool): bool =
  let activeStr = (if active: "true" else: "false")
  let answerName = fmt"Active_{activeStr}"
  controller.sendWithAck(
    fmt"CMD SetActive {activeStr}",
    DEFAULT_ANSWER_TIMEOUT,
    answerName,
  )


proc zeroAllJoints*(controller: CRIController): bool =
  controller.sendWithAck("CMD SetJointsToZero", DEFAULT_ANSWER_TIMEOUT)

proc referenceAllJoints*(controller: CRIController): bool =
  controller.sendWithAck("CMD ReferenceAllJoints", 30.0)

proc referenceSingleJoint*(controller: CRIController; joint: string): bool =
  if joint.len < 2:
    return false
  let first = joint[0]
  if (first notin {'A', 'E', 'T', 'P'}) or (not joint[1].isDigit):
    return false
  let idx = parseInt($joint[1])
  if idx <= 0:
    return false
  let jointMsg = fmt"{first}{idx - 1}"
  controller.sendWithAck(fmt"CMD ReferenceSingleJoint {jointMsg}", 30.0)

proc getReferencingInfo*(controller: CRIController): bool =
  controller.sendWithAck("CMD GetReferencingInfo", DEFAULT_ANSWER_TIMEOUT, "info_referencing")

proc waitForKinematicsReady*(controller: CRIController; timeout: float = 30.0): bool =
  let startTime = epochTime()
  var remaining = timeout
  while remaining > 0 or timeout < 0:
    try:
      controller.waitForStatusUpdate(if timeout < 0: -1.0 else: remaining)
    except CRICommandTimeOutError:
      return false
    if controller.robot_state.kinematics_state == KinematicsState(0) and
        controller.robot_state.combined_axes_error == "NoError":
      return true
    if timeout < 0:
      continue
    remaining = timeout - (epochTime() - startTime)
  false

proc moveJoints*(controller: CRIController; A1, A2, A3, A4, A5, A6, E1, E2,
    E3, velocity: float; waitMoveFinished = false; moveFinishedTimeout: float =
    300.0; acceleration: Option[float] = none(float)): bool =
  var command =
    fmt"CMD Move Joint {A1} {A2} {A3} {A4} {A5} {A6} {E1} {E2} {E3} {velocity}"
  if acceleration.isSome:
    let accVal = acceleration.get()
    if accVal >= 0.0 and accVal <= 100.0:
      command &= fmt" {accVal}"
  if waitMoveFinished:
    controller.registerAnswer("EXECEND")
  let msgIdOpt = controller.sendCommand(command, true)
  if msgIdOpt.isNone:
    return false
  if (let err = controller.waitForAnswer($msgIdOpt.get(), 30.0); err.isSome):
    return false
  if waitMoveFinished:
    let timeoutVal = (if moveFinishedTimeout < 0: -1.0 else: moveFinishedTimeout)
    if (let execErr = controller.waitForAnswer("EXECEND", timeoutVal); execErr.isSome):
      return false
  true

proc moveJointsRelative*(controller: CRIController; A1, A2, A3, A4, A5, A6, E1,
    E2, E3, velocity: float; waitMoveFinished = false; moveFinishedTimeout: float =
    300.0; acceleration: Option[float] = none(float)): bool =
  var command =
    fmt"CMD Move RelativeJoint {A1} {A2} {A3} {A4} {A5} {A6} {E1} {E2} {E3} {velocity}"
  if acceleration.isSome:
    let accVal = acceleration.get()
    if accVal >= 0.0 and accVal <= 100.0:
      command &= fmt" {accVal}"
  if waitMoveFinished:
    controller.registerAnswer("EXECEND")
  let msgIdOpt = controller.sendCommand(command, true)
  if msgIdOpt.isNone:
    return false
  if (let err = controller.waitForAnswer($msgIdOpt.get(), 30.0); err.isSome):
    return false
  if waitMoveFinished:
    let timeoutVal = (if moveFinishedTimeout < 0: -1.0 else: moveFinishedTimeout)
    if (let execErr = controller.waitForAnswer("EXECEND", timeoutVal); execErr.isSome):
      return false
  true

proc moveCartesian*(controller: CRIController; X, Y, Z, A, B, C, E1, E2, E3,
    velocity: float; frame: string = "#base"; waitMoveFinished = false;
    moveFinishedTimeout: float = 300.0; acceleration: Option[float] =
    none(float)): bool =
  var command = fmt"CMD Move Cart {X} {Y} {Z} {A} {B} {C} {E1} {E2} {E3} {velocity} {frame}"
  if acceleration.isSome:
    let accVal = acceleration.get()
    if accVal >= 0.0 and accVal <= 100.0:
      command &= fmt" {accVal}"
  if waitMoveFinished:
    controller.registerAnswer("EXECEND")
  let msgIdOpt = controller.sendCommand(command, true)
  if msgIdOpt.isNone:
    return false
  if (let err = controller.waitForAnswer($msgIdOpt.get(), 30.0); err.isSome):
    return false
  if waitMoveFinished:
    let timeoutVal = (if moveFinishedTimeout < 0: -1.0 else: moveFinishedTimeout)
    if (let execErr = controller.waitForAnswer("EXECEND", timeoutVal); execErr.isSome):
      return false
  true

proc moveBaseRelative*(controller: CRIController; X, Y, Z, A, B, C, E1, E2, E3,
    velocity: float; waitMoveFinished = false; moveFinishedTimeout: float =
    300.0; acceleration: Option[float] = none(float)): bool =
  var command =
    fmt"CMD Move RelativeBase {X} {Y} {Z} {A} {B} {C} {E1} {E2} {E3} {velocity}"
  if acceleration.isSome:
    let accVal = acceleration.get()
    if accVal >= 0.0 and accVal <= 100.0:
      command &= fmt" {accVal}"
  if waitMoveFinished:
    controller.registerAnswer("EXECEND")
  let msgIdOpt = controller.sendCommand(command, true)
  if msgIdOpt.isNone:
    return false
  if (let err = controller.waitForAnswer($msgIdOpt.get(), 30.0); err.isSome):
    return false
  if waitMoveFinished:
    let timeoutVal = (if moveFinishedTimeout < 0: -1.0 else: moveFinishedTimeout)
    if (let execErr = controller.waitForAnswer("EXECEND", timeoutVal); execErr.isSome):
      return false
  true

proc moveToolRelative*(controller: CRIController; X, Y, Z, A, B, C, E1, E2, E3,
    velocity: float; waitMoveFinished = false; moveFinishedTimeout: float =
    300.0; acceleration: Option[float] = none(float)): bool =
  var command =
    fmt"CMD Move RelativeTool {X} {Y} {Z} {A} {B} {C} {E1} {E2} {E3} {velocity}"
  if acceleration.isSome:
    let accVal = acceleration.get()
    if accVal >= 0.0 and accVal <= 100.0:
      command &= fmt" {accVal}"
  if waitMoveFinished:
    controller.registerAnswer("EXECEND")
  let msgIdOpt = controller.sendCommand(command, true)
  if msgIdOpt.isNone:
    return false
  if (let err = controller.waitForAnswer($msgIdOpt.get(), 30.0); err.isSome):
    return false
  if waitMoveFinished:
    let timeoutVal = (if moveFinishedTimeout < 0: -1.0 else: moveFinishedTimeout)
    if (let execErr = controller.waitForAnswer("EXECEND", timeoutVal); execErr.isSome):
      return false
  true

proc stopMove*(controller: CRIController): bool =
  controller.sendWithAck("CMD Move Stop", 5.0)

proc startJog*(controller: CRIController) =
  controller.jog_interval = ACTIVE_JOG_INTERVAL_SEC
  controller.live_jog_active = true

proc stopJog*(controller: CRIController) =
  controller.live_jog_active = false
  controller.jog_interval = ALIVE_JOG_INTERVAL_SEC
  controller.jog_speeds = initJogSpeeds()

proc setJogValues*(controller: CRIController; A1, A2, A3, A4, A5, A6, E1, E2,
    E3: float) =
  withLock(controller.jog_speeds_lock.addr):
    controller.jog_speeds = initTable[string, float]()
    controller.jog_speeds["A1"] = A1
    controller.jog_speeds["A2"] = A2
    controller.jog_speeds["A3"] = A3
    controller.jog_speeds["A4"] = A4
    controller.jog_speeds["A5"] = A5
    controller.jog_speeds["A6"] = A6
    controller.jog_speeds["E1"] = E1
    controller.jog_speeds["E2"] = E2
    controller.jog_speeds["E3"] = E3

proc setMotionType*(controller: CRIController; motionType: MotionType): bool =
  let command = fmt"CMD MotionType{motionTypeToString(motionType)}"
  controller.sendWithAck(command, DEFAULT_ANSWER_TIMEOUT)

proc setOverride*(controller: CRIController; override: float): bool =
  controller.sendWithAck(fmt"CMD Override {override}", DEFAULT_ANSWER_TIMEOUT)

proc setDout*(controller: CRIController; id: int; value: bool): bool =
  if (id < 0) or (id > 63):
    raise newException(ValueError, "DOUT id out of range")
  controller.sendWithAck(fmt"CMD DOUT {id} {value}", DEFAULT_ANSWER_TIMEOUT)

proc setDin*(controller: CRIController; id: int; value: bool): bool =
  if (id < 0) or (id > 63):
    raise newException(ValueError, "DIN id out of range")
  controller.sendWithAck(fmt"CMD DIN {id} {value}", DEFAULT_ANSWER_TIMEOUT)

proc setGlobalSignal*(controller: CRIController; id: int; value: bool): bool =
  if (id < 0) or (id > 99):
    raise newException(ValueError, "Global signal id out of range")
  controller.sendWithAck(fmt"CMD GSIG {id} {value}", DEFAULT_ANSWER_TIMEOUT)

proc loadProgramm*(controller: CRIController; programName: string): bool =
  controller.sendWithAck(fmt"CMD LoadProgram {programName}", DEFAULT_ANSWER_TIMEOUT)

proc loadLogicProgramm*(controller: CRIController; programName: string): bool =
  controller.sendWithAck(fmt"CMD LoadLogicProgram {programName}", DEFAULT_ANSWER_TIMEOUT)

proc startProgramm*(controller: CRIController): bool =
  controller.sendWithAck("CMD StartProgram", DEFAULT_ANSWER_TIMEOUT)

proc stopProgramm*(controller: CRIController): bool =
  controller.sendWithAck("CMD StopProgram", DEFAULT_ANSWER_TIMEOUT)

proc pauseProgramm*(controller: CRIController): bool =
  controller.sendWithAck("CMD PauseProgram", DEFAULT_ANSWER_TIMEOUT)

proc uploadFile*(controller: CRIController; path: string; targetDirectory: string): bool =
  let filePath = path
  var lines: seq[string]
  try:
    lines = readFile(filePath).splitLines()
  except OSError:
    return false

  let initCommand = fmt"CMD UploadFileInit {targetDirectory}/{extractFilename(filePath)} {lines.len} 0"
  if controller.sendCommand(initCommand, true).isNone:
    return false

  for line in lines:
    let cmd = fmt"CMD UploadFileLine {line.strip(trailing = true, leading = false)}"
    if controller.sendCommand(cmd, true).isNone:
      return false

  if controller.sendCommand("CMD UploadFileFinish", true).isNone:
    return false
  true

proc enableCanBridge*(controller: CRIController; enabled: bool) =
  if enabled:
    controller.can_mode = true
    discard controller.sendCommand("CANBridge SwitchOn")
  else:
    discard controller.sendCommand("CANBridge SwitchOff")
    controller.can_mode = false

proc canSend*(controller: CRIController; msg_id: int; length: int;
    data: openArray[byte]) =
  if not controller.can_mode:
    return
  var dataStrParts: seq[string] = @[]
  for b in data:
    dataStrParts.add($int(b))
  let dataStr = dataStrParts.join(" ")
  let command = fmt"CANBridge Msg ID {msg_id} Len {length} Data {dataStr}"
  discard controller.sendCommand(command)


proc canReceive*(controller: CRIController; blocking = true; timeout: Option[float] =
    none(float)): Option[CanMessage] =
  if not controller.can_mode:
    return none(CanMessage)
  let timeoutVal = if timeout.isSome: timeout.get() else: -1.0
  let startTime = epochTime()
  while true:
    if (let msg = controller.can_queue.try_get(); msg.isSome):
      return msg
    if not blocking:
      return none(CanMessage)
    if timeoutVal >= 0 and (epochTime() - startTime) >= timeoutVal:
      return none(CanMessage)
    sleep(10)

proc getBoardTemperatures*(controller: CRIController; timeout: float =
    DEFAULT_ANSWER_TIMEOUT): bool =
  controller.sendWithAck("SYSTEM GetBoardTemp", timeout, "info_boardtemp")

proc getMotorTemperatures*(controller: CRIController; timeout: float =
    DEFAULT_ANSWER_TIMEOUT): bool =
  controller.sendWithAck("SYSTEM GetMotorTemp", timeout, "info_motortemp")
