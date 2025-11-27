## Nim port of the Python `cri_lib` package initializer.
## Exposes the same surface objects and parser/controller helpers used by the tests.

import std/[deques, locks, options, strutils, tables]

type
  CRIError* = object of CatchableError
  CRIConnectionError* = object of CRIError
  CRICommandTimeOutError* = object of CRIError

  RobotMode* = enum
    JOINT,
    CARTBASE,
    CARTTOOL,
    PLATFORM,
    FSM

  KinematicsState* = distinct int
  OperationMode* = distinct int

  RunState* = enum
    STOPPED = 0,
    PAUSED = 1,
    RUNNING = 2

  ReplayMode* = enum
    SINGLE = 0,
    REPEAT = 1,
    STEP = 2,
    FAST = 3

  ErrorStates* = object
    over_temp*: bool
    estop_lowv*: bool
    motor_not_enabled*: bool
    com*: bool
    position_lag*: bool
    ENC*: bool
    overcurrent*: bool
    driver*: bool

  RobotCartesianPosition* = object
    X*: float
    Y*: float
    Z*: float
    A*: float
    B*: float
    C*: float

  PlatformCartesianPosition* = object
    X*: float
    Y*: float
    RZ*: float

  JointsState* = object
    A1*: float
    A2*: float
    A3*: float
    A4*: float
    A5*: float
    A6*: float
    E1*: float
    E2*: float
    E3*: float
    G1*: float
    G2*: float
    G3*: float
    P1*: float
    P2*: float
    P3*: float
    P4*: float

  PosVariable* = object
    X*: float
    Y*: float
    Z*: float
    A*: float
    B*: float
    C*: float
    A1*: float
    A2*: float
    A3*: float
    A4*: float
    A5*: float
    A6*: float
    E1*: float
    E2*: float
    E3*: float

  OperationInfo* = object
    program_starts_total*: int
    up_time_complete*: float
    up_time_enabled*: float
    up_time_motion*: float
    up_time_last*: float
    last_programm_duration*: int
    num_program_starts_since_startup*: int

  ReferencingAxisState* = enum
    NOT_REFERENCED = 0,
    REFERENCED = 1,
    REFERENCING = 2

  ReferencingState* = object
    global_state*: ReferencingAxisState
    mandatory*: bool
    ref_prog_enabled*: bool
    ref_prog_running*: bool
    A1*: ReferencingAxisState
    A2*: ReferencingAxisState
    A3*: ReferencingAxisState
    A4*: ReferencingAxisState
    A5*: ReferencingAxisState
    A6*: ReferencingAxisState
    E1*: ReferencingAxisState
    E2*: ReferencingAxisState
    E3*: ReferencingAxisState
    E4*: ReferencingAxisState
    E5*: ReferencingAxisState
    E6*: ReferencingAxisState

  VariableKind* = enum
    Number,
    Position

  VariableValue* = object
    case kind*: VariableKind
    of VariableKind.Number:
      number*: float
    of VariableKind.Position:
      pos*: PosVariable

  CanMessage* = object
    id*: int
    length*: int
    data*: seq[byte]
    time*: int
    system_time*: int

  RobotState* = ref object
    mode*: RobotMode
    joints_set_point*: JointsState
    joints_current*: JointsState
    position_robot*: RobotCartesianPosition
    position_platform*: PlatformCartesianPosition
    cart_speed_mm_per_s*: float
    override*: float
    din*: seq[bool]
    dout*: seq[bool]
    emergency_stop_ok*: bool
    main_relay*: bool
    supply_voltage*: float
    battery_percent*: float
    current_total*: float
    current_joints*: seq[float]
    kinematics_state*: KinematicsState
    operation_mode*: OperationMode
    global_signals*: seq[bool]
    frame_name*: string
    frame_position_current*: RobotCartesianPosition
    main_main_program*: string
    main_current_program*: string
    logic_main_program*: string
    logic_current_program*: string
    main_commands_count*: int
    logic_commands_count*: int
    main_current_command*: int
    logic_current_command*: int
    main_runstate*: RunState
    logic_runstate*: RunState
    main_replay_mode*: ReplayMode
    logic_replay_mode*: ReplayMode
    error_states*: seq[ErrorStates]
    combined_axes_error*: string
    cycle_time*: float
    workload*: float
    gripper_state*: float
    variabels*: Table[string, VariableValue]
    operation_info*: OperationInfo
    active_control*: bool
    robot_control_version*: string
    robot_configuration*: string
    robot_type*: string
    gripper_type*: string
    project_file*: string
    referencing_state*: ReferencingState
    board_temps*: seq[float]
    motor_temps*: seq[float]

  ParseResult* = object
    answer*: string
    hasError*: bool
    error*: string
    hasCan*: bool
    can*: CanMessage

  CRIProtocolParser* = object
    robot_state*: RobotState
    robot_state_lock*: ptr Lock

  Event* = ref object
    flag*: bool

  CanQueue* = ref object
    data: Deque[CanMessage]

  CRIController* = object
    robot_state*: RobotState
    robot_state_lock*: Lock
    parser*: CRIProtocolParser
    answer_events*: Table[string, Event]
    error_messages*: Table[string, string]
    can_queue*: CanQueue
    status_callback*: proc (state: RobotState) {.closure.}

const
  OperationModeNotEnabled* = OperationMode(-1)
  OperationModeNormal* = OperationMode(0)
  OperationModeManual* = OperationMode(1)
  OperationModeMotionNotAllowed* = OperationMode(2)

  KinematicsStateMotionNotAllowed* = KinematicsState(99)

template withLock*(lockPtr: ptr Lock; body: untyped) =
  if lockPtr != nil:
    acquire(lockPtr[])
  try:
    body
  finally:
    if lockPtr != nil:
      release(lockPtr[])

proc newEvent*(): Event =
  Event(flag: false)

proc set*(e: Event) =
  if e != nil:
    e.flag = true

proc isSet*(e: Event): bool =
  if e == nil:
    return false
  e.flag

proc newCanQueue*(): CanQueue =
  CanQueue(data: initDeque[CanMessage]())

proc put_nowait*(q: CanQueue; msg: CanMessage) =
  q.data.addLast(msg)

proc get_nowait*(q: CanQueue): CanMessage =
  if q.data.len == 0:
    raise newException(ValueError, "Queue is empty")
  result = q.data.popFirst()

proc initOperationInfo*(): OperationInfo =
  OperationInfo(
    program_starts_total: 0,
    up_time_complete: 0.0,
    up_time_enabled: 0.0,
    up_time_motion: 0.0,
    up_time_last: 0.0,
    last_programm_duration: 0,
    num_program_starts_since_startup: 0,
  )

proc initReferencingState*(): ReferencingState =
  ReferencingState(
    global_state: ReferencingAxisState.NOT_REFERENCED,
    mandatory: true,
    ref_prog_enabled: false,
    ref_prog_running: false,
    A1: ReferencingAxisState.NOT_REFERENCED,
    A2: ReferencingAxisState.NOT_REFERENCED,
    A3: ReferencingAxisState.NOT_REFERENCED,
    A4: ReferencingAxisState.NOT_REFERENCED,
    A5: ReferencingAxisState.NOT_REFERENCED,
    A6: ReferencingAxisState.NOT_REFERENCED,
    E1: ReferencingAxisState.NOT_REFERENCED,
    E2: ReferencingAxisState.NOT_REFERENCED,
    E3: ReferencingAxisState.NOT_REFERENCED,
    E4: ReferencingAxisState.NOT_REFERENCED,
    E5: ReferencingAxisState.NOT_REFERENCED,
    E6: ReferencingAxisState.NOT_REFERENCED,
  )

proc initRobotState*(): RobotState =
  result.new()
  result.mode = RobotMode.JOINT
  result.joints_set_point = JointsState()
  result.joints_current = JointsState()
  result.position_robot = RobotCartesianPosition()
  result.position_platform = PlatformCartesianPosition()
  result.cart_speed_mm_per_s = 0.0
  result.override = 100.0
  result.din = newSeq[bool](64)
  result.dout = newSeq[bool](64)
  result.emergency_stop_ok = false
  result.main_relay = false
  result.supply_voltage = 0.0
  result.battery_percent = 0.0
  result.current_total = 0.0
  result.current_joints = newSeq[float](16)
  result.kinematics_state = KinematicsStateMotionNotAllowed
  result.operation_mode = OperationModeNotEnabled
  result.global_signals = newSeq[bool](128)
  result.frame_name = ""
  result.frame_position_current = RobotCartesianPosition()
  result.main_main_program = ""
  result.main_current_program = ""
  result.logic_main_program = ""
  result.logic_current_program = ""
  result.main_commands_count = 0
  result.logic_commands_count = 0
  result.main_current_command = 0
  result.logic_current_command = 0
  result.main_runstate = RunState.STOPPED
  result.logic_runstate = RunState.STOPPED
  result.main_replay_mode = ReplayMode.SINGLE
  result.logic_replay_mode = ReplayMode.SINGLE
  result.error_states = newSeq[ErrorStates](16)
  result.combined_axes_error = "_not_ready"
  result.cycle_time = 0.0
  result.workload = 0.0
  result.gripper_state = 0.0
  result.variabels = initTable[string, VariableValue]()
  result.operation_info = initOperationInfo()
  result.active_control = false
  result.robot_control_version = ""
  result.robot_configuration = ""
  result.robot_type = ""
  result.gripper_type = ""
  result.project_file = ""
  result.referencing_state = initReferencingState()
  result.board_temps = newSeq[float](16)
  result.motor_temps = newSeq[float](16)

proc numberVariable*(value: float): VariableValue =
  VariableValue(kind: VariableKind.Number, number: value)

proc positionVariable*(pos: PosVariable): VariableValue =
  VariableValue(kind: VariableKind.Position, pos: pos)

proc initCRIProtocolParser*(robot_state: var RobotState; robot_state_lock: ptr Lock): CRIProtocolParser =
  CRIProtocolParser(robot_state: robot_state, robot_state_lock: robot_state_lock)

proc initCRIController*(): CRIController =
  initLock(result.robot_state_lock)
  result.robot_state = initRobotState()
  result.parser = initCRIProtocolParser(result.robot_state, result.robot_state_lock.addr)
  result.answer_events = initTable[string, Event]()
  result.error_messages = initTable[string, string]()
  result.can_queue = newCanQueue()
  result.status_callback = nil

proc `==`*(a, b: VariableValue): bool =
  if a.kind != b.kind:
    return false
  case a.kind
  of VariableKind.Number:
    result = a.number == b.number
  of VariableKind.Position:
    result = a.pos == b.pos

proc `==`*(a, b: KinematicsState): bool =
  int(a) == int(b)

proc `==`*(a, b: OperationMode): bool =
  int(a) == int(b)

proc `==`*(a, b: RobotState): bool =
  `==`(a[], b[])

proc variablesEqual(a, b: Table[string, VariableValue]): bool =
  if a.len != b.len:
    return false
  for key, value in a:
    if not b.hasKey(key):
      return false
    if b[key] != value:
      return false
  true
