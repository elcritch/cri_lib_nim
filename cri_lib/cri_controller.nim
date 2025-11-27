import std/[deques, locks, options, strutils, tables]

import ./robot_state
import ./cri_protocol_parser

type
  CRIController* = object
    robot_state*: RobotState
    robot_state_lock*: Lock
    parser*: CRIProtocolParser
    answer_events*: Table[string, Event]
    error_messages*: Table[string, string]
    can_queue*: CanQueue
    status_callback*: proc (state: RobotState) {.closure.}

proc initCRIController*(): CRIController =
  initLock(result.robot_state_lock)
  result.robot_state = initRobotState()
  result.parser = initCRIProtocolParser(result.robot_state, result.robot_state_lock.addr)
  result.answer_events = initTable[string, Event]()
  result.error_messages = initTable[string, string]()
  result.can_queue = newCanQueue()
  result.status_callback = nil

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
