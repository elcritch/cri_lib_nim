import std/[logging, os, sugar]

import ../cri_lib

proc configureLogging() =
  let consoleLog = newConsoleLogger(fmtStr = "$datetime - $levelname - $msg")
  addHandler(consoleLog)
  setLogFilter(lvlDebug)

proc main(): bool =
  configureLogging()
  var controller = initCRIController()

  # Connect to default iRC IP
  # if not controller.connect("127.0.0.1", 3921):
  if not controller.connect("192.168.3.11"):
    error "Unable to connect"
    return false

  defer:
    discard controller.disable()
    controller.close()

  if not controller.setActiveControl(true):
    error "Unable to acquire active control."
    return false

  info "Enabling motors..."
  if not controller.enable():
    error "Unable to enable motors."
    return false

  info "Waiting for kinematics to be ready..."
  if not controller.waitForKinematicsReady(10.0):
    error "Kinematics were not ready in time."
    return false

  discard controller.setOverride(50.0)

  info "Load program"
  if not controller.loadProgramm("ReBeL_MoveToZero.xml"):
    error "Unable to load programm"
    return false

  info "Start program"
  if not controller.startProgramm():
    error "Unable to start programm"
    return false

  sleep(5000)

  info "Pause program"
  if not controller.pauseProgramm():
    error "Unable to pause programm"
    return false

  sleep(5000)

  info "Start programm again"
  if not controller.startProgramm():
    error "Unable to start programm"
    return false

  sleep(5000)

  info "Stop program"
  if not controller.stopProgramm():
    error "Unable to stop programm"
    return false

  true

when isMainModule:
  if not main():
    quit 1
