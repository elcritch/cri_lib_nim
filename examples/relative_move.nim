import std/[logging, sugar]

import ../cri_lib

proc configureLogging() =
  let consoleLog = newConsoleLogger(fmtStr = "$datetime - $levelname - $msg")
  addHandler(consoleLog)
  setLogFilter(lvlDebug)

proc main(): bool =
  configureLogging()
  var controller = initCRIController()

  # Connect to default iRC IP
  # if not controller.connect("192.168.3.11"):
  if not controller.connect("127.0.0.1", 3921):
    error "Unable to connect to iRC! Ensure the simulator is running."
    return false

  defer:
    info "Disabling motors and disconnecting..."
    discard controller.disable()
    controller.close()

  if not controller.setActiveControl(true):
    error "Unable to acquire active control."
    return false

  info "Acquired active control."

  info "Enabling motors..."
  if not controller.enable():
    error "Unable to enable motors."
    return false

  info "Waiting for kinematics to be ready..."
  if not controller.waitForKinematicsReady(10.0):
    error "Kinematics were not ready in time."
    return false

  discard controller.setOverride(100.0)

  info "Moving base relative: +20mm in X, Y, Z..."
  if not controller.moveBaseRelative(
      20.0, 20.0, 20.0,
      0.0, 0.0, 0.0,
      0.0, 0.0, 0.0,
      10.0,
      waitMoveFinished = true,
      moveFinishedTimeout = 1000.0,
    ):
    error "Unable to move base relative forward."
    return false

  info "Moving back: -20mm in X, Y, Z..."
  if not controller.moveBaseRelative(
      -20.0, -20.0, -20.0,
      0.0, 0.0, 0.0,
      0.0, 0.0, 0.0,
      10.0,
      waitMoveFinished = true,
      moveFinishedTimeout = 1000.0,
    ):
    error "Unable to move base relative backward."
    return false

  info "Script execution completed successfully."
  true

when isMainModule:
  if not main():
    quit 1
