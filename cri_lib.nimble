version       = "0.1.0"
description   = "Nim Port of cri_lib"
license       = "MIT"
srcDir        = "."

requires "nim >= 2.0.0"

feature "reference":
  requires "https://github.com/CommonplaceRobotics/CRI-Python-Lib/[Python]"
