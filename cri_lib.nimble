version       = "0.1.0"
description   = "G-Code parser"
license       = "MIT"
srcDir        = "."
bin           = @["geecode"]

requires "nim >= 2.0.0"

feature "reference":
  requires "https://github.com/CommonplaceRobotics/CRI-Python-Lib/[Python]"
