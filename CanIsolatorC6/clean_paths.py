# PlatformIO pre-build step: "~" instead of this computer's home folder in the image. The compiler puts the source files'
# full names in it (__FILE__, in the core's error messages).
import os
Import("env")

env.Append(CCFLAGS=["-fmacro-prefix-map=%s=~" % os.path.expanduser("~")])
