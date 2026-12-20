import sys

print (sys.prefix)
import glfw
import numpy
import OpenGL
import serial

print(OpenGL.__version__, glfw.__version__,serial.__version__,numpy.__version__)
print("glfw init:", glfw.init())
glfw.terminate()
