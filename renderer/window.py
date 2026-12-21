
# Imports:
import sys
import threading
import time

import glfw
import serial
from OpenGL.GL import *
from OpenGL.GLU import *

from serial_reader import open_port, read_serial


# Error callback, declaring and passing the error callback to glfw
def error_callback(error,description):
    print(f"Error: {description.decode()}", file=sys.stderr)
glfw.set_error_callback(error_callback) 


# Start glfw. If it fails > print a message and stop
attempts = 0
init_flag = glfw.init()
while not init_flag and attempts <= 10:
    print(f"GLFW init() failed, Trying again - attempt : {attempts}")
    init_flag = glfw.init()
    attempts+=1

if not init_flag:
    sys.exit("GLFW init failed")
print("GLFW init() success") 

 
# Create a window with a default title. If it returns None, stop and hold.
glfw.window_hint(glfw.SAMPLES, 4)
window = glfw.create_window(1280, 800, "MPU-6500 Orientation", None, None)
if not window:
    glfw.terminate()
    sys.exit("Window creation failed")
mode = 3            # 1 gyro only, 2 accel only, 3 fused
yaw_offset = 0.0

#window close on esc
def on_key(win, key, scancode, action, mods):
    global mode, yaw_offset      
    print("key", key, "action", action, "mode", mode, "offset", yaw_offset)                             # new
    if key == glfw.KEY_ESCAPE and action == glfw.PRESS:
        glfw.set_window_should_close(win,glfw.TRUE)
    if key == glfw.KEY_1 and action == glfw.PRESS:            # new
        mode = 1
    if key == glfw.KEY_2 and action == glfw.PRESS:            # new
        mode = 2
    if key == glfw.KEY_3 and action == glfw.PRESS:            # new
        mode = 3
    if key == glfw.KEY_R and action == glfw.PRESS:            # new: current yaw becomes zero
        yaw_offset = latest[2]
    if key == glfw.KEY_4 and action == glfw.PRESS:
        mode = 4                   # compare: fused box + both ghosts
glfw.set_key_callback(window, on_key)

#window resize
def on_resize(win, width, height):
    if height == 0: return
    glViewport(0, 0, width, height)
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    ratio = width/height 
    gluPerspective(45, ratio, 0.1, 100)
    glMatrixMode(GL_MODELVIEW)
glfw.set_framebuffer_size_callback(window, on_resize)


# Make this window's OpenGL context current
#before this line, any gl call has nowhere to draw and fails
glfw.make_context_current(window)
glEnable(GL_MULTISAMPLE)
quad = gluNewQuadric()

#turns on Vsync and caps the loop at 60FPS
glfw.swap_interval(1)


# The render loop setup
glClearColor(0.1, 0.1, 0.12, 1.0)
w, h = glfw.get_framebuffer_size(window)
glViewport(0,0,w,h)

glEnable(GL_DEPTH_TEST)
glEnable(GL_BLEND)
glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

glMatrixMode(GL_PROJECTION)
glLoadIdentity()
gluPerspective(45, w / h, 0.1, 100)
glMatrixMode(GL_MODELVIEW)

glEnable(GL_LIGHT0)                                          # one light source
glEnable(GL_COLOR_MATERIAL)                                  # keep using glColor for surfaces
glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
glLightModelfv(GL_LIGHT_MODEL_AMBIENT, (0.35, 0.35, 0.35, 1.0))   # no face goes fully black


# Renderer helper functions
#camera setup fucntion 
eye    = (4, -6, 4)
center = (0, 0, 0)          
up     = (0, 0, 1)
def camera_setup():
    glLoadIdentity()
    gluLookAt(*eye, *center, *up)

#draw axes function
def draw_axes():
    glLineWidth(2)

    # Positive axes
    glBegin(GL_LINES)
    # +x-axis
    glColor3f(1, 0, 0)
    glVertex3f(AXIS_L, 0, 0)
    glVertex3f(0, 0, 0)
    # +y-axis
    glColor3f(0, 1, 0)
    glVertex3f(0, AXIS_L, 0)
    glVertex3f(0, 0, 0)
    # +z-axis 
    glColor3f(0, 0, 1)
    glVertex3f(0, 0, AXIS_L)
    glVertex3f(0, 0, 0) 
    glEnd()

    # Negative axes
    glEnable(GL_LINE_STIPPLE)
    glLineStipple(1, 0x00FF)
    glBegin(GL_LINES)
    # -x-axis
    glColor3f(0.5, 0, 0)
    glVertex3f(-AXIS_L, 0, 0)
    glVertex3f(0, 0, 0)
    # -y-axis
    glColor3f(0, 0.5, 0)
    glVertex3f(0, -AXIS_L, 0)
    glVertex3f(0, 0, 0)
    # -z-axis 
    glColor3f(0, 0, 0.5)
    glVertex3f(0, 0, -AXIS_L)
    glVertex3f(0, 0, 0) 
    glEnd()
    glDisable(GL_LINE_STIPPLE)

#axis arrowheds
ARROW_LEN = 0.26
ARROW_R   = 0.04   
def draw_cone():
    gluCylinder(quad, ARROW_R, 0, ARROW_LEN, 16, 1)   # slanted side
    glPushMatrix()
    glRotatef(180, 1, 0, 0)                            # flip: the cap faces -z, away from the tip
    gluDisk(quad, 0, ARROW_R, 16, 1)                   # base cap
    glPopMatrix()                          # created once the context exists
def draw_arrowheads():
    L = AXIS_L - ARROW_LEN               # cone tip lands exactly at the axis end
    # z: the cone already points along +z
    glColor3f(0, 0, 1)

    glEnable(GL_LIGHTING)

    glPushMatrix()
    glTranslatef(0, 0, L)
    draw_cone()
    glPopMatrix()
    # x: +90° about y turns +z into +x
    glColor3f(1, 0, 0)
    glPushMatrix()
    glTranslatef(L, 0, 0)
    glRotatef(90, 0, 1, 0)
    draw_cone()
    glPopMatrix()
    # y: −90° about x turns +z into +y
    glColor3f(0, 1, 0)
    glPushMatrix()
    glTranslatef(0, L, 0)
    glRotatef(-90, 1, 0, 0)
    draw_cone()


    glDisable(GL_LIGHTING)

    glPopMatrix()

#boards own axes
def draw_triad(length=0.6):
    glLineWidth(3)
    glBegin(GL_LINES)
    glColor3f(1.0, 0.25, 0.55)   # body x: hot pink-red
    glVertex3f(0, 0, 0)
    glVertex3f(length, 0, 0)
    glColor3f(0.65, 1.0, 0.0)    # body y: lime
    glVertex3f(0, 0, 0)
    glVertex3f(0, length, 0)
    glColor3f(0.0, 0.85, 1.0)    # body z: cyan-blue
    glVertex3f(0, 0, 0)
    glVertex3f(0, 0, length)
    glEnd()
    glLineWidth(2)                  # restore, so later lines aren't thick

#background grid walls:
AXIS_L    = 2.5    # world axis length = distance to the walls
GRID_STEP = 0.5    # spacing between grid lines
def draw_walls():
    L = AXIS_L

    glDisable(GL_DEPTH_TEST)    # walls are background: they never hide anything

    # wall surfaces, the three far sides as seen from the camera
    glBegin(GL_QUADS)
    # floor: x-y plane at z = -L
    glColor3f(0.17, 0.17, 0.20)
    glVertex3f(-L, -L, -L)
    glVertex3f( L, -L, -L)
    glVertex3f( L,  L, -L)
    glVertex3f(-L,  L, -L)
    # back wall: x-z plane at y = +L
    glColor3f(0.15, 0.15, 0.18)
    glVertex3f(-L,  L, -L)
    glVertex3f( L,  L, -L)
    glVertex3f( L,  L,  L)
    glVertex3f(-L,  L,  L)
    # side wall: y-z plane at x = -L
    glColor3f(0.13, 0.13, 0.16)
    glVertex3f(-L, -L, -L)
    glVertex3f(-L,  L, -L)
    glVertex3f(-L,  L,  L)
    glVertex3f(-L, -L,  L)
    glEnd()

    # grid lines: faint white (alpha works because GL_BLEND is on)
    glLineWidth(1)
    glColor4f(1.0, 1.0, 1.0, 0.12)
    gaps = int(round(2 * L / GRID_STEP))     # 5.0 / 0.5 = 10 gaps → 11 lines per direction  # noqa: RUF046
    glBegin(GL_LINES)
    for i in range(gaps + 1):
        t = -L + i * GRID_STEP               # -2.5, -2.0, ... , 2.5

        # floor (z = -L): one line along y, one along x
        glVertex3f(t, -L, -L)
        glVertex3f(t,  L, -L)
        glVertex3f(-L, t, -L)
        glVertex3f( L, t, -L)

        # back wall (y = +L): one line along z, one along x
        glVertex3f(t,  L, -L)
        glVertex3f(t,  L,  L)
        glVertex3f(-L, L,  t)
        glVertex3f( L, L,  t)

        # side wall (x = -L): one line along z, one along y
        glVertex3f(-L, t, -L)
        glVertex3f(-L, t,  L)
        glVertex3f(-L, -L, t)
        glVertex3f(-L,  L, t)
    glEnd()

    glEnable(GL_DEPTH_TEST)
#function to draw translucent box of chosen color scheme(state machine o/p)
def draw_box(faces, alpha = 0.45):
    a = 0.6
    b = 1.0
    c = 0.1
    glBegin(GL_QUADS)
    #top face
    glNormal3f(0, 0, 1)
    glColor4f(*faces[0], alpha)
    glVertex3f(-a, -b,  c)
    glVertex3f( a, -b,  c)
    glVertex3f( a,  b,  c)
    glVertex3f(-a,  b,  c)
    #bottom face
    glNormal3f(0, 0, -1)
    glColor4f(*faces[1], alpha)
    glVertex3f(-a,  b, -c)
    glVertex3f( a,  b, -c)
    glVertex3f( a, -b, -c)
    glVertex3f(-a, -b, -c)
    #right face
    glNormal3f(1, 0, 0)
    glColor4f(*faces[2], alpha)
    glVertex3f( a, -b,  c)
    glVertex3f( a, -b, -c)
    glVertex3f( a,  b, -c)
    glVertex3f( a,  b,  c)
    #left face
    glNormal3f(-1, 0, 0)
    glColor4f(*faces[3], alpha)
    glVertex3f(-a,  b,  c)
    glVertex3f(-a,  b, -c)
    glVertex3f(-a, -b, -c)
    glVertex3f(-a, -b,  c)
    #front face
    glNormal3f(0, 1, 0)
    glColor4f(*faces[4], alpha)
    glVertex3f( a,  b,  c)
    glVertex3f( a,  b, -c)
    glVertex3f(-a,  b, -c)
    glVertex3f(-a,  b,  c)
    #back face
    glNormal3f(0, -1, 0)
    glColor4f(*faces[5], alpha)
    glVertex3f(-a, -b,  c)
    glVertex3f(-a, -b, -c)
    glVertex3f( a, -b, -c)
    glVertex3f( a, -b,  c)
    glEnd()
    
#function to draw darkened box edges 
def draw_box_edges(edge):
    a, b, c = 0.6, 1.0, 0.1
    glColor3f(*edge)
    for z in (c, -c):                 # top and bottom rectangles
        glBegin(GL_LINE_LOOP)
        glVertex3f(-a, -b, z)
        glVertex3f( a, -b, z)
        glVertex3f( a,  b, z)
        glVertex3f(-a,  b, z)
        glEnd()
    glBegin(GL_LINES)                 # 4 vertical edges
    for x in (-a, a):
        for y in (-b, b):
            glVertex3f(x, y,  c)
            glVertex3f(x, y, -c)
    glEnd()

#function to rotate the box
def draw_box_rotated(roll, pitch, yaw, faces, edge):
    glPushMatrix()

    glEnable(GL_LIGHTING)
    lit_faces = (faces[0],) * 6 

    glRotatef(yaw, 0, 0, 1)
    glRotatef(pitch, 0, 1, 0)
    glRotatef(roll, 1, 0, 0)

    glEnable(GL_CULL_FACE)
    glDepthMask(GL_FALSE)      # box doesn't hide what's behind it

    glCullFace(GL_FRONT)       # pass 1: far faces
    draw_box(lit_faces)
    glCullFace(GL_BACK)        # pass 2: near faces on top
    draw_box(lit_faces)

    glDepthMask(GL_TRUE)
    glDisable(GL_CULL_FACE)
    glDisable(GL_LIGHTING)

    draw_box_edges(edge)           # opaque outline last
    draw_triad()    
    glPopMatrix()

#ghost for overlaps
GYRO_GHOST  = (0.30, 0.75, 1.00)   # gyro-only outline: cyan-blue
ACCEL_GHOST = (1.00, 0.60, 0.20)   # accel-only outline: orange

def draw_ghost(roll, pitch, yaw, color):
    glPushMatrix()
    glRotatef(yaw, 0, 0, 1)
    glRotatef(pitch, 0, 1, 0)
    glRotatef(roll, 1, 0, 0)
    draw_box_edges(color)          # outline only, no faces
    glPopMatrix()
#function to make and rotate the box shadow
SHADOW_FACES = ((0.10, 0.10, 0.12),) * 6    # one dark colour for all 6 faces
def draw_shadow(roll, pitch, yaw):
    glDisable(GL_DEPTH_TEST)                # background layer, like the walls
    glPushMatrix()
    glTranslatef(0, 0, -AXIS_L)             # 3. move onto the floor
    glScalef(1, 1, 0)                       # 2. flatten: z → 0
    glRotatef(yaw,   0, 0, 1)               # 1. rotate exactly like the box
    glRotatef(pitch, 0, 1, 0)
    glRotatef(roll,  1, 0, 0)
    draw_box(SHADOW_FACES, alpha=1.0)       # opaque, so overlapping faces don't stack darker
    glPopMatrix()
    glEnable(GL_DEPTH_TEST)

# State machine
#color schemes
#everything ok > sand
#                 top(+z)            bottom(-z)         right (+x)
OK_FACES  = ((0.92,0.82,0.66), (0.30,0.24,0.20), (0.68,0.55,0.42), 
             (0.58,0.46,0.35), (0.50,0.39,0.30), (0.80,0.68,0.52))
#                 left (-x)          front (+y)         back (-y)
OK_EDGE   = (0.95, 0.90, 0.80)

#SDA/SCL out: ESP32 alive, sensor lost > red
I2C_FACES = ((0.90,0.32,0.28), (0.30,0.11,0.09), (0.67,0.24,0.21), 
             (0.57,0.20,0.18), (0.49,0.17,0.15), (0.78,0.28,0.24))
I2C_EDGE  = (1.00, 0.45, 0.40)

#USB out: no data at all > grey
USB_FACES = ((0.62,0.64,0.68), (0.20,0.21,0.22), (0.46,0.47,0.50), 
             (0.39,0.40,0.43), (0.33,0.35,0.37), (0.54,0.56,0.59))
USB_EDGE  = (0.70, 0.72, 0.76)

threshold_time  = 0.25
def state_machine(flag):
    current_time = time.monotonic()
    line_timer = current_time - last_time > threshold_time
    if not line_timer: 
        if not flag:
            faces = OK_FACES  
            edge =  OK_EDGE  
        else: 
            faces = I2C_FACES
            edge =  I2C_EDGE  
    else :
        faces = USB_FACES 
        edge =  USB_EDGE  
    return faces, edge


# Serial setup
latest = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)
last_time = time.monotonic()
lock = threading.Lock()
def serial_loop():
    global latest, last_time
    ser = None
    while True:
        if ser is None:                       
            try:
                ser = open_port("COM5")
            except serial.SerialException:
                time.sleep(1)                   
                continue
        try:
            t = read_serial(ser)
            if t is not None:
                with lock:
                    latest = t
                    last_time = time.monotonic()
        except serial.SerialException:         
            try:
                ser.close()
            except serial.SerialException:
                pass                         
            ser = None                          

threading.Thread(target=serial_loop, daemon=True).start()

        
#  The main render loop():
while not glfw.window_should_close(window):
    #serial read
    with lock:
        roll, pitch, yaw, roll_gyro, pitch_gyro, roll_acc, pitch_acc, flag = latest
        faces , edge = state_machine(flag)
    yaw = yaw - yaw_offset                                     # new
    if mode == 1:                                              # new: gyro only
        roll, pitch = roll_gyro, pitch_gyro
    if mode == 2:                                              # new: accel only, no yaw
        roll, pitch, yaw = roll_acc, pitch_acc, 0.0
    
    # clear the colour buffer
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

    #camera setup
    camera_setup()
    glLightfv(GL_LIGHT0, GL_POSITION, (2.0, -3.0, 5.0, 0.0))     # w = 0 → a direction (sun-like)

    #axes and walls
    draw_walls()
    draw_shadow(roll, pitch, yaw)
    draw_axes()
    draw_arrowheads()
    
    #box
    draw_box_rotated(roll, pitch, yaw, faces, edge)
    if mode == 4:
        draw_ghost(roll_gyro, pitch_gyro, yaw, GYRO_GHOST)
        draw_ghost(roll_acc,  pitch_acc,  yaw, ACCEL_GHOST)

    # swap buffers  (shows the frame you just drew)
    glfw.swap_buffers(window)

    # poll events   (processes mouse/keyboard/close-button)
    glfw.poll_events()

# --- cleanup (runs once) ---
glfw.destroy_window(window)
# 6. terminate GLFW
glfw.terminate()