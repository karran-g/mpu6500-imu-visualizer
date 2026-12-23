# window.py: renders the board's orientation live, using the angles streamed by the ESP32.
# Keys: 1 gyro only, 2 accel only, 3 fused, 4 compare, R yaw to zero, Esc quit
# The serial port is set in serial_reader.py

# Imports:
import sys
import threading
import time

import glfw
import serial
from OpenGL.GL import *
from OpenGL.GLU import *

from serial_reader import PORT, open_port, read_serial

# --- Constants ---
#camera
eye    = (4, -6, 4)
center = (0, 0, 0)          
up     = (0, 0, 1)

#background grid
AXIS_L    = 2.5    # world axis length 
GRID_STEP = 0.5    # spacing between grid lines

#axis arrowheds
ARROW_LEN = 0.26
ARROW_R   = 0.04   

#box half sizes: x, y, z
BOX_HALF = (0.6, 1.0, 0.1)

#color schemes: one face colour + one edge colour each
#everything ok > sand
OK_FACES  = (0.92, 0.82, 0.66)
OK_EDGE   = (0.95, 0.90, 0.80)

#SDA/SCL out: ESP32 alive, sensor lost > red
I2C_FACES = (0.90, 0.32, 0.28)
I2C_EDGE  = (1.00, 0.45, 0.40)

#USB out: no data at all > grey
USB_FACES = (0.62, 0.64, 0.68)
USB_EDGE  = (0.70, 0.72, 0.76)

#ghost for overlaps
GYRO_GHOST  = (0.30, 0.75, 1.00)   # gyro-only outline: cyan-blue
ACCEL_GHOST = (1.00, 0.60, 0.20)   # accel-only outline: orange

#shadow on the floor
SHADOW_FACES = (0.10, 0.10, 0.12)

#no good line for this long (s) > USB lost
threshold_time  = 0.25


# --- Shared state ---
mode = 3            # 1 gyro only, 2 accel only, 3 fused, 4 compare
yaw_offset = 0.0

#written by the serial thread, read by the render loop
latest = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0)
last_time = time.monotonic()
lock = threading.Lock()


# --- Serial thread ---
def serial_loop():
    global latest, last_time
    ser = None
    while True:
        if ser is None:                       
            try:
                ser = open_port(PORT)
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


# --- Drawing: camera, room, axes ---
#camera setup fucntion 
def camera_setup():
    glLoadIdentity()
    gluLookAt(*eye, *center, *up)

#background grid walls:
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
    gaps = int(round(2 * L / GRID_STEP))    
    glBegin(GL_LINES)
    for i in range(gaps + 1):
        t = -L + i * GRID_STEP               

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
def draw_cone():
    gluCylinder(quad, ARROW_R, 0, ARROW_LEN, 16, 1)   # slanted side
    glPushMatrix()
    glRotatef(180, 1, 0, 0)                            # flip: the cap faces -z, away from the tip
    gluDisk(quad, 0, ARROW_R, 16, 1)                   # base cap
    glPopMatrix()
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
    glPopMatrix()

    glDisable(GL_LIGHTING)


# --- Drawing: box, ghost, shadow ---
#rotation order ZYX: yaw > pitch > roll
def rotate_zyx(roll, pitch, yaw):
    glRotatef(yaw, 0, 0, 1)
    glRotatef(pitch, 0, 1, 0)
    glRotatef(roll, 1, 0, 0)

#function to draw translucent box of chosen color scheme(state machine o/p)
def draw_box(faces, alpha = 0.45):
    a, b, c = BOX_HALF
    glColor4f(*faces, alpha)          # one colour, the lighting shades each face
    glBegin(GL_QUADS)
    #top face
    glNormal3f(0, 0, 1)
    glVertex3f(-a, -b,  c)
    glVertex3f( a, -b,  c)
    glVertex3f( a,  b,  c)
    glVertex3f(-a,  b,  c)
    #bottom face
    glNormal3f(0, 0, -1)
    glVertex3f(-a,  b, -c)
    glVertex3f( a,  b, -c)
    glVertex3f( a, -b, -c)
    glVertex3f(-a, -b, -c)
    #right face
    glNormal3f(1, 0, 0)
    glVertex3f( a, -b,  c)
    glVertex3f( a, -b, -c)
    glVertex3f( a,  b, -c)
    glVertex3f( a,  b,  c)
    #left face
    glNormal3f(-1, 0, 0)
    glVertex3f(-a,  b,  c)
    glVertex3f(-a,  b, -c)
    glVertex3f(-a, -b, -c)
    glVertex3f(-a, -b,  c)
    #front face
    glNormal3f(0, 1, 0)
    glVertex3f( a,  b,  c)
    glVertex3f( a,  b, -c)
    glVertex3f(-a,  b, -c)
    glVertex3f(-a,  b,  c)
    #back face
    glNormal3f(0, -1, 0)
    glVertex3f(-a, -b,  c)
    glVertex3f(-a, -b, -c)
    glVertex3f( a, -b, -c)
    glVertex3f( a, -b,  c)
    glEnd()
    

#function to draw darkened box edges 
def draw_box_edges(edge):
    a, b, c = BOX_HALF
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

#function to rotate the box
def draw_box_rotated(roll, pitch, yaw, faces, edge):
    glPushMatrix()

    glEnable(GL_LIGHTING)

    rotate_zyx(roll, pitch, yaw)

    glEnable(GL_CULL_FACE)
    glDepthMask(GL_FALSE)      # box doesn't hide what's behind it

    glCullFace(GL_FRONT)       # pass 1: far faces
    draw_box(faces)
    glCullFace(GL_BACK)        # pass 2: near faces on top
    draw_box(faces)

    glDepthMask(GL_TRUE)
    glDisable(GL_CULL_FACE)
    glDisable(GL_LIGHTING)

    draw_box_edges(edge)           # opaque outline last
    draw_triad()    
    glPopMatrix()

#ghost for overlaps
def draw_ghost(roll, pitch, yaw, color):
    glPushMatrix()
    rotate_zyx(roll, pitch, yaw)
    draw_box_edges(color)          # outline only, no faces
    glPopMatrix()

#function to make and rotate the box shadow
def draw_shadow(roll, pitch, yaw):
    glDisable(GL_DEPTH_TEST)                # background layer, like the walls
    glPushMatrix()
    glTranslatef(0, 0, -AXIS_L)             # 3. move onto the floor
    glScalef(1, 1, 0)                       # 2. flatten: z -> 0
    rotate_zyx(roll, pitch, yaw)            # 1. rotate exactly like the box
    draw_box(SHADOW_FACES, alpha=1.0)       # opaque, so overlapping faces don't stack darker
    glPopMatrix()
    glEnable(GL_DEPTH_TEST)


# --- State machine ---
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


# --- Callbacks ---
# Error callback, declaring and passing the error callback to glfw
def error_callback(error,description):
    print(f"Error: {description.decode()}", file=sys.stderr)

#key controls: window close on esc, modes on 1-4, yaw re-zero on R
def on_key(win, key, scancode, action, mods):
    global mode, yaw_offset      
    if key == glfw.KEY_ESCAPE and action == glfw.PRESS:
        glfw.set_window_should_close(win,glfw.TRUE)
    if key == glfw.KEY_1 and action == glfw.PRESS:
        mode = 1
    if key == glfw.KEY_2 and action == glfw.PRESS:
        mode = 2
    if key == glfw.KEY_3 and action == glfw.PRESS:
        mode = 3
    if key == glfw.KEY_R and action == glfw.PRESS:            # current yaw becomes zero
        yaw_offset = latest[2]
    if key == glfw.KEY_4 and action == glfw.PRESS:
        mode = 4                   # compare: fused box + both ghosts

#window resize
def on_resize(win, width, height):
    if height == 0: return
    glViewport(0, 0, width, height)
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    ratio = width/height 
    gluPerspective(45, ratio, 0.1, 100)
    glMatrixMode(GL_MODELVIEW)


# --- Window and OpenGL setup ---
glfw.set_error_callback(error_callback) 

# Start glfw. If it fails > print a message and stop
if not glfw.init():
    sys.exit("GLFW init failed")
print("GLFW init() success") 

 
# Create a window with a default title. If it returns None, stop and hold.
glfw.window_hint(glfw.SAMPLES, 4)
window = glfw.create_window(1280, 800, "MPU-6500 Orientation", None, None)
if not window:
    glfw.terminate()
    sys.exit("Window creation failed")

glfw.set_key_callback(window, on_key)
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
on_resize(window, w, h)      # viewport + projection for the starting size

glEnable(GL_DEPTH_TEST)
glEnable(GL_BLEND)
glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

glEnable(GL_LIGHT0)                                          # one light source
glEnable(GL_COLOR_MATERIAL)                                  # keep using glColor for surfaces
glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
glLightModelfv(GL_LIGHT_MODEL_AMBIENT, (0.35, 0.35, 0.35, 1.0))   # no face goes fully black


# --- Run ---
threading.Thread(target=serial_loop, daemon=True).start()

#  The main render loop():
while not glfw.window_should_close(window):
    #serial read
    with lock:
        roll, pitch, yaw, roll_gyro, pitch_gyro, roll_acc, pitch_acc, flag = latest
        faces , edge = state_machine(flag)
    yaw = yaw - yaw_offset
    if mode == 1:                                              # gyro only
        roll, pitch = roll_gyro, pitch_gyro
    if mode == 2:                                              # accel only, no yaw
        roll, pitch, yaw = roll_acc, pitch_acc, 0.0
    
    # clear the colour buffer
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

    #camera setup
    camera_setup()
    glLightfv(GL_LIGHT0, GL_POSITION, (2.0, -3.0, 5.0, 0.0))     # w = 0 -> a direction (sun-like)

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

    # swap buffers  (shows the frame)
    glfw.swap_buffers(window)

    # poll events   (processes mouse/keyboard/close-button)
    glfw.poll_events()

# --- cleanup (runs once) ---
glfw.destroy_window(window)
# terminate GLFW
glfw.terminate()