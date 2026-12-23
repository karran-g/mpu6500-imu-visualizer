# serial_reader.py: opens the serial port and parses the ESP32's angle stream.
# Line format, angles in degrees:
# roll,pitch,yaw,gyroRoll,gyroPitch,accRoll,accPitch,flag

import serial

PORT = "COM5" 


def open_port(com, baud=115200):
    ser = serial.Serial(com, baud, timeout=1)  # readline() gives up after 1 s without a full line
    ser.readline()  # throwaway the first line
    return ser


# Returns the 8 values as a tuple, or None for anything that isn't a full data line
# for example : boot messages, cut-off lines and timeouts.
def read_serial(ser):
    raw = ser.readline()
    data = raw.decode(errors="ignore").strip()
    line = data.split(",")
    if len(line) == 8:
        try:
            roll = float(line[0])
            pitch = float(line[1])
            yaw = float(line[2])
            roll_gyro = float(line[3])
            pitch_gyro = float(line[4])
            roll_acc = float(line[5])
            pitch_acc = float(line[6])
            flag = int(line[7])  # 1 = sensor lost, angles are stale
            return (roll, pitch, yaw, roll_gyro, pitch_gyro, roll_acc, pitch_acc, flag)
        except ValueError:
            return None
    return None


if __name__ == "__main__":
    ser = open_port(PORT)
    try:
        while True:  # runs until Ctrl+C
            line = read_serial(ser)
            if line is not None:
                print(line)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()