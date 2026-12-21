import serial

#For the serial part I did it as a mix of how i did it in my arduino radar project
#along with what you suggested for error handling

def open_port(com, baud = 115200):
    ser = serial.Serial(com, baud, timeout = 1)
    ser.readline() # throwaway line
    return ser

def read_serial(ser):
    raw = ser.readline()
    data = raw.decode(errors="ignore").strip()
    line = data.split(",")
    if len(line) == 8:
        try :
            roll = float(line[0])
            pitch = float(line[1])
            yaw = float(line[2])
            roll_gyro = float(line[3])
            pitch_gyro = float(line[4])
            roll_acc = float(line[5])
            pitch_acc = float(line[6])
            flag = int(line[7])
            return (roll, pitch, yaw, roll_gyro, pitch_gyro, roll_acc, pitch_acc, flag)
        except ValueError:
            return None
    return None
        
#idk what the loop condition for a bare serial run should be
if __name__ == "__main__" :
    ser = open_port("COM5")
    try: 
        while True:
            line = read_serial(ser)     
            if line != None:
                print(line)              
    finally :
        ser.close()

    
    
