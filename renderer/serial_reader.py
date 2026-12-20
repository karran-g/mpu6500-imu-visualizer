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
    if len(line) == 4:
        try :
            roll = float(line[0])
            pitch = float(line[1])
            yaw = float(line[2])
            flag = int(line[3])
            return (roll,pitch,yaw,flag)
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

    
    
