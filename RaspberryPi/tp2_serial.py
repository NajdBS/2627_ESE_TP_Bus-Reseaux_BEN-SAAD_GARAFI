import serial

ser = serial.Serial("/dev/ttyAMA0", 115200, timeout=1)

def envoyer_cmd(cmd):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode())
    return ser.readline().decode(errors="ignore").strip()

def get_t():
    return envoyer_cmd("GET_T")

def get_p():
    return envoyer_cmd("GET_P")

def set_k(k):
    return envoyer_cmd(f"SET_K={int(k)}")

def get_k():
    return envoyer_cmd("GET_K")

def get_a():
    return envoyer_cmd("GET_A")

if __name__ == "__main__":
    print("Temperature :", get_t())
    print("Pression    :", get_p())
    print("Reglage K   :", set_k(1234))
    print("Lecture K   :", get_k())
    print("Angle       :", get_a())
    ser.close()
