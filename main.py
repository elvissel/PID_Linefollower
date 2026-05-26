from machine import Pin, PWM, ADC, Timer
import time

# --- 1. Ρύθμιση Κινητήρων ---
M1A = PWM(Pin(8))
M1B = PWM(Pin(9))
M2A = PWM(Pin(11))
M2B = PWM(Pin(10))

for p in [M1A, M1B, M2A, M2B]:
    p.freq(1000)

# --- 2. Ρύθμιση Αισθητήρων & Κουμπιού ---
pinL = ADC(Pin(28))
pinC = ADC(Pin(26))
pinR = ADC(Pin(27))

btnAction = Pin(20, Pin.IN, Pin.PULL_UP) # Κουμπί GP20

# Θα τα βρει μόνο του το ρομπότ πλέον!
minValues = [65535, 65535, 65535] 
maxValues = [0, 0, 0]              

# --- 3. Μεταβλητές PID & Ταχύτητας ---
Kp = 52.0        
Kd = 320.0       
baseSpeed = 35000 
minSpeed = 4000

RIGHT_BIAS = 4750

lastError = 0.0
isRunning = False
blackCounter = 0

# --- Συνάρτηση Ελέγχου Κινητήρων ---
def setMotor(pwmA, pwmB, speed):
    if speed > 0:
        pwmA.duty_u16(int(speed))
        pwmB.duty_u16(0)
    elif speed < 0:
        pwmA.duty_u16(0)
        pwmB.duty_u16(int(-speed))
    else:
        pwmA.duty_u16(0)
        pwmB.duty_u16(0)

# --- Δυναμική Βαθμονόμηση (Calibration) ---
def calibrate_sensors():
    global minValues, maxValues
    print("\n[CALIBRATION] Started!")
    print("Moving forward for 2 seconds to calibrate...")
    
    minValues = [65535, 65535, 65535]
    maxValues = [0, 0, 0]
    
    time.sleep(1)
    
    # Drive forward while sampling
    setMotor(M1A, M1B, 30000)
    setMotor(M2A, M2B, 30000)
    
    start_time = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start_time) < 2000:
        raw = [pinL.read_u16(), pinC.read_u16(), pinR.read_u16()]
        for i in range(3):
            if raw[i] < minValues[i]:
                minValues[i] = raw[i]
            if raw[i] > maxValues[i]:
                maxValues[i] = raw[i]
        time.sleep(0.005)
    
    setMotor(M1A, M1B, 0)
    setMotor(M2A, M2B, 0)
    
    print("\n[CALIBRATION] Done!")
    print(f"White (Min): {minValues}")
    print(f"Black (Max): {maxValues}")

# --- Συνάρτηση Υπολογισμού Θέσης ---
def getLinePosition():
    global lastError
    raw = [pinL.read_u16(), pinC.read_u16(), pinR.read_u16()]
    norm = [0.0, 0.0, 0.0]
    sum_val = 0.0
    
    for i in range(3):
        div = maxValues[i] - minValues[i]
        if div == 0: div = 1 
        
        val = ((raw[i] - minValues[i]) / div) * 1000.0
        norm[i] = max(0, min(1000, val))
        sum_val += norm[i]
        
    all_black = (norm[0] > 700.0) and (norm[1] > 700.0) and (norm[2] > 700.0)
        
    if sum_val < 300:
        return (1000.0 if lastError > 0 else -1000.0), all_black
        
    position = ((norm[2] * 1000.0) - (norm[0] * 1000.0)) / sum_val
    return position, all_black

# --- Η Καρδιά του PID (Timer Interrupt) ---
def pid_loop(timer):
    global lastError, isRunning, blackCounter
    if not isRunning:
        return
        
    error, all_black = getLinePosition()
    
    if abs(error) < 20: 
        error = 0.0
    
    # Αν δουν και οι 3 μαύρο για 0.1s, σταμάτα!
    if all_black:
        blackCounter += 1
        if blackCounter >= 20:  # 100ms / 5ms = 20
            setMotor(M1A, M1B, 0)
            setMotor(M2A, M2B, 0)
            isRunning = False
        return
    else:
        blackCounter = 0
    
    P = Kp * error
    D = Kd * (error - lastError)
    correction = P + D
    lastError = error
    
    speedL = baseSpeed + correction
    speedR = (baseSpeed + RIGHT_BIAS) - correction
    
    speedL = max(-65535, min(65535, speedL))
    speedR = max(-65535, min(65535, speedR))
    
    if abs(speedL) < minSpeed and speedL != 0:
        speedL = minSpeed if speedL > 0 else -minSpeed
    if abs(speedR) < minSpeed and speedR != 0:
        speedR = minSpeed if speedR > 0 else -minSpeed
        
    setMotor(M1A, M1B, speedL)
    setMotor(M2A, M2B, speedR)


# ==========================================
# Κύριο Πρόγραμμα (Main)
# ==========================================
print("Σύστημα έτοιμο.")

# --- ΒΗΜΑ 1: Calibration (Γίνεται ΜΟΝΟ μια φορά) ---
print("👉 Πάτα το κουμπί GP20 για να ξεκινήσει το Calibration...")
while btnAction.value() == 1:
    time.sleep(0.1)

calibrate_sensors()
time.sleep(1) # Ασφάλεια για το κουμπί

# Ξεκινάμε το Timer ΜΙΑ φορά. Το PID θα τρέχει μόνο όταν isRunning == True
tim = Timer(-1)
tim.init(period=5, mode=Timer.PERIODIC, callback=pid_loop)

try:
    while True: # Ατέρμονη λούπα για πολλαπλές εκκινήσεις!
        
        # --- ΒΗΜΑ 2: Αναμονή για Εκκίνηση ---
        print("\n👉 Βάλε το ρομπότ στην αφετηρία.")
        print("👉 Πάτα το κουμπί GP20 για εκκίνηση!")
        
        while btnAction.value() == 1:
            time.sleep(0.1)

        print("Πάμε σε 2 δευτερόλεπτα...")
        time.sleep(2) # Η ζητούμενη καθυστέρηση 2 δευτερολέπτων
        
        lastError = 0.0 # Μηδενίζουμε το σφάλμα πριν από κάθε νέα κούρσα
        blackCounter = 0
        isRunning = True

        # --- ΒΗΜΑ 3: Το ρομπότ τρέχει ---
        # Η λούπα θα τρέχει όσο το isRunning είναι True (μέχρι να βρει τερματισμό)
        while isRunning:
            time.sleep(0.1)
            
        # Μόλις βγει από τη λούπα (το isRunning έγινε False από το pid_loop)
        setMotor(M1A, M1B, 0)
        setMotor(M2A, M2B, 0)
        print("\n🏁 ΤΕΡΜΑΤΙΣΜΟΣ: Το ρομπότ βρήκε διασταύρωση και σταμάτησε!")
        
        time.sleep(1) # Μικρή παύση πριν σου ξαναζητήσει να πατήσεις το κουμπί
        
except KeyboardInterrupt:
    tim.deinit() 
    setMotor(M1A, M1B, 0)
    setMotor(M2A, M2B, 0)
    print("\nΣταμάτησε χειροκίνητα με Ctrl+C!")