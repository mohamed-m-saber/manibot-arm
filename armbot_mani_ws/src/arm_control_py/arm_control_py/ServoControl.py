import time
import serial

# ----------------- Constants -----------------
LOBOT_CMD_SERVO_MOVE = 3

# ----------------- Initialize Serial -----------------
serialHandle = serial.Serial("/dev/ttyTHS1", 9600, timeout=0.1)

# ----------------- Pre-initialize servos on module load -----------------
def _preinit_servos():
    """Send initial slow command to wake up servos properly"""
    print("🔧 Pre-initializing servos...")
    # Send all servos to center (500) with slow 2000ms timing
    servo_positions = [(i, 500) for i in range(1, 7)]
    
    count = len(servo_positions)
    buf = bytearray([0x55, 0x55])
    buf.append(count*3 + 5)
    buf.append(LOBOT_CMD_SERVO_MOVE)
    buf.append(count)
    
    move_time = 2000
    buf += move_time.to_bytes(2, 'little')
    
    for sid, pos in servo_positions:
        buf.append(sid)
        buf += pos.to_bytes(2, 'little')
    
    serialHandle.write(buf)
    serialHandle.flush()
    time.sleep(2.5)  # Wait for movement to complete
    print("✅ Servos pre-initialized")

# Run pre-initialization when module loads
_preinit_servos()

# ----------------- Servo Control -----------------
def setMoreBusServoMove(servos, move_time=1000):
    """Send pulses to multiple servos"""
    count = len(servos)
    buf = bytearray([0x55, 0x55])
    buf.append(count*3 + 5)
    buf.append(LOBOT_CMD_SERVO_MOVE)
    buf.append(count)

    move_time = max(0, min(move_time, 30000))
    buf += move_time.to_bytes(2, 'little')

    for sid, pos in servos:
        sid = max(1, min(sid, 254))
        pos = max(0, min(pos, 1000))
        buf.append(sid)
        buf += pos.to_bytes(2, 'little')

    serialHandle.write(buf)
    serialHandle.flush()
