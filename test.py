import time
import serial

# Replace with your VEX V5 serial port
# Linux: "/dev/ttyACM0" (or check dmesg)
# Windows: "COM3" (check Device Manager)
PORT = "/dev/ttyACM1"
BAUD = 115200

try:
  print(f"Connecting to VEX Brain on {PORT}...")
  ser = serial.Serial(PORT, BAUD, timeout=1)
  time.sleep(2)  # Allow connection to settle

  # The single double value you want to send
  while True: 
    print(">>>", end='');
    my_value = input();

    # Format as a string with a newline delimiter
    message = f"{my_value}\n"
    ser.write(message.encode("utf-8"))
    print(f"Sent: {my_value}")
      # Optional: Read response back from the VEX Brain if it echoes
    time.sleep(0.1)
    if ser.in_waiting > 0:
      response = ser.readline().decode("utf-8").strip()
      print(f"Brain echo: {response}")

  ser.close()

except serial.SerialException as e:
  print(f"Serial error: {e}")
