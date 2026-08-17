import serial

# Открываем порт. Рекомендуется явно указать скорость (baudrate)
stm = serial.Serial("/dev/ttyACM0", baudrate=9600, timeout=1)

while True:
    line = stm.readline()
    if line:  # Исправлено: убраны скобки () у переменной line
        # Исправлено: опечатка в "replace"
        print(line.decode(errors="replace").strip())
