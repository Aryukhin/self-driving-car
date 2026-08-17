import select
import sys
import termios
import time
import tty

import serial


PORT = "/dev/ttyACM0"

START_PWM = 250
PWM_STEP = 50
PWM_MIN = 100
PWM_MAX = 1000

HEARTBEAT_PERIOD = 0.1


ser = serial.Serial(
    PORT,
    baudrate=115200,
    timeout=0,
)


def send_motor(value):
    value = max(
        -PWM_MAX,
        min(PWM_MAX, value)
    )

    ser.write(
        f"M {value}\n".encode()
    )


def stop():
    ser.write(b"STOP\n")


old_terminal_settings = termios.tcgetattr(
    sys.stdin
)


pwm = START_PWM
command = 0

rx_buffer = bytearray()


print("""
Controls:

W       forward
S       reverse
SPACE   stop

+       increase PWM
-       decrease PWM

Q       quit
""")


try:
    tty.setcbreak(
        sys.stdin.fileno()
    )

    last_send = 0.0

    while True:
        readable, _, _ = select.select(
            [sys.stdin],
            [],
            [],
            0.01
        )


        if readable:
            key = sys.stdin.read(1).lower()

            if key == "w":
                command = pwm

            elif key == "s":
                command = -pwm

            elif key == " ":
                command = 0

            elif key in ("+", "="):
                pwm = min(
                    PWM_MAX,
                    pwm + PWM_STEP
                )

                if command > 0:
                    command = pwm

                elif command < 0:
                    command = -pwm

                print(
                    f"\nPWM = {pwm}"
                )

            elif key == "-":
                pwm = max(
                    PWM_MIN,
                    pwm - PWM_STEP
                )

                if command > 0:
                    command = pwm

                elif command < 0:
                    command = -pwm

                print(
                    f"\nPWM = {pwm}"
                )

            elif key == "q":
                break

            elif key == 'z':
                ser.write(b'ZERO\n')
                command = 0
                print(f'Encoder zeroed')


        now = time.monotonic()

        if (
            now - last_send
            >= HEARTBEAT_PERIOD
        ):
            send_motor(command)
            last_send = now


        waiting = ser.in_waiting

        if waiting:
            rx_buffer.extend(
                ser.read(waiting)
            )

            while b"\n" in rx_buffer:
                line, _, rx_buffer = (
                    rx_buffer.partition(b"\n")
                )

                text = line.decode(
                    errors="replace"
                ).strip()
                if text:
                    parts = text.split()

                    if len(parts) == 6 and parts[0] == "TEL":
                        position = int(parts[1])
                        delta = int(parts[2])
                        cps = int(parts[3])
                        rpm = int(parts[4]) / 10.0
                        motor_pwm = int(parts[5])

                        print(
                            f"PWM={motor_pwm:4d} | "
                            f"RPM={rpm:6.1f} | "
                            f"delta={delta:4d} | "
                            f"position={position}"
                        )
                    else:
                        print(text)


finally:
    stop()

    termios.tcsetattr(
        sys.stdin,
        termios.TCSADRAIN,
        old_terminal_settings
    )

    ser.close()

    print("Motor stopped.")