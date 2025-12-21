import RPi.GPIO as GPIO
import time
from sys import version_info

if version_info.major == 3:
    raw_input = input

# Set up pins
MotorPin1   = 17
MotorPin2   = 27
MotorEnable = 22
ButtonPin   = 21

def print_message():
    print ("========================================")
    print ("|                Motor                 |")
    print ("|    ------------------------------    |")
    print ("|     Motor pin 1 connect to GPIO17    |")
    print ("|     Motor pin 2 connect to GPIO27    |")
    print ("|     Motor enable connect to GPIO22   |")
    print ("|     Button connect to GPIO21         |")
    print ("|                                      |")
    print ("|         Forward motor control        |")
    print ("|                                      |")
    print ("|                            SunFounder|")
    print ("======================================\n")
    print ("Program is running...")
    print ("Please press Ctrl+C to end the program...")
    #raw_input ("Press Enter to begin\n")

def setup():
    # Set the GPIO modes to BCM Numbering
    GPIO.setmode(GPIO.BCM)
    # Set pins to output
    GPIO.setup(MotorPin1, GPIO.OUT)
    GPIO.setup(MotorPin2, GPIO.OUT)
    GPIO.setup(MotorEnable, GPIO.OUT, initial=GPIO.LOW)
    GPIO.setup(ButtonPin, GPIO.IN, pull_up_down=GPIO.PUD_UP)


# def motor_forward(running):
#     """Start or stop the motor moving forward."""
#     if running:
#         set_direction_forward()
#         start_motor()
#         print ("Forward")
#     else:
#         stop_motor()
#         print ("Stop")

def main():
    print_message()
    # running = False
    set_direction_forward()
    while True:
        if GPIO.input(ButtonPin) == GPIO.LOW:  # Button pressed (active low)
            # running = not running
            toggle_motor()
            # Wait for release to avoid rapid toggles
            while GPIO.input(ButtonPin) == GPIO.LOW:
                time.sleep(0.05)
            time.sleep(0.2)  # Debounce delay
        time.sleep(0.05)

def destroy():
    # Stop the motor
    GPIO.output(MotorEnable, GPIO.LOW)
    # Release resource
    GPIO.cleanup()

def stop_motor():
    GPIO.output(MotorEnable, GPIO.LOW)

def start_motor():
    GPIO.output(MotorEnable, GPIO.HIGH)

def set_direction_forward():
    GPIO.output(MotorPin1, GPIO.HIGH)
    GPIO.output(MotorPin2, GPIO.LOW)

def toggle_motor():
    """Toggle the motor state between running and stopped."""
    current_state = GPIO.input(MotorEnable)
    if current_state == GPIO.HIGH:
        stop_motor()
        print("Motor Stopped")
    else:
        set_direction_forward()
        start_motor()
        print("Motor Running Forward")

# If run this script directly, do:
if __name__ == '__main__':
    setup()
    try:
        main()
    # When 'Ctrl+C' is pressed, the child program
    # destroy() will be executed.
    except KeyboardInterrupt:
        destroy()
