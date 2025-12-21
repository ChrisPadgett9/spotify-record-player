import threading
import RPi.GPIO as GPIO
import time
from sys import version_info

from learning import button_callback

if version_info.major == 3:
    raw_input = input

# Set up pins
MotorPin1   = 17
MotorPin2   = 27
MotorEnable = 22
BTNPIN = 21 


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

def set_direction_backward():
    GPIO.output(MotorPin1, GPIO.LOW)
    GPIO.output(MotorPin2, GPIO.HIGH)

def setup():
    # Set the GPIO modes to BCM Numbering
    GPIO.setmode(GPIO.BCM)
    # Set pins to output
    GPIO.setup(MotorPin1, GPIO.OUT)
    GPIO.setup(MotorPin2, GPIO.OUT)
    GPIO.setup(MotorEnable, GPIO.OUT, initial=GPIO.LOW)
    GPIO.setup(BTNPIN, GPIO.IN,pull_up_down=GPIO.PUD_UP)  # Use pull-up for button


def main():
    print('started')
    # Define a dictionary to make the script more readable
    # CW as clockwise, CCW as counterclockwise, STOP as stop
    motor_running = False
    GPIO.add_event_detect(BTNPIN, GPIO.FALLING, callback=button_callback(motor_running=motor_running), bouncetime=300)
    set_direction_forward()

    while True:
        # Start motor
        motor_running = True
        start_motor()
        print('Motor running forward')
        # If button is pressed, stop the motor
        while motor_running:    
            time.sleep(0.05)
        stop_motor()
        print('Motor stopped')

def button_callback(channel, motor_running):
    if motor_running:
        print("Stopping motor via button")
        motor_running = False
        stop_motor()
    else:
        print("Starting motor via button")
        motor_running = True
        start_motor()

# If run this script directly, do:
if __name__ == '__main__':
    setup()

    try:
        main()
    # When 'Ctrl+C' is pressed, the child program
    # destroy() will be executed.
    except KeyboardInterrupt:
        destroy()