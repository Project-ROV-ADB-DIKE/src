#!/usr/bin/env python3

import pygame
import socket
import json
import time



# ============================================================
# UDP CONFIG
# ============================================================

UDP_IP = "192.168.2.2"
UDP_PORT = 5005

SEND_RATE = 50



# ============================================================
# JOYSTICK MAPPING
# REXUS SHOOTER III
# ============================================================

AXIS_SWAY = 0
AXIS_SURGE = 1

AXIS_YAW = 2
AXIS_HEAVE = 3


BUTTON_ARM = 2
BUTTON_ALT_HOLD = 3
BUTTON_GRIP = 7



# ============================================================
# AXIS NORMALIZATION
# ============================================================

def normalize_axis(value, deadzone=0.05):

    if abs(value) < deadzone:
        return 0.0


    return max(
        -1.0,
        min(
            1.0,
            float(value)
        )
    )



# ============================================================
# INITIALIZE JOYSTICK
# ============================================================

def initialize_joystick():

    if pygame.joystick.get_count() == 0:

        return None



    joystick = pygame.joystick.Joystick(0)

    joystick.init()



    print()
    print("==============================")
    print("Joystick Connected")
    print("==============================")
    print(
        "Name   :",
        joystick.get_name()
    )
    print(
        "Axis   :",
        joystick.get_numaxes()
    )
    print(
        "Button :",
        joystick.get_numbuttons()
    )
    print("==============================")
    print()


    return joystick



# ============================================================
# MAIN
# ============================================================

def main():

    pygame.init()

    pygame.joystick.init()



    joystick = initialize_joystick()



    sock = socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM
    )


    clock = pygame.time.Clock()



    print(
        "Joystick UDP sender running..."
    )



    try:


        while True:


            # proses event pygame

            for event in pygame.event.get():


                if event.type == pygame.JOYDEVICEREMOVED:


                    print(
                        "\nJoystick disconnected"
                    )


                    joystick = None



                elif event.type == pygame.JOYDEVICEADDED:


                    print(
                        "\nJoystick connected"
                    )


                    joystick = initialize_joystick()



            pygame.event.pump()



            # ====================================================
            # DEFAULT SAFE DATA
            # ====================================================


            data = {


                # movement

                "surge":0.0,

                "sway":0.0,

                "heave":0.0,

                "yaw":0.0,



                # hardware status

                "joystick_present":False,



                # raw button

                "arm_button":False,

                "alt_hold_button":False,

                "grip_button":False,



                "timestamp":
                    time.time()

            }



            # ====================================================
            # READ JOYSTICK
            # ====================================================


            if joystick is not None:


                try:


                    data["joystick_present"] = True



                    # ------------------------------
                    # AXIS
                    # ------------------------------


                    data["sway"] = normalize_axis(

                        joystick.get_axis(
                            AXIS_SWAY
                        )

                    )



                    # balik arah surge

                    data["surge"] = normalize_axis(

                        -joystick.get_axis(
                            AXIS_SURGE
                        )

                    )



                    data["yaw"] = normalize_axis(

                        joystick.get_axis(
                            AXIS_YAW
                        )

                    )



                    # balik arah heave

                    data["heave"] = normalize_axis(

                        -joystick.get_axis(
                            AXIS_HEAVE
                        )

                    )



                    # ------------------------------
                    # BUTTON RAW
                    # ------------------------------


                    data["arm_button"] = bool(

                        joystick.get_button(
                            BUTTON_ARM
                        )

                    )



                    data["alt_hold_button"] = bool(

                        joystick.get_button(
                            BUTTON_ALT_HOLD
                        )

                    )



                    data["grip_button"] = bool(

                        joystick.get_button(
                            BUTTON_GRIP
                        )

                    )



                except pygame.error:


                    print(
                        "\nJoystick read error"
                    )


                    joystick = None





            # ====================================================
            # SEND UDP
            # ====================================================


            packet = json.dumps(
                data
            )


            sock.sendto(

                packet.encode(
                    "utf-8"
                ),

                (
                    UDP_IP,
                    UDP_PORT
                )

            )



            # ====================================================
            # DEBUG
            # ====================================================


            print(

                f"\r"

                f"P:{data['joystick_present']} "

                f"S:{data['surge']:+.2f} "

                f"W:{data['sway']:+.2f} "

                f"H:{data['heave']:+.2f} "

                f"Y:{data['yaw']:+.2f} "

                f"A:{data['arm_button']} "

                f"X:{data['alt_hold_button']} "

                f"RT:{data['grip_button']}",

                end=""

            )



            clock.tick(
                SEND_RATE
            )



    except KeyboardInterrupt:


        print(
            "\nStopped"
        )



    finally:


        sock.close()

        pygame.quit()




if __name__ == "__main__":

    main()