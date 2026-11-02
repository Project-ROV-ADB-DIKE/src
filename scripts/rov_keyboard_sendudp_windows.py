#!/usr/bin/env python3

import pygame
import socket
import json
import time



# ============================================================
# UDP CONFIG
# ============================================================

UDP_IP = "192.168.2.2"
UDP_PORT = 5006

SEND_RATE = 50



# ============================================================
# PWM CONFIG
# ============================================================

PWM_NEUTRAL = 1500

PWM_MIN = 1100

PWM_MAX = 1900

STEP_PWM = 10



# ============================================================
# PWM CONVERSION
# ============================================================

def pwm_to_normalized(
    pwm
):

    return max(

        -1.0,

        min(

            1.0,

            (pwm - PWM_NEUTRAL) / 400.0

        )

    )



# ============================================================
# RAMP FUNCTION
# ============================================================

def update_pwm(
    current,
    target
):


    if current < target:

        current += STEP_PWM

        if current > target:

            current = target



    elif current > target:

        current -= STEP_PWM

        if current < target:

            current = target



    return current



# ============================================================
# MAIN
# ============================================================

def main():


    pygame.init()



    # diperlukan agar pygame menerima keyboard

    pygame.display.set_mode(
        (400,200)
    )


    pygame.display.set_caption(

        "ROV Keyboard UDP Sender"

    )



    sock = socket.socket(

        socket.AF_INET,

        socket.SOCK_DGRAM

    )



    clock = pygame.time.Clock()



    # ========================================================
    # PWM STATE
    # ========================================================

    surge_pwm = PWM_NEUTRAL

    sway_pwm = PWM_NEUTRAL

    heave_pwm = PWM_NEUTRAL

    yaw_pwm = PWM_NEUTRAL



    keyboard_present = True



    print()
    print("==============================")
    print("Keyboard UDP Sender")
    print("==============================")
    print("W/S       : Surge")
    print("A/D       : Sway")
    print("UP/DOWN   : Heave")
    print("LEFT/RIGHT: Yaw")
    print("J         : ARM")
    print("K         : ALT HOLD")
    print("L         : GRIP")
    print("==============================")
    print()



    try:


        while True:



            # ====================================================
            # EVENT PROCESS
            # ====================================================

            pygame.event.pump()



            for event in pygame.event.get():

                if event.type == pygame.QUIT:

                    keyboard_present = False



            keys = pygame.key.get_pressed()



            # ====================================================
            # RAW BUTTON INPUT
            # ====================================================


            arm_button = keys[
                pygame.K_j
            ]


            alt_hold_button = keys[
                pygame.K_k
            ]


            grip_button = keys[
                pygame.K_l
            ]



            # ====================================================
            # TARGET PWM
            # ====================================================


            surge_target = PWM_NEUTRAL

            sway_target = PWM_NEUTRAL

            heave_target = PWM_NEUTRAL

            yaw_target = PWM_NEUTRAL



            # ====================================================
            # SURGE
            # ====================================================


            if keys[pygame.K_w]:

                surge_target = PWM_MAX



            elif keys[pygame.K_s]:

                surge_target = PWM_MIN



            # ====================================================
            # SWAY
            # ====================================================


            if keys[pygame.K_d]:

                sway_target = PWM_MAX



            elif keys[pygame.K_a]:

                sway_target = PWM_MIN



            # ====================================================
            # HEAVE
            # ====================================================


            if keys[pygame.K_UP]:

                heave_target = PWM_MAX



            elif keys[pygame.K_DOWN]:

                heave_target = PWM_MIN



            # ====================================================
            # YAW
            # ====================================================


            if keys[pygame.K_RIGHT]:

                yaw_target = PWM_MAX



            elif keys[pygame.K_LEFT]:

                yaw_target = PWM_MIN



            # ====================================================
            # APPLY RAMP
            # ====================================================


            surge_pwm = update_pwm(

                surge_pwm,

                surge_target

            )


            sway_pwm = update_pwm(

                sway_pwm,

                sway_target

            )


            heave_pwm = update_pwm(

                heave_pwm,

                heave_target

            )


            yaw_pwm = update_pwm(

                yaw_pwm,

                yaw_target

            )



            # ====================================================
            # UDP DATA
            # ====================================================


            data = {


                # status hardware

                "keyboard_present":

                    keyboard_present,



                # movement

                "surge":

                    pwm_to_normalized(

                        surge_pwm

                    ),


                "sway":

                    pwm_to_normalized(

                        sway_pwm

                    ),


                "heave":

                    pwm_to_normalized(

                        heave_pwm

                    ),


                "yaw":

                    pwm_to_normalized(

                        yaw_pwm

                    ),



                # raw buttons

                "arm_button":

                    bool(

                        arm_button

                    ),



                "alt_hold_button":

                    bool(

                        alt_hold_button

                    ),



                "grip_button":

                    bool(

                        grip_button

                    ),



                "timestamp":

                    time.time()

            }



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

                f"K:{keyboard_present} "

                f"S:{surge_pwm} "

                f"W:{sway_pwm} "

                f"H:{heave_pwm} "

                f"Y:{yaw_pwm} "

                f"J:{arm_button} "

                f"K:{alt_hold_button} "

                f"L:{grip_button}",

                end=""

            )



            clock.tick(

                SEND_RATE

            )



    except KeyboardInterrupt:


        print(

            "\nKeyboard sender stopped"

        )



    finally:


        # ketika program dihentikan,

        # kirim status mati sekali

        try:


            data = {

                "keyboard_present":False,

                "surge":0.0,

                "sway":0.0,

                "heave":0.0,

                "yaw":0.0,

                "arm_button":False,

                "alt_hold_button":False,

                "grip_button":False,

                "timestamp":time.time()

            }


            sock.sendto(

                json.dumps(data).encode(
                    "utf-8"
                ),

                (

                    UDP_IP,

                    UDP_PORT

                )

            )


        except Exception:

            pass



        sock.close()

        pygame.quit()




if __name__ == "__main__":

    main()