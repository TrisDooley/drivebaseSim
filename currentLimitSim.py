import math
import numpy as np
import matplotlib.pyplot as plt


voltage = 12.0
dutyCycle = 1.0

#Motor Parameters for X60 FOC
STALL_CURRENT = 476.0
FREE_CURRENT = 3.0
MAX_RPM = 5785.0
KT = 0.01966

vBar = voltage/12.0

def statorCurrent(omega, statorLimit, supplyLimit):
    myspeed = omega/MAX_RPM
    iDif = STALL_CURRENT-FREE_CURRENT
    iTmax = (-iDif * myspeed + math.sqrt(math.pow(iDif * myspeed,2) + 4 * vBar * STALL_CURRENT * supplyLimit)) / 2
    iTmotor = STALL_CURRENT * (vBar*dutyCycle-myspeed) + FREE_CURRENT*myspeed
    return min(statorLimit, iTmax, iTmotor)

def plotAccel(COF, GEAR_RATIO, STATOR, SUPPLY):
    WEIGHT = 68 #kg
    RADIUS = 0.049 #meters
    MOTORS = 4 #number of drive motors
    DRAG = 0.14 # Nm

    tractionForce = WEIGHT * COF * 9.81
    timestep = 1.0/128.0
    cir = math.pi*RADIUS*2

    speed = np.array([0.0]) #meters/sec
    force = np.array([0.0]) #max force
    time = np.array([0.0]) #time sync

    i = 0 #timestep
    while i <= 1:
        curSpeed = speed[-1]
        curOmega = curSpeed/cir*GEAR_RATIO*60
        nowCurrent = statorCurrent(curOmega, STATOR, SUPPLY)
        curTorque = KT * nowCurrent - DRAG
        maxForce = curTorque*GEAR_RATIO/RADIUS*MOTORS
        appliedForce = min(tractionForce, maxForce)
        accel = appliedForce/WEIGHT

        speed = np.append(speed, [curSpeed+accel*timestep])
        force = np.append(force, [appliedForce])
        time = np.append(time, i)

        print(i)
        i = i + timestep


    plt.subplot(1,2,1)
    plt.plot(time, speed)
    plt.ylabel("Speed")
    plt.xlabel("Time")
    plt.subplot(1,2,2)
    plt.plot(time, force)
    plt.ylabel("Traction force")
    plt.xlabel("Time")

L3_RATIO = (50/16)*(16/28)*(45/15)
L2_RATIO = (50/16)*(17/27)*(45/15)
plotAccel(1.5, L3_RATIO, 80, 40)
plotAccel(1.5, L3_RATIO, 80, 60)
plotAccel(1.5, L3_RATIO, 100, 40)
plotAccel(1.5, L3_RATIO, 100, 60)
plt.legend(["40/80", "60/80", "40/100", "60/100"])
plt.title("1.5 L3 X60 FOC supply/stator")
plt.show()