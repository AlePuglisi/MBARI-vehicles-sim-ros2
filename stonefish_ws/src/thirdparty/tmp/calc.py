import numpy as np
import math 

# compute angle of rudder 
x1 = -1.05638 
y1 = -0.002446
z1 = -0.088767 

x2 = -0.968655
y2 = -0.004374 
z2 = -0.105342 

dz = z2-z1
dx = x2-x1

print("dx = ", dx, "\ndz = ", dz)
# alpha = 0
# d = abs(dx)*math.sin(alpha)
# d = abs(dz)*math.cos(alpha)

alpha_rad = math.atan2(dz,dx)
alpha_deg = alpha_rad *180 / math.pi
print("rudder angle: ", alpha_deg)
