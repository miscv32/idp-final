from hw import TimeOfFlight
from time import sleep

l_tof = TimeOfFlight(0,8,9)
r_tof = TimeOfFlight(1,26,27)

while True:
    l_distances = [l_tof.distance_sample() for i in range(10)]
    r_distances = [r_tof.distance_sample() for i in range(10)]
    print(sum(l_distances) / len(l_distances),sum(r_distances) / len(r_distances))
