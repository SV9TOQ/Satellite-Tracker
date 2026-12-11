# Satellite-Tracker
Making a satellite dish that can track LEO satellites with an Arduino and simple things combined together.

## Update Reports
### 11/12/2026
The satellite dish is working based on the code and circuit. For now PWM has not been implemented and we have no good timing belt (we use string for checks). On the other end a function has been implemented so we can simulate a satellite pass with a height of 75° and passing from North to South. A function has existed in the past but now we distribute a total of 81 points across the pass so we have smoother movement across the pass. Because near the center we have faster change of Azimuth we must have more of the points near the center than the AOS and LOS (a diagram is shown below).

<p align="center">
  <img width="800" src="readImages/satellite_pass_distribution.png">
</p>

NOTE: The gear system has been abandoned because we can’t keep the same torque ratio for each axis because the gears will be too large even if we reduce the aspect a bit. Also the system can work without PWM because we can just simply distribute the points closer or further away from each other.
