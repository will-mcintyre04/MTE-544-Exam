import numpy as np


# Mecanum wheel kinematics
#
# The full robot model (wheel positions, roller orientations, chassis) is in
# final_project_handout.pdf, section "The robot".
#
class mecanum_kinematics:


    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, max_wheel_speed=12.0):

        # assign instance variables
        self.r=wheel_radius
        self.lx=lx
        self.ly=ly
        self.max_wheel_speed=max_wheel_speed


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        length_sum = self.lx + self.ly

        # calculate all angular wheel speeds
        w_fl = (1/self.r)*(vx -vy -length_sum*w)
        w_fr = (1/self.r)*(vx + vy +length_sum*w)
        w_rl = (1/self.r)*(vx + vy -length_sum*w)
        w_rr = (1/self.r)*(vx - vy +length_sum*w)

        # convert to numpy array and return
        return np.array([w_fl, w_fr, w_rl, w_rr])


    # Scale ALL the wheels by the same factor so that the fastest one respects
    # max_wheel_speed. Clipping each wheel on its own would change the ratios between
    # the wheels, and the robot would move in another direction than the one commanded.
    def saturate(self, wheel_speeds):
        wheel_speeds=np.asarray(wheel_speeds, dtype=float)
        peak=np.max(np.abs(wheel_speeds))
        if peak > self.max_wheel_speed:
            wheel_speeds=wheel_speeds * (self.max_wheel_speed / peak)
        return wheel_speeds


    # True when Part 1 is done: lx and ly are set and inverse_kinematics() returns 4 numbers
    def is_implemented(self):
        if self.lx is Ellipsis or self.ly is Ellipsis:
            return False
        out=self.inverse_kinematics(0.0, 0.0, 0.0)
        return out is not None and out is not Ellipsis and np.size(out) == 4


if __name__=="__main__":
    # self-test: the wheel speeds for a few body twists. Check them against the robot model
    # (handout), then drive with teleop_wheels.py: 'w' forward, 'a' strafe LEFT, 'q' turn CCW.
    kin=mecanum_kinematics()

    if not kin.is_implemented():
        print("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")
    else:
        for name, twist in [("forward", (0.3, 0, 0)), ("strafe left", (0, 0.3, 0)),
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")
<<<<<<< HEAD
            # this should be forward [6,6,6,6], strafe-left [−6,6,6,−6], CCW [−4,4,−4,4], Combined [4,4,0,8] rad/s
=======
            # this should be forward [6,6,6,6], strafe-left [−6,6,6,−6], CCW [−4,4,−4,4] rad/s, combined [4,4,0,8]
>>>>>>> e22f7cf (final commit)


        # check saturation. Max speed is 12 rad/sec, so any speed above
        # 12 x 0.05 (w x r) = 0.6 m/s should trigger saturation
        wheels=kin.inverse_kinematics(1,0,0)
        print(f"saturated speeds: {kin.saturate(wheels)}")
