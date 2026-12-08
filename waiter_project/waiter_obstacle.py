

import rclpy
import numpy as np
import tf2_ros

from math import pi, sin, cos, acos, atan2, sqrt, fmod, exp

from asyncio import Future
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

# Grab the Utilities
from utils.TransformHelpers import *
from utils.TrajectoryUtils import *

# Grab the general fkin from HW5 P6.
from waiter_project.KinematicChain import KinematicChain


#
#   Trajectory Generator Node Class
#
#   This inherits all the standard ROS node stuff, but adds an
#   update() method to be called regularly by an internal timer and a
#   shutdown method to stop the timer.
#
#   Arguments are the node name and a future object (to force a shutdown).
#
class TrajectoryNode(Node):
    # Initialization.
    def __init__(self, name, future):
        # Initialize the node and store the future object (to end).
        super().__init__(name)
        self.future = future

        ##############################################################
        # INITIALIZE YOUR TRAJECTORY DATA!

        self.basenames = ['base_x', 'base_y', 'base_yaw']

        self.leftnames = ['left/j1', 'left/j2', 'left/j3', 'left/j4', 'left/j5', 'left/j6', 'left/j7']
        self.rightnames = ['right/j1', 'right/j2', 'right/j3', 'right/j4', 'right/j5', 'right/j6', 'right/j7']

        self.necknames = ['frame_to_neck_pan', 'neck_pan_to_neck_tilt']

        self.jointnames = self.basenames + self.leftnames + self.rightnames

        self.chainL = KinematicChain(self, 'world', 'tray', self.basenames + self.leftnames)
        self.chainR = KinematicChain(self, 'world', 'right/force_torque', self.basenames + self.rightnames)

        ptray = pxyz(0.90, 0.0125, 0.95)
        Rtray = Reye()

        phandle = ptray + Rtray @ pxyz(0.0, -0.20, 0.0)
        Rhandle = Rtray @ Rotx(-pi/2)

        qbase = np.array([0.0, 0.0, 0.0])
        qleftguess = np.array([pi/2, -pi/4, 0.0, 3*pi/4, -pi, 0.0, 0.0])
        qrightguess = np.array([3*pi/2, -pi/4, 0.0, 3*pi/4, -pi, 0.0, 0.0])

        qleft = self.newton_raphson(self.chainL, ptray, Rtray, qbase, qleftguess)
        qright = self.newton_raphson(self.chainR, phandle, Rhandle, qbase, qrightguess)

        self.q0 = np.concatenate((qbase, qleft, qright))

        qL0 = self.qL(self.q0)
        (self.p0, self.R0, JvL, JwL) = self.chainL.fkin(qL0)
        qR0 = self.qR(self.q0)
        (pR, RR, JvR, JwR) = self.chainR.fkin(qR0)
        gap = np.linalg.norm(phandle - pR)

        self.qc = self.q0.copy()
        
        self.lambd = 20

   
        self.phandle_in_tray = pxyz(0.0, -0.20, 0.0)
        self.Rhandle_in_tray = Rotx(-pi/2)

        self.gamma2 = 0.1
        self.Winv = np.diag([1.0/5.0] * 3 + [1.0] * 14)
        self.lambd_second = 2

        self.g = 9.81
        self.maxa = 1.5
        self.maxv = 0.4

        self.targets = [pxyz(3.80, 0.0125, 0.95)]
        self.orients = [None]

        self.pobs = np.array([2.20, -0.05])
        self.robs = 0.20
        self.rbase = 0.35
        self.dinf = 1.5
        self.c_obs = 6.0
        self.dmin = 100.0

        self.hold = 1.0


        self.k = -1





        ##############################################################
        # Setup the logistics of the node:
        # Add publishers to send the joint and task commands.  Also
        # add a TF broadcaster, so the desired pose appears in RVIZ.
        self.pubjoint = self.create_publisher(JointState, '/joint_states', 10)
        self.pubpose = self.create_publisher(PoseStamped, '/pose', 10)
        self.pubtwist = self.create_publisher(TwistStamped, '/twist', 10)
        self.tfbroad = tf2_ros.TransformBroadcaster(self)

        # Wait for a connection to happen.  This isn't necessary, but
        # means we don't start until the rest of the system is ready.
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while(not self.count_subscribers('/joint_states')):
            pass

        # Set up the timer to update at 100Hz, with (t=0) occuring in
        # the first update cycle (dt) from now.
        self.dt = 0.01  # 100Hz.
        self.t = -self.dt  # Seconds since start
        self.now = self.get_clock().now()  # ROS time since 1970
        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info("Running with dt of %f seconds (%fHz)" %
                               (self.dt, 1/self.dt))

    def qL(self, q):
        qbase = q[0:3]
        qleft = q[3:10]
        return np.concatenate((qbase, qleft))

    def qR(self, q):
        qbase = q[0:3]
        qright = q[10:17]
        return np.concatenate((qbase, qright))

    def newton_raphson(self, chain, pgoal, Rgoal, qbase, qarm):
        for i in range(100):
            q = np.concatenate((qbase, qarm))
            (p, R, Jv, Jw) = chain.fkin(q)

            error = np.concatenate((ep(pgoal, p), eR(Rgoal, R)))
            if np.linalg.norm(error) < 1e-12:
                break

            J = np.vstack((Jv, Jw))
            Jarm = J[:, 3:10]

            Jinv = Jarm.T @ np.linalg.inv(Jarm @ Jarm.T)

            qarm = qarm + Jinv @ error

        return qarm

    def goto5acceleration(self, t, T, p0, pf):
        tau = t / T
        p = p0 + (pf - p0) * (10* tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5)
        v = (pf - p0) / T * (30 * tau** 2 - 60 * tau ** 3 + 30 * tau **4)
        a = (pf - p0) / T ** 2 * (60 * tau - 180* tau **2 + 120 * tau** 3)
        return (p, v, a)


    def new_segment(self):
        self.k = self.k + 1
        (pL, RL, JvL, JwL) = self.chainL.fkin(self.qL(self.qc))

        self.pstart = pL
        self.pgoal = self.targets[self.k]

        self.Rstart = RL
        self.Rgoal = self.orients[self.k]

        self.tstart = self.t

        d = np.linalg.norm(self.pgoal - self.pstart)

        if self.Rgoal is None: 
            self.Tseg = 14
        else:
            self.Tseg = 12



    def path(self, t):
        tau = t - self.tstart
        if tau < self.Tseg:
            (s, sdot, sddot) = self.goto5acceleration(tau, self.Tseg, 0.0, 1.0)
        else:
            (s, sdot, sddot) = (1.0, 0.0, 0.0)

        pd = self.pstart + (self.pgoal - self.pstart) * s
        vd = (self.pgoal - self.pstart) * sdot
        ad = (self.pgoal - self.pstart) * sddot
        return (pd, vd, ad, s, sdot)

    def normal(self, ad):
        n = ad + self.g * nz()
        n = n / np.linalg.norm(n)
        return n

    # Shutdown
    def shutdown(self):
        # Destroy the timer, then shut down the node.
        self.timer.destroy()
        self.destroy_node()


    # Update - send a new joint command every time step.
    def update(self):
        # Increment time.  We do so explicitly to avoid system jitter.
        self.t = self.t + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        ##############################################################
        # COMPUTE THE TRAJECTORY AT THIS TIME INSTANCE.

        if self.k < 0 or self.t > self.tstart + self.Tseg + self.hold:
            if self.k == len(self.targets) - 1:
                self.future.set_result("Trajectory complete")
                return
            self.new_segment()

        # the desired p, v, a, at this update step
        (pd, vd, ad, s, sdot) = self.path(self.t)
        (pd_next, vd_next, ad_next, s_next, sdot_next) = self.path(self.t + self.dt)

        # current joint angles
        last_qc = self.qc

        # getting pose from joint angles
        (pL, RL, JvL, JwL) = self.chainL.fkin(self.qL(last_qc))
        (pR, RR, JvR, JwR) = self.chainR.fkin(self.qR(last_qc))

        JL = np.zeros((6, 17))
        JL[0:3, 0:3] = JvL[:, 0:3]
        JL[0:3, 3:10] = JvL[:, 3:10]
        JL[3:6, 0:3] = JwL[:, 0:3]
        JL[3:6, 3:10] = JwL[:, 3:10]
        JR = np.zeros((6, 17))
        JR[0:3, 0:3] = JvR[:, 0:3]
        JR[0:3, 10:17] = JvR[:, 3:10]
        JR[3:6, 0:3] = JwR[:, 0:3]
        JR[3:6, 10:17] = JwR[:, 3:10]

        #setting handle on tray according to tray 
        r = RL @ self.phandle_in_tray
        pH = pL + r
        RH = RL @ self.Rhandle_in_tray

        JH = np.zeros((6, 17))
        JH[0:3, :] = JL[0:3, :] - crossmat(r) @ JL[3:6, :]
        JH[3:6, :] = JL[3:6, :]

        #making the tray tilt with accel
        if self.Rgoal is None:

            # desired tilt now
            nd = self.normal(ad)

            #desired next 
            nd_next = self.normal(ad_next)

            # how fast to tilt 
            wd = cross(nd, nd_next) / self.dt

            # what the actual tilt is 
            n = RL[:, 2]
            etilt = cross(n, nd)
            Rd = RL

            J = np.zeros((11, 17))
            J[0:3, :] = JL[0:3, :]
            J[3:5, :] = JL[3:5, :]
            J[5:11, :] = JR - JH

            # follow path and fix errors 
            xdot = np.zeros(11)
            xdot[0:3] = vd + self.lambd * (pd - pL)
            xdot[3:5] = wd[0:2] + self.lambd * etilt[0:2]

            xdot[5:8] = self.lambd * (pH - pR)
            xdot[8:11] = self.lambd * eR(RH, RR)
        else:
            Rd = Rinter(self.Rstart, self.Rgoal, s)
            wd = winter(self.Rstart, self.Rgoal, sdot)

            J = np.zeros((12, 17))
            J[0:6, :] = JL
            J[6:12, :] = JR - JH

            xdot = np.zeros(12)
            xdot[0:3] = vd + self.lambd * (pd - pL)
            xdot[3:6] = wd + self.lambd * eR(Rd, RL)
            xdot[6:9] = self.lambd * (pH - pR)
            xdot[9:12] = self.lambd * eR(RH, RR)

        rows = J.shape[0]
        J1 = J[rows-6:rows, :]
        x1 = xdot[rows-6:rows]

        J2 = J[0:rows-6, :]
        x2 = xdot[0:rows-6]

        J1inv = self.Winv @ J1.T @ np.linalg.pinv(J1 @ self.Winv @ J1.T)
        N1 = np.eye(17) - J1inv @ J1
        qdot1 = J1inv @ x1

        J2b = J2 @ N1
        J2binv = self.Winv @ J2b.T @ np.linalg.pinv(J2b @ self.Winv @ J2b.T + self.gamma2 ** 2 * np.eye(rows - 6))
        qdot2 = J2binv @ (x2 - J2 @ qdot1)
        N2 = N1 - J2binv @ J2b

        qdot_secondary = self.lambd_second * (self.q0 - last_qc)
        qdot_secondary[0:3] = 0.0

        pbase = last_qc[0:2]
        d = np.linalg.norm(pbase - self.pobs)
        if d < self.dinf:
            away = (pbase - self.pobs) / d
            qdot_secondary[0:2] = self.c_obs * (1/d - 1/self.dinf) * away

        qcdot = qdot1 + qdot2 + N2 @ qdot_secondary

        qc = last_qc + qcdot * self.dt
        self.qc = qc

        (pL, RL, JvL, JwL) = self.chainL.fkin(self.qL(qc))
        (pR, RR, JvR, JwR) = self.chainR.fkin(self.qR(qc))
        self.ep = pd - pL
        dobs = np.linalg.norm(qc[0:2] - self.pobs)
        self.dmin = min(self.dmin, dobs)



        ##############################################################
        # Finish by publishing the data (joint and task commands).
        #  qc and qcdot = Joint Commands  as  /joint_states  to view/plot
        #  pd and Rd    = Task pos/orient as  /pose & TF     to view/plot
        #  vd and wd    = Task velocities as  /twist         to      plot
        header=Header(stamp=self.now.to_msg(), frame_id='world')
        self.pubjoint.publish(JointState(
            header=header,
            name=self.jointnames + self.necknames,
            position=qc.tolist() + [0.0, 0.0],
            velocity=qcdot.tolist() + [0.0, 0.0]))
        self.pubpose.publish(PoseStamped(
            header=header,
            pose=Pose_from_Rp(Rd,pd)))
        self.pubtwist.publish(TwistStamped(
            header=header,
            twist=Twist_from_vw(vd,wd)))
        self.tfbroad.sendTransform(TransformStamped(
            header=header,
            child_frame_id='desired',
            transform=Transform_from_Rp(Rd,pd)))


#
#  Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Create a future object to signal when the trajectory ends.
    future = Future()

    # Initialize the trajectory generator node.
    trajectory = TrajectoryNode('trajectory', future)

    # Spin, meaning keep running (taking care of the timer callbacks
    # and message passing), until interrupted or the trajectory is
    # complete (as signaled by the future object).
    rclpy.spin_until_future_complete(trajectory, future)

    # Report the reason for shutting down.
    if future.done():
        trajectory.get_logger().info("Stopping: " + future.result())
    else:
        trajectory.get_logger().info("Stopping: Interrupted")

    # Shutdown the node and ROS.
    trajectory.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
