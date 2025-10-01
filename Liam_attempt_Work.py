##  @file
#   @brief Rough version of UR3 Robot on a linear rail defined by standard static DH parameters with 3D model
#   @author Adam Scicluna
#   @date August 23, 2025

import swift
import roboticstoolbox as rtb
import spatialmath.base as spb
from spatialmath import SE3
from ir_support.robots.DHRobot3D import DHRobot3D
import time
import os

# Useful variables
from math import pi

# -----------------------------------------------------------------------------------#
class LinearUR3(DHRobot3D):
    def __init__(self):
        """
        UR3 Robot on a Linear Rail.
        See the use of `UR3` and base class `DHRobot3D`

        """
        # DH links
        links = self._create_DH()

        # Names of the robot link files in the directory
        link3D_names = dict(link0 = 'base_rail', color0 = (0.2,0.2,0.2,1),      # color option only takes effect for stl file
                            link1 = 'slider_rail', color1 = (0.1,0.1,0.1,1),
                            link2 = 'shoulder_ur3',
                            link3 = 'upperarm_ur3',
                            link4 = 'forearm_ur3',
                            link5 = 'wrist1_ur3',
                            link6 = 'wrist2_ur3',
                            link7 = 'wrist3_ur3')

        # A joint config and the 3D object transforms to match that config
        qtest = [0,0,-pi/2,0,0,0,0]
        qtest_transforms = [spb.transl(0,0,0),
                            spb.trotx(-pi/2),
                            spb.transl(0,0.146,0) @ spb.rpy2tr(0,pi,pi, order='xyz'),
                            spb.transl(0,0.146,-0.13) @ spb.rpy2tr(0,0,-pi/2, order='xyz'),
                            spb.transl(0,0.39,-0.0378) @ spb.rpy2tr(0,0,-pi/2, order='xyz'),
                            spb.transl(0,0.603,-0.0378) @ spb.rpy2tr(0,pi/2,-pi/2, order='xyz'),
                            spb.transl(0,0.603,-0.1225) @ spb.rpy2tr(0,pi/2,-pi/2, order='xyz'),
                            spb.transl(0.08535,0.603,-0.1225) @ spb.rpy2tr(0,pi/2,-pi/2, order='xyz')]

        current_path = os.path.abspath(os.path.dirname(__file__))
        mesh_path = os.path.join(current_path, 'meshes', 'UR3elinearMesh')
        super().__init__(links, link3D_names, name = 'LinearUR3', link3d_dir = mesh_path, qtest = qtest, qtest_transforms = qtest_transforms)
        self.base = self.base * SE3.Rx(pi/2) * SE3.Ry(pi/2)
        self.q = qtest

    # -----------------------------------------------------------------------------------#
    def _create_DH(self):
        """
        Create robot's standard DH model
        Using official UR3e parameters from Universal Robots documentation
        """
        # Linear rail (prismatic joint)
        links = [rtb.PrismaticDH(
            theta=pi,        # Fixed rotation
            a=0,             # No offset along X
            alpha=pi/2,      # 90° twist to robot base
            qlim=[-0.8, 0]   # Rail travel limits
        )]
        
        # Official UR3e DH parameters (from Universal Robots)
        # Source: UR3e technical specifications
        a = [
            0,         # Joint 1: Base
            -0.24355,  # Joint 2: Shoulder (24.355cm upper arm)
            -0.2132,   # Joint 3: Elbow (21.32cm forearm)
            0,         # Joint 4: Wrist 1
            0,         # Joint 5: Wrist 2
            0          # Joint 6: Wrist 3
        ]
        
        d = [
            0.15185,   # Joint 1: Height from base (15.185cm)
            0,         # Joint 2: No offset
            0,         # Joint 3: No offset
            0.13105,   # Joint 4: Wrist offset (13.105cm)
            0.08535,   # Joint 5: Wrist offset (8.535cm)
            0.0921     # Joint 6: Tool flange (9.21cm)
        ]
        
        alpha = [
            pi/2,      # Joint 1: 90° twist
            0,         # Joint 2: Parallel
            0,         # Joint 3: Parallel
            pi/2,      # Joint 4: 90° twist
            -pi/2,     # Joint 5: -90° twist
            0          # Joint 6: Parallel
        ]
        
        offset = [0, 0, 0, 0, 0, 0]  # No theta offsets
        qlim = [[-2*pi, 2*pi] for _ in range(6)]  # ±360° for all joints
        
        # Create revolute joints
        for i in range(6):
            link = rtb.RevoluteDH(
                d=d[i],
                a=a[i],
                alpha=alpha[i],
                offset=offset[i],
                qlim=qlim[i]
            )
            links.append(link)
        
        return links

  

# ---------------------------------------------------------------------------------------#
if __name__ == "__main__":
    r = LinearUR3()
    input("Press enter to test movement of LinearUR3")
    r.test()

