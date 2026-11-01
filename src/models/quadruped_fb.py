import math

import numpy as np

import contact
import graphics
import spatial_vector as sv
from model import Model


class QuadrupedFB(Model):
    def __init__(self):
        # Physical properties
        l0 = 0.4  # length of first link
        l1 = 0.5  # length of second link
        rl = 0.025  # radius of link
        gc = 0.5  # ground clearance
        offset_x = 0.4
        offset_y = 0.2

        h_body = 0.1
        l_body = offset_x * 2
        w_body = offset_y * 2

        num_legs = 4
        dof = 6

        q = [
            0,
            0,
            0.5,
            0,
            0,
            0,
            math.pi / 4,# math.pi / 4,
            0,
            math.pi / 4, # math.pi / 4,
            0,
            -math.pi / 4, # -math.pi / 4,
            0,
            -math.pi / 4, #-math.pi / 4, 
            0,
        ]

        parent = [
            # 3 revolute joints and 3 prismatic joints
            None,
            0,
            1,
            2,
            3,
            4,
            # Quadruped leg joints (8)
            5,
            6,
            5,
            8,
            5,
            10,
            5,
            12,
        ]
        joint_types = ["Px", "Py", "Pz", "Rx", "Ry", "Rz"] + ["Ry", "Ry"] * num_legs
        joint_transforms = [
            sv.PluckerTransform.xlt(sv.vec3(0, 0, gc)),
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.xlt(sv.vec3(offset_x, offset_y, 0)),
            sv.PluckerTransform.xlt(sv.vec3(0, 0, l0)),
            sv.PluckerTransform.xlt(sv.vec3(offset_x, -offset_y, 0)),
            sv.PluckerTransform.xlt(sv.vec3(0, 0, l0)),
            sv.PluckerTransform.xlt(sv.vec3(-offset_x, offset_y, 0)),
            sv.PluckerTransform.xlt(sv.vec3(0, 0, l0)),
            sv.PluckerTransform.xlt(sv.vec3(-offset_x, -offset_y, 0)),
            sv.PluckerTransform.xlt(sv.vec3(0, 0, l0)),
        ]

        com = [np.array([0, 0, l0 / 2]), np.array([0, 0, l1 / 2])]

        inertia = [
            sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.cuboid(4, l_body, w_body, h_body, np.array([0, 0, 0])),
        ] + [
            sv.RigidBodyInertia.cylinder(1, rl, l0, com[0]),
            sv.RigidBodyInertia.cylinder(1, rl, l1, com[1]),
        ] * num_legs

        Model.__init__(self, q, parent, joint_types, joint_transforms, [], inertia)

        gc_points = contact.bbox_cuboid(l_body, w_body, h_body)
        gc_body = [5] * 8 

        # for i in range(6, 14, 2):
        #     gc_points += bbox.bbox_cylinder_z(rl, l0)
        #     gc_points += bbox.bbox_cylinder_z(rl, l1)

        #     gc_body += [i] * 8 + [i + 1] * 8

        # self.gc_point = np.array(gc_points)
        # self.gc_body = np.array(gc_body)

        self.colors = ["#8C887A", "#C9553E", "#96C26D", "#9568BD", "#385E8C"]

        self.gc_body = np.array(gc_body + [6, 7, 8, 9, 10, 11, 12, 13])
        self.gc_point = np.array(
            gc_points + [
                sv.vec3(0.0, 0.0, 0.4),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.4),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.4),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.4),
                sv.vec3(0.0, 0.0, 0.5),
            ]
        )

        self.appearance = {}

        self.appearance[dof - 1] = [
            graphics.DrawColor(self.colors[0]),
            graphics.DrawBox(sv.vec3(-l_body/2, -w_body/2, -h_body/2), sv.vec3(l_body/2, w_body/2, h_body/2)),
        ]

        for i in range(dof, dof + 8, 2):
            # Upper leg
            self.appearance[i] = [
                graphics.DrawColor(self.colors[(i - dof + 2) // 2]),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.05, 0.0),
                    p2=sv.vec3(0.0, -0.05, 0.0),
                    radius=0.05,
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0), p2=sv.vec3(0.0, 0.0, l0), radius=rl
                ),
            ]
            # Lower leg
            self.appearance[i + 1] = [
                graphics.DrawColor(self.colors[(i - dof + 2) // 2]),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.05, 0.0),
                    p2=sv.vec3(0.0, -0.05, 0.0),
                    radius=0.05,
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0), p2=sv.vec3(0.0, 0.0, l1), radius=rl
                ),
            ]

    def joint_forces(self):
        f_ext = {}

        return f_ext
