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

        # Dimensions of body
        h_body = 0.1
        l_body = offset_x * 2
        w_body = offset_y * 2

        num_legs = 4
        # DEV: Change this
        dof = 3  # 6

        q_hip = math.pi  # + (math.pi / 4)
        q_knee = 0. # -math.pi / 2

        # Assumes knee is at 90 degree angle initially.
        h0 = l0 + l1 # math.sqrt(l0**2 + l1**2) * math.cos(q_hip - math.pi)
        # h0 = l0 * math.cos(math.pi / 4)
        # h0 = -l0 * math.cos(math.pi)  # + math.pi / 8)
        # gc = h0  # I think this is correct
        # print(h0)

        # q_hip = math.pi + (math.pi / 4)
        q = [
            0,  # 1,
            0,  # -1,
            h0,  # 0.5,
            # 0,
            # 0, # DEV: change this
            # 0,
            # LF
            q_hip,  # math.pi / 4,
            q_knee,
            # RF
            q_hip,  # math.pi / 4,
            q_knee,
            # LB
            q_hip,  # -math.pi / 4,
            q_knee,
            # RB
            q_hip,  # -math.pi / 4,
            q_knee,
        ]

        # q_hip = math.pi + (math.pi / 4)
        # q = [
        #     0,  # 1,
        #     0,  # -1,
        #     h0,  # 0.5,
        #     0,
        #     # 0, # DEV: change this
        #     0,
        #     # LF
        #     math.pi, # - (math.pi / 8), # -q_hip + math.pi,  # -math.pi / 4,
        #     math.pi, # - (math.pi / 4), # q_hip - math.pi,
        #     math.pi, # + (math.pi / 4), # -q_hip,  # math.pi / 4,
        #     math.pi, # + (math.pi / 8), # q_hip,  # -math.pi / 4,
        # ]

        base = dof - 1  # 4

        parent = [
            # 3 revolute joints and 3 prismatic joints
            None,
            0,
            1,
            # 2,
            # 3,
            # 4, # DEV: change this
            # Quadruped leg joints (8)
            base, # 3
            base + 1,
            base,
            base + 3,
            base,
            base + 5,
            base,
            base + 7,
        ]

        joint_types = [
            "Px",  # 0
            # Dumbass formatting
            "Py",  # 1
            "Pz",  # 2
            # "Rx", # DEV: change this
            # "Ry",  # 3
            # "Rz",  # 4
        ] + ["Ry", "Ry"] * num_legs

        # c] + ["Ry"] * num_legs

        joint_transforms = [
            # TODO: Why does my Px joint control the vertical height of the robot???
            sv.PluckerTransform.xlt(sv.vec3(0, 0, 0)),
            sv.PluckerTransform.eye(),
            # sv.PluckerTransform.eye(),
            # sv.PluckerTransform.eye(), # DEV: change this
            # sv.PluckerTransform.eye(),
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
            # sv.RigidBodyInertia.default(),
            # sv.RigidBodyInertia.default(), # DEV: change this
            # sv.RigidBodyInertia.default(),
            sv.RigidBodyInertia.cuboid(9, l_body, w_body, h_body, np.array([0, 0, 0])),
        ] + [
            sv.RigidBodyInertia.cylinder(2.25, rl, l0, com[0]),
            sv.RigidBodyInertia.cylinder(1, rl, l1, com[1]),
        ] * num_legs

        Model.__init__(self, q, parent, joint_types, joint_transforms, [], inertia)

        gc_points = contact.bbox_cuboid(l_body, w_body, h_body)
        gc_body = [base] * 8

        # for i in range(6, 14, 2):
        #     gc_points += bbox.bbox_cylinder_z(rl, l0)
        #     gc_points += bbox.bbox_cylinder_z(rl, l1)

        #     gc_body += [i] * 8 + [i + 1] * 8

        # self.gc_point = np.array(gc_points)
        # self.gc_body = np.array(gc_body)

        self.colors = ["#8C887A", "#C9553E", "#96C26D", "#9568BD", "#385E8C"]

        self.gc_body = np.array(
            gc_body
            + [
                base + 1,
                base + 1,
                base + 2,
                base + 2,
                base + 3,
                base + 3,
                base + 4,
                base + 4,
                base + 5,
                base + 6,
                base + 7,
                base + 8,
            ]
        )
        self.gc_point = np.array(
            gc_points
            + [
                sv.vec3(-rl, 0.0, l0),
                sv.vec3(rl, 0.0, l0),
                sv.vec3(-rl, 0.0, l0),
                sv.vec3(rl, 0.0, l0),
                sv.vec3(-rl, 0.0, l0),
                sv.vec3(rl, 0.0, l0),
                sv.vec3(-rl, 0.0, l0),
                sv.vec3(rl, 0.0, l0),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.5),
                sv.vec3(0.0, 0.0, 0.5),
            ]
        )

        self.appearance = {}

        self.appearance[dof - 1] = [
            graphics.DrawColor(self.colors[0]),
            graphics.DrawBox(
                sv.vec3(-l_body / 2, -w_body / 2, -h_body / 2),
                sv.vec3(l_body / 2, w_body / 2, h_body / 2),
            ),
            graphics.DrawCylinder(
                sv.vec3(l_body / 2.0 - 0.1, 0.0, h_body / 2),
                sv.vec3(l_body / 2.0 - 0.1, 0.0, h_body * 2),
                radius=0.1,
            ),
            graphics.DrawColor(self.colors[1]),
        ]

        for p in gc_points:
            self.appearance[dof - 1].append(
                graphics.DrawCylinder(
                    sv.vec3(p[0], p[1], p[2] - 0.01),
                    sv.vec3(p[0], p[1], p[2] + 0.01),
                    radius=0.01,
                )
            )

        links_per_leg = 2 # 2
        links = 4 * links_per_leg
        for i in range(dof, dof + links, links_per_leg):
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
