import math

import numpy as np

import graphics
import spatial_vector as sv
from model import Model


class DoublePendulumFB(Model):
    def __init__(self):
        # Physical properties
        l0 = 0.4  # length of first link (about 16 inches)
        l1 = 0.5  # length of second link (about 20 inches)
        rl = 0.025  # radius of link (about 1 inch)
        h0 = 0.7  # Initial height of first joint

        # Calculate mass of each link by selecting some uniform density
        # and multplying that by the volume of each joint.
        rho = 2700  # density (roughly the same density as aluminum)
        m0 = math.pi * (rl**2) * l0 * rho
        m1 = math.pi * (rl**2) * l1 * rho

        q_hip = 3 * math.pi / 4
        q_knee = math.pi / 2

        # h0 = math.sqrt(l0**2 + l1**2) * math.cos(math.pi - q_hip)

        q = [h0, math.pi / 3, q_hip, q_knee]
        parent = [None, 0, 1, 2]
        joint_types = ["Pz", "Rz", "Ry", "Ry"]

        joint_transforms = [
            sv.PluckerTransform.eye(),
            sv.PluckerTransform.eye(),
            # sv.PluckerTransform.xlt(sv.vec3(0.0, 0.0, 0.0)),
            sv.PluckerTransform.xlt(sv.vec3(0.0, 1.0, 0.0)),
            sv.PluckerTransform.xlt(sv.vec3(0.0, 0.0, l0)),
            # sv.PluckerTransform.xlt(sv.vec3(0., 0., l0)),
        ]

        # Mass of each leg, in kgs
        m = [m0, m1]

        # body_transforms = [
        #     sv.PluckerTransform.xlt(sv.vec3(0., 0., l0 / 2)),
        #     sv.PluckerTransform.xlt(sv.vec3(0., 0., l1 / 2)),
        #     # sv.PluckerTransform.xlt(sv.vec3(0., 0., l1 / 2)),
        # ]

        # TODO: I have no idea if this is correct.
        com = [
            np.array([0, 0, l0 / 2]),
            np.array([0, 0, l1 / 2]),
            # np.array([0, 0, l1 / 2]),
        ]

        inertia = [
            sv.RigidBodyInertia.cylinder(0, 0.0, 0.0, sv.ZERO),  # Massless link
            sv.RigidBodyInertia.cylinder(0, 0.0, 0.0, sv.ZERO),  # Massless link
            # sv.RigidBodyInertia.cylinder(0, 0.0, 0.0, sv.ZERO),  # Massless link
            sv.RigidBodyInertia.cylinder(m[0], rl, l0, com[0]),
            sv.RigidBodyInertia.cylinder(m[1], rl, l1, com[1]),
            # sv.RigidBodyInertia.cylinder(m[0], rl, l1, com[1]),
        ]

        Model.__init__(self, q, parent, joint_types, joint_transforms, [], inertia)

        self.links = [l0, l1, l1]
        self.colors = ["#8C887A", "#C9553E", "#96C26D", "#9568BD", "#385E8C"]
        self.rl = rl

        self.gc_body = np.array([1, 2, 2, 3, 3])
        # Locations of contact points expressed in local coordinates.
        self.gc_point = np.array(
            [
                sv.vec3(0.0, 0.0, 0),
                sv.vec3(0.0, 0.0, 0),
                sv.vec3(0.0, 0.0, l0),
                sv.vec3(0.0, 0.0, 0),
                sv.vec3(0.0, 0.0, l1),
            ]
        )

        self.appearance = {
            "base": [
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0),
                    p2=sv.vec3(0.0, 0.0, 2 * h0),
                    radius=0.01
                )
            ],
            # 0: [
            #     graphics.DrawCylinder(
            #         p1=sv.vec3(0.0, -0.2, 0.0),
            #         p2=sv.vec3(0.0, 0.2, 0.0),
            #         radius=0.01
            #     )
            # ],
            1: [
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0),
                    p2=sv.vec3(0.0, 1.0, 0.0),
                    radius=0.01
                )
            ],
            2: [
                graphics.DrawColor("#385E8C"),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.05, 0.0),
                    p2=sv.vec3(0.0, -0.05, 0.0),
                    radius=0.05,
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0), p2=sv.vec3(0.0, 0.0, l0), radius=rl
                ),
            ],
            3: [
                graphics.DrawColor("#96C26D"),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.05, 0.0),
                    p2=sv.vec3(0.0, -0.05, 0.0),
                    radius=0.05,
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0), p2=sv.vec3(0.0, 0.0, l1), radius=rl
                ),
            ],
        }

    def joint_forces(self):
        return {}
