import math

import numpy as np

import graphics
import spatial_vector as sv
from model import Model


class InvertedPendulum(Model):
    def __init__(self):
        # Physical properties
        wb = 1.0  # length of base rod
        hb = 0.3  # Height of slider above ground plane.
        l0 = 0.07  # length of first link
        l1 = 0.4  # length of second link (about 16 inches)
        r0 = 0.025  # radius of first link (about 1 inch)
        r1 = 0.025  # radius of second link

        # Calculate mass of each link by selecting some uniform density
        # and multplying that by the volume of each joint.
        rho = 2700  # density (roughly the same density as aluminum)
        m0 = math.pi * (r0**2) * l0 * rho
        m1 = math.pi * (r0**2) * l1 * rho

        q = [0.0, 0.01]
        parent = [None, 0]
        joint_types = ["Px", "Ry"]

        joint_transforms = [
            sv.PluckerTransform.xlt(sv.vec3(0.0, 0.0, hb)),
            sv.PluckerTransform.xlt(sv.vec3(0.0, 0.0, 0.0)),
        ]

        inertia = [
            sv.RigidBodyInertia.cylinder(m0, r0, l0, np.array([0, 0, l0 / 2])),
            sv.RigidBodyInertia.cylinder(m1, r1, l1, np.array([0, 0, l1 / 2])),
        ]

        Model.__init__(self, q, parent, joint_types, joint_transforms, [], inertia)

        self.colors = ["orange", "green", "purple"]

        self.gc_body = np.array([1, 1])
        # Locations of contact points expressed in local coordinates.
        self.gc_point = np.array([sv.vec3(0.0, 0.0, 0.0), sv.vec3(0.0, 0.0, l1)])

        self.appearance = {
            "base": [
                graphics.DrawCylinder(
                    p1=sv.vec3(-wb / 2, 0.0, hb),
                    p2=sv.vec3(wb / 2, 0.0, hb),
                    radius=0.01,
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(-wb / 2, 0, 0), p2=sv.vec3(-wb / 2, 0.0, hb), radius=0.05
                ),
                graphics.DrawCylinder(
                    p1=sv.vec3(wb / 2, 0, 0), p2=sv.vec3(wb / 2, 0.0, hb), radius=0.05
                ),
            ],
            0: [
                graphics.DrawCylinder(
                    p1=sv.vec3(-l0 / 2, 0.0, 0.0),
                    p2=sv.vec3(l0 / 2, 0.0, 0.0),
                    radius=r0,
                )
            ],
            1: [
                graphics.DrawCylinder(
                    p1=sv.vec3(0.0, 0.0, 0.0),
                    p2=sv.vec3(0.0, 0.0, l1),
                    radius=r1,
                )
            ],
        }
