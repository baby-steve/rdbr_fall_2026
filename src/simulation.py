import numpy as np

import contact
import spatial_vector as sv
from model import Model
from controller import SimpleController


class Simulation:
    def __init__(self, model: Model):
        self.model = model
        self.tau = np.zeros((self.model.nb, 1))
        self.controller = SimpleController(model)
        self.u = np.zeros((len(self.model.gc_point), 2))
        self.fcone = np.empty((0, 0))

        self.max_commanded_tau = 0
        self.min_commanded_tau = 0

    def step(self, dt):
        """
        Step the simulation, updating the model.

        Parameters
        ==========
        dt : float
            Change in time.
        """
        # TODO: forces from controller (pass in as parameter)
        # self.controller.step(self, None, dt)

        # Get external forces. These are in joint space
        f_ext = self.model.joint_forces()

        p, pd = self.model.calculate_pos_vel()

        fns, ud, fcone = contact.ground_contact(p, pd, self.u)

        for fn, i, pt in zip(fns, self.model.gc_body, p):
            if type(fn) is float:
                fn = np.array([0., 0., fn])

            if np.isnan(fn).any():
                print(fns)

            # assert(not np.isnan(fn).any())

            f = sv.ForceVector.from_linear(fn, pt)
            # print(f.f)
            if np.isnan(f.f).any():
                print(i, f)
                print(self.model.q)

            # assert(not np.isnan(f.f).any())
            # assert(not np.isnan(f.n).any())
            if i in f_ext: # TODO: is there a better way to do this?
                f_ext[i] += f
            else:
                f_ext[i] = f

        self.u += 0.001 * ud
        self.fcone = fcone

        # Calculate joint space inertia matrix and the joint space
        # bias force.
        H, C = self.model.compute_H_and_C(f_ext)
        # assert(not np.isnan(H).any())
        # assert(not np.isnan(C).any())

        self.controller.step(self, C, dt)
        # assert(not np.isnan(self.tau).any())

        self.min_commanded_tau = min(self.min_commanded_tau, np.min(self.tau))
        self.max_commanded_tau = max(self.max_commanded_tau, np.max(self.tau))

        # Solve the EOM for acceleration.
        qdd = np.linalg.inv(H) @ (self.tau - C)
        # assert(not np.isnan(qdd).any())

        # Integrate acceleration to get velocity.
        # TODO: better integration algorithm.
        self.model.qd += dt * qdd.reshape((len(self.model.q),))
        # assert(not np.isnan(self.model.qd).any())

        # Integrate velocity to get position.
        # TODO: better integration algorithm.
        self.model.q += dt * self.model.qd
        # assert(not np.isnan(self.model.q).any())


        # HACK: use our torque chart to display impact forces
        # self.tau[i] = fn
        self.model.pos = p


def integrate(f, t1, t2):
    # Left-endpoint integration.
    # TODO(Luke): we can probably do better.
    return (t2 - t1) * f

class Controller:
    def step(self):
        pass
