import numpy as np
import math
import inverse_kinematics as ik

class Controller:
    """
    Control motor torque.
    """

    ...


class CPG:
    def __init__(self, model):
        self.x = np.array(
            [
                -(math.pi / 4),  # FL
                (math.pi / 4),  # FR
                (math.pi / 4),  # BL
                -(math.pi / 4),  # BR
            ]
        )
        self.y = np.array([0.0, 0.0, 0.0, 0.0])
        self.dx = np.array([0.0, 0.0, 0.0, 0.0])
        self.dy = np.array([0.0, 0.0, 0.0, 0.0])
        
        self.w_swing = 2
        self.w_stance = 4 * self.w_swing

    def step(self, dt, i):
        # Convergence factors
        mu = 1
        alpha = 5  # 5
        beta = 50  # 50
        b = 10  # I don't know what this should be.
        
        # Coupling matrix for a trot
        k = np.array([[0, -1, -1, 1], [-1, 0, 1, -1], [-1, 1, 0, -1], [1, -1, -1, 0]])
        
        r = np.sqrt(self.x**2 + self.y**2)
        w_f_stance = self.w_stance / (np.exp(-b * self.y) + 1)
        w_f_swing = self.w_swing / (np.exp(b * self.y) + 1)
        w = w_f_stance + w_f_swing
        
        self.dx = alpha * (mu - r**2) * self.x - w * self.y
        self.dy = beta * (mu - r**2) * self.y + w * self.x + np.sum(k * self.y)
        
        self.x += dt * self.dx
        self.y += dt * self.dy

        # Using the same convention as the one used by paper this is derived
        # from, the control policy variable x represents the joint angle of
        # the most proximal joint in the sagittal plane (in layman's terms, that
        # would be the shoulder or the hip joint in the sagittal plane (if you
        # don't know what the sagittal plane is, go look it up)). The other joint
        # (the most distal joint in the sagittal plane or the elbow/knee joint) 
        # is defined such that it bends during swing and does not move during 
        # stance. The leg is in the stance phase when y < 0 and in the swing 
        # phase when it is greater than 0.
        q1 = np.pi - self.x
        q2 = self.x * (self.y > 0)
        
        return q1, q2 
        # return np.pi - np.array([0.4, 0.5, 0.6, 0.7]), np.array([0.1, 0.2, 0.3, 0.4])


BASE = 1  # DOF - 1
HIP_1 = BASE + 1
HIP_2 = BASE + 3
HIP_3 = BASE + 5
HIP_4 = BASE + 7

class SimpleController(Controller):
    """
    Command enough torque to keep the leg from collapsing.
    """

    def __init__(self, model):
        # # Assume link has a mass of 1 kg
        # w = 9.81  # N
        # r = 0.8 / 2
        # # T0*r - W0 = 0
        # self.target_tau = w / r

        # self.prev_tau = 0
        # self.error = 0
        # self.error_sum = 0
        # self.time = 0

        # # State variables and their derivatives.
        # self.x = np.array(
        #     [
        #         0., # (math.pi / 8),  # FL
        #         0., # (math.pi / 4),  # FR
        #         0., # (math.pi / 4),  # BL
        #         0., # (math.pi / 8),  # BR
        #     ]
        # )
        # self.y = np.array([0.0, 0.0, 0.0, 0.0])
        # self.dx = np.array([0.0, 0.0, 0.0, 0.0])
        # self.dy = np.array([0.0, 0.0, 0.0, 0.0])

        # self.w_swing = 2
        # self.w_stance = 2 * self.w_swing

        # self.e_i = 0

        self.Kp = 120
        self.Kd = 10

        self.cpg = CPG(model)

    def step(self, sim, bias_force, dt):
        # kp = 100
        # kd = 10
        # ki = 10
        # kff = 10
        # alpha = 0.5
        # self.time += dt

        # # if self.time < 1:
        # #     sim.tau = bias_force
        # #     return

        # # current_tau = bias_force[0]
        # # self.error = self.target_tau - current_tau
        # # e_sum_temp = self.error + self.error * dt
        # # self.error_sum = (alpha * e_sum_temp) + (1 - alpha) * self.error_sum

        # # u = kp * self.error + ki * self.error_sum + kff * self.target_tau

        # # tau = u
        # # self.prev_tau = current_tau

        # # x is the trajectory of our policy.
        # # TODO: Should x be affected by q?

        # # Convergence factors
        # mu = 1
        # alpha = 5  # 5
        # beta = 50  # 50
        # b = 100  # I don't know what this should be.

        # # Coupling matrix for a trot
        # k = np.array([[0, -1, -1, 1], [-1, 0, 1, -1], [-1, 1, 0, -1], [1, -1, -1, 0]])
        # # Coupling matrix for a walk
        # # k = np.array([[0, -1, 1, -1], [-1, 0, -1, 1], [-1, 1, 0, -1], [1, -1, -1, 0]])

        # # k_sum = 0
        # # for j in range(4):
        # #     for i in range(4):
        # #         k_sum += k[i][j] * self.y[j]

        # # assert(np.abs(k_sum - np.sum(k * self.y)) < 1e-10)

        # r = np.sqrt(self.x**2 + self.y**2)
        # w_f_stance = self.w_stance / (np.exp(-b * self.y) + 1)
        # w_f_swing = self.w_swing / (np.exp(b * self.y) + 1)
        # w = w_f_stance + w_f_swing

        # self.dx = alpha * (mu - r**2) * self.x - w * self.y
        # self.dy = beta * (mu - r**2) * self.y + w * self.x + np.sum(k * self.y)

        # self.x += dt * self.dx
        # self.y += dt * self.dy

        # Kp = 200
        # # Time constant with which the controller will attempt to approach the set point.
        # Td = 0.25
        # # How long the controller will tolerate the output being consistently above or below the set point
        # Ti = 1  # 5.5

        # K = Kp  # 7_200
        # D = Kp * Td  # 0.05 # .0001
        # Ki = Kp / Ti

        # Working values (ish):
        # K = 70
        # D = 1
        # k = 5000 (in contact)
        # d = 300 (in contact)

        # tau = K * (self.x - q) - D * (self.dx - qd)
        # sim.tau[0] = 0 # bias_force[0] # -3.39828368 # self.target_tau # + 500

        # if y > 0: stance
        # if y < 0: swing
        # Knees bend during swing (y < 0) and do not move during stance (y < 0)
        
        qhs, qks = self.cpg.step(dt, 0)

        for i, j in enumerate([3, 5, 7, 9]):
            qh_ref = sim.model.q[j]
            qk_ref = sim.model.q[j + 1]
            qh = qhs[i]
            qk = qks[i]
            
            qdh_ref = sim.model.qd[j]
            qdk_ref = sim.model.qd[j + 1]

            sim.tau[j] = self.Kp * (qh - qh_ref) + self.Kd * (0 - qdh_ref)
            sim.tau[j + 1] = self.Kp * (qk - qk_ref) + self.Kd * (0 - qdk_ref)

        # print(sim.tau[2:])

            # assert not np.isnan(sim.tau).any()

            # if self.y[i] < 0:
            #     sim.tau[j + 1] = -K * (x - sim.model.q[j + 1]) - D * (dx - sim.model.qd[j + 1])
            # else:
            #     sim.tau[j + 1] = 0

        tau_limit = 50
        sim.tau = np.clip(sim.tau, -tau_limit, tau_limit)


class SimpleCPGController(Controller):
    def __init__(self, model):
        self.n = 1
        self.r = np.zeros((self.n,))
        self.rd = np.zeros((self.n,))
        self.rdd = np.zeros((self.n,))
        self.t = np.zeros((self.n,))
        self.td = np.zeros((self.n,))

    def step(self, sim, bias_force, dt):
        # Convergence factor
        a = 150

        # Maximum step length
        d_step = 0.2

        # Robot height
        h = 0.7

        # Max ground clearance during swing
        g_c = 0.4

        # Max ground penetration during stance
        g_p = 0.001

        # Values in the range [1, 2]
        # mu = np.array([1.0, 1.0, 1.0, 1.0])
        mu = 1.0

        # Values in the range [0, 4.5]
        # omega = np.array(
        #     [
        #         2.0,
        #         2.0,
        #         2.0,
        #         2.0,
        #     ]
        # )
        omega = 2.0

        # Values in the range [-1.5, 1.5]
        psi = np.array([0.0, 0.0, 0.0, 0.0])

        # Coupling matrix for a trot
        k = np.array([[0, -1, -1, 1], [-1, 0, 1, -1], [-1, 1, 0, -1], [1, -1, -1, 0]])

        # Phase bias
        phi = np.array([[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]])

        self.rdd = a * ((a / 4) * (mu - self.r) - self.rd)
        self.td = omega

        # TODO: Probably a more concise way to code this.
        # for i in range(self.n):
        #     self.td[i] += omega[i]
        #     # for j in range(self.n):
        #     #     self.td[i] += (
        #     #         self.r[j] * k[i, j] * np.sin(self.t[i] - self.t[j] - phi[i, j])
        #     #     )

        self.rd += dt * self.rdd
        self.r += dt * self.rd
        self.t += dt * self.td

        x_foot = -d_step * (self.r - 1) * np.cos(self.t)

        z_foot = np.select(
            np.sin(self.t) > 0, -h + g_c * np.sin(self.t), -h + g_p * np.sin(self.t)
        )

        Kp = 100

        # sim.tau = bias_force

        base = 2
        for i, j in enumerate([base]): # , base + 2, base + 4, base + 6]):
            q1 = sim.model.q[j]
            q2 = sim.model.q[j + 1]
            
            # qd1 = sim.model.qd[j]
            # qd2 = sim.model.qd[j + 1]

            # Foot positions, in Cartesian coordinates.
            x = x_foot[i] + 0.1
            z = z_foot[i] + 0.1
            y = 0 # TODO: this might need to be our actual y value.

            assert(not np.isnan(x))
            assert(not np.isnan(y))
            assert(not np.isnan(z))

            # Relative joint angles
            q1_t, q2_t = ik.ik_double_pendulum(x, y, z, 0.4, 0.5)

            # print(q1_t - (q1 - np.pi), q2_t - (q2 - np.pi))

            sim.tau[j] = Kp * (q1_t - (q1 - np.pi))
            sim.tau[j + 1] = Kp * (q2_t - q2)

            # print(sim.tau[j], sim.tau[j + 1])

            if np.isnan(sim.tau).any():
                print(q1_t, q2_t)
                print(x, z)
                print(sim.tau)
                exit(0)
        
        tau_limit = 10
        sim.tau = np.clip(sim.tau, -tau_limit, tau_limit)
