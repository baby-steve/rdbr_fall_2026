from datetime import datetime

import numpy as np

from data import DataManager
from graphics import GraphicsManager
from model import get_model
from simulation import Simulation
# from graphics_fury import FuryGraphicsManager


class ShutdownSession(Exception):
    """Stop and exit the session."""


class Session:
    # Whether or not this session requires rendering and a corresponding graphics
    # manager instance.
    render = False

    def update(self):
        pass

    def shutdown(self):
        pass


class RunSession(Session):
    def __init__(self, model, record, timestep, duration):
        self.model = model
        self.sim = Simulation(model)

        # Timestep/render loop stuff:
        self.elapsed = 0
        self.dt = timestep # 0.005
        self.now = datetime.now().timestamp()
        self.acc = 0.0
        self.duration = duration

        self.sample = 0.0

        # self.graphics = graphics
        self.record = record
        self.data = DataManager(model)

        self.render = True

    def update(self):
        new_time = datetime.now().timestamp()
        frame_time = new_time - self.now

        if frame_time > 0.125:
            frame_time = 0.125

        self.now = new_time
        self.acc += frame_time


        # TODO: this kind of timestep shenanigans is probably overkill for our
        # use case:
        while self.acc >= self.dt:
            # Tick the simulaton.
            self.sim.step(self.dt)

            self.sample += self.dt

            if self.sample > 0.1:
                self.sample = 0.0
                # Record current timestamp.
                self.data.time.append(self.elapsed)

                # Record joint positions.
                for i, q in enumerate(self.model.q):
                    self.data.position[i].append(q)

                # Record joint velocities
                for i, qd in enumerate(self.model.qd[5:]):
                # for i, qd in enumerate(self.sim.controller.cpg.x):
                    self.data.velocity[i].append(qd)

                # Record joint torques
                for i, tau in enumerate(self.sim.tau):
                    self.data.torque[i].append(tau[0])

                sys_state = self.model.calculate_energy_momentum()
                ke = sys_state["KE"]
                pe = sys_state["PE"]
                tot = ke + pe
                self.data.energy[0].append(ke)
                self.data.energy[1].append(pe)
                self.data.energy[2].append(tot)

            self.acc -= self.dt
            self.elapsed += self.dt

        if self.elapsed >= self.duration:
            raise ShutdownSession()

    def shutdown(self):
        if self.record is None:
            return

        self.data.write_to_file(self.record)


class PlaybackSession(Session):
    render = True

    def __init__(self, file):
        # Read model and sim data from file.
        with open(file, "r") as f:
            content = f.read()
            lines = content.split("\n")

            model_name = lines[0]
            self.model = get_model(model_name)

            self.data = DataManager(self.model)
            self.data.init_from_file(content)

            # self.graphics = GraphicsManager(self.model)
            self.timestamp = 0
            self.time = 0

    def update(self):
        self.timestamp += 1

        if self.timestamp >= len(self.data.time):
            return

        q = [q[self.timestamp] for q in self.data.position]

        self.model.q = np.array(q)
        # TODO: update charts
        # self.graphics.update_render_model()
        # self.graphics.plotter.update()

        self.time += self.data.time[self.timestamp]


class ViewSession(Session):
    def __init__(self, model):
        self.model = model
        self.data = DataManager(model)
        # self.graphics = FuryGraphicsManager(model)
        # self.graphics.data = self.data
        self.render = True

