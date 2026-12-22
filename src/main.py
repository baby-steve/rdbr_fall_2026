# import argparse
# import sys

# import graphics
# import graphics_fury
# import model
# from session import PlaybackSession, RunSession, ViewSession

import argparse
import sys
import graphics_fury
import math

from model import get_model
from session import PlaybackSession, RunSession, ViewSession, ShutdownSession

class App:
    def __init__(self):
        parser = argparse.ArgumentParser()
        subparsers = parser.add_subparsers(dest="subparser_name")

        run_parser = subparsers.add_parser("run", help="simulate the given model")
        run_parser.add_argument("model", help="model to simulate")
        run_parser.add_argument("--record", help="file to record simulation data to")
        run_parser.add_argument("--timestep", help="set simulation timestep")
        run_parser.add_argument("--no-autostart", action="store_true")
        run_parser.add_argument("--duration", help="run simulation for given number of seconds")
        run_parser.add_argument("--headless", help="run simulation without rendering", action="store_true")

        playback_parser = subparsers.add_parser("playback", help="playback recorded simulation")
        playback_parser.add_argument("file", help="file to load playback from")

        view_parser = subparsers.add_parser("view", help="view a model")
        view_parser.add_argument("model", help="the model to view")

        args = parser.parse_args()

        match args.subparser_name:
            case "run":
                print("Run")

                model_name = args.model
                model = get_model(model_name)
                
                if args.timestep:
                    timestep = float(args.timestep)
                else:
                    timestep = 0.005

                if args.duration:
                    duration = float(args.duration)
                else:
                    duration = math.inf
                
                self.session = RunSession(model, args.record, timestep, duration)

                # Set render flag to false if the user requested that we run this as a
                # headless application.
                if args.headless:
                    self.session.render = False
                
            case "playback":
                print("Playback")

                file = args.file
                self.session = PlaybackSession(file)
            case "view":
                model_name = args.model
                model = get_model(model_name)
                self.session = ViewSession(model)
            case _:
                parser.print_help()
                sys.exit(0)

    def start(self):
        if self.session.render:
            graphics = graphics_fury.FuryGraphicsManager(self.session.model)
            graphics.data = self.session.data
            self.session.graphics = graphics
            # Graphics manager takes control until the program exits.
            graphics.start(self.session)
        else:
            self._start_loop()

    def _start_loop(self):
        quit = False
        try:
            while not quit:
                self.session.update()
        
        except (KeyboardInterrupt, ShutdownSession):
            # Gracefully shutdown if we get a keyboard interrupt.
            quit = True
            print("\nShutting down...")
            self.session.shutdown()
            print("Goodbye")


# Start the application.
if __name__ == "__main__":
    App().start()

# parser = argparse.ArgumentParser()
# subparsers = parser.add_subparsers(dest="subparser_name")

# run_parser = subparsers.add_parser("run", help="simulate the given model")
# run_parser.add_argument("model", help="model to simulate")
# run_parser.add_argument("--record", help="file to record simulation data to")
# run_parser.add_argument("--timestep", help="set simulation timestep")
# # TODO: remove this once we finishing porting the graphics code
# run_parser.add_argument("--fury", help="use fury for graphics", action="store_true")
# run_parser.add_argument("--no-autostart", action="store_true")

# playback_parser = subparsers.add_parser("playback", help="playback recorded simulation")
# playback_parser.add_argument("file", help="file to load playback from")

# view_parser = subparsers.add_parser("view", help="view a model")
# view_parser.add_argument("model", help="the model to view")

# args = parser.parse_args()

# if args.subparser_name == "run":
#     print("Run")
#     model_name = args.model
#     model = model.get_model(model_name)

#     if args.timestep:
#         timestep = float(args.timestep)
#     else:
#         timestep = 0.005

#     if args.fury:
#         graphics_manager = graphics_fury.FuryGraphicsManager(model)
#     else:
#         graphics_manager = graphics.GraphicsManager(model)

#     session = RunSession(model, args.record, timestep, graphics_manager)
# elif args.subparser_name == "playback":
#     print("Playback")
#     file = args.file
#     session = PlaybackSession(file)
# elif args.subparser_name == "view":
#     model_name = args.model
#     model = model.get_model(model_name)
#     session = ViewSession(model)
# else:
#     parser.print_help()
#     sys.exit(0)

# if args.subparser_name == "run" and args.fury:
#     # Blocks until the application is closed.
#     graphics_manager.data = session.data

#     if args.no_autostart:
#         session.state.running = False

#     session.graphics.start(session)
# elif args.subparser_name == "view":
#     session.graphics.start(session)
# else:
#     quit = False
#     try:
#         while not quit:
#             session.update()

#     except KeyboardInterrupt:
#         quit = True
#         print("\nShutting down...")
#         session.shutdown()
#         print("Goodbye")
