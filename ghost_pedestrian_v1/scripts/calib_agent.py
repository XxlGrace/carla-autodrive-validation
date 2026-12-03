"""Calibration agent: no cameras, keeps the ego moving, to measure walker Tp."""
import carla
from leaderboard.autoagents import autonomous_agent


def get_entry_point():
    return 'CalibAgent'


class CalibAgent(autonomous_agent.AutonomousAgent):
    def setup(self, path_to_conf_file):
        self.step = -1

    def sensors(self):
        return [{'type': 'sensor.speedometer', 'reading_frequency': 20,
                 'id': 'SPEED'}]

    def run_step(self, input_data, timestamp):
        self.step += 1
        c = carla.VehicleControl()
        c.throttle = 0.55
        return c

    def destroy(self):
        pass
