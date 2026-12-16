"""Reserved controller backends for later verification stages."""

from .controller import ControllerBackend
from .sitl import PX4SITLController as PX4SITLController


class PixhawkPILController(ControllerBackend):
    """Reserved; the serial transport would implement sitl.PacketTransport."""
    def reset(self):
        raise NotImplementedError("Pixhawk PIL is reserved for Stage 3")

    def step(self, inp):
        raise NotImplementedError("Pixhawk PIL is reserved for Stage 3")
