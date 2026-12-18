"""Common base for the simulated sensors and actuators."""

from rclpy.node import Node

from fake_lolo.simulator import LoloSimulator


class Component:
    """A sensor or actuator of the fake lolo.

    Keeps the ROS node, the simulator and the tick rate. Subclasses create
    their own publishers, subscribers and parameters, and do their work in
    tick(), which runs at <name>.rate Hz (no timer if the rate is 0).
    """

    def __init__(self, node: Node, sim: LoloSimulator, name: str, rate: float):
        self.node = node
        self.sim = sim
        self.name = name
        self.robot_name = node.get_parameter('robot_name').value
        self.rate = self.declare('rate', rate)
        if self.rate > 0.0:
            self.node.create_timer(1.0 / self.rate, self.tick)

    def declare(self, key: str, default):
        """Declare the parameter <name>.<key> and return its value."""
        return self.node.declare_parameter(f'{self.name}.{key}', default).value

    def frame(self, frame: str) -> str:
        """Frame id prefixed with the robot name, e.g. odom -> lolo/odom."""
        return f'{self.robot_name}/{frame}'

    @property
    def logger(self):
        return self.node.get_logger()

    def now(self):
        """Current ROS time as a message stamp."""
        return self.node.get_clock().now().to_msg()

    def tick(self) -> None:
        """Called at the component's rate."""

    def close(self) -> None:
        """Release sockets and other resources."""
