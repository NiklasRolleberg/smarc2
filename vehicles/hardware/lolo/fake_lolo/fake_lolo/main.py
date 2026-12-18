"""Entry point of fake_lolo.

Creates the simulator and, depending on the parameters, the sensors and
actuators that read from and write to it.

Parameters:
  robot_name      prefixed to every frame id; the launch file also uses it as namespace.
  mode            'sim': publish ROS messages directly (components/sim/).
                  'hardware': talk to the drivers like the real devices (components/hardware/).
  components      names of the sensors/actuators to start, see SIM / HARDWARE below.
  state_rate      rate [Hz] at which the simulator is stepped.
  seafloor_depth  depth [m] of the flat seafloor, used for the altitude.
  initial.*       initial position, heading and geodetic origin.
  model.*         gains of the placeholder motion model, see ModelGains.
Each component declares its own parameters as <name>.*.

Every parameter has a working default in the code; no parameter file is
needed. fake_lolo is meant for simple CI tests, not to replace the Unity
simulator.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from fake_lolo.components.hardware.hardware_actuators import HardwareActuators
from fake_lolo.components.hardware.hardware_ctd import HardwareCtd
from fake_lolo.components.hardware.hardware_do import HardwareDo
from fake_lolo.components.hardware.hardware_fluorescence import HardwareFluorescence
from fake_lolo.components.hardware.hardware_gps import HardwareGps
from fake_lolo.components.hardware.hardware_ins import HardwareIns
from fake_lolo.components.hardware.hardware_mbes import HardwareMbes
from fake_lolo.components.hardware.hardware_svs import HardwareSvs
from fake_lolo.components.hardware.hardware_turbidity import HardwareTurbidity
from fake_lolo.components.sim.sim_actuators import SimActuators
from fake_lolo.components.sim.sim_ctd import SimCtd
from fake_lolo.components.sim.sim_gps import SimGps
from fake_lolo.components.sim.sim_ins import SimIns
from fake_lolo.components.sim.sim_mbes import SimMbes
from fake_lolo.simulator import LoloSimulator, ModelGains, State

SIM = {
    'actuators': SimActuators,
    'ins': SimIns,
    'mbes': SimMbes,
    'gps': SimGps,
    'ctd': SimCtd,
}

HARDWARE = {
    'actuators': HardwareActuators,
    'ins': HardwareIns,
    'mbes': HardwareMbes,
    'gps': HardwareGps,
    'ctd': HardwareCtd,
    'svs': HardwareSvs,
    'do': HardwareDo,
    'turbidity': HardwareTurbidity,
    'fluorescence': HardwareFluorescence,
}


def create_simulator(node: Node) -> LoloSimulator:
    """Create the simulator from the node's parameters."""
    def param(name, default):
        return node.declare_parameter(name, default).value

    return LoloSimulator(
        initial=State(
            x=param('initial.x', 0.0),
            y=param('initial.y', 0.0),
            z=param('initial.z', 0.0),
            yaw=param('initial.yaw', 0.0),
        ),
        gains=ModelGains(**{
            name: param(f'model.{name}', default)
            for name, default in vars(ModelGains()).items()
        }),
        origin_lat=param('initial.origin_lat', 59.35),
        origin_lon=param('initial.origin_lon', 18.07),
        seafloor_depth=param('seafloor_depth', 50.0),
    )


def main(args=None):
    rclpy.init(args=args)
    node = Node('fake_lolo')

    node.declare_parameter('robot_name', 'lolo')
    mode = node.declare_parameter('mode', 'sim').value.lower()
    names = node.declare_parameter('components', list(HARDWARE)).value
    state_rate = node.declare_parameter('state_rate', 50.0).value

    if mode == 'sim':
        available = SIM
    elif mode == 'hardware':
        available = HARDWARE
    else:
        raise ValueError(f"Unknown mode '{mode}', expected 'sim' or 'hardware'")

    sim = create_simulator(node)
    dt = 1.0 / state_rate
    node.create_timer(dt, lambda: sim.step(dt))

    components = []
    for name in names:
        if name not in available:
            node.get_logger().warning(f"No '{name}' in {mode} mode, skipped")
            continue
        components.append(available[name](node, sim))

    node.get_logger().info(
        f'fake_lolo running in {mode} mode with: '
        f'{", ".join(c.name for c in components) or "nothing"}')

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for component in components:
            component.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
