"""The simulated lolo: vehicle state, actuators and motion model in one place.

Plain Python, no ROS. The node feeds actuator setpoints in through the set_*
functions and calls step(); the sensors read everything through the get_*
functions.

Frames (the ROS convention, REP 103):
  World: local ENU, x east, y north, z up, origin at (origin_lat, origin_lon).
  Body:  FLU, x forward, y left, z up.
  Euler angles: rotation from world to body, applied as yaw about z, then
  pitch about y, then roll about x. yaw = 0 faces east and grows
  counter-clockwise (towards north). Positive pitch is nose down, positive
  roll is starboard side down.
  Depth and altitude are positive down/up distances, so depth = -z.

Deliberately simple, for CI tests: a kinematic model with hand-picked gains,
actuators that reach their setpoint instantly, a flat seafloor, pitch and roll
hard-limited to +-30 deg and pulled back to level at 0.5 deg/s, and positive
buoyancy that lifts the vehicle 2 m per minute.

Horizontal thrusters: setpoints in RPM. Each gives a force ~ rpm * |rpm|.
The mean force sets the forward speed (speed ~ sqrt(force), so equal RPM on
both gives speed proportional to RPM: 800 RPM -> 1 m/s). The force
difference turns the vehicle, as the two thrusters sit side by side.
Rudder: positive turns the vehicle to starboard (clockwise seen from above).
Elevator: positive pitches the nose up.
TODO: verify the signs and units of the elevons and vertical thrusters.
"""

from dataclasses import dataclass, replace
import math

EARTH_RADIUS = 6378137.0  # [m]


@dataclass
class State:
    """Pose and twist of the vehicle."""

    # Position [m], world frame (ENU).
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    # Orientation [rad], world to body, see Frames in the module docstring.
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    # Linear velocity [m/s], world frame (ENU). See get_body_velocity().
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    # Angular velocity [rad/s], body frame (FLU).
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0
    # Height above the seafloor [m]: seafloor depth - vehicle depth.
    altitude: float = 0.0


@dataclass
class ModelGains:
    """Gains of the motion model."""

    # Both horizontal thrusters at reference_rpm give speed_at_reference_rpm forward.
    reference_rpm: float = 800.0
    speed_at_reference_rpm: float = 1.0  # [m/s]
    # Yaw rate [rad/s] per unit of thrust force difference (stbd - port), with the
    # force of one thruster at reference_rpm as unit. Port at -800 and starboard at
    # +800 RPM is a difference of 2, so 0.3 rad/s turning to port on the spot.
    yaw_rate_per_thrust_diff: float = 0.15
    # Hard limits on pitch and roll [deg]. There is no restoring moment, so without
    # them a held elevator or elevon would keep rotating the vehicle.
    max_pitch_deg: float = 30.0
    max_roll_deg: float = 30.0
    # Pull back to level [deg/s], at a fixed rate: 30 deg levels out in 60 s.
    level_rate_deg: float = 0.5
    # Positive buoyancy: rise speed [m/s] towards the surface, 2 m per minute.
    rise_speed: float = 2.0 / 60.0
    # Heave speed [m/s, positive down] per unit of mean vertical thruster setpoint.
    heave_per_thrust: float = 0.0005
    # Turn rates [rad/s] per unit of surface setpoint per m/s of speed.
    yaw_rate_per_rudder: float = 0.5
    pitch_rate_per_elevator: float = 0.5
    roll_rate_per_elevon: float = 0.5


class LoloSimulator:
    """The simulated vehicle."""

    def __init__(self, initial: State = None, gains: ModelGains = None,
                 origin_lat: float = 0.0, origin_lon: float = 0.0,
                 seafloor_depth: float = 50.0):
        self._state = replace(initial) if initial else State()
        self._gains = gains or ModelGains()
        # Flat seafloor at a fixed depth [m].
        self._seafloor_depth = seafloor_depth
        self._state.altitude = self._seafloor_depth - self.get_depth()
        self._origin_lat = origin_lat
        self._origin_lon = origin_lon

        # Actuator positions; they equal the setpoints.
        self._rudder = 0.0
        self._elevator = 0.0
        self._elevon_port = 0.0
        self._elevon_stbd = 0.0
        self._thruster_port = 0.0
        self._thruster_stbd = 0.0
        self._vertical_thruster_back_port = 0.0
        self._vertical_thruster_back_stbd = 0.0
        self._vertical_thruster_front_port = 0.0
        self._vertical_thruster_front_stbd = 0.0

    # ---------------------------------------------------------------- motion

    def step(self, dt: float) -> None:
        """Advance the simulation by dt seconds."""
        s, g = self._state, self._gains

        # Thruster forces, with the force at reference_rpm as unit.
        force_port = self._thrust_force(self._thruster_port)
        force_stbd = self._thrust_force(self._thruster_stbd)
        mean_force = (force_port + force_stbd) / 2.0
        # Quadratic drag: speed ~ sqrt(force).
        surge = g.speed_at_reference_rpm * math.copysign(math.sqrt(abs(mean_force)), mean_force)
        heave_down = g.heave_per_thrust * (
            self._vertical_thruster_back_port + self._vertical_thruster_back_stbd
            + self._vertical_thruster_front_port + self._vertical_thruster_front_stbd) / 4.0

        # Control surfaces only turn the vehicle when it moves through the water.
        # Plus a fixed-rate pull back to level.
        level_rate = math.radians(g.level_rate_deg)
        s.wx = (g.roll_rate_per_elevon * (self._elevon_port - self._elevon_stbd) / 2.0 * surge
                + self._towards_zero(s.roll, level_rate, dt))
        # Positive elevator pitches the nose up, i.e. negative pitch rate (nose down is +).
        s.wy = (-g.pitch_rate_per_elevator * self._elevator * surge
                + self._towards_zero(s.pitch, level_rate, dt))
        # Positive rudder turns to starboard, i.e. negative yaw rate in FLU.
        s.wz = (-g.yaw_rate_per_rudder * self._rudder * surge
                + g.yaw_rate_per_thrust_diff * (force_stbd - force_port))

        # Body rates integrated as Euler angle rates (fine for small angles).
        s.roll, s.wx = self._limit(s.roll, s.wx, dt, math.radians(g.max_roll_deg))
        s.pitch, s.wy = self._limit(s.pitch, s.wy, dt, math.radians(g.max_pitch_deg))
        s.yaw = math.atan2(math.sin(s.yaw + s.wz * dt), math.cos(s.yaw + s.wz * dt))

        # Positive pitch is nose down, so it takes the vehicle deeper.
        s.vx = surge * math.cos(s.pitch) * math.cos(s.yaw)
        s.vy = surge * math.cos(s.pitch) * math.sin(s.yaw)
        s.vz = -surge * math.sin(s.pitch) - heave_down + g.rise_speed

        s.x += s.vx * dt
        s.y += s.vy * dt
        # Stay between the surface and the seafloor (no vertical speed while held there).
        new_z = s.z + s.vz * dt
        s.z = min(0.0, max(-self._seafloor_depth, new_z))
        if s.z != new_z:
            s.vz = 0.0
        s.altitude = self._seafloor_depth - self.get_depth()

    @staticmethod
    def _towards_zero(angle: float, rate: float, dt: float) -> float:
        """Rate that moves angle towards 0 at the given rate, without overshooting."""
        return -math.copysign(min(rate, abs(angle) / dt), angle)

    @staticmethod
    def _limit(angle: float, rate: float, dt: float, limit: float) -> tuple:
        """Integrate rate into angle, stopping at +-limit (the rate is 0 there)."""
        new_angle = angle + rate * dt
        if abs(new_angle) >= limit and new_angle * rate > 0:
            return math.copysign(limit, new_angle), 0.0
        return new_angle, rate

    def _thrust_force(self, rpm: float) -> float:
        """Thruster force, with the force at reference_rpm as unit."""
        ratio = rpm / self._gains.reference_rpm
        return ratio * abs(ratio)

    # ----------------------------------------------------------------- state

    def get_state(self) -> State:
        """Copy of the current pose and twist."""
        return replace(self._state)

    def get_depth(self) -> float:
        """Depth [m], positive down."""
        return -self._state.z

    def get_altitude(self) -> float:
        """Height above the seafloor [m]."""
        return self._state.altitude

    def get_lat_lon(self) -> tuple:
        """Approximate geodetic position [deg] (flat earth around the origin)."""
        lat = self._origin_lat + math.degrees(self._state.y / EARTH_RADIUS)
        lon = self._origin_lon + math.degrees(
            self._state.x / (EARTH_RADIUS * math.cos(math.radians(self._origin_lat))))
        return lat, lon

    def get_euler(self) -> tuple:
        """Orientation as (roll, pitch, yaw) [rad]."""
        s = self._state
        return s.roll, s.pitch, s.yaw

    def get_body_velocity(self) -> tuple:
        """Linear velocity [m/s] in the body frame (FLU) as (forward, left, up)."""
        s = self._state
        cr, sr = math.cos(s.roll), math.sin(s.roll)
        cp, sp = math.cos(s.pitch), math.sin(s.pitch)
        cy, sy = math.cos(s.yaw), math.sin(s.yaw)
        # Undo yaw, then pitch, then roll (transpose of R = Rz * Ry * Rx).
        x1 = cy * s.vx + sy * s.vy
        y1 = -sy * s.vx + cy * s.vy
        z1 = s.vz
        x2 = cp * x1 - sp * z1
        z2 = sp * x1 + cp * z1
        return x2, cr * y1 + sr * z2, -sr * y1 + cr * z2

    def get_quaternion(self) -> tuple:
        """Orientation (world to body) as a quaternion (x, y, z, w)."""
        s = self._state
        cr, sr = math.cos(s.roll / 2), math.sin(s.roll / 2)
        cp, sp = math.cos(s.pitch / 2), math.sin(s.pitch / 2)
        cy, sy = math.cos(s.yaw / 2), math.sin(s.yaw / 2)
        return (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )

    # ------------------------------------------------------------- actuators
    # get_*: where the actuator is now. set_*: its new setpoint.

    def get_rudder(self) -> float:
        return self._rudder

    def set_rudder(self, value: float) -> None:
        self._rudder = 0.8*self._rudder + 0.2*value

    def get_elevator(self) -> float:
        return self._elevator

    def set_elevator(self, value: float) -> None:
        self._elevator = value

    def get_elevon_port(self) -> float:
        return self._elevon_port

    def set_elevon_port(self, value: float) -> None:
        self._elevon_port = value

    def get_elevon_stbd(self) -> float:
        return self._elevon_stbd

    def set_elevon_stbd(self, value: float) -> None:
        self._elevon_stbd = value

    def get_thruster_port(self) -> float:
        return self._thruster_port

    def set_thruster_port(self, value: float) -> None:
        self._thruster_port = value

    def get_thruster_stbd(self) -> float:
        return self._thruster_stbd

    def set_thruster_stbd(self, value: float) -> None:
        self._thruster_stbd = value

    def get_vertical_thruster_back_port(self) -> float:
        return self._vertical_thruster_back_port

    def set_vertical_thruster_back_port(self, value: float) -> None:
        self._vertical_thruster_back_port = value

    def get_vertical_thruster_back_stbd(self) -> float:
        return self._vertical_thruster_back_stbd

    def set_vertical_thruster_back_stbd(self, value: float) -> None:
        self._vertical_thruster_back_stbd = value

    def get_vertical_thruster_front_port(self) -> float:
        return self._vertical_thruster_front_port

    def set_vertical_thruster_front_port(self, value: float) -> None:
        self._vertical_thruster_front_port = value

    def get_vertical_thruster_front_stbd(self) -> float:
        return self._vertical_thruster_front_stbd

    def set_vertical_thruster_front_stbd(self, value: float) -> None:
        self._vertical_thruster_front_stbd = value
