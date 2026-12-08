"""
| File: multirotor.py
| Author: Marcelo Jacinto (marcelo.jacinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2024, Marcelo Jacinto. All rights reserved.
| Description: Definition of the Multirotor class which is used as the base for all the multirotor vehicles.
"""

import numpy as np

# Isaac 6.2 移植：Isaac 6.2 沒有 dynamic_control，改用 isaacsim.core.experimental 的批次 tensor API
from isaacsim.core.experimental.prims import Articulation, RigidPrim

# The vehicle interface
from pegasus.simulator.logic.vehicles.vehicle import Vehicle

# Mavlink interface
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig

# Sensors and dynamics setup
from pegasus.simulator.logic.dynamics import LinearDrag
from pegasus.simulator.logic.thrusters import QuadraticThrustCurve
from pegasus.simulator.logic.sensors import Barometer, IMU, Magnetometer, GPS

class MultirotorConfig:
    """
    A data class that is used for configuring a Multirotor
    """

    def __init__(self):
        """
        Initialization of the MultirotorConfig class
        """

        # Stage prefix of the vehicle when spawning in the world
        self.stage_prefix = "quadrotor"

        # The USD file that describes the visual aspect of the vehicle (and some properties such as mass and moments of inertia)
        self.usd_file = ""

        # The default thrust curve for a quadrotor and dynamics relating to drag
        self.thrust_curve = QuadraticThrustCurve()
        self.drag = LinearDrag([0.50, 0.30, 0.0])

        # The default sensors for a quadrotor
        self.sensors = [Barometer(), IMU(), Magnetometer(), GPS()]

        # The default graphical sensors for a quadrotor
        self.graphical_sensors = []

        # The default omnigraphs for a quadrotor
        self.graphs = []

        # The backends for actually sending commands to the vehicle. By default use mavlink (with default mavlink configurations)
        # [Can be None as well, if we do not desired to use PX4 with this simulated vehicle]. It can also be a ROS2 backend
        # or your own custom Backend implementation!
        self.backends = [PX4MavlinkBackend(config=PX4MavlinkBackendConfig())]


class Multirotor(Vehicle):
    """Multirotor class - It defines a base interface for creating a multirotor
    """
    def __init__(
        self,
        # Simulation specific configurations
        stage_prefix: str = "quadrotor",
        usd_file: str = "",
        vehicle_id: int = 0,
        # Spawning pose of the vehicle
        init_pos=[0.0, 0.0, 0.07],
        init_orientation=[0.0, 0.0, 0.0, 1.0],
        config=MultirotorConfig(),
    ):
        """Initializes the multirotor object

        Args:
            stage_prefix (str): The name the vehicle will present in the simulator when spawned. Defaults to "quadrotor".
            usd_file (str): The USD file that describes the looks and shape of the vehicle. Defaults to "".
            vehicle_id (int): The id to be used for the vehicle. Defaults to 0.
            init_pos (list): The initial position of the vehicle in the inertial frame (in ENU convention). Defaults to [0.0, 0.0, 0.07].
            init_orientation (list): The initial orientation of the vehicle in quaternion [qx, qy, qz, qw]. Defaults to [0.0, 0.0, 0.0, 1.0].
            config (MultirotorConfig, optional): Defaults to MultirotorConfig().
        """

        # 1. Initiate the Vehicle object itself
        super().__init__(stage_prefix, usd_file, init_pos, init_orientation, config.sensors, config.graphical_sensors, config.graphs, config.backends)

        # 2. Setup the dynamics of the system - get the thrust curve of the vehicle from the configuration
        self._thrusters = config.thrust_curve
        self._drag = config.drag

        # 物理開始後才建立的 tensor 視圖：index 0 是機身，1 起是各旋翼；旋翼動畫用 articulation 的 joint0 到 joint3
        self._batch_prims = None
        self._articulation = None
        self._joint_indices = None

    def start(self):
        """In this case we do not need to do anything extra when the simulation starts"""
        pass

    def stop(self):
        """物理停止後 tensor 視圖失效，下次開始時重建"""
        self._batch_prims = None
        self._articulation = None
        self._joint_indices = None

    def _get_batch_prims(self):
        # 物理重新初始化（world.reset、timeline 重新 play）後舊視圖失效，要重建；建好仍失效時回傳 None，該步不施力
        if self._batch_prims is not None and not self._batch_prims.is_physics_tensor_entity_valid():
            self._batch_prims = None
            self._articulation = None
        if self._batch_prims is None:
            parts = ["/body"] + ["/rotor" + str(i) for i in range(self._thrusters._num_rotors)]
            self._batch_prims = RigidPrim([self._stage_prefix + p for p in parts])
        return self._batch_prims if self._batch_prims.is_physics_tensor_entity_valid() else None

    def update(self, dt: float):
        """
        Method that computes and applies the forces to the vehicle in simulation based on the motor speed. 
        This method must be implemented by a class that inherits this type. This callback
        is called on every physics step.

        Args:
            dt (float): The time elapsed between the previous and current function calls (s).
        """

        # Get the desired angular velocities for each rotor from the first backend (can be mavlink or other) expressed in rad/s
        if len(self._backends) != 0:
            desired_rotor_velocities = self._backends[0].input_reference()
        else:
            desired_rotor_velocities = [0.0 for i in range(self._thrusters._num_rotors)]

        # Input the desired rotor velocities in the thruster model
        self._thrusters.set_input_reference(desired_rotor_velocities)

        # Get the desired forces to apply to the vehicle
        forces_z, _, rolling_moment = self._thrusters.update(self._state, dt)

        # 原版逐一呼叫 dynamic_control 施力 6 次；這裡合成一次批次呼叫：
        # 機身受阻力與偏航力矩，各旋翼沿自身 z 軸受推力，皆以剛體自身座標表示、施於剛體原點
        drag = self._drag.update(self._state, dt)
        n = self._thrusters._num_rotors
        forces = np.zeros((n + 1, 3))
        torques = np.zeros((n + 1, 3))
        forces[0, :] = drag
        forces[1:, 2] = forces_z
        torques[0, 2] = rolling_moment
        prims = self._get_batch_prims()
        if prims is not None:
            prims.apply_forces_and_torques_at_pos(forces, torques, local_frame=True)
            # 旋翼轉動動畫
            self.handle_propeller_visuals(forces_z)

        # Call the update methods in all backends
        for backend in self._backends:
            backend.update(dt)

    def handle_propeller_visuals(self, forces_z):
        """
        依各旋翼推力設定 joint0 到 joint3 的角速度，只為動畫用：armed 但推力小於 0.1 N 時慢轉，推力較大時快轉，否則停止。
        原版每個旋翼各呼叫一次 dynamic_control，這裡一次設定四個 DOF。
        """
        if self._articulation is None:
            self._articulation = Articulation(self._stage_prefix)
            idx = self._articulation.get_dof_indices(["joint" + str(i) for i in range(self._thrusters._num_rotors)])
            self._joint_indices = [int(i) for i in idx.numpy()]
        vel = np.zeros((1, len(self._joint_indices)))
        for i, f in enumerate(forces_z):
            if 0.0 < f < 0.1:
                vel[0, i] = 5 * self._thrusters.rot_dir[i]
            elif 0.1 <= f:
                vel[0, i] = 100 * self._thrusters.rot_dir[i]
        self._articulation.set_dof_velocities(vel, dof_indices=self._joint_indices)

    def force_and_torques_to_velocities(self, force: float, torque: np.ndarray):
        """
        Auxiliar method used to get the target angular velocities for each rotor, given the total desired thrust [N] and
        torque [Nm] to be applied in the multirotor's body frame.

        Note: This method assumes a quadratic thrust curve. This method will be improved in a future update,
        and a general thrust allocation scheme will be adopted. For now, it is made to work with multirotors directly.

        Args:
            force (np.ndarray): A vector of the force to be applied in the body frame of the vehicle [N]
            torque (np.ndarray): A vector of the torque to be applied in the body frame of the vehicle [Nm]

        Returns:
            list: A list of angular velocities [rad/s] to apply in reach rotor to accomplish suchs forces and torques
        """

        # 旋翼相對機身的位置：由世界位姿換到機身座標（原版用 dynamic_control 的 get_relative_body_poses）
        from scipy.spatial.transform import Rotation
        world_p, world_q = RigidPrim([self._stage_prefix + p for p in ["/body"] + ["/rotor" + str(i) for i in range(self._thrusters._num_rotors)]]).get_world_poses()
        world_p = world_p.numpy()
        q = world_q.numpy()[0]
        body_rot = Rotation.from_quat([q[1], q[2], q[3], q[0]])
        rel = body_rot.inv().apply(world_p[1:] - world_p[0])

        # Define the alocation matrix
        aloc_matrix = np.zeros((4, self._thrusters._num_rotors))
        
        # Define the first line of the matrix (T [N])
        aloc_matrix[0, :] = np.array(self._thrusters._rotor_constant)                                           

        # Define the second and third lines of the matrix (\tau_x [Nm] and \tau_y [Nm])
        aloc_matrix[1, :] = np.array([rel[i][1] * self._thrusters._rotor_constant[i] for i in range(self._thrusters._num_rotors)])
        aloc_matrix[2, :] = np.array([-rel[i][0] * self._thrusters._rotor_constant[i] for i in range(self._thrusters._num_rotors)])

        # Define the forth line of the matrix (\tau_z [Nm])
        aloc_matrix[3, :] = np.array([self._thrusters._rolling_moment_coefficient[i] * self._thrusters._rot_dir[i] for i in range(self._thrusters._num_rotors)])

        # Compute the inverse allocation matrix, so that we can get the angular velocities (squared) from the total thrust and torques
        aloc_inv = np.linalg.pinv(aloc_matrix)

        # Compute the target angular velocities (squared)
        squared_ang_vel = aloc_inv @ np.array([force, torque[0], torque[1], torque[2]])

        # Making sure that there is no negative value on the target squared angular velocities
        squared_ang_vel[squared_ang_vel < 0] = 0.0

        # ------------------------------------------------------------------------------------------------
        # Saturate the inputs while preserving their relation to each other, by performing a normalization
        # ------------------------------------------------------------------------------------------------
        max_thrust_vel_squared = np.power(self._thrusters.max_rotor_velocity[0], 2)
        max_val = np.max(squared_ang_vel)

        if max_val >= max_thrust_vel_squared:
            normalize = np.maximum(max_val / max_thrust_vel_squared, 1.0)

            squared_ang_vel = squared_ang_vel / normalize

        # Compute the angular velocities for each rotor in [rad/s]
        ang_vel = np.sqrt(squared_ang_vel)

        return ang_vel
