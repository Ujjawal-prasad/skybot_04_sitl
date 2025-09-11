import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleAttitude, SensorCombined, VehicleRatesSetpoint,ActuatorMotors,VehicleTorqueSetpoint
import numpy as np
from geometry_msgs.msg import Vector3
import matplotlib.pyplot as plt


best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=10
)

class TestPlotter(Node):
    def __init__(self):
        super().__init__('test_plotter')
        self.sub0 = self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.cb_att, best_effort_qos)
        self.sub1 = self.create_subscription(Vector3, '/vehicle/desired_acceleration', self.cb_des_accel, 10)
        self.sub2 = self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.cb_sensors, best_effort_qos)
        self.sub3 = self.create_subscription(VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', self.vrs_callback, best_effort_qos)
        self.sub4 = self.create_subscription(ActuatorMotors,'/fmu/in/actuator_motors',self.actuat_callback,best_effort_qos)
        self.sub5 = self.create_subscription(VehicleTorqueSetpoint,'/fmu/in/vehicle_torque_setpoint',self.Tor_callback,best_effort_qos)

        # Current states
        self.quat = np.array([1.0, 0.0, 0.0, 0.0]) 
        self.current_accel = np.array([0.0, 0.0, 0.0]) 
        self.desired_accel = np.array([0.0, 0.0, 0.0]) 
        self.desired_body_rates = np.array([0.0,0.0,0.0])
        self.body_rates = np.array([0.0,0.0,0.0])
        self.motor_speed = np.array([0,0,0,0])
        self.desired_torque = np.array([0,0,0])

        # Logs
        self.time_log = []
        self.time_log_motors = []
        self.current_accel_log = []
        self.desired_accel_log = []
        self.body_rates_log = []
        self.desired_body_rates_log = []
        self.motor_speed_log = []
        self.desired_torque_log = []

        self.start_time = self.get_clock().now().nanoseconds * 1e-9

    def cb_att(self, msg: VehicleAttitude):
        self.quat = np.array(msg.q, dtype=float)

    def cb_des_accel(self, msg: Vector3):
        self.desired_accel = np.array([msg.x, msg.y, msg.z], dtype=float)

    def cb_sensors(self, msg: SensorCombined):
        raw_acc = np.array(msg.accelerometer_m_s2, dtype=float)
        alpha = 0.98  # smoothing factor
        self.current_accel = alpha * self.current_accel + (1 - alpha) * raw_acc
        self.body_rates = np.array(msg.gyro_rad, dtype=float)

        # log data each time sensor message arrives
        t = self.get_clock().now().nanoseconds * 1e-9 - self.start_time
        self.time_log.append(t)
        self.current_accel_log.append(self.current_accel.copy())
        self.desired_accel_log.append(self.desired_accel.copy())
        self.body_rates_log.append(self.body_rates.copy())
        self.desired_body_rates_log.append(self.desired_body_rates.copy())
        self.desired_torque_log.append(self.desired_torque.copy())
        

    def vrs_callback(self, msg: VehicleRatesSetpoint):
        self.desired_body_rates = np.array([msg.roll, msg.pitch, msg.yaw],dtype=float)

    def actuat_callback(self, msg:ActuatorMotors):
        self.motor_speed = np.array([msg.control[0],msg.control[1],msg.control[2],msg.control[3]])
        t2 = t = self.get_clock().now().nanoseconds * 1e-9 - self.start_time
        self.time_log_motors.append(t)
        self.motor_speed_log.append(self.motor_speed.copy())
    def Tor_callback(self, msg:VehicleTorqueSetpoint):
        self.desired_torque = np.array(msg.xyz,dtype=float)
    

    def plot(self):
        time = np.array(self.time_log)
        motor_time = np.array(self.time_log_motors)
        current_accel = np.array(self.current_accel_log)
        desired_accel = np.array(self.desired_accel_log)
        body_rates = np.array(self.body_rates_log)
        desired_body_rates = np.array(self.desired_body_rates_log)
        motor_speed = np.array(self.motor_speed_log)
        desired_torque = np.array(self.desired_torque_log)

        fig, axs = plt.subplots(3, 1, figsize=(10, 10))

        # Accel X
        axs[0].plot(time, current_accel[:,0], label="Accel X (measured)")
        axs[0].plot(time, desired_accel[:,0], '--', label="Accel X (desired)")
        axs[0].plot(time, desired_body_rates[:,0], '--', label="Roll rate (desired)")
        axs[0].set_title("Acceleration X")
        axs[0].set_xlabel("Time [s]")
        axs[0].set_ylabel("m/s²")
        axs[0].legend()
        axs[0].grid(True)

        # Accel Y
        axs[1].plot(time, current_accel[:,1], label="Accel Y (measured)")
        axs[1].plot(time, desired_accel[:,1], '--', label="Accel Y (desired)")
        axs[1].plot(time, desired_body_rates[:,1], '--', label="Pitch rate (desired)")
        axs[1].set_title("Acceleration Y")
        axs[1].set_xlabel("Time [s]")
        axs[1].set_ylabel("m/s²")
        axs[1].legend()
        axs[1].grid(True)

        # Accel Z
        axs[2].plot(time, current_accel[:,2], label="Accel Z (measured)")
        axs[2].plot(time, desired_accel[:,2], '--', label="Accel Z (desired)")
        axs[2].plot(time, desired_torque[:,2],'--',label="yaw torque")
        axs[2].set_title("Acceleration Z")
        axs[2].set_xlabel("Time [s]")
        axs[2].set_ylabel("m/s²")
        axs[2].legend()
        axs[2].grid(True)

        plt.tight_layout()
        plt.show()

        # Body rates separately
        fig, axs2 = plt.subplots(3, 1, figsize=(10, 10))

        axs2[0].plot(time, body_rates[:,0], label="Roll rate (measured)")
        axs2[0].plot(time, desired_body_rates[:,0], '--', label="Roll rate (desired)")
        # axs2[0].plot(time, desired_torque[:,0],'--',label="Roll torque")
        axs2[2].set_title("Roll Rate")
        axs2[0].set_xlabel("Time [s]")
        axs2[0].set_ylabel("rad/s")
        axs2[0].legend()
        axs2[0].grid(True)

        axs2[1].plot(time, body_rates[:,1], label="Pitch rate (measured)")
        axs2[1].plot(time, desired_body_rates[:,1], '--', label="Pitch rate (desired)")
        # axs2[1].plot(time, desired_torque[:,1],'--',label="Pitch torque")
        axs2[1].set_title("Pitch Rate")
        axs2[1].set_xlabel("Time [s]")
        axs2[1].set_ylabel("rad/s")
        axs2[1].legend()
        axs2[1].grid(True)

        axs2[2].plot(time, body_rates[:,2], label="Yaw rate (measured)")
        axs2[2].plot(time, desired_body_rates[:,2], '--', label="Yaw rate (desired)")
        # axs2[2].plot(time, desired_torque[:,2],'--',label="yaw torque")
        axs2[2].set_title("Yaw Rate")
        axs2[2].set_xlabel("Time [s]")
        axs2[2].set_ylabel("rad/s")
        axs2[2].legend()
        axs2[2].grid(True)

        plt.tight_layout()
        plt.show()

        fig, axs3 = plt.subplots(4, 1, figsize=(10, 10))
        axs3[0].plot(motor_time, motor_speed[:,0], label="RPM")
        axs3[0].set_title("Motor 0 speed")
        axs3[0].set_xlabel("Time [s]")
        axs3[0].set_ylabel("rpm")
        axs3[0].legend()
        axs3[0].grid(True)

        axs3[1].plot(motor_time, motor_speed[:,1], label="RPM")
        axs3[1].set_title("Motor 1 speed")
        axs3[1].set_xlabel("Time [s]")
        axs3[1].set_ylabel("rpm")
        axs3[1].legend()
        axs3[1].grid(True)

        axs3[2].plot(motor_time, motor_speed[:,2], label="RPM")
        axs3[2].set_title("Motor 2 speed")
        axs3[2].set_xlabel("Time [s]")
        axs3[2].set_ylabel("rpm")
        axs3[2].legend()
        axs3[2].grid(True)

        axs3[3].plot(motor_time, motor_speed[:,3], label="RPM")
        axs3[3].set_title("Motor 3 speed")
        axs3[3].set_xlabel("Time [s]")
        axs3[3].set_ylabel("rpm")
        axs3[3].legend()
        axs3[3].grid(True)

        plt.tight_layout()
        plt.show()


def main(args=None):
    rclpy.init(args=args)
    node = TestPlotter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.plot()  # plot when shutting down
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()