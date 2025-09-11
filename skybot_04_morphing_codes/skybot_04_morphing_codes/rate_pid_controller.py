import rclpy 
from rclpy.node import Node 
from px4_msgs.msg import VehicleRatesSetpoint, VehicleTorqueSetpoint, SensorCombined 
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy 
from std_msgs.msg import Float32MultiArray
import numpy as np 
import time 
best_effort_qos = QoSProfile( reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=10 ) 

class RatePIDController(Node): 
    def __init__(self): 
        super().__init__('rate_pid_controller')
         # Subscribers 
        self.sub_rate_sp = self.create_subscription( VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', self.rate_sp_callback, best_effort_qos ) 
        self.sub_sensors = self.create_subscription( SensorCombined, '/fmu/out/sensor_combined', self.sensors_callback, best_effort_qos ) 
        self.sub_pid = self.create_subscription(Float32MultiArray,'/skybot_04/pid',self.pid_test_callback,best_effort_qos)
        # Publisher 
        self.pub_torque_sp = self.create_publisher( VehicleTorqueSetpoint, '/fmu/in/vehicle_torque_setpoint', best_effort_qos ) 
        # State variables 
        self.rate_sp = np.zeros(3) 
        self.rate_meas = np.zeros(3) 
        self.last_time = self.get_clock().now() 
        # PID parameters (tune these!) 
        self.Kp = np.array([2000, 1200, 0.05]) 
        self.Ki = np.array([5.000, 3.000, 0.00]) 
        self.Kd = np.array([0.000, 20.000, 0.0000]) 
        self.c = 0.01
        self.integrator = np.zeros(3) 
        self.prev_error = np.zeros(3) 
        self.pid_test = np.zeros(3)

    def pid_test_callback(self, msg: Float32MultiArray):
        self.Kp = np.array([msg.data[0], msg.data[1], msg.data[2]], dtype=float)
        self.Ki = np.array([msg.data[3], msg.data[4], msg.data[5]], dtype=float)
        self.Kd = np.array([msg.data[6], msg.data[7], msg.data[8]], dtype=float)

        
    def rate_sp_callback(self, msg: VehicleRatesSetpoint):
        # Desired angular rates [rad/s] 
        self.rate_sp = np.array([msg.roll, msg.pitch, msg.yaw]) 
         
    def sensors_callback(self, msg: SensorCombined): 
        # Measured angular rates from gyro [rad/s] 
        self.rate_meas = np.array([ -msg.gyro_rad[0], msg.gyro_rad[1], msg.gyro_rad[2] ]) 
        self.update_control() 
        
    def update_control(self): 
        now = self.get_clock().now() 
        dt = (now - self.last_time).nanoseconds * 1e-9 
        self.last_time = now 
        if dt <= 0.0: 
            return 
        # Error 
        error = self.rate_sp - self.rate_meas 
        # PID terms 
        # self.get_logger().info(f"PID's val:{self.Kp,self.Ki,self.Kd}")
        self.integrator += error * dt 
        derivative = (error - self.prev_error) / dt 
        self.prev_error = error 
        torque_cmd = self.c*( self.Kp * error + self.Ki * self.integrator + self.Kd * derivative ) 
        
        # Publish torque setpoint 
        msg = VehicleTorqueSetpoint() 
        msg.timestamp = int(now.nanoseconds / 1000) # PX4 expects µs 
        msg.xyz = torque_cmd.astype(np.float32).tolist() 
        self.pub_torque_sp.publish(msg) 
        
def main(args=None): 
    rclpy.init(args=args) 
    node = RatePIDController() 
    try: 
        rclpy.spin(node) 
    except KeyboardInterrupt: pass 
    node.destroy_node() 
    rclpy.shutdown()