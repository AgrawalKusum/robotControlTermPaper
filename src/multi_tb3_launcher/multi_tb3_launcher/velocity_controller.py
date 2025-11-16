import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time

# Simple PID Controller Class
class PIDController:
    def __init__(self, kp, ki, kd, max_out):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()

    def update(self, error):
        current_time = time.time()
        dt = current_time - self.last_time
        
        # 1. Proportional Term
        p_term = self.kp * error
        
        # 2. Integral Term (Accumulating error over time)
        self.integral += error * dt
        # Optional: Implement integral windup guard (limit max integral value)
        
        i_term = self.ki * self.integral
        
        # 3. Derivative Term
        derivative = (error - self.last_error) / dt
        d_term = self.kd * derivative

        # 4. Final Control Output
        output = p_term + i_term + d_term
        
        # 5. Output Saturation (Stability Objective)
        output = max(min(output, self.max_out), -self.max_out)

        self.last_error = error
        self.last_time = current_time
        return output

class TurtleBot3VelocityController(Node):
    def __init__(self):
        super().__init__('velocity_controller')
        self.get_logger().info('Initializing TurtleBot3 Velocity Controller...')

        # 1. PARAMETER DECLARATION (from YAML)
        self.declare_parameters(
            namespace='',
            parameters=[
                ('wheel_radius', 0.0),
                ('wheel_separation', 0.0),
                ('max_linear_velocity', 0.0),
                ('max_angular_velocity', 0.0),
                ('kp', 0.0), ('ki', 0.0), ('kd', 0.0),
                ('control_frequency', 0.0)
            ]
        )
        
        # Get parameters
        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.v_max = self.get_parameter('max_linear_velocity').value
        self.w_max = self.get_parameter('max_angular_velocity').value
        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
        freq = self.get_parameter('control_frequency').value

        # Initialize PID controllers for each wheel
        # NOTE: The "max_out" for PID is the maximum possible PWM/torque command. 
        # For simplicity, we assume a normalized max motor command of 100 for now.
        self.pid_l = PIDController(kp, ki, kd, max_out=100.0) 
        self.pid_r = PIDController(kp, ki, kd, max_out=100.0)
        
        # State Variables
        self.target_v = 0.0      # Desired linear velocity
        self.target_w = 0.0      # Desired angular velocity
        self.actual_v_l = 0.0    # Actual left wheel velocity (from odometry/encoders)
        self.actual_v_r = 0.0    # Actual right wheel velocity

        # 2. SUBSCRIBERS
        # Subscription to desired velocity commands
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        # Subscription to odometry (provides actual velocity feedback)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10) 

        # 3. PUBLISHER (Example: publishing the required wheel commands)
        # In a real TB3, this would talk to the OpenCR board. 
        # For simulation, we'll assume a dummy command structure or rely on the Gazebo ROS 2 control plugin. 
        # For this script, we'll just focus on calculating the PID output.
        self.motor_pub = self.create_publisher(Twist, 'wheel_commands', 10) # Placeholder

        # 4. CONTROL LOOP TIMER
        self.timer = self.create_timer(1.0 / freq, self.control_loop)
        
    def cmd_vel_callback(self, msg):
        """Receives the desired linear (x) and angular (z) velocity."""
        
        # ENFORCING PHYSICAL CONSTRAINTS (Stability Objective)
        # Saturate incoming commands to prevent robot physics violation
        self.target_v = max(min(msg.linear.x, self.v_max), -self.v_max)
        self.target_w = max(min(msg.angular.z, self.w_max), -self.w_max)
        
    def odom_callback(self, msg):
        """Receives the actual velocity feedback from encoders/IMU."""
        # This part requires proper conversion from odometry message 
        # to individual wheel speeds, which often happens at a lower level 
        # (e.g., in the robot's firmware or control plugin).
        # For simplicity here, we assume the Odom message gives the robot's 
        # overall velocity, but a full controller would use raw encoder ticks.
        
        # Assuming the robot is moving straight (v_x)
        robot_v = msg.twist.twist.linear.x
        robot_w = msg.twist.twist.angular.z

        # Reverse Kinematics: Calculate apparent wheel velocities from robot velocity
        # The true PID controller would use raw encoder data, not Odom.
        # This is a simplification for a high-level ROS node.
        self.actual_v_l = robot_v - (robot_w * self.L / 2.0)
        self.actual_v_r = robot_v + (robot_w * self.L / 2.0)
        
    def control_loop(self):
        """Main control loop that runs at the specified frequency."""
        
        # Convert robot velocities (m/s) to wheel angular velocities (rad/s)
        # DESIRED WHEEL SPEEDS (Kinematic Conversion)
        target_w_l = (self.target_v - (self.target_w * self.L / 2.0)) / self.r
        target_w_r = (self.target_v + (self.target_w * self.L / 2.0)) / self.r
        
        # Convert actual linear wheel speeds (m/s) to angular speeds (rad/s)
        actual_w_l = self.actual_v_l / self.r
        actual_w_r = self.actual_v_r / self.r

        # Calculate Error
        error_l = target_w_l - actual_w_l
        error_r = target_w_r - actual_w_r

        # Apply PID to get Motor Commands (Control Effort)
        u_l = self.pid_l.update(error_l)
        u_r = self.pid_r.update(error_r)

        # PUBLISH COMMANDS (The final output of the Velocity Controller)
        # This message (often a Twist, or a custom MotorCommand) is what 
        # drives the robot's actuators to achieve the desired motion.
        cmd_msg = Twist()
        cmd_msg.linear.x = u_l # Re-purposing the Twist message for example output
        cmd_msg.linear.y = 0.0
        cmd_msg.linear.z = 0.0
        cmd_msg.angular.z = u_r # Re-purposing the Twist message for example output
        self.motor_pub.publish(cmd_msg)
        
        # Optional: logging for tuning
        # self.get_logger().info(f'L: Error={error_l:.3f}, Cmd={u_l:.3f} | R: Error={error_r:.3f}, Cmd={u_r:.3f}')


def main(args=None):
    rclpy.init(args=args)
    controller = TurtleBot3VelocityController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()