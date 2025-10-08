'''
def main():
    print('Hi from swerve.')


if __name__ == '__main__':
    main()
'''
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Float32MultiArray
import math

class SwerveControlSubsrciber(Node):
    """
    ROS2 Node to receive swerve commands and translate them into 
    VESC-compatible CAN bus command strings.
    Publishes: /can_msg (String)
    """

    def __init__(self):
        super().__init__('swerve_control')
        
        # --- Rover Configuration ---
        self.vesc_ids = {"FL":["70","71"], # 70: Drive (RPM), 71: Steering (POS)
                         "FR":["72","73"],
                         "BL":["74","75"],
                         "BR":["76","77"]
                        }
        self.max_rpm = 6000.0
        self.limit_rotation = 0 # Currently no rotation limit offset is applied

        # --- Publishers ---
        self.publisher_ = self.create_publisher(String, 'can_msg', 10)

        # --- Subscriptions for each swerve module ---
        self.subscription_FL = self.create_subscription(
            Float32MultiArray,
            'swerve_FL',
            lambda msg: self.swerve_listener(msg, "FL"),
            10)

        self.subscription_FR = self.create_subscription(
            Float32MultiArray,
            'swerve_FR',
            lambda msg: self.swerve_listener(msg, "FR"),
            10)
        
        self.subscription_BL = self.create_subscription(
            Float32MultiArray,
            'swerve_BL',
            lambda msg: self.swerve_listener(msg, "BL"),
            10)
            
        self.subscription_BR = self.create_subscription(
            Float32MultiArray,
            'swerve_BR',
            lambda msg: self.swerve_listener(msg, "BR"),
            10)
        
        self.get_logger().info("Swerve Control (CAN) node started.")

    def swerve_listener(self, msg, module_name):
        """
        Generic listener callback to process Float32MultiArray message 
        [speed, angle] and generate CAN commands.
        """
        # msg.data[0] = speed factor (normalized -1.0 to 1.0)
        # msg.data[1] = angle (degrees, -90.0 to 90.0)
        speed_factor = msg.data[0]
        wheel_angle = msg.data[1]
        
        drive_id = self.vesc_ids[module_name][0]
        steer_id = self.vesc_ids[module_name][1]

        # --- 1. Angle Command (Steering Motor - CAN_PACKET_SET_POS) ---
        can_msg_angle = String()
        
        # Angle Transformation: turn_amount = (wheel_angle / 4) + 180
        # This maps the +/- 90 degree output from Kinematics to a VESC position 
        # range centered around 180.
        turn_amount = (wheel_angle / 4.0) + 180.0
        
        # Safety Check: Angle limiting (135 to 225 degrees)
        min_angle = 135.0 + self.limit_rotation
        max_angle = 225.0 - self.limit_rotation

        if turn_amount < min_angle or turn_amount > max_angle:
            # Log an error but do NOT publish the potentially dangerous angle command
            self.get_logger().error(
                f"[{module_name}] SENT INCORRECT ANGLE of {turn_amount:.2f} (from {wheel_angle:.2f} deg). "
                f"Must be between {min_angle}-{max_angle}."
            )
        else:
            # Format and publish VESC Position (Angle) command
            can_msg_angle.data = f"{steer_id} CAN_PACKET_SET_POS {turn_amount:.4f} float"
            self.publisher_.publish(can_msg_angle)

        # --- 2. RPM Command (Drive Motor - CAN_PACKET_SET_RPM) ---
        can_msg_rpm = String()
        
        # RPM Scaling: normalized speed * MAX_RPM
        rpm = speed_factor * self.max_rpm
        
        # Format and publish VESC RPM (Speed) command
        can_msg_rpm.data = f"{drive_id} CAN_PACKET_SET_RPM {rpm:.4f} float"
        self.publisher_.publish(can_msg_rpm)


def main(args=None):
    rclpy.init(args=args)

    swerve_control_subscriber = SwerveControlSubsrciber()

    try:
        rclpy.spin(swerve_control_subscriber)
    except KeyboardInterrupt:
        pass
    finally:
        # Destroy the node explicitly
        swerve_control_subscriber.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
