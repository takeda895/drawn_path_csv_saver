import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from std_srvs.srv import Trigger

import math
import csv
import os

class PathCsvSaver(Node):
    def __init__(self):
        super().__init__('path_csv_saver')
        self.declare_parameter("drawn_path_topic", "/drawn_path")
        self.declare_parameter('output_file', 'my_path_csv.csv')

        drawn_path_topic = self.get_parameter("drawn_path_topic").get_parameter_value().string_value
        self.output_file = self.get_parameter('output_file').get_parameter_value().string_value

        self.path_sub = self.create_subscription(Path, drawn_path_topic, self.path_cb, 10)
        self.save_server = self.create_service(Trigger, "/save_drawn_path", self.csv_save_server)

        self.latest_path = None

        self.get_logger().info("Service ready: /save_drawn_path")
    
    def path_cb(self, msg):
        if msg is None or len(msg.poses) == 0:
            self.get_logger().warn("Received empty Path. Ignored.")
            return
        self.latest_path = msg

    def csv_save_server(self, req, res):
        output_file = self.get_parameter('output_file').get_parameter_value().string_value
        if os.path.exists(output_file):
            self.get_logger().error(f"File {output_file} already exists. Exiting to prevent overwrite.")
        else: 
            try:
                self._write_csv(output_file, self.latest_path)
                res.success = True
                res.message = f"saved: {output_file}"
                self.get_logger().info(res.message)
            except Exception as e:
                res.success = False
                res.message = f"failed: {e}"
                self.get_loger().error(res.message)
            
        return res

    def _write_csv(self, output_file, path_msg):
    
        with open(output_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['x', 'y', 'z', 'roll', 'pitch', 'yaw'])
            for ps in path_msg.poses:
                p = ps.pose.position
                q = ps.pose.orientation
                
                x, y, z = p.x, p.y, p.z
                roll, pitch, yaw = self.euler_from_quaternion([q.x, q.y, q.z, q.w])

                writer.writerow([x, y, z, roll, pitch, yaw])

    def euler_from_quaternion(self, q):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw)
        q: [x, y, z, w]
        Returns: roll, pitch, yaw
        """
        x, y, z, w = q
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)  # use 90 degrees if out of range
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (w * z + x * y)
        cos_y_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cos_y_cosp)

        return roll, pitch, yaw

    
def main():
    rclpy.init()
    node = PathCsvSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()