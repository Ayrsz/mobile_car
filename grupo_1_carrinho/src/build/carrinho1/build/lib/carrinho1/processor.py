import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
import lgpio
import time
from math import pi as PI
from threading import Thread


class Processor(Node):

    def __init__(self):
        super().__init__('processor')
        self.subscription = self.create_subscription(
            LaserScan,
            'scan_grupo1',
            self.message_from_lidar,
            10)
        
        self.publisher_ = self.create_publisher(String, 'driver_topic', 10)

        
    def message_from_lidar(self, msg):
        for d in msg.ranges:
            msg = String()
            print(d)
        print('\n\n')



def main(args=None):
    rclpy.init(args=args)

    processor = Processor()

    rclpy.spin(processor)


    processor.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
