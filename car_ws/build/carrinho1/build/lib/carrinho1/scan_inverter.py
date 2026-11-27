import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from math import pi as PI


class ScanInverter(Node):

    def __init__(self):
        super().__init__('scan_inverter')

        self.sub = self.create_subscription(
            LaserScan,
            'scan_grupo1',      # tópico original
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            LaserScan,
            'scan_invertido',   # tópico para visualizar no RViz
            10
        )

    def callback(self, msg: LaserScan):
        # scan = LaserScan()

        # # Copiando header e frame
        # scan.header = msg.header
        # scan.header.frame_id = msg.header.frame_id

        # # Invertendo ângulos
        # scan.angle_min = -msg.angle_max
        # scan.angle_max = -msg.angle_min
        # scan.angle_increment = -msg.angle_increment

        # # Copiando demais parâmetros
        # scan.time_increment = msg.time_increment
        # scan.scan_time = msg.scan_time
        # scan.range_min = msg.range_min
        # scan.range_max = msg.range_max

        # # Invertendo leituras
        # scan.ranges = list(reversed(msg.ranges))

        # if msg.intensities:
        #     scan.intensities = list(reversed(msg.intensities))

        # self.pub.publish(scan)
        j = 0
        for i in msg.ranges:
            angle_0 = msg.angle_min + j * msg.angle_increment
            angle_f_i = angle_0 + 2*PI/360 * 118
            if angle_f_i > PI:
                angle_f_i = -2*PI + angle_f_i
            elif angle_f_i < -PI:
                angle_f_i = 2*PI + angle_f_i
            
            angle_f = angle_f_i*-1
            print("angulo: ", angle_f, " dist: ", i)
            j = j + 1
        
        print("-----------------------------------------")
            
            


def main(args=None):
    rclpy.init(args=args)
    node = ScanInverter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
        