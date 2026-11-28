import rclpy                         
from rclpy.node import Node 

from sensor_msgs.msg import LaserScan 
from nav_msgs.msg import OccupancyGrid 
from geometry_msgs.msg import Pose  
import math
import numpy as np

class MiniMapper(Node):

    def __init__(self):
        super().__init__('mini_mapper')

        self.declare_parameter('map_size', 200)   
        self.declare_parameter('resolution', 0.05)  

        self.map_size = self.get_parameter('map_size').get_parameter_value().integer_value 
        self.resolution = self.get_parameter('resolution').get_parameter_value().double_value 


        #self.map = np.zeros((self.map_size, self.map_size), dtype=np.int8)  % map is created once at the start %

        self.center = self.map_size // 2

        self.sub = self.create_subscription(LaserScan,'/scan',self.scan_callback,10)

        self.pub = self.create_publisher(OccupancyGrid,'/costmap',10)

        self.get_logger().info('MiniMapper node started — waiting for /scan data...')

    def scan_callback(self, msg: LaserScan):

        self.map = np.full((self.map_size, self.map_size), -1, dtype=np.int8)

        for i, r in enumerate(msg.ranges):

            if math.isinf(r) or math.isnan(r):
                continue

            angle = msg.angle_min + i * msg.angle_increment

            x =  int(self.center + (r * math.cos(angle)) / self.resolution)
            y =  int(self.center + (r * math.sin(angle)) / self.resolution)

            if 0 <= x < self.map_size and 0 <= y < self.map_size:
                self.map[y, x] = 100

        grid = OccupancyGrid()
        grid.header.stamp = msg.header.stamp   # copy the scan's timestamp
        grid.header.frame_id = 'base_link'
        
        grid.info.resolution = self.resolution
        grid.info.width = self.map_size
        grid.info.height = self.map_size

        grid.info.origin.position.x = (-self.map_size * self.resolution)/2
        grid.info.origin.position.y = (-self.map_size * self.resolution)/2
        grid.info.origin.position.z = 0.0

        grid.data = self.map.flatten().tolist()

        self.pub.publish(grid)

        self.get_logger().info('Published updated map.')



def main(args=None):
    rclpy.init(args=args)

    node = MiniMapper()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()