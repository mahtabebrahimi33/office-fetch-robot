import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose



class OccupancyMapper(Node):
    def __init__ (self):

        super().__init__('occupancy_mapper')


        self.resolution = 0.05
        self.width = 700
        self.height = 600
        self.origin_x = -5.0
        self.origin_y = -5.0


        p_occ = 0.7
        p_free = 0.45

        self.l_occ = np.log(p_occ / (1 - p_occ))
        self.l_free = np.log(p_free / (1-p_free))

        self.l_max = 4.0
        self.l_min = -1.0

        



        self.grid = np.zeros((self.height, self.width))

        self.scan_sub = self.create_subscription(
                LaserScan,
                '/P1_robot0/lidar_2d',
                self.scan_callback,
                10,
        )

        self.tf_buffer = Buffer()
        self.tf_transform = TransformListener(self.tf_buffer, self)

        self.map_pub = self.create_publisher(OccupancyGrid, '/my_map',10)
        self.map_timer = self.create_timer(0.5, self.publish_map)


        

     

        self.get_logger().info(f'occupancy mapping started grid = {self.height} x {self.width} cells'
                               f' at {self.resolution} m/cell')
        
    def world_to_grid (self,wx, wy):
               
               col = int((wx - self.origin_x)/self.resolution)
               row = int((wy - self.origin_y)/self.resolution)
               return row, col
    

    def bresenham(self, r0, c0, r1, c1):
        cells = []
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r0 < r1 else -1
        sc = 1 if c0 < c1 else -1
        err = dc - dr
        r, c = r0, c0
        while True:
            cells.append((r, c))
            if r == r1 and c == c1:
                break
            e2 = 2 * err
            if e2 > -dr:
                err -= dr
                c += sc
            if e2 < dc:
                err += dc
                r += sr
        return cells
            



    def scan_callback (self, msg):
        try:
               t = self.tf_buffer.lookup_transform(
                      'world',
                      'P1_robot0/base_link',
                      msg.header.stamp
               )
        except (LookupException, ConnectivityException, ExtrapolationException):
               self.get_logger().warn('no transform yet, skipping scan')
               return
        
        robot_x = t.transform.translation.x
        robot_y = t.transform.translation.y

        qz = t.transform.rotation.z
        qw = t.transform.rotation.w

        robot_yaw = 2.0 * np.arctan2(qz, qw)

        useful_max = 20.0

        max_range_threshold = min(msg.range_max, useful_max) * 0.99
        min_useful_range = 0.15
        for i in range (len(msg.ranges)):
            r = msg.ranges[i]
            if not np.isfinite(r) or r < min_useful_range:
            
                continue

            no_hit = r >= max_range_threshold

            if no_hit:
                  r = msg.range_max

        
            beam_angle = msg.angle_min + i * msg.angle_increment

            world_angle = beam_angle + robot_yaw

            hit_x = robot_x + r * np.cos(world_angle)
            hit_y = robot_y + r * np.sin(world_angle)

            robot_row, robot_col = self.world_to_grid(robot_x, robot_y)
            hit_row, hit_col = self.world_to_grid(hit_x, hit_y)

            ray = self.bresenham(robot_row, robot_col, hit_row, hit_col)
            for (rr, cc) in ray[:-1]:
                if 0 <= rr < self.height and 0 <= cc < self.width:
                    self.grid[rr, cc] += self.l_free
            if not no_hit:
                er, ec = ray[-1]
                if 0 <= er < self.height and 0 <= ec < self.width:
                    self.grid[er,ec]+= self.l_occ

        np.clip(self.grid, self.l_min, self.l_max, out=self.grid)
        occupied = int(np.sum(self.grid > 0))
        free = int(np.sum(self.grid < 0))
        self.get_logger().info(f'map: {occupied} occupied cells, {free} free cells')
    

    def publish_map(self):
          
          msg = OccupancyGrid()

          msg.header.stamp = self.get_clock().now().to_msg()
          msg.header.frame_id = 'world'


          msg.info.resolution = self.resolution
          msg.info.width = self.width
          msg.info.height = self.height
          msg.info.origin.position.x = self.origin_x
          msg.info.origin.position.y = self.origin_y

          prob = 1.0 - 1.0 / (1.0 + np.exp(self.grid))

          out = np.full(self.grid.shape, -1, dtype=np.int8)
          out[(self.grid != 0.0) & (prob < 0.5)] = 0 
          out[(self.grid != 0.0) & (prob > 0.5)] = 100

          msg.data = out.flatten().tolist()
          self.map_pub.publish(msg)
          


        
       

def main(args=None):
            rclpy.init(args=args)
            node = OccupancyMapper()
            rclpy.spin(node)
            node.destroy_node()
            rclpy.shutdown()
        

if __name__ == '__main__':
            main()



