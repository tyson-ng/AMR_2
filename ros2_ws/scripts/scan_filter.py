import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MIN_RANGE_M = 0.15          # Loại bỏ phản xạ sát thân xe
MAX_RANGE_M = 2.40          # Giữ mật độ tia dày, tránh tạo khe răng lược ở rìa xa
BASE_CLUSTER_M = 0.06       # Ngưỡng gom cụm cơ bản (6 cm)
RANGE_SCALE = 0.035         # Nới nhẹ ngưỡng theo khoảng cách (3.5 cm mỗi mét)
NEIGHBOR_WINDOW = 3         # Kiểm tra ±3 tia lân cận
MIN_NEIGHBORS = 1           # Xóa điểm nhiễu đơn lẻ


class LaserSpeckleFilter(Node):
    def __init__(self):
        super().__init__('laser_speckle_filter')
        self.sub_ = self.create_subscription(
            LaserScan,
            '/scan',
            self._scan_callback,
            qos_profile_sensor_data
        )
        self.pub_ = self.create_publisher(
            LaserScan,
            '/scan_filtered',
            qos_profile_sensor_data
        )

    def _scan_callback(self, msg: LaserScan):
        raw_ranges = msg.ranges
        n = len(raw_ranges)
        is_full_circle = abs(msg.angle_max - msg.angle_min) > 6.0

        valid = [False] * n
        for i, r in enumerate(raw_ranges):
            if math.isfinite(r) and MIN_RANGE_M <= r <= MAX_RANGE_M:
                valid[i] = True

        filtered = [float('inf')] * n

        for i in range(n):
            if not valid[i]:
                continue
            r1 = raw_ranges[i]
            cluster_r = max(BASE_CLUSTER_M, RANGE_SCALE * r1)
            max_dist_sq = cluster_r * cluster_r
            neighbors = 0
            for offset in range(-NEIGHBOR_WINDOW, NEIGHBOR_WINDOW + 1):
                if offset == 0:
                    continue
                j = i + offset
                if is_full_circle:
                    j %= n
                elif j < 0 or j >= n:
                    continue
                if not valid[j]:
                    continue
                r2 = raw_ranges[j]
                d_theta = offset * msg.angle_increment
                dist_sq = r1 * r1 + r2 * r2 - 2.0 * r1 * r2 * math.cos(d_theta)
                if dist_sq <= max_dist_sq:
                    neighbors += 1
                    if neighbors >= MIN_NEIGHBORS:
                        break
            if neighbors >= MIN_NEIGHBORS:
                filtered[i] = r1

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = MIN_RANGE_M
        out.range_max = MAX_RANGE_M
        out.ranges = filtered
        out.intensities = msg.intensities if len(msg.intensities) == n else []
        self.pub_.publish(out)


def main():
    rclpy.init()
    node = LaserSpeckleFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
