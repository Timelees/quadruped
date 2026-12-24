"""Gazebo forward-left-up cloud to noisy D430 optical coordinates, simulation only."""
import sys
from array import array
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields


class DepthCloud(Node):
    def __init__(self, params, seed):
        super().__init__('d430_sim')
        self.p = params
        self.rng = np.random.default_rng(seed)
        self.out = self.create_publisher(PointCloud2, '/d430/depth/points', 1)
        self.create_subscription(PointCloud2, '/depth_camera/points', self.convert,
                                 qos_profile_sensor_data)

    def convert(self, msg):
        if msg.header.frame_id != 'D435_camera_link' or msg.is_bigendian:
            raise ValueError(f'Unexpected Gazebo cloud frame or byte order: {msg.header.frame_id}')
        dtype = dtype_from_fields(msg.fields, point_step=msg.point_step)
        pts = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                         strides=(msg.row_step, msg.point_step))
        # Use a 3x3 stride to bound CPU cost. Only the mapper consumes this cloud.
        pts = pts[::3, ::3].copy()
        p = self.p
        z = pts['x'].copy()
        valid = np.isfinite(z) & (z >= p['cutoff_min_depth']) & (z <= p['cutoff_max_depth'])
        if not np.any(valid):
            return  # No observation. Let the controller expire the previous map.
        z[~valid] = np.nan
        sigma = (p['normal_factor_a'] + p['normal_factor_b']*(z-p['normal_factor_c'])**2
                 + p['normal_factor_d']*z**p['normal_factor_e'])
        # Preserve each ray when perturbing range. Model mm quantization and
        # 1% random missing returns; no texture or multipath model.
        depth = np.round(z + sigma*self.rng.standard_normal(z.shape, dtype=np.float32), 3)
        depth[self.rng.random(z.shape, dtype=np.float32) < .01] = np.nan
        scale = depth/z
        pts['x'] = -pts['y']*scale
        pts['y'] = -pts['z']*scale
        pts['z'] = depth
        msg.header.frame_id = 'd430_depth_optical_frame'
        msg.height, msg.width = pts.shape
        msg.row_step = msg.width*msg.point_step
        msg.is_dense = False
        msg.data = array("B", pts.tobytes())
        self.out.publish(msg)


if __name__ == '__main__':
    with open(sys.argv[1]) as f:
        params = yaml.safe_load(f)['sensor_processor']['ros__parameters']
    rclpy.init(args=[])
    node = DepthCloud(params, int(sys.argv[2]))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
