"""One camera's depth -> filtered map-frame points. Pure numpy (tested without ROS). Each camera has its OWN instance, intrinsics and pose."""
import numpy as np

from . import cloud_ops as C


def depth_msg_to_array(height, width, encoding, data):
    """sensor_msgs/Image fields -> (array, depth_scale_to_metres). 32FC1 is metres; 16UC1 is raw units (scale applied by the caller)."""
    if encoding == '32FC1':
        return np.frombuffer(data, np.float32).reshape(height, width), 1.0
    if encoding == '16UC1':
        return np.frombuffer(data, np.uint16).reshape(height, width), None
    raise ValueError('unsupported depth encoding %r' % encoding)


class CameraPipeline:
    def __init__(self, name, cfg, depth_scale_m_per_unit=0.001):
        """cfg = mapping.yaml mapping.per_camera (+ ground) dictionaries merged: stride,min_range_m,max_range_m,voxel_filter_m,outlier_removal,floor_z_m,band_m."""
        self.name, self.cfg, self.unit = name, cfg, depth_scale_m_per_unit

    def process(self, depth, K, R_map_cam, t_map_cam, scale=1.0):
        """depth: array; K=(fx,fy,cx,cy) of THIS camera's depth image; (R,t) = pose of the depth OPTICAL frame in the map frame.
        Returns dict: points_map (filtered, all), hit_mask (not ground), origin (sensor position in map), valid_fraction, n_raw."""
        c = self.cfg
        fx, fy, cx, cy = K
        pts, vf = C.depth_to_points(depth, fx, fy, cx, cy, stride=c['stride'], min_range=c['min_range_m'],
                                    max_range=c['max_range_m'], depth_scale=scale)
        n_raw = len(pts)
        pts = C.voxel_downsample(pts, c['voxel_filter_m'])            # in the camera frame: duplicates removed before the costly steps
        orr = c.get('outlier_removal', {})
        if orr.get('enabled', True):
            pts, _ = C.statistical_outlier_removal(pts, int(orr.get('k', 8)), float(orr.get('std_ratio', 2.0)))
        pm = C.transform_points(pts, R_map_cam, t_map_cam)            # the ONLY place points change frame: camera -> map via this camera's pose
        return {'points_map': pm, 'hit_mask': C.ground_mask(pm, c['floor_z_m'], c['band_m']) if len(pm) else np.zeros(0, bool),
                'origin': np.asarray(t_map_cam, float), 'valid_fraction': vf, 'n_raw': n_raw}
