#!/usr/bin/env python3
import math

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class StaticTFBroadcaster(Node):
    def __init__(self):
        super().__init__('static_tf_broadcaster')
        self.declare_parameter('config_file', '')
        path = self.get_parameter('config_file').get_parameter_value().string_value
        self.prefix = self.declare_parameter('frame.prefix', '').value
        base_frame = self.declare_parameter('frame.base', 'base_link').value
        mount_pose = self.declare_parameter('mount.pose', '').value

        with open(path) as f:
            config = yaml.safe_load(f)

        br = StaticTransformBroadcaster(self)
        transforms = []

        mount = config.get('mount')
        if mount and mount_pose:
            values = [float(v) for v in mount_pose.replace(',', ' ').split()]
            if len(values) != 6:
                raise ValueError(f'mount.pose needs x,y,z,roll,pitch,yaw, got "{mount_pose}"')
            q = quat_from_rpy(*values[3:])
            offset = mount.get('offset', {'x': 0.0, 'y': 0.0, 'z': 0.0})
            dx, dy, dz = rotate(q, (offset['x'], offset['y'], offset['z']))
            transforms.append(self.make_transform(
                base_frame, mount['child_frame'],
                (values[0] + dx, values[1] + dy, values[2] + dz), q))

        for t in config['static_transforms']:
            tr, rot = t['translation'], t['rotation']
            transforms.append(self.make_transform(
                t['parent_frame'], t['child_frame'],
                (tr['x'], tr['y'], tr['z']),
                (rot['x'], rot['y'], rot['z'], rot['w'])))

        br.sendTransform(transforms)
        self.get_logger().info(f'Published {len(transforms)} static transforms from {path}')

    def make_transform(self, parent, child, translation, rotation):
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.prefix + parent
        msg.child_frame_id = self.prefix + child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = translation
        (msg.transform.rotation.x, msg.transform.rotation.y,
         msg.transform.rotation.z, msg.transform.rotation.w) = rotation
        return msg


def main():
    rclpy.init()
    node = StaticTFBroadcaster()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
