#!/usr/bin/env python3
"""Nó ROS 2 de odometria visual estéreo (Gazebo Fortress + ROS 2 Humble).

Assina: imagens esquerda/direita (sincronizadas) e camera_info.
Publica: nav_msgs/Odometry, nav_msgs/Path, (opcional) TF odom->base_link e
         imagem de debug com as features rastreadas.
"""
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import message_filters
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from vo_core import (StereoVO, StereoCamera, VOParams, param_names, make_T, inv_T,
                      rpy_to_R, R_to_quat)

# Rotação fixa do frame óptico (x dir, y baixo, z frente) para o frame de corpo
# da câmera (x frente, y esquerda, z cima), convenção REP-103.
R_BODY_OPT = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])


def to_gray(msg: Image):
    """Image -> uint8 cinza, sem cv_bridge."""
    ch = {'mono8': 1, '8UC1': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(msg.encoding)
    if ch is None:
        return None
    buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    buf = buf[:, :msg.width * ch]
    if ch == 1:
        return np.ascontiguousarray(buf)
    img = buf.reshape(msg.height, msg.width, ch)
    code = {'rgb8': cv2.COLOR_RGB2GRAY, 'bgr8': cv2.COLOR_BGR2GRAY,
            'rgba8': cv2.COLOR_RGBA2GRAY, 'bgra8': cv2.COLOR_BGRA2GRAY}[msg.encoding]
    return cv2.cvtColor(np.ascontiguousarray(img), code)


def bgr_to_msg(bgr, header):
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = bgr.tobytes()
    return msg


class StereoVONode(Node):
    def __init__(self):
        super().__init__('stereo_visual_odometry')

        # ---------------- parâmetros
        d = self.declare_parameter
        d('left_image_topic', '/stereo/left/image_raw')
        d('left_info_topic', '/stereo/left/camera_info')
        d('right_image_topic', '/stereo/right/image_raw')
        d('right_info_topic', '/stereo/right/camera_info')
        d('odom_topic', '/stereo_vo/odom')
        d('path_topic', '/stereo_vo/path')
        d('odom_frame', 'odom')
        d('base_frame', 'base_link')
        d('publish_tf', False)
        d('publish_debug_image', True)
        d('planar_motion', False)       # robô terrestre: força z=0, roll=pitch=0
        d('baseline', 0.12)              # m; <=0 => usa P[0,3] do camera_info direito
        d('cam_xyz', [0.15, 0.12, 0.22])   # posição da câmera esquerda em base_link
        d('cam_rpy', [0.0, -0.35, 0.0])   # orientação (corpo, x à frente) em base_link
        d('sync_slop', 0.02)
        d('pose_cov_xy', 0.02)
        d('pose_cov_yaw', 0.02)
        for f in VOParams.__dataclass_fields__.values():
            d(f.name, f.default)

        g = lambda n: self.get_parameter(n).value
        self.vo_params = VOParams(**{n: g(n) for n in param_names()})
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.publish_tf = g('publish_tf')
        self.planar = g('planar_motion')
        self.baseline_param = float(g('baseline'))
        self.pose_cov_xy, self.pose_cov_yaw = g('pose_cov_xy'), g('pose_cov_yaw')

        # T_base_cam: pose do frame óptico da câmera esquerda em base_link
        T_body_cam = make_T(rpy_to_R(*g('cam_rpy')), g('cam_xyz'))
        self.T_b_c = T_body_cam @ make_T(R_BODY_OPT, [0, 0, 0])
        self.T_c_b = inv_T(self.T_b_c)

        # ---------------- estado
        self.vo = None
        self.left_info = None
        self.right_info = None
        self.warned_distortion = False
        self.prev_T_b = None
        self.prev_stamp = None
        self.path = Path()
        self.path.header.frame_id = self.odom_frame
        self.last_path_xy = None

        # ---------------- comunicação
        self.create_subscription(CameraInfo, g('left_info_topic'), self._left_info_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, g('right_info_topic'), self._right_info_cb,
                                 qos_profile_sensor_data)
        sub_l = message_filters.Subscriber(self, Image, g('left_image_topic'),
                                           qos_profile=qos_profile_sensor_data)
        sub_r = message_filters.Subscriber(self, Image, g('right_image_topic'),
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [sub_l, sub_r], queue_size=10, slop=float(g('sync_slop')))
        self.sync.registerCallback(self._stereo_cb)

        self.odom_pub = self.create_publisher(Odometry, g('odom_topic'), 10)
        self.path_pub = self.create_publisher(Path, g('path_topic'), 10)
        self.debug_pub = (self.create_publisher(Image, '/stereo_vo/debug_image', 1)
                          if g('publish_debug_image') else None)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.get_logger().info('Odometria visual estéreo aguardando camera_info e imagens...')

    # ------------------------------------------------------------ camera_info
    def _left_info_cb(self, msg):
        self.left_info = msg
        self._try_init()

    def _right_info_cb(self, msg):
        self.right_info = msg
        self._try_init()

    def _try_init(self):
        if self.vo is not None or self.left_info is None:
            return
        P = np.array(self.left_info.p).reshape(3, 4)
        K = np.array(self.left_info.k).reshape(3, 3)
        M = P[:, :3] if P[0, 0] > 0 else K
        fx, fy, cx, cy = M[0, 0], M[1, 1], M[0, 2], M[1, 2]

        baseline = self.baseline_param
        if baseline <= 0.0 and self.right_info is not None:
            Pr = np.array(self.right_info.p).reshape(3, 4)
            if Pr[0, 0] > 0 and Pr[0, 3] < 0:
                baseline = -Pr[0, 3] / Pr[0, 0]
        if baseline <= 0.0:
            self.get_logger().warn(
                'Baseline desconhecido: o camera_info direito não tem Tx em P[0,3]. '
                "Defina o parâmetro 'baseline' (distância entre as câmeras no SDF).",
                throttle_duration_sec=5.0)
            return

        if any(abs(x) > 1e-6 for x in self.left_info.d) and not self.warned_distortion:
            self.get_logger().warn('camera_info tem distorção; o algoritmo assume imagens '
                                   'retificadas (sem distorção).')
            self.warned_distortion = True

        cam = StereoCamera(fx, fy, cx, cy, baseline)
        self.vo = StereoVO(cam, self.vo_params)
        self.get_logger().info(f'VO inicializada: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} '
                               f'cy={cy:.1f} baseline={baseline:.4f} m')

    # ----------------------------------------------------------- callback VO
    def _stereo_cb(self, lmsg: Image, rmsg: Image):
        if self.vo is None:
            return
        left, right = to_gray(lmsg), to_gray(rmsg)
        if left is None or right is None:
            self.get_logger().error(f'Encoding não suportado: {lmsg.encoding}',
                                    throttle_duration_sec=5.0)
            return

        res = self.vo.process(left, right)
        if res.lost_frames > 0:
            self.get_logger().warn(f'Rastreamento perdido ({res.lost_frames} frames); '
                                   f'pose mantida.', throttle_duration_sec=2.0)

        # pose da base: T_b0_bk = T_b_c * T_c0_ck * T_c_b
        T_b = self.T_b_c @ res.T_w_c @ self.T_c_b
        if self.planar:
            yaw = math.atan2(T_b[1, 0], T_b[0, 0])
            T_b = make_T(rpy_to_R(0, 0, yaw), [T_b[0, 3], T_b[1, 3], 0.0])

        stamp = lmsg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9

        # velocidade no frame da base (child_frame)
        vlin, vang = np.zeros(3), np.zeros(3)
        if self.prev_T_b is not None and t > self.prev_stamp + 1e-6:
            dt = t - self.prev_stamp
            delta = inv_T(self.prev_T_b) @ T_b
            rvec, _ = cv2.Rodrigues(delta[:3, :3])
            vlin, vang = delta[:3, 3] / dt, rvec.ravel() / dt
        self.prev_T_b, self.prev_stamp = T_b, t

        self._publish(stamp, T_b, vlin, vang, res)
        if self.debug_pub is not None and self.debug_pub.get_subscription_count() > 0:
            self._publish_debug(lmsg.header, left, res)

    # ------------------------------------------------------------ publicação
    def _publish(self, stamp, T_b, vlin, vang, res):
        q = R_to_quat(T_b[:3, :3])
        pos = T_b[:3, 3]

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, pos)
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = map(float, q)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, vlin)
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = map(float, vang)

        # covariância: aumenta quando o rastreamento falha / há poucos inliers
        scale = 1.0 if res.tracking_ok else 100.0
        scale *= max(1.0, 100.0 / max(res.num_inliers, 1))
        cov = [0.0] * 36
        for i in (0, 7, 14):
            cov[i] = self.pose_cov_xy * scale
        for i in (21, 28, 35):
            cov[i] = self.pose_cov_yaw * scale
        odom.pose.covariance = cov
        odom.twist.covariance = cov
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, pos)
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = map(float, q)
            self.tf_broadcaster.sendTransform(tf)

        # path (decimado a cada 5 cm)
        xy = (float(pos[0]), float(pos[1]))
        if self.last_path_xy is None or math.hypot(xy[0] - self.last_path_xy[0],
                                                   xy[1] - self.last_path_xy[1]) > 0.05:
            ps = PoseStamped()
            ps.header = odom.header
            ps.pose = odom.pose.pose
            self.path.poses.append(ps)
            self.path.header.stamp = stamp
            self.path_pub.publish(self.path)
            self.last_path_xy = xy

    def _publish_debug(self, header, left, res):
        img = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        for u, v in self.vo.pts2d:
            cv2.circle(img, (int(u), int(v)), 3, (0, 255, 0), -1)
        txt = f"inliers={res.num_inliers} {'KF' if res.new_keyframe else ''} " \
              f"{'OK' if res.tracking_ok else 'LOST'}"
        cv2.putText(img, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        self.debug_pub.publish(bgr_to_msg(img, header))


def main(args=None):
    rclpy.init(args=args)
    node = StereoVONode()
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
