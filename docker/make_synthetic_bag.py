#!/usr/bin/env python3
"""Generate a synthetic Azure-Kinect-like DVI rosbag for the DVI mapping system demo.

The public Bunker DVI dataset share is offline, so this script renders a textured
8 x 6 x 3 m box room seen by a moving depth-visual-inertial sensor and writes:
  /k4a/imu                        sensor_msgs/Imu          200 Hz (noisy, unbiased)
  /k4a/rgb/image_raw/compressed   sensor_msgs/CompressedImage 15 Hz, 640x360 JPEG
  /k4a/points2                    sensor_msgs/PointCloud2  15 Hz, x,y,z,rgb (depth frame)
plus a ground-truth file (npz) with the IMU/body pose at every image stamp.

Extrinsics (camera/depth -> IMU) are those of config/azure-kinect.yaml (orthonormalised),
intrinsics are the half-resolution ones of docker/synthetic_k4a.yaml.
"""
import argparse
import numpy as np
import cv2
import rosbag
import rospy
from sensor_msgs.msg import Imu, CompressedImage, PointCloud2, PointField
from std_msgs.msg import Header
from sensor_msgs import point_cloud2
from scipy.spatial.transform import Rotation as Rot

# scipy 1.3 (Ubuntu 20.04) only has as_dcm/from_dcm
if not hasattr(Rot, 'as_matrix'):
    Rot.as_matrix = Rot.as_dcm
    Rot.from_matrix = Rot.from_dcm

W, H = 640, 360
FX, FY, CX, CY = 303.2365417480469, 303.2070922851562, 319.0253295898438, 183.7191467285156
R_IC_RAW = np.array([0.00126084, 0.114868, -0.99338, -0.999999, -0.000837242, -0.00136605,
                     -0.000988615, 0.99338, 0.114867]).reshape(3, 3)
U_, _, Vt_ = np.linalg.svd(R_IC_RAW)
R_IC = U_ @ Vt_
T_IC = np.array([-0.0510614, 0.00310264, 0.00160977])
ROOM_MIN = np.array([-4.0, -3.0, 0.0])
ROOM_MAX = np.array([4.0, 3.0, 3.0])
G = 9.81
T0 = 1000.0       # bag start time (s)
STATIC = 3.0      # initial static period for IMU initialisation (s), overridable with --static
RAMP = 3.0        # smooth ramp-in of the motion (s), overridable with --ramp
TEX_BLUR = 2.5    # texture blur sigma (texels of 1 cm), --tex_blur
EXC = 0.0         # amplitude (m) of extra high-frequency translational excitation, --exc


def smoother(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (x * (6 * x - 15) + 10)


def body_pose(t):
    """IMU (body) pose in world: returns (R_wb, p_wb)."""
    tau = max(t - STATIC, 0.0)
    s = smoother(tau / RAMP)
    p = np.array([0.0, 0.0, 1.5]) + s * np.array([1.5 * np.sin(0.5 * tau) + EXC * np.sin(2.3 * tau),
                                                  1.0 * np.sin(0.7 * tau) + EXC * np.sin(1.9 * tau + 1.0),
                                                  0.2 * np.sin(0.9 * tau) + EXC * np.sin(2.7 * tau + 2.0)])
    yaw = s * (0.25 * tau + 0.3 * np.sin(1.1 * tau))
    pitch = s * 0.15 * np.sin(0.8 * tau)
    roll = s * 0.10 * np.sin(1.3 * tau)
    # base orientation: Azure Kinect IMU z axis points down when the camera looks horizontally
    R0 = Rot.from_euler('x', np.pi).as_matrix()
    R = Rot.from_euler('zyx', [yaw, pitch, roll]).as_matrix() @ R0
    return R, p


def imu_sample(t):
    h = 1e-4
    Ra, _ = body_pose(t - h)
    Rb, _ = body_pose(t + h)
    w = Rot.from_matrix(Ra.T @ Rb).as_rotvec() / (2 * h)
    h2 = 1e-3
    _, p0 = body_pose(t - h2)
    R1, p1 = body_pose(t)
    _, p2 = body_pose(t + h2)
    acc_w = (p2 - 2 * p1 + p0) / (h2 * h2)
    f_b = R1.T @ (acc_w + np.array([0.0, 0.0, G]))
    return w, f_b


def make_texture(rng, w_m, h_m, res=100):
    """Random rectangles / circles / lines texture, res pixels per metre."""
    tw, th = int(w_m * res), int(h_m * res)
    img = np.full((th, tw), 128, np.uint8)
    n = int(w_m * h_m * 12)
    for _ in range(n):
        c = int(rng.integers(0, 256))
        kind = rng.integers(0, 3)
        x, y = int(rng.integers(0, tw)), int(rng.integers(0, th))
        if kind == 0:
            sx, sy = int(rng.integers(8, 40)), int(rng.integers(8, 40))
            cv2.rectangle(img, (x, y), (x + sx, y + sy), c, -1)
        elif kind == 1:
            cv2.circle(img, (x, y), int(rng.integers(5, 25)), c, -1)
        else:
            cv2.line(img, (x, y), (x + int(rng.integers(-60, 60)), y + int(rng.integers(-60, 60))), c, 3)
    img = cv2.GaussianBlur(img, (0, 0), TEX_BLUR)   # band-limit the texture to limit aliasing at grazing angles
    return img


class Room:
    # faces: (axis, bound value, (u axis, v axis))
    FACES = [(0, ROOM_MIN[0], (1, 2)), (0, ROOM_MAX[0], (1, 2)),
             (1, ROOM_MIN[1], (0, 2)), (1, ROOM_MAX[1], (0, 2)),
             (2, ROOM_MIN[2], (0, 1)), (2, ROOM_MAX[2], (0, 1))]

    def __init__(self, seed=0, res=100):
        rng = np.random.default_rng(seed)
        self.res = res
        size = ROOM_MAX - ROOM_MIN
        self.tex = []
        for ax, _, (ua, va) in self.FACES:
            self.tex.append(make_texture(rng, size[ua], size[va], res))
        # vertical atlas with a 2 px gap
        self.offsets = []
        wmax = max(t.shape[1] for t in self.tex)
        y = 0
        for t in self.tex:
            self.offsets.append(y)
            y += t.shape[0] + 2
        self.atlas = np.zeros((y, wmax), np.uint8)
        for t, o in zip(self.tex, self.offsets):
            self.atlas[o:o + t.shape[0], :t.shape[1]] = t
        self.colors = np.array([[200, 120, 120], [120, 200, 120], [120, 120, 200],
                                [200, 200, 120], [200, 120, 200], [120, 200, 200]], np.float32) / 200.0
        uu, vv = np.meshgrid(np.arange(W), np.arange(H))
        self.rays_c = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu, dtype=float)], -1).reshape(-1, 3)

    def render(self, R_wc, p_wc):
        d = self.rays_c @ R_wc.T                        # ray directions in world (not normalised, z_c = 1)
        with np.errstate(divide='ignore', invalid='ignore'):
            t_max = np.where(d > 0, (ROOM_MAX - p_wc) / d, (ROOM_MIN - p_wc) / d)
        t_max[~np.isfinite(t_max)] = np.inf
        axis = np.argmin(t_max, axis=1)
        tz = t_max[np.arange(len(d)), axis]             # = depth along optical axis (z_c), since rays have z_c = 1
        hit = p_wc + d * tz[:, None]
        sign = np.take_along_axis(d, axis[:, None], 1)[:, 0] > 0
        face = axis * 2 + sign.astype(int)
        mapx = np.zeros(len(d), np.float32)
        mapy = np.zeros(len(d), np.float32)
        for f, (ax, _, (ua, va)) in enumerate(self.FACES):
            m = face == f
            mapx[m] = (hit[m, ua] - ROOM_MIN[ua]) * self.res
            mapy[m] = (hit[m, va] - ROOM_MIN[va]) * self.res + self.offsets[f]
        gray = cv2.remap(self.atlas, mapx.reshape(H, W), mapy.reshape(H, W), cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_REPLICATE)
        return gray, tz.reshape(H, W), face.reshape(H, W)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/synthetic_dvi.bag')
    ap.add_argument('--gt', default='/tmp/synthetic_dvi_gt.npz')
    ap.add_argument('--duration', type=float, default=40.0)
    ap.add_argument('--cam_hz', type=float, default=15.0)
    ap.add_argument('--imu_hz', type=float, default=200.0)
    ap.add_argument('--cloud_step', type=int, default=4, help='pixel subsampling of the depth cloud')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--static', type=float, default=STATIC)
    ap.add_argument('--ramp', type=float, default=RAMP)
    ap.add_argument('--exc', type=float, default=EXC)
    ap.add_argument('--tex_blur', type=float, default=TEX_BLUR)
    a = ap.parse_args()
    globals()['STATIC'], globals()['RAMP'], globals()['EXC'] = a.static, a.ramp, a.exc
    globals()['TEX_BLUR'] = a.tex_blur

    rng = np.random.default_rng(a.seed + 1)
    room = Room(a.seed)
    bag = rosbag.Bag(a.out, 'w')
    acc_n, gyr_n = 0.02, 0.002

    n_imu = int(a.duration * a.imu_hz) + 1
    for i in range(n_imu):
        t = i / a.imu_hz
        w, f = imu_sample(t)
        w = w + rng.normal(0, gyr_n, 3)
        f = f + rng.normal(0, acc_n, 3)
        m = Imu()
        m.header.stamp = rospy.Time.from_sec(T0 + t)
        m.header.frame_id = 'imu_link'
        m.orientation.w = 1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = f
        bag.write('/k4a/imu', m, m.header.stamp)

    fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
              PointField('z', 8, PointField.FLOAT32, 1), PointField('rgb', 12, PointField.FLOAT32, 1)]
    n_cam = int(a.duration * a.cam_hz)
    gt_t, gt_p, gt_q = [], [], []
    vv, uu = np.mgrid[0:H:a.cloud_step, 0:W:a.cloud_step]
    for k in range(n_cam):
        t = (k + 0.5) / a.cam_hz
        R_wb, p_wb = body_pose(t)
        R_wc = R_wb @ R_IC
        p_wc = p_wb + R_wb @ T_IC
        gray, depth, face = room.render(R_wc, p_wc)
        img = gray.astype(np.float32) + rng.normal(0, 2.0, gray.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        stamp = rospy.Time.from_sec(T0 + t)
        ci = CompressedImage()
        ci.header.stamp = stamp
        ci.header.frame_id = 'rgb_camera_link'
        ci.format = 'bgr8; jpeg compressed bgr8'
        ci.data = cv2.imencode('.jpg', cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
        bag.write('/k4a/rgb/image_raw/compressed', ci, stamp)

        # depth cloud in the depth(=rgb) camera frame, 5 mm range noise
        z = depth[vv, uu] + rng.normal(0, 0.005, vv.shape)
        x = (uu - CX) / FX * z
        y = (vv - CY) / FY * z
        g = gray[vv, uu].astype(np.float32)
        col = (room.colors[face[vv, uu]] * g[..., None]).clip(0, 255).astype(np.uint32)
        rgb = (col[..., 0] << 16) | (col[..., 1] << 8) | col[..., 2]
        rgbf = rgb.astype(np.uint32).view(np.float32)
        pts = np.stack([x.ravel(), y.ravel(), z.ravel(), rgbf.ravel()], -1).astype(np.float32)
        hdr = Header(stamp=stamp, frame_id='depth_camera_link')
        pc = point_cloud2.create_cloud(hdr, fields, pts.tolist())
        bag.write('/k4a/points2', pc, stamp)

        gt_t.append(T0 + t)
        gt_p.append(p_wb)
        gt_q.append(Rot.from_matrix(R_wb).as_quat())
        if k % 100 == 0:
            print('[gen] frame %d/%d' % (k, n_cam), flush=True)
    bag.close()
    np.savez(a.gt, t=np.array(gt_t), p=np.array(gt_p), q=np.array(gt_q))
    L = np.sum(np.linalg.norm(np.diff(np.array(gt_p), axis=0), axis=1))
    print('[gen] wrote %s: %d IMU, %d images, %d clouds, trajectory length %.1f m' % (a.out, n_imu, n_cam, n_cam, L))


if __name__ == '__main__':
    main()
