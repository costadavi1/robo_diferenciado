"""Núcleo da odometria visual estéreo (sem dependência de ROS).

Pipeline (baseado em keyframes):
  1. Keyframe: detecta cantos (Shi-Tomasi) na imagem esquerda, encontra a
     correspondência na direita por KLT e triangula (Z = fx*B/d).
  2. Frames seguintes: rastreia os pontos com KLT (checagem forward-backward),
     estima a pose relativa ao keyframe por PnP + RANSAC + refinamento LM.
  3. Cria novo keyframe quando o movimento acumulado é grande ou quando restam
     poucos pontos rastreados.

Convenção: poses são do frame óptico da câmera esquerda (x direita, y baixo,
z à frente), relativas ao primeiro frame.
"""
from dataclasses import dataclass, fields
import numpy as np
import cv2


# --------------------------------------------------------------------------
# Utilitários de geometria
# --------------------------------------------------------------------------
def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float).ravel()
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def rpy_to_R(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def R_to_quat(R):
    """Matriz de rotação -> quaternion (x, y, z, w)."""
    tr = np.trace(R)
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def rot_angle(R):
    return float(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))


# --------------------------------------------------------------------------
# Parâmetros e resultado
# --------------------------------------------------------------------------
@dataclass
class VOParams:
    # detecção / estéreo
    max_features: int = 600
    quality_level: float = 0.01
    min_distance: int = 12
    min_disparity: float = 1.0       # px
    max_vertical_error: float = 1.5  # px (restrição epipolar, imagens retificadas)
    min_depth: float = 0.3           # m
    max_depth: float = 25.0          # m
    # KLT
    klt_win: int = 21
    klt_levels: int = 3
    fb_threshold: float = 1.0        # px (forward-backward)
    # PnP
    pnp_reproj_error: float = 2.0    # px
    pnp_iterations: int = 200
    min_inliers: int = 25
    # sanidade do movimento entre frames consecutivos
    max_step: float = 1.0            # m
    max_rotation_deg: float = 30.0   # graus
    # critérios de novo keyframe
    kf_min_tracked: int = 80
    kf_distance: float = 0.25        # m
    kf_angle_deg: float = 8.0        # graus


@dataclass
class StereoCamera:
    fx: float
    fy: float
    cx: float
    cy: float
    baseline: float  # m

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])


@dataclass
class VOResult:
    T_w_c: np.ndarray      # pose da câmera (frame óptico) relativa ao 1º frame
    tracking_ok: bool
    num_inliers: int
    new_keyframe: bool
    lost_frames: int


def param_names():
    return [f.name for f in fields(VOParams)]


# --------------------------------------------------------------------------
# Odometria visual
# --------------------------------------------------------------------------
class StereoVO:
    def __init__(self, cam: StereoCamera, params: VOParams = None):
        self.cam = cam
        self.p = params or VOParams()
        self.K = cam.K
        self.lk = dict(winSize=(self.p.klt_win, self.p.klt_win),
                       maxLevel=self.p.klt_levels,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        self.T_w_cur = np.eye(4)
        self.T_w_key = np.eye(4)
        self.prev_gray = None
        self.pts2d = np.empty((0, 2), np.float32)   # pontos 2D no frame anterior
        self.pts3d = np.empty((0, 3), np.float64)   # pontos 3D no frame do keyframe
        self.lost_frames = 0

    # ---------------------------------------------------------------- estéreo
    def _stereo_points(self, left, right):
        p, c = self.p, self.cam
        pts = cv2.goodFeaturesToTrack(left, p.max_features, p.quality_level,
                                      p.min_distance, blockSize=7)
        if pts is None or len(pts) == 0:
            return np.empty((0, 2), np.float32), np.empty((0, 3))
        pts = pts.astype(np.float32)
        pr, st, _ = cv2.calcOpticalFlowPyrLK(left, right, pts, None, **self.lk)
        pts, pr = pts.reshape(-1, 2), pr.reshape(-1, 2)
        disp = pts[:, 0] - pr[:, 0]
        dv = np.abs(pts[:, 1] - pr[:, 1])
        good = (st.ravel() == 1) & (disp > p.min_disparity) & (dv < p.max_vertical_error)
        disp_safe = np.where(good, disp, 1.0)
        Z = c.fx * c.baseline / disp_safe
        good &= (Z > p.min_depth) & (Z < p.max_depth)
        X = (pts[:, 0] - c.cx) * Z / c.fx
        Y = (pts[:, 1] - c.cy) * Z / c.fy
        pts3d = np.stack([X, Y, Z], axis=1)
        return pts[good].astype(np.float32), pts3d[good].astype(np.float64)

    def _make_keyframe(self, left, right):
        self.T_w_key = self.T_w_cur.copy()
        self.pts2d, self.pts3d = self._stereo_points(left, right)

    # --------------------------------------------------------- rastreamento
    def _track_and_estimate(self, cur):
        p = self.p
        if len(self.pts2d) < p.min_inliers:
            return False, 0
        p0 = self.pts2d.reshape(-1, 1, 2)
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, cur, p0, None, **self.lk)
        p0r, st2, _ = cv2.calcOpticalFlowPyrLK(cur, self.prev_gray, p1, None, **self.lk)
        fb = np.linalg.norm(p0 - p0r, axis=2).ravel()
        p1 = p1.reshape(-1, 2)
        h, w = cur.shape[:2]
        good = ((st1.ravel() == 1) & (st2.ravel() == 1) & (fb < p.fb_threshold)
                & (p1[:, 0] >= 0) & (p1[:, 0] < w) & (p1[:, 1] >= 0) & (p1[:, 1] < h))
        n_good = int(good.sum())
        if n_good < p.min_inliers:
            return False, n_good

        obj = np.ascontiguousarray(self.pts3d[good])
        img = np.ascontiguousarray(p1[good].astype(np.float64))
        ok, rvec, tvec, inl = cv2.solvePnPRansac(
            obj, img, self.K, None, iterationsCount=p.pnp_iterations,
            reprojectionError=p.pnp_reproj_error, confidence=0.999,
            flags=cv2.SOLVEPNP_EPNP)
        if not ok or inl is None or len(inl) < p.min_inliers:
            return False, 0 if inl is None else len(inl)
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], self.K, None, rvec, tvec)

        R, _ = cv2.Rodrigues(rvec)
        T_cur_key = make_T(R, tvec)                 # X_cur = R X_key + t
        T_w_new = self.T_w_key @ inv_T(T_cur_key)
        delta = inv_T(self.T_w_cur) @ T_w_new       # movimento desde o frame anterior
        if (np.linalg.norm(delta[:3, 3]) > p.max_step or
                np.degrees(rot_angle(delta[:3, :3])) > p.max_rotation_deg):
            return False, len(inl)

        self.T_w_cur = T_w_new
        self.pts2d = img[inl].astype(np.float32)    # mantém só os inliers
        self.pts3d = obj[inl]
        return True, len(inl)

    # ------------------------------------------------------------------ API
    def process(self, left, right):
        """left/right: imagens uint8 em escala de cinza (retificadas)."""
        if self.prev_gray is None:
            self._make_keyframe(left, right)
            self.prev_gray = left
            return VOResult(self.T_w_cur.copy(), len(self.pts2d) >= self.p.min_inliers,
                            len(self.pts2d), True, 0)

        ok, n_in = self._track_and_estimate(left)
        new_kf = False
        if not ok:
            self.lost_frames += 1
            new_kf = True            # pose mantida; recomeça a partir deste frame
        else:
            self.lost_frames = 0
            T_key_cur = inv_T(self.T_w_key) @ self.T_w_cur
            if (n_in < self.p.kf_min_tracked
                    or np.linalg.norm(T_key_cur[:3, 3]) > self.p.kf_distance
                    or np.degrees(rot_angle(T_key_cur[:3, :3])) > self.p.kf_angle_deg):
                new_kf = True
        if new_kf:
            self._make_keyframe(left, right)
        self.prev_gray = left
        return VOResult(self.T_w_cur.copy(), ok, n_in, new_kf, self.lost_frames)
