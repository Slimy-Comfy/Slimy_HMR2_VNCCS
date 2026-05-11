"""
Slimy_HMR2_VNCCS — HMR2 keypoints_3d → PoseStudio Pose JSON Converter

【処理の流れ】

  HMR2 keypoints_3d (SMPL座標系)
      ↓ fit_kp_to_mannequin()
  fittedKP (マネキン空間に正規化した棒人形)
      ↓ convert_fitted_to_pose()
  pose JSON (PoseStudio用ボーン回転値)

【座標系】
  SMPL KP座標系: X右, Y下, Z奥（カメラから遠ざかる方向）
  マネキン座標系: X右, Y上, Z奥
  変換: v_mq = [vx, -vy, -vz]

【pelvis回転の計算方針】
  2D KPレイアウトの配置を忠実に反映する。重力前提は持たない。
    right   = (left_hip - right_hip) をXZ平面に投影
              （横向きポーズでもX・Z傾きが出ない）
    up      = pelvis → neck の方向
              （頭が下なら逆立ちとして-Y方向になる）
    forward = 骨盤三角形の巻き順（法線）で前後を決定

【FK計算方針】
  PoseStudio fitMannequinToHMR2() に準拠:
    1. Aposeにリセット（各ボーンworld_q = pelvis回転を継承）
    2. currentDir = Apose時のボーン方向（world_qで回転済み）
    3. targetDir  = fittedKP の parent→child 方向
    4. deltaQ     = currentDir → targetDir の最短回転
    5. newWorldQ  = deltaQ * currentBoneWorldQ
    6. localQ     = parentWorldQ.inv * newWorldQ
  clavicleはKPにないため neck→shoulder 方向で代替（PoseStudio方式）

【modelRotation】
  global_orient から人体の前方向を計算し、カメラ正面（-Z）との
  Y軸角度差を modelRotation[1] として出力する。
  PoseStudioで読み込んだとき、このY回転を適用することで
  元の2D画像のカメラアングルが再現しやすくなる。

【既知の限界】
  - thigh/calf: FKのみのためIKが必要な大きな膝曲げは精度が落ちる
  - clavicle: KPがないため neck→shoulder 方向で近似
  - pelvis X・Z回転: KP配置から計算するため前傾・横傾きポーズでは誤差あり
"""

import json
import math
import numpy as np


# ============================================================
# Math utilities
# ============================================================

def normalize(v):
    v = np.array(v, dtype=float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-8 else np.array([0., 1., 0.])


def quat_from_vecs(a, b):
    """2ベクトル間の最短回転クォータニオン"""
    a = normalize(a)
    b = normalize(b)
    dot = float(np.clip(np.dot(a, b), -1., 1.))
    if dot > 0.9999:
        return np.array([0., 0., 0., 1.])
    if dot < -0.9999:
        perp = np.array([1., 0., 0.]) if abs(a[0]) < 0.9 else np.array([0., 1., 0.])
        axis = normalize(np.cross(a, perp))
        return np.array([axis[0], axis[1], axis[2], 0.])
    axis = normalize(np.cross(a, b))
    half = math.acos(dot) / 2
    s = math.sin(half)
    return np.array([axis[0]*s, axis[1]*s, axis[2]*s, math.cos(half)])


def quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ])


def quat_inv(q):
    x, y, z, w = q
    return np.array([-x, -y, -z, w])


def quat_normalize(q):
    n = np.linalg.norm(q)
    return q / n if n > 1e-8 else np.array([0., 0., 0., 1.])


def quat_rotate_vec(q, v):
    qv = np.array([v[0], v[1], v[2], 0.])
    return quat_mul(quat_mul(q, qv), quat_inv(q))[:3]


def rot_to_quat(R):
    trace = R[0,0] + R[1,1] + R[2,2]
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.)
        w = 0.25 / s
        x = (R[2,1] - R[1,2]) * s
        y = (R[0,2] - R[2,0]) * s
        z = (R[1,0] - R[0,1]) * s
    elif R[0,0] > R[1,1] and R[0,0] > R[2,2]:
        s = 2. * math.sqrt(1. + R[0,0] - R[1,1] - R[2,2])
        w = (R[2,1] - R[1,2]) / s
        x = 0.25 * s
        y = (R[0,1] + R[1,0]) / s
        z = (R[0,2] + R[2,0]) / s
    elif R[1,1] > R[2,2]:
        s = 2. * math.sqrt(1. + R[1,1] - R[0,0] - R[2,2])
        w = (R[0,2] - R[2,0]) / s
        x = (R[0,1] + R[1,0]) / s
        y = 0.25 * s
        z = (R[1,2] + R[2,1]) / s
    else:
        s = 2. * math.sqrt(1. + R[2,2] - R[0,0] - R[1,1])
        w = (R[1,0] - R[0,1]) / s
        x = (R[0,2] + R[2,0]) / s
        y = (R[1,2] + R[2,1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_to_euler_xyz(q):
    """クォータニオン → XYZ Euler角（度、Three.js XYZ order対応）
    
    Three.js の Euler XYZ order は Intrinsic XYZ (R = Rx * Ry * Rz) に対応する。
    Three.js Euler.js setFromRotationMatrix XYZ case:
        ey = asin(m[0,2])
        ex = atan2(-m[1,2], m[2,2])
        ez = atan2(-m[0,1], m[0,0])
    """
    x, y, z, w = q
    m = np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
        [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)],
    ])
    ey = math.asin(max(-1., min(1., m[0, 2])))
    if abs(m[0, 2]) < 0.9999999:
        ex = math.atan2(-m[1, 2], m[2, 2])
        ez = math.atan2(-m[0, 1], m[0, 0])
    else:
        ex = math.atan2(m[2, 1], m[1, 1])
        ez = 0.
    return [math.degrees(ex), math.degrees(ey), math.degrees(ez)]


# ============================================================
# マネキン定義（PoseStudio Apose実測値）
# ============================================================

MANNEQUIN_APOSE = {
    'pelvis':         [ 0.000,  7.362,  0.397],
    'right_hip':      [-0.817,  7.088,  0.492],
    'left_hip':       [ 0.817,  7.088,  0.492],
    'right_knee':     [-1.116,  3.834,  0.673],
    'left_knee':      [ 1.116,  3.834,  0.673],
    'right_ankle':    [-1.328,  0.560,  0.254],
    'left_ankle':     [ 1.328,  0.560,  0.254],
    'spine_01':       [ 0.000,  7.639,  0.082],
    'spine_02':       [ 0.000,  8.143,  0.208],
    'spine_03':       [ 0.000,  8.758,  0.322],
    'right_clavicle': [-0.211, 10.697,  0.422],
    'left_clavicle':  [ 0.211, 10.697,  0.422],
    'right_shoulder': [-1.242, 10.503,  0.404],
    'left_shoulder':  [ 1.242, 10.503,  0.404],
    'right_elbow':    [-2.549,  9.042,  0.351],
    'left_elbow':     [ 2.549,  9.042,  0.351],
    'right_wrist':    [-3.517,  8.094,  1.653],
    'left_wrist':     [ 3.517,  8.094,  1.653],
    'neck_01':        [ 0.000, 11.263,  0.282],
    'head':           [ 0.000, 12.144,  0.572],
}

def _bone_len(a, b):
    return float(np.linalg.norm(
        np.array(MANNEQUIN_APOSE[b]) - np.array(MANNEQUIN_APOSE[a])
    ))

MANNEQUIN_BONE_LEN = {
    'clavicle_r': _bone_len('right_clavicle', 'right_shoulder'),
    'clavicle_l': _bone_len('left_clavicle',  'left_shoulder'),
    'upperarm_r': _bone_len('right_shoulder', 'right_elbow'),
    'upperarm_l': _bone_len('left_shoulder',  'left_elbow'),
    'lowerarm_r': _bone_len('right_elbow',    'right_wrist'),
    'lowerarm_l': _bone_len('left_elbow',     'left_wrist'),
    'thigh_r':    _bone_len('right_hip',      'right_knee'),
    'thigh_l':    _bone_len('left_hip',       'left_knee'),
    'calf_r':     _bone_len('right_knee',     'right_ankle'),
    'calf_l':     _bone_len('left_knee',      'left_ankle'),
}

MANNEQUIN_TRUNK_LEN = float(np.linalg.norm(
    np.array(MANNEQUIN_APOSE['neck_01']) - np.array(MANNEQUIN_APOSE['pelvis'])
))


# ============================================================
# ボーン定義
# ============================================================

KP_PAIRS = [
    ('thigh_r',    'right_hip',      'right_knee'),
    ('thigh_l',    'left_hip',       'left_knee'),
    ('calf_r',     'right_knee',     'right_ankle'),
    ('calf_l',     'left_knee',      'left_ankle'),
    ('clavicle_r', 'right_clavicle', 'right_shoulder'),
    ('clavicle_l', 'left_clavicle',  'left_shoulder'),
    ('upperarm_r', 'right_shoulder', 'right_elbow'),
    ('upperarm_l', 'left_shoulder',  'left_elbow'),
    ('lowerarm_r', 'right_elbow',    'right_wrist'),
    ('lowerarm_l', 'left_elbow',     'left_wrist'),
]

KP_PAIR_DICT = {bone: (p, c) for bone, p, c in KP_PAIRS}

PARENT = {
    'thigh_r':        'pelvis',
    'thigh_l':        'pelvis',
    'calf_r':         'thigh_r',
    'calf_l':         'thigh_l',
    'spine_03':       'pelvis',
    'neck_01':        'spine_03',
    'clavicle_r':     'spine_03',
    'clavicle_l':     'spine_03',
    'upperarm_r':     'clavicle_r',
    'upperarm_l':     'clavicle_l',
    'right_shoulder': 'clavicle_r',
    'left_shoulder':  'clavicle_l',
    'lowerarm_r':     'upperarm_r',
    'lowerarm_l':     'upperarm_l',
}

PROCESS_ORDER = [
    'thigh_r', 'thigh_l',
    'calf_r',  'calf_l',
    'spine_03',
    'neck_01',
    'clavicle_r', 'clavicle_l',
    'upperarm_r', 'upperarm_l',
    'lowerarm_r', 'lowerarm_l',
]

# Apose時の各ボーン方向（parent → child の正規化ベクトル）
MANNEQUIN_REST_DIR = {
    bone: normalize(
        np.array(MANNEQUIN_APOSE[c]) - np.array(MANNEQUIN_APOSE[p])
    )
    for bone, p, c in KP_PAIRS
}


# ============================================================
# Step 1: 生KP → fittedKP（マネキン空間に正規化した棒人形）
# ============================================================

def fit_kp_to_mannequin(kp_raw: dict) -> dict:
    SMPL_REFERENCE_HEIGHT = 1.5

    mannequin_height = float(
        MANNEQUIN_APOSE['head'][1] -
        (MANNEQUIN_APOSE['right_ankle'][1] + MANNEQUIN_APOSE['left_ankle'][1]) / 2
    )
    smpl_scale = mannequin_height / SMPL_REFERENCE_HEIGHT

    kp_world = {
        k: np.array([v[0], -v[1], -v[2]], dtype=float)
        for k, v in kp_raw.items()
    }

    kp_fitted = {
        k: np.array([v[0]*smpl_scale, v[1]*smpl_scale, v[2]*smpl_scale])
        for k, v in kp_world.items()
    }

    mannequin_pelvis = np.array(MANNEQUIN_APOSE['pelvis'])
    offset = mannequin_pelvis - kp_fitted['pelvis']
    kp_fitted = {k: v + offset for k, v in kp_fitted.items()}

    kp_fitted['mid_shoulder'] = (
        kp_fitted['right_shoulder'] + kp_fitted['left_shoulder']
    ) / 2

    _spine_top  = kp_fitted['neck'] if 'neck' in kp_fitted else (
        kp_fitted['right_shoulder'] + kp_fitted['left_shoulder']
    ) / 2
    _spine_85 = kp_fitted['pelvis'] + 0.85 * (_spine_top - kp_fitted['pelvis'])
    _clav_x   = abs(MANNEQUIN_APOSE['right_clavicle'][0])
    kp_fitted['right_clavicle'] = np.array([_spine_85[0] - _clav_x, _spine_85[1], _spine_85[2]])
    kp_fitted['left_clavicle']  = np.array([_spine_85[0] + _clav_x, _spine_85[1], _spine_85[2]])

    kp_fitted['right_hip_raw'] = kp_fitted['right_hip'].copy()
    kp_fitted['left_hip_raw']  = kp_fitted['left_hip'].copy()

    _rescale_chain(kp_fitted,
        joints=['right_shoulder', 'right_elbow'],
        bone_lens=[MANNEQUIN_BONE_LEN['upperarm_r']])
    _rescale_chain(kp_fitted,
        joints=['left_shoulder', 'left_elbow'],
        bone_lens=[MANNEQUIN_BONE_LEN['upperarm_l']])
    _rescale_chain(kp_fitted,
        joints=['right_hip', 'right_knee'],
        bone_lens=[MANNEQUIN_BONE_LEN['thigh_r']])
    _rescale_chain(kp_fitted,
        joints=['left_hip', 'left_knee'],
        bone_lens=[MANNEQUIN_BONE_LEN['thigh_l']])

    for elbow_key, wrist_key, bone_len in [
        ('right_elbow', 'right_wrist', MANNEQUIN_BONE_LEN['lowerarm_r']),
        ('left_elbow',  'left_wrist',  MANNEQUIN_BONE_LEN['lowerarm_l']),
    ]:
        vec = kp_fitted[wrist_key] - kp_fitted[elbow_key]
        length = np.linalg.norm(vec)
        if length > 1e-8:
            kp_fitted[wrist_key] = kp_fitted[elbow_key] + (vec / length) * bone_len

    for knee_key, ankle_key, bone_len in [
        ('right_knee', 'right_ankle', MANNEQUIN_BONE_LEN['calf_r']),
        ('left_knee',  'left_ankle',  MANNEQUIN_BONE_LEN['calf_l']),
    ]:
        vec = kp_fitted[ankle_key] - kp_fitted[knee_key]
        length = np.linalg.norm(vec)
        if length > 1e-8:
            kp_fitted[ankle_key] = kp_fitted[knee_key] + (vec / length) * bone_len

    return kp_fitted


def _rescale_chain(kp_fitted, joints, bone_lens):
    for p_name, c_name, target_len in zip(joints[:-1], joints[1:], bone_lens):
        if p_name not in kp_fitted or c_name not in kp_fitted:
            continue
        p_pos = kp_fitted[p_name]
        vec = kp_fitted[c_name] - p_pos
        current_len = np.linalg.norm(vec)
        if current_len < 1e-8:
            continue
        kp_fitted[c_name] = p_pos + (vec / current_len) * target_len


# ============================================================
# Step 2: fittedKP → pose JSON
# ============================================================

def compute_pelvis_rotation(kp: dict) -> np.ndarray:
    rh = kp.get('right_hip_raw', kp['right_hip'])
    lh = kp.get('left_hip_raw',  kp['left_hip'])
    pelvis = kp['pelvis']

    right = normalize(lh - rh)

    v1 = rh - pelvis
    v2 = lh - pelvis
    forward = normalize(np.cross(v1, v2))

    up = normalize(np.cross(forward, right))

    if up[1] < 0:
        up      = -up
        forward = -forward

    right   = normalize(np.cross(up, forward))
    forward = normalize(np.cross(right, up))

    return np.column_stack([right, up, forward])


_apose_pelvis_kp = {k: np.array(v) for k, v in MANNEQUIN_APOSE.items()}
_apose_pelvis_kp['right_hip_raw'] = np.array(MANNEQUIN_APOSE['right_hip'])
_apose_pelvis_kp['left_hip_raw']  = np.array(MANNEQUIN_APOSE['left_hip'])
_apose_pelvis_kp['right_knee']    = np.array(MANNEQUIN_APOSE['right_knee'])
_apose_pelvis_kp['left_knee']     = np.array(MANNEQUIN_APOSE['left_knee'])
PELVIS_REST_ROT = compute_pelvis_rotation(_apose_pelvis_kp)


def compute_spine03_rotation(kp: dict, spine03_world_pos: np.ndarray = None,
                              pelvis_forward: np.ndarray = None) -> np.ndarray:
    rs = kp['right_shoulder']
    ls = kp['left_shoulder']
    mid_sh = kp.get('mid_shoulder', (rs + ls) / 2)

    if spine03_world_pos is not None:
        sp3 = spine03_world_pos
    else:
        sp3 = kp.get('spine_03', kp['pelvis'])

    right = normalize(ls - rs)

    up_vec = mid_sh - sp3
    up_vec = up_vec - right * np.dot(up_vec, right)
    up = normalize(up_vec)

    forward = normalize(np.cross(right, up))

    if pelvis_forward is not None and np.dot(forward, pelvis_forward) < 0:
        forward = -forward

    up      = normalize(np.cross(forward, right))
    right   = normalize(np.cross(up, forward))

    return np.column_stack([right, up, forward])


_apose_kp2 = {k: np.array(v) for k, v in MANNEQUIN_APOSE.items()}
_apose_kp2['right_hip_raw'] = np.array(MANNEQUIN_APOSE['right_hip'])
_apose_kp2['left_hip_raw']  = np.array(MANNEQUIN_APOSE['left_hip'])
_apose_kp2['mid_shoulder']  = (
    np.array(MANNEQUIN_APOSE['right_shoulder']) + np.array(MANNEQUIN_APOSE['left_shoulder'])
) / 2
_apose_R_p       = compute_pelvis_rotation(_apose_kp2)
_apose_pelvis_wq = quat_normalize(rot_to_quat(_apose_R_p))
_apose_pelvis_fwd = quat_rotate_vec(_apose_pelvis_wq, np.array([0., 0., 1.]))
_apose_sp3_offset = np.array(MANNEQUIN_APOSE['spine_03']) - np.array(MANNEQUIN_APOSE['pelvis'])
_apose_sp3_pos    = np.array(MANNEQUIN_APOSE['pelvis']) + quat_rotate_vec(_apose_pelvis_wq, _apose_sp3_offset)
SPINE03_REST_ROT = compute_spine03_rotation(
    _apose_kp2,
    spine03_world_pos=_apose_sp3_pos,
    pelvis_forward=_apose_pelvis_fwd,
)


# 頭の下向き補正オフセット（度）。正の値ほど下を向く。
HEAD_X_OFFSET = 12.0
# 頭の回転中心を耳中点から後方にずらすオフセット（マネキンスケール）
# 耳→鼻の距離が約1.0。正の値ほど後頭部寄りになる。
HEAD_PIVOT_OFFSET = 0.65


def compute_head_rotation(kp: dict) -> np.ndarray:
    for key in ('nose', 'right_ear', 'left_ear'):
        if key not in kp:
            return None

    nose      = kp['nose']
    right_ear = kp['right_ear']
    left_ear  = kp['left_ear']
    mid_ear   = (right_ear + left_ear) / 2

    right   = normalize(left_ear - right_ear)
    forward_raw = normalize(nose - mid_ear)
    pivot   = mid_ear - forward_raw * HEAD_PIVOT_OFFSET
    forward = normalize(nose - pivot)
    forward = normalize(forward - right * np.dot(forward, right))
    up      = normalize(np.cross(forward, right))
    right   = normalize(np.cross(up, forward))

    return np.column_stack([right, up, forward])


_hn    = np.array(MANNEQUIN_APOSE['neck_01'])
_hd    = np.array(MANNEQUIN_APOSE['head'])
_h_up  = normalize(_hd - _hn)
_h_fwd = normalize(np.array([0., 0., 1.]))
_h_fwd = normalize(_h_fwd - _h_up * np.dot(_h_fwd, _h_up))
_h_r   = normalize(np.cross(_h_up, _h_fwd))
_h_fwd = normalize(np.cross(_h_r, _h_up))
HEAD_REST_ROT = np.column_stack([_h_r, _h_up, _h_fwd])


def convert_fitted_to_pose(kp_fitted: dict, global_orient: list = None) -> dict:
    identity = np.array([0., 0., 0., 1.])
    bones = {}

    R_current      = compute_pelvis_rotation(kp_fitted)
    R_diff         = PELVIS_REST_ROT.T @ R_current

    _a_corr = math.radians(-19.0)
    _cx_c, _sx_c = math.cos(_a_corr), math.sin(_a_corr)
    _Rx_corr = np.array([[1.,0.,0.],[0.,_cx_c,-_sx_c],[0.,_sx_c,_cx_c]])
    R_diff_corr    = _Rx_corr @ R_diff
    pelvis_q       = quat_normalize(rot_to_quat(R_diff_corr))
    pelvis_world_q = quat_normalize(rot_to_quat(R_current))

    pelvis_euler = quat_to_euler_xyz(pelvis_q)
    if any(abs(e) > 0.05 for e in pelvis_euler):
        bones['pelvis'] = [round(e, 4) for e in pelvis_euler]

    _CLAV_APOSE_DIR = {
        'clavicle_r': normalize(
            np.array(MANNEQUIN_APOSE['right_shoulder']) - np.array(MANNEQUIN_APOSE['right_clavicle'])
        ),
        'clavicle_l': normalize(
            np.array(MANNEQUIN_APOSE['left_shoulder']) - np.array(MANNEQUIN_APOSE['left_clavicle'])
        ),
    }
    BONE_JOINT_KP = {
        'thigh_r':    'right_hip',
        'thigh_l':    'left_hip',
        'calf_r':     'right_knee',
        'calf_l':     'left_knee',
        'spine_03':   'spine_03',
        'neck_01':    'neck_01',
        'clavicle_r': 'right_clavicle',
        'clavicle_l': 'left_clavicle',
        'upperarm_r': 'right_shoulder',
        'upperarm_l': 'left_shoulder',
        'lowerarm_r': 'right_elbow',
        'lowerarm_l': 'left_elbow',
    }
    BONE_TIP_KP = {
        'thigh_r':    'right_knee',
        'thigh_l':    'left_knee',
        'calf_r':     'right_ankle',
        'calf_l':     'left_ankle',
        'spine_03':   'mid_shoulder',
        'neck_01':    'neck',
        'clavicle_r': 'right_shoulder',
        'clavicle_l': 'left_shoulder',
        'upperarm_r': 'right_elbow',
        'upperarm_l': 'left_elbow',
        'lowerarm_r': 'right_wrist',
        'lowerarm_l': 'left_wrist',
    }

    bone_world_quats = {'pelvis': pelvis_world_q}
    for bone in PROCESS_ORDER:
        bone_world_quats[bone] = bone_world_quats.get(PARENT[bone], identity).copy()

    pelvis_apose = np.array(MANNEQUIN_APOSE['pelvis'])
    joint_world_pos = {'pelvis': kp_fitted['pelvis']}
    for bone in PROCESS_ORDER:
        if PARENT.get(bone) == 'pelvis':
            joint_kp = BONE_JOINT_KP[bone]
            apose_offset = np.array(MANNEQUIN_APOSE[joint_kp]) - pelvis_apose
            joint_world_pos[bone] = kp_fitted['pelvis'] + quat_rotate_vec(pelvis_world_q, apose_offset)

    for bone in PROCESS_ORDER:
        parent_world_q       = bone_world_quats.get(PARENT[bone], identity)
        current_bone_world_q = bone_world_quats[bone]

        if bone not in joint_world_pos:
            parent_bone  = PARENT.get(bone)
            parent_pos   = joint_world_pos.get(parent_bone, kp_fitted['pelvis'])
            joint_kp     = BONE_JOINT_KP[bone]
            parent_jkp   = BONE_JOINT_KP.get(parent_bone, 'pelvis') if parent_bone else 'pelvis'
            apose_offset = (
                np.array(MANNEQUIN_APOSE[joint_kp])
                - np.array(MANNEQUIN_APOSE[parent_jkp] if parent_jkp in MANNEQUIN_APOSE else MANNEQUIN_APOSE['pelvis'])
            )
            joint_world_pos[bone] = parent_pos + quat_rotate_vec(parent_world_q, apose_offset)

        tip_kp = BONE_TIP_KP[bone]
        if tip_kp not in kp_fitted:
            continue

        if bone == 'spine_03':
            pelvis_forward = quat_rotate_vec(pelvis_world_q, np.array([0., 0., 1.]))
            R_sp3      = compute_spine03_rotation(
                kp_fitted,
                spine03_world_pos=joint_world_pos[bone],
                pelvis_forward=pelvis_forward,
            )
            new_world_q = quat_normalize(rot_to_quat(R_sp3))
            local_q     = quat_normalize(quat_mul(quat_inv(pelvis_world_q), new_world_q))
            bone_world_quats[bone] = new_world_q
            for child_bone in PROCESS_ORDER:
                if PARENT.get(child_bone) == 'spine_03':
                    bone_world_quats[child_bone] = new_world_q.copy()
                    child_joint_kp = BONE_JOINT_KP[child_bone]
                    child_offset = (
                        np.array(MANNEQUIN_APOSE[child_joint_kp])
                        - np.array(MANNEQUIN_APOSE['spine_03'])
                    )
                    joint_world_pos[child_bone] = joint_world_pos[bone] + quat_rotate_vec(new_world_q, child_offset)
            euler = quat_to_euler_xyz(local_q)
            if any(abs(e) > 0.05 for e in euler):
                bones[bone] = [round(e, 4) for e in euler]
            continue

        if bone == 'neck_01':
            if 'neck' in kp_fitted and 'nose' in kp_fitted and 'right_ear' in kp_fitted and 'left_ear' in kp_fitted:
                _neck01_rest_dir = normalize(
                    np.array(MANNEQUIN_APOSE['neck_01']) - np.array(MANNEQUIN_APOSE['spine_03'])
                )
                neck01_pos   = joint_world_pos[bone]
                mid_ear      = (kp_fitted['right_ear'] + kp_fitted['left_ear']) / 2
                head_forward = normalize(kp_fitted['nose'] - mid_ear)
                neck_target  = mid_ear - head_forward * HEAD_PIVOT_OFFSET
                target_dir   = normalize(neck_target - neck01_pos)
                current_dir  = quat_rotate_vec(current_bone_world_q, _neck01_rest_dir)
                delta_q      = quat_normalize(quat_from_vecs(current_dir, target_dir))
                new_world_q  = quat_normalize(quat_mul(delta_q, current_bone_world_q))
                local_q      = quat_normalize(quat_mul(quat_inv(parent_world_q), new_world_q))
                bone_world_quats[bone] = new_world_q
                euler = quat_to_euler_xyz(local_q)
                if any(abs(e) > 0.05 for e in euler):
                    bones[bone] = [round(e, 4) for e in euler]
            continue

        if bone in _CLAV_APOSE_DIR:
            tip_kp_name  = BONE_TIP_KP[bone]
            target_dir  = normalize(kp_fitted[tip_kp_name] - joint_world_pos[bone])
            current_dir = quat_rotate_vec(current_bone_world_q, _CLAV_APOSE_DIR[bone])
            delta_q     = quat_normalize(quat_from_vecs(current_dir, target_dir))
            new_world_q = quat_normalize(quat_mul(delta_q, current_bone_world_q))
            local_q     = quat_normalize(quat_mul(quat_inv(parent_world_q), new_world_q))
            bone_world_quats[bone] = new_world_q
            for child_bone in PROCESS_ORDER:
                if PARENT.get(child_bone) == bone:
                    bone_world_quats[child_bone] = new_world_q.copy()
                    child_joint_kp  = BONE_JOINT_KP[child_bone]
                    parent_joint_kp = BONE_JOINT_KP[bone]
                    child_offset = (
                        np.array(MANNEQUIN_APOSE[child_joint_kp])
                        - np.array(MANNEQUIN_APOSE[parent_joint_kp])
                    )
                    joint_world_pos[child_bone] = joint_world_pos[bone] + quat_rotate_vec(new_world_q, child_offset)
            euler = quat_to_euler_xyz(local_q)
            if any(abs(e) > 0.05 for e in euler):
                bones[bone] = [round(e, 4) for e in euler]
            continue

        joint_pos  = joint_world_pos[bone]
        target_dir = normalize(kp_fitted[tip_kp] - joint_pos)
        current_dir   = quat_rotate_vec(current_bone_world_q, MANNEQUIN_REST_DIR[bone])

        delta_q     = quat_normalize(quat_from_vecs(current_dir, target_dir))
        new_world_q = quat_normalize(quat_mul(delta_q, current_bone_world_q))
        local_q     = quat_normalize(quat_mul(quat_inv(parent_world_q), new_world_q))

        bone_world_quats[bone] = new_world_q

        for child_bone in PROCESS_ORDER:
            if PARENT.get(child_bone) == bone:
                bone_world_quats[child_bone] = new_world_q.copy()
                child_joint_kp  = BONE_JOINT_KP[child_bone]
                parent_joint_kp = BONE_JOINT_KP[bone]
                child_offset = (
                    np.array(MANNEQUIN_APOSE[child_joint_kp])
                    - np.array(MANNEQUIN_APOSE[parent_joint_kp])
                )
                joint_world_pos[child_bone] = (
                    joint_world_pos[bone] + quat_rotate_vec(new_world_q, child_offset)
                )

        euler = quat_to_euler_xyz(local_q)
        if any(abs(e) > 0.05 for e in euler):
            bones[bone] = [round(e, 4) for e in euler]

    R_head = compute_head_rotation(kp_fitted)
    if R_head is not None:
        R_head_diff  = HEAD_REST_ROT.T @ R_head
        head_local_q = quat_normalize(rot_to_quat(R_head_diff))
        head_world_q = quat_normalize(rot_to_quat(R_head))
        spine03_world_q = bone_world_quats.get('spine_03', pelvis_world_q)
        neck01_world_q  = bone_world_quats.get('neck_01', spine03_world_q)
        head_local_q = quat_normalize(quat_mul(quat_inv(neck01_world_q), head_world_q))
        head_euler   = quat_to_euler_xyz(head_local_q)
        head_euler[0] += HEAD_X_OFFSET
        if any(abs(e) > 0.05 for e in head_euler):
            bones['head'] = [round(e, 4) for e in head_euler]

    return {
        "type": "single_pose",
        "version": "1.0",
        "bones": bones,
        "modelRotation": [0, 0, 0],
        "debug_kp_fitted": {
            k: [round(float(x), 3) for x in v]
            for k, v in sorted(kp_fitted.items())
        },
    }


# ============================================================
# ComfyUI Node
# ============================================================

class HMR2ToPoseNode:
    CATEGORY = "Slimy/HMR2"

    @classmethod
    def INPUT_TYPES(cls):
        return {
            "required": {
                "keypoints_json": ("STRING", {"forceInput": True}),
            },
        }

    RETURN_TYPES  = ("STRING", "STRING")
    RETURN_NAMES  = ("VNCCS_POSE", "debug_json")
    FUNCTION      = "convert"
    OUTPUT_NODE   = True

    def convert(self, keypoints_json: str):
        try:
            data = json.loads(keypoints_json)
        except json.JSONDecodeError as e:
            msg = f"JSON パースエラー: {e}"
            return {"ui": {"text": [msg]}, "result": (msg, "{}")}

        person = data["people"][0] if "people" in data else data
        kp_raw = (
            person.get("keypoints_3d")
            or data.get("keypoints_3d")
            or {}
        )
        if not kp_raw and isinstance(data, dict) and "pelvis" in data:
            kp_raw = data

        if not kp_raw:
            msg = "エラー: keypoints_3d が見つかりません"
            return {"ui": {"text": [msg]}, "result": (msg, "{}")}

        kp_raw_np = {k: np.array(v, dtype=float) for k, v in kp_raw.items()}

        try:
            kp_fitted = fit_kp_to_mannequin(kp_raw_np)

            smpl_params   = person.get("smpl_params", {})
            global_orient = smpl_params.get("global_orient", [None])[0]

            pose = convert_fitted_to_pose(kp_fitted, global_orient=global_orient)

            # VNCCS_POSE: debug_kp_fitted を除いたクリーンなpose JSON
            pose_clean = {k: v for k, v in pose.items() if k != 'debug_kp_fitted'}
            result_json = json.dumps(pose_clean, indent=2, ensure_ascii=False)

            # debug_json: debug_kp_fitted込みの全データ
            debug_json = json.dumps(pose, indent=2, ensure_ascii=False)

            fitted_preview = json.dumps(
                {k: [round(float(x), 3) for x in v]
                 for k, v in sorted(kp_fitted.items())},
                indent=2, ensure_ascii=False
            )

            return {
                "ui": {
                    "text":          [result_json],
                    "input_preview": [fitted_preview],
                    "debug_json":    [debug_json],
                },
                "result": (result_json, debug_json),
            }

        except Exception as e:
            import traceback
            msg = f"変換エラー: {e}\n{traceback.format_exc()}"
            return {
                "ui": {"text": [msg], "input_preview": [keypoints_json]},
                "result": (msg, "{}"),
            }


NODE_CLASS_MAPPINGS = {
    "Slimy_HMR2_VNCCS": HMR2ToPoseNode,
}

NODE_DISPLAY_NAME_MAPPINGS = {
    "Slimy_HMR2_VNCCS": "Slimy_HMR2_VNCCS",
}