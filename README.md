# Slimy_HMR2_VNCCS

HMR2 が出力する `keypoints_3d` を、VNCCS PoseStudio 用の Pose JSON に変換する ComfyUI カスタムノードです。

---

## できること

HMR2（人体姿勢推定AI）が推定した3Dキーポイントを読み込み、PoseStudio のマネキンに合ったボーン回転値（Euler角）を自動生成します。
---

## 使い方

1. HMR2ノードの出力（`keypoints_json`）をこのノードの入力に接続します
2. ノードを実行すると、画面上のテキストエリアに変換結果が表示されます
3. **Export VNCCS PoseData** ボタンを押すと、PoseStudio に読み込める Pose JSON ファイルをダウンロードできます

### 出力ソケット

| ソケット名 | 内容 |
|---|---|
| `VNCCS_POSE` | PoseStudio用クリーンなPose JSON |
| `debug_json` | デバッグ情報（KPf座標）込みの全データ |

---

## 処理の流れ

```
HMR2 keypoints_3d (SMPL座標系)
    ↓ fit_kp_to_mannequin()
fittedKP（マネキン空間に正規化した棒人形座標）
    ↓ convert_fitted_to_pose()
Pose JSON（PoseStudio用ボーン回転値 + modelRotation）
```

---

## 座標系

HMR2とPoseStudioでは座標系が異なります。変換時に自動的に補正されます。

| 座標系 | X | Y | Z |
|---|---|---|---|
| SMPL KP（HMR2出力） | 右 | 下 | カメラから遠ざかる |
| マネキン（PoseStudio） | 右 | 上 | カメラから遠ざかる |

変換式: `v_mq = [vx, -vy, -vz]`

---

## 技術詳細

### Step 1: fit_kp_to_mannequin()

HMR2の生キーポイントをマネキン空間に正規化します。

1. **座標系変換** — Y・Z反転
2. **均一スケール** — `smpl_scale = マネキン身長 / SMPL基準身長(1.5m)` をXYZ全軸に適用
3. **平行移動** — pelvisをマネキンのApose位置に合わせて全身を移動
4. **hip_raw保存** — 生KPのhip位置を `right_hip_raw` / `left_hip_raw` として保存（pelvis前後判定に使用）
5. **ボーン長正規化** — 肩/hip起点でマネキンのボーン長に合わせてリスケール
6. **clavicle補完** — SMPLにclavicle KPがないため、pelvis-neck直線の85%点からX方向にオフセットして補完

---

### Step 2: convert_fitted_to_pose()

fittedKPをもとに、各ボーンのローカル回転を計算します。

#### ボーン階層

```
pelvis
├── thigh_r → calf_r
├── thigh_l → calf_l
└── spine_03
    ├── neck_01 → head
    ├── clavicle_r → upperarm_r → lowerarm_r
    └── clavicle_l → upperarm_l → lowerarm_l
```

#### pelvis回転

KPの2D配置を忠実に反映する方式。重力前提は持たない。

```
right   = (left_hip_raw - right_hip_raw) を正規化
up      = pelvis → neck 方向（right成分を除去して直交化）
forward = cross(right, up)  ← 骨盤三角形の巻き順で前後を決定
```

ApoaseのRest基準（`PELVIS_REST_ROT`）との差分をローカル回転として出力。X軸に -19度の補正オフセットを適用済み。

#### spine_03回転

`compute_spine03_rotation()` でワールド回転行列を直接計算。

```
right   = (left_shoulder - right_shoulder) を正規化
up      = spine_03(FK位置) → mid_shoulder 方向（right成分を除去）
forward = cross(right, up)  ← pelvis_forwardで前後の符号を決定
```

ローカル回転 = `pelvis_world_q.inv * spine03_world_q`

#### neck_01回転

```
target = mid_ear(KPf) - head_forward * HEAD_PIVOT_OFFSET
```

`HEAD_PIVOT_OFFSET`（デフォルト: 0.65）で後頭部寄りの点をターゲットにすることで、頭部が前に飛び出すのを抑制する。

ローカル回転 = `spine03_world_q.inv * neck01_world_q`

#### head回転

顔KP（nose / right_ear / left_ear）からワールド回転行列を計算。

```
right   = left_ear → right_ear
forward = pivot → nose（pivotはmid_earから後方にHEAD_PIVOT_OFFSETずらした点）
up      = cross(forward, right)
```

`HEAD_X_OFFSET`（デフォルト: 12.0）をX回転に加算して下向き補正を適用。
ローカル回転 = `neck01_world_q.inv * head_world_q`

#### clavicle / upperarm / lowerarm / thigh / calf（共通FK）

```
currentDir = Apose時のボーン方向（現在のworld_qで回転済み）
targetDir  = FK起点位置 → fittedKP の末端KP 方向
deltaQ     = currentDir → targetDir の最短回転
newWorldQ  = deltaQ * currentBoneWorldQ
localQ     = parentWorldQ.inv * newWorldQ
```

#### modelRotation

`global_orient`（SMPLの全体向き行列）から人体の前方向をマネキン空間に変換し、カメラ正面（-Z）とのY軸角度差を `modelRotation[1]` として出力。

---

### 調整用定数

コード上部で以下の定数を変更することでキャリブレーションできます。

| 定数 | デフォルト | 説明 |
|---|---|---|
| `HEAD_PIVOT_OFFSET` | `0.65` | neck_01のターゲットを後頭部方向にずらす量（マネキンスケール）。大きいほど首が後ろに倒れる |
| `HEAD_X_OFFSET` | `12.0` | headボーンのX回転補正（度）。正の値ほど下を向く |

---

## 出力 JSON フォーマット

```json
{
  "type": "single_pose",
  "version": "1.0",
  "bones": {
    "pelvis":     [rx, ry, rz],
    "thigh_r":    [rx, ry, rz],
    "thigh_l":    [rx, ry, rz],
    "calf_r":     [rx, ry, rz],
    "calf_l":     [rx, ry, rz],
    "spine_03":   [rx, ry, rz],
    "neck_01":    [rx, ry, rz],
    "head":       [rx, ry, rz],
    "clavicle_r": [rx, ry, rz],
    "clavicle_l": [rx, ry, rz],
    "upperarm_r": [rx, ry, rz],
    "upperarm_l": [rx, ry, rz],
    "lowerarm_r": [rx, ry, rz],
    "lowerarm_l": [rx, ry, rz]
  },
  "modelRotation": [0, Y, 0]
}
```

`bones` の値は Three.js XYZ order の Euler 角（度）。

---

## マネキン定義（Apose実測値）

```python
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
```

マネキンのモデルを変更した場合はこの値を実測値に更新してください。値が古いままだとボーン回転がずれます。

---

## 既知の限界

- **thigh / calf** — FKのみのため、大きな膝曲げはIKが必要で精度が落ちる
- **clavicle** — KPがないためApose位置から補完。肩の上下動が大きいポーズでは誤差が出る
- **pelvis X・Z回転** — KP配置から計算するため、強い前傾・横傾きポーズでは誤差が出る
- **twist自由度** — 各ボーンのtwist（捻り）は未解決。後段IKでの補正を想定
- **顔向き** — HMR2のZ方向精度が低いため、顔の前後方向（Z）には誤差が出やすい
