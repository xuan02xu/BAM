# 使用步驟（XH540-W270 馬達模型識別）

完整流程：**錄製資料 → 前處理 → 擬合參數 → 比較模型 → 匯出到模擬器**。
以下指令都在 repo 根目錄執行。

## 0. 安裝

```bash
pip install -e .
```

需要 Python 3、`optuna`、`numpy`、`matplotlib`（`pyproject.toml` 會一起裝）。
錄製 XH540 需要另外安裝 `rustypot`。

## 1. 硬體準備

- XH540-W270 接 U2D2，預設 port `/dev/ttyUSB0`，baudrate 4 Mbps，Operating Mode = 3（position），PWM Limit = 885
- 單擺測試台：馬達軸上裝擺臂，末端掛負重
- 錄製前先量好以下數值：
  - `--mass`：末端負重質量 [kg]
  - `--arm-mass`：擺臂質量 [kg]
  - `--length`：轉軸到負重的距離 [m]
  - `--vin`：實際供電電壓 [V]。**要填實際量到的電壓**，後面算扭矩、轉速都會用到。

## 2. 錄製資料（需要實機）

一次錄完所有 Kp × 軌跡組合。Kp 有 100/200/400/800 四種，軌跡有 `sin_sin`、`lift_and_drop`、`up_and_down`、`sin_time_square` 四種，總共 16 筆：

```bash
python3 -m bam.dynamixel.all_record \
    --motor xh540_w270 \
    --mass 1.5 --arm-mass 0.2 --length 0.15 \
    --vin 16.5 \
    --port /dev/ttyUSB0 \
    --logdir data_raw
```

上面的數值是目前這批資料用的設定，換了負重或擺臂要改成新的量測值。

只錄單一組合時：

```bash
python3 -m bam.dynamixel.record \
    --motor xh540_w270 --mass 1.5 --arm-mass 0.2 --length 0.15 \
    --vin 16.5 --kp 100 --trajectory sin_sin --logdir data_raw
```

**錄完確認：** `data_raw/` 下有 16 個 `.json`。

## 3. 檢查原始資料（選用）

```bash
python3 plot_raw.py
```

這一步會把每筆資料畫成圖存到 `plots/`，並印出取樣率、電壓和 `error_gain`。設定寫在 `plot_raw.py` 開頭。

**要看的地方：**
- 取樣率是否穩定，max gap 不要太大
- 電壓是否接近 `--vin`
- 預測 duty 跟實測 duty 是否吻合。這可以驗證 `XH540_KP_DIVISOR = 128`，目前資料推算的除數約 128～132。

## 4. 前處理

```bash
python3 -m bam.process --raw data_raw --logdir data_processed --dt 0.005
```

這一步會把資料重新取樣成固定時間間隔，輸出到 `data_processed/`。資料夾不存在時會自動建立。

## 5. 擬合 m1～m6

```bash
for m in m1 m2 m3 m4 m5 m6; do
    python3 -m bam.fit --actuator xh540_w270 --model $m \
        --logdir data_processed --validation_kp 200 \
        --output params/xh540_w270/$m.json --trials 10000
done
```

- `--validation_kp 200`：Kp=200 的資料不拿來訓練，只用來驗證，這樣可以看出模型有沒有 overfitting。選 200 是因為它夾在 100 和 400 中間，測的是內插能力。設成 `0` 就是全部資料都拿來訓練。
- `--workers N`：用 N 個平行 worker 加速
- 執行時終端機上會原地更新進度條、best score、validation score 和目前最佳參數
- 結果會定期寫入 `--output`，中途就能看；資料夾不存在時會自動建立

**六個模型的差別（只差在摩擦模型）：**

| 模型 | 摩擦模型 |
|---|---|
| m1 | 庫倫 + 黏滯摩擦 |
| m2 | m1 + Stribeck（靜止時摩擦較大） |
| m3 | m1 + 負載相關摩擦（齒輪箱受力越大，摩擦越大） |
| m4 | m3 + Stribeck |
| m5 | m4 + 方向性（馬達出力和外力反推用不同係數） |
| m6 | m5 + 二次項 |

## 6. 比較模型

```bash
python3 -m bam.mae --params params/xh540_w270 --logdir data_processed
```

這會算出每個模型在全部資料上的 MAE（模擬位置和實測位置的平均誤差）。加 `--json out.json` 可以把結果存成檔案。

目前資料的結果（mrad）：

| 模型 | 訓練集 | 驗證集 (Kp=200) |
|---|---|---|
| m1 | 10.84 | 13.83 |
| m2 | 10.56 | 13.77 |
| m3 | 6.95 | 6.79 |
| m4 | 6.44 | **6.70** |
| m5 | 6.45 | 7.34 |
| m6 | 6.39 | 6.80 |

**怎麼選：** 看驗證集，不要看訓練集。這顆馬達主要的效應是負載相關摩擦，加上之後（m3 以後）誤差大約減半。m4 的驗證集誤差最低，m5、m6 參數比較多，但驗證集沒有更好。

把模擬和實測畫在同一張圖上比較：

```bash
python3 -m bam.plot --actuator xh540_w270 --logdir data_processed \
    --params params/xh540_w270/m4.json --sim
```

## 7. 匯出到模擬器

### Isaac Lab

先修改 `to_isaaclab.py` 開頭的設定：

```python
PARAMS = "params/xh540_w270/m1.json"  # 用 m1
KP = 800      # 機器人上實際用的 Position P Gain
VIN = 16.5    # 機器人上的供電電壓
```

然後執行：

```bash
python3 to_isaaclab.py
```

程式會印出可以直接貼上的 `DCMotorCfg`：

```python
MOTOR_CFG = DCMotorCfg(
    joint_names_expr=[".*"],
    stiffness=67.2409,
    damping=2.52724,
    saturation_effort=14.6055,
    effort_limit=14.6055,
    velocity_limit=5.9421,
    armature=0.0355284,
    friction=0.163873,
)
```

注意事項：
- **要用 m1。** `DCMotorCfg` 能完整表達 m1 的馬達方程式（反電動勢、隨轉速下降的扭矩上限），但沒辦法表達 m3 以後的負載相關摩擦。
- `KP` 或 `VIN` 改了要重新執行，因為 stiffness、扭矩上限、速度上限都跟它們有關。
- `friction` 在 BAM 裡是庫倫摩擦扭矩 [Nm]，請確認你的 Isaac Lab 版本是怎麼把它傳給 PhysX 的。
- 沒有模擬 command delay（約 3.4 ms）。
- 建議訓練時對 stiffness、saturation_effort、friction 做 domain randomization。

### MuJoCo

```bash
python3 -m bam.to_mujoco --params params/xh540_w270/m1.json --kp 800 --vin 16.5
```

想用完整的 m3～m6，請用 `bam.mujoco.MujocoController`（CPU）或 `bam.mjlab.BamActuatorCfg`（GPU），說明見 `docs/usage/`。

## 資料夾說明

| 路徑 | 內容 |
|---|---|
| `data_raw/` | 原始錄製資料（被 `.gitignore` 排除，不上傳） |
| `data_processed/` | 前處理後的資料（被 `.gitignore` 排除） |
| `params/xh540_w270/` | 擬合出的 m1～m6 參數 |
| `plots/` | `plot_raw.py` 輸出的圖 |
| `to_isaaclab.py` | BAM 參數轉 Isaac Lab `DCMotorCfg` |

---

本專案改自 [Rhoban/bam](https://github.com/Rhoban/bam)，授權為 Apache-2.0（見 `LICENSE`）。
