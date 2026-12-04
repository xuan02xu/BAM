# 使用步驟（XH540-W270 摩擦模型識別）

完整流程：**錄製資料 → 前處理 → 擬合參數 → 檢查結果**。
以下指令都在 repo 根目錄執行。

## 0. 安裝

```bash
pip install -e .
```

需要 Python 3、`dynamixel_sdk`、`optuna`、`numpy`、`matplotlib`（`pyproject.toml` 會一起裝）。

## 1. 硬體準備

- XH540-W270 馬達接 U2D2，預設 port `/dev/ttyUSB0`
- 單擺測試台：馬達軸上裝擺臂，末端掛負重
- 量好三個數值，錄製時要填：
  - `--mass`：末端負重質量 [kg]
  - `--arm-mass`：擺臂質量 [kg]
  - `--length`：轉軸到負重的距離 [m]
- 量供電電壓，填進 `--vin` [V]

## 2. 錄製資料（需要實機）

一次錄完所有 Kp × 軌跡組合。XH540 的 Kp 是 100/200/400/800，軌跡是 `sin_sin`、`lift_and_drop`、`up_and_down`、`sin_time_square`，總共 16 筆：

```bash
python3 -m bam.dynamixel.all_record \
    --motor xh540_w270 \
    --mass 1.5 --arm-mass 0.2 --length 0.15 \
    --vin 16.5 \
    --port /dev/ttyUSB0 \
    --logdir data_raw
```

上面的數值是目前 `data_raw/` 那批資料用的設定，換了負重或擺臂要改成新的量測值。

只錄單一組合時：

```bash
python3 -m bam.dynamixel.record \
    --motor xh540_w270 --mass 1.5 --arm-mass 0.2 --length 0.15 \
    --vin 16.5 --kp 100 --trajectory sin_sin --logdir data_raw
```

**錄完確認：** `data_raw/` 下每個組合各有一個 `.json`，總共 16 個。

## 3. 檢查原始資料（選用）

```bash
python3 plot_raw.py
```

這一步會把 `data_raw/` 裡每筆資料畫成圖存到 `plots/`，並印出取樣率、電壓和擬合出的 `error_gain`。
設定寫在 `plot_raw.py` 開頭（`DATA_DIRS`、`KP_DIVISOR`、`SHOW` 等）。

**要看的地方：**
- 取樣率是否穩定，max gap 不要太大
- 電壓是否接近 `--vin`
- 預測 duty 跟實測 duty 是否吻合

## 4. 前處理

```bash
python3 -m bam.process --raw data_raw --logdir data_processed
```

這一步會把資料重新取樣到固定時間間隔（預設 `--dt 0.005`），結果放到 `data_processed/`。

## 5. 擬合摩擦模型

```bash
python3 -m bam.fit \
    --actuator xh540_w270 \
    --model m6 \
    --logdir data_processed \
    --validation_kp 800 \
    --output params/xh540_w270/m6.json \
    --trials 100000
```

- `--model`：`m1` ~ `m6`，m6 最完整
- `--validation_kp 800`：Kp=800 的資料不拿來訓練，只用來驗證，可以看出有沒有 overfitting
- `--workers N`：用 N 個平行 worker 加速
- 跑的過程中會定期寫入 output 檔，中途就能看結果

一次擬合全部模型來比較：

```bash
for model in m1 m2 m3 m4 m5 m6; do
    python3 -m bam.fit --actuator xh540_w270 --model $model \
        --logdir data_processed --validation_kp 800 \
        --output params/xh540_w270/$model.json --trials 100000
done
```

**怎麼選模型：** 挑 validation MAE 最低、參數量又可以接受的那個。

## 6. 檢查擬合結果

```bash
python3 -m bam.plot --actuator xh540_w270 --logdir data_processed \
    --params params/xh540_w270/m6.json --sim
```

這會把模擬跟實測畫在同一張圖上比較。`--params` 可以一次給多個檔案，用來比較不同模型。

## 7. 在 MuJoCo 中使用

詳見 `docs/usage/`（`mujoco_cpu.rst`、`mjlab_gpu.rst`），或線上文件 https://bam.readthedocs.io/en/latest/ 。

## 資料夾說明

| 路徑 | 內容 |
|---|---|
| `data_raw/` | 原始錄製資料（被 `.gitignore` 排除，未上傳） |
| `data_raw.zip` | 較早一批（2026-11-06）的原始資料 |
| `data_processed/` | 前處理後的資料（被 `.gitignore` 排除） |
| `params/xh540_w270/` | 擬合出的 m1 ~ m6 參數 |
| `plots/` | `plot_raw.py` 輸出的圖 |
