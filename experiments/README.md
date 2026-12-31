# 實驗封存與重現

每次從專案根目錄開始，啟用既有的 `ada-grasp-ctrl`。搜尋沒有隨機抽樣，種子不適用。由 A 至 K 的批次順序與版本號見 [研究紀錄](../research_log.md)。搜尋帳本已滿額，以下重跑範例供另行複驗。

## 單一候選

可用編號 001–500 的任一個 `policy.py`。以下取 V173，從原始紀錄讀取開發決策上限。即使策略沒有改動，不同的決策上限也會影響未達標時的終止狀態。

```bash
conda activate ada-grasp-ctrl
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
trial=experiments/173
limit=$(python -c 'import json,sys;print(json.load(open(sys.argv[1]))["decision_limit"])' "$trial/run.json")
out=$(mktemp -d)
nice -n 12 python -B run.py evaluate "$trial/policy.py" --decisions "$limit" --out "$out/check"
python -B replay.py "$out/check/replay.mp4" --run "$out/check"
```

## 已有證據

```bash
python -B experiments/verify.py
python -B experiments/summary.py K
python -B experiments/kinematics.py
```

這三項不積分物理步。`verify.py` 核對 500 回合的數值、檔案與兩組重現陣列，輸出見 [verify.txt](verify.txt)。`audit.py` 逐步分析指定的目錄，會在該目錄寫出 `audit.json`。以 `python -B experiments/audit.py experiments/final` 可再次產生凍結自驗摘要。

- `setup.json` 記錄套件、清單雜湊與環境檢查。`geometry.txt` 為獨立運動學資料上的中立姿勢和預張範圍，不含動力學回合。
- `results.jsonl` 每個版本一列。`i` 為編號，`group` 為批次，`h` 是最高提升量 m，`ok` 是數值達標，`valid` 排除異常。`xy` 是水平位移峰值 mm，`tilt` 以四元數最短角量測包含偏航的總旋轉峰值（度）。`depth` 是手塊接觸負距離最大幅值 mm，`peak` 是手塊單點合力峰值 N，`apeak` 是方塊每毫秒線速度差分的最大範數 m/s²，含初始落桌瞬態。`touch` 是接觸步數。`liftOff`、`gap`、`minF` 用提升超過 1 mm 篩選，分別記錄首次步號、無手接觸步數和最小向上合力。正式離桌判斷一律用桌面接觸旗標。`desk` 是手桌接觸列數。`start`、`finish` 為 Unix 秒。`progress.json` 含搜尋起訖。
- 每個三位編號目錄保留完整策略、參數、`run.json`、原始 `trajectory.npz` 和 `samples.f32`。NPZ 欄位依專案 README。後者為每 20 ms 加終點的獨立幾何量測，每幀 356 個小端 float32。前 8 項為時間、高度、最高提升量、速率、向上速度、手塊接觸數、垂直合力、桌面接觸，其後依模型索引存 29 個可見幾何的世界位置及列優先旋轉矩陣。所有評測與報告以原始 1 ms 雙精度軌跡為準。
- `B.txt` 至 `K.txt` 為批次標準輸出，依序為編號、狀態、步數、最大提升 mm、側移 mm、姿態偏轉度、接觸深度 mm、單點峰力 N、峰值加速度、提升逾 1 mm 後的最小向上力 N、接觸幾何編號集合。
- `final/` 是唯一凍結後自驗。已保存首次成功、代表失敗與凍結自驗影片，分別位於 `001/`、`173/`、`final/`。其他版本可直接由軌跡回放。
- `study.py` 使用原版 `verified_env`、`Lift.step` 及 `Trace`。開發程式順序執行，控制器只收到觀測副本。回合開始前重建模型、物理狀態與控制器。直接使用 `run.py evaluate` 進行凍結驗證。`freeze_winner.py` 保留首次凍結邏輯，拒絕覆蓋現有提交。

## 另建完整重現副本

以下是已執行批次的重建順序。只供另一次獨立研究使用，會另消耗 500 回合，原始封存不覆寫。程式重建固定的候選列表，無須重做當時的人工作業間隔。所有實際回合均使用檔案內的候選設定，牆鐘時間不會相同。

```bash
work=$(mktemp -d)
mkdir "$work/experiments"
cp -r scene.xml meshes lift.py run.py requirements.txt environment.json replay.py "$work/"
cp experiments/*.py "$work/experiments/"
(
  cd "$work" || exit 1
  export PYTHONPATH="$PWD/experiments:$PWD" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl
  set -e
  nice -n 12 python -B experiments/study.py
  nice -n 12 python -B -c "from study import batch,params;batch('A','新程序重現',[params(1)])"
  for group in B C D E F G H I J K; do
    nice -n 12 python -B experiments/rounds.py "$group"
  done
  python -B experiments/freeze_winner.py
)
```
