# Sharpa Wave 01 · Cube Lift

獨立右手在 MuJoCo 裡抓起 100 g、邊長 5 cm 的方塊。方塊質心上升 **20 cm** 且仍由手支撐即可結束。手腕有六自由度，不接機械手臂。本專案提供固定場景和量測工具，探索者自行撰寫控制器。

![初始場景。懸浮右手、桌面與方塊](initial.png)

[給探索者的短指令](prompt.txt) · [任務與評測規則](TASK.md) · [環境清單](environment.json)

## 驗證環境

在 Linux x86-64、Python 3.12.14 測試。下列指令從專案根目錄執行。規劃者先安裝依賴，再交由探索者離線使用。物理模擬與測試無須顯示器、GPU 或 FFmpeg。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python run.py check
python -m unittest -v
```

`check` 核對模型、程式、網格雜湊和套件版本，測試重置、桌面承重、一秒懸浮與空載上移 25 cm。共 2,500 個物理步，與抓取搜尋分開計數。若驗證失敗，先確認使用完整的同一版檔案與指定版本。請勿重建清單來略過驗證。

## 執行自己的策略

在自己的 Python 檔案中定義無參數的 `Policy` 類別，實作 `act(self, obs)`，每次傳回形狀為 `(28,)` 的有限實數向量。以下以自行建立的 `policy.py` 為例。輸出目錄必須尚未存在。

```bash
python run.py evaluate policy.py --out experiments/run001
MUJOCO_GL=egl python replay.py experiments/run001/replay.mp4 --run experiments/run001
```

短測可加 `--decisions 50`。未到終點即停止時為 `partial`，同樣計入開發預算。完整版最多 1,500 次決策。每次啟動會建立全新模擬器和策略。評測在本機 Python 程序內載入可信程式，僅傳入觀測副本，沒有作業系統層級的隔離。正式複驗時由獨立評測者核對原始清單與凍結檔案，在乾淨程序內重跑。跨回合的 500 回合或 60 分鐘預算由探索者統計。

回放另需 FFmpeg（含 libx264）與可用的 OpenGL 後端。無螢幕 Linux 可用 EGL，有桌面顯示時可省略 `MUJOCO_GL=egl`。執行 `MUJOCO_GL=egl python replay.py start.png` 可渲染初始畫面。影片由記錄的姿態產生，不匯入策略。每秒 25 幀，保留第一幀及終止幀，末段不足 40 ms 也保留最後狀態。精確時間以軌跡為準。

## 控制介面

所有量採 SI 單位。世界 +Z 向上，四元數依 wxyz 排列。每次決策維持 10 個 1 ms 物理步，達標可提早結束。手指位置目標與手腕速度命令每次都須完整提供。

| 動作切片 | 定義 | 限制 |
|---|---|---|
| `u[:3]` | 世界座標線速度，m/s | 向量長度 ≤ 0.5 |
| `u[3:6]` | 世界座標角速度，rad/s | 向量長度 ≤ 3 |
| `u[6:]` | 22 個手指絕對角度，rad | 按清單 `finger_order` 內的 `range` |

手腕伺服器每毫秒將速度參考值朝命令調整，線、角加速度參考值上限分別為 4 m/s² 和 16 rad/s²。積分後的參考位姿與當前位姿產生 PD 輸出。平移增益為 2000 N/m、100 N·s/m，轉動增益為 12 N·m/rad、0.55 N·m·s/rad。加入基座的重力與速度偏置補償後，限制合力為 60 N、合力矩為 4 N·m。驅動只施於手腕自由關節。速度及加速度限制作用在參考命令上，接觸仍可改變實際速度。這些參數只供模擬，未經實機校準。

## 觀測字典

模型結構、慣性與碰撞參數可從 `scene.xml` 讀取。索引從 0 起算，順序見清單中的 `body_order`、`geom_order` 和 `finger_order`。觀測陣列都是副本。

| 欄位 | 內容 |
|---|---|
| `time` | 本回合模擬秒數 |
| `qpos` | 手腕位置和四元數 `[:7]`，手指角度 `[7:29]`，方塊位置和四元數 `[29:36]` |
| `qvel`, `qacc` | 手腕 `[:6]`、手指 `[6:28]`、方塊 `[28:34]`。自由關節的前三維為世界平移，後三維為局部旋轉 |
| `xpos`, `xquat`, `xipos` | 各剛體原點、姿態、質心的世界狀態。手腕索引 1，方塊索引 24 |
| `body_velocity` | 每個剛體原點的世界角速度 3 維，接著為世界線速度 3 維 |
| `geom_xpos`, `geom_xmat` | 各幾何的世界位置與展平的 3 × 3 旋轉矩陣 |
| `ctrl`, `actuator_force` | 22 個手指目標與致動器力矩 |
| `qfrc_applied`, `qfrc_bias` | 廣義外加力與動力學偏置，順序同 `qvel` |
| `wrist_pose`, `wrist_twist` | 伺服參考位置與四元數、世界線速度與角速度 |
| `contacts` | 每列 12 欄。兩個 geom ID、帶正負號的距離、世界接觸點 xyz、作用於第二個 geom 的世界力 xyz 和力矩 xyz |

## 讀取結果

- `run.json` 含狀態、時間、步數、策略與環境雜湊、起始高度、最高位移、終止接觸與錯誤。環境檢查失敗會在載入策略前終止。策略或模擬錯誤會回傳非零退出碼。
- `trajectory.npz` 可用 `numpy.load(..., allow_pickle=False)` 讀取。`commands` 每個決策一列。其餘狀態從第 0 幀開始，每毫秒保存 `qpos`、`qvel`、`ctrl`、`qfrc_applied`、`wrist_pose`、`wrist_twist`。第 i 幀的接觸為 `contacts[offsets[i]:offsets[i+1]]`。若模擬異常，軌跡截至最後有效幀。
- `metrics` 各欄依序為時間、相對起點的質心上升量、手對方塊的世界 Z 向合力、方塊是否碰桌。每步積分後重新計算接觸，配對同時刻的質心高度。
- `review` 代表數值通過，仍須核對完整軌跡與回放。`timeout` 代表回合已滿但未達標。`invalid_action`、`policy_error` 和 `simulation_error` 分開報告。程序正常結束本身不代表抓取成功。

## 模型來源

Sharpa Wave 01 右手模型與網格 © 2025 Sharpa Group，源自 [官方模型](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/tree/8007f8aba499373bf6cae0e5c2d8fd10148cae36/wave_01/right_sharpa_wave)，沿用 HaoFangHowFun 的場景版本 `9f28473aea67b2cacf35610435ca9c7add3c706b`。保留全部 22 個原始網格、手部慣性、致動器與碰撞排除。修改初始位姿、桌面和鏡頭，移除舊關鍵幀，加入方塊及動態手腕。詳見 [LICENSE.txt](LICENSE.txt)、[NOTICE.txt](NOTICE.txt) 和 [Apache-2.0.txt](Apache-2.0.txt)。
