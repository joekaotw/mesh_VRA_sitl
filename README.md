# VRA Mission Generator (PoC)

處方圖 GeoTIFF + 田區邊界 GeoJSON → 每台無人機一份 QGC `.plan`,
變量噴灑透過 `DO_SET_SERVO` 控制泵 PWM。

## 環境

```bash
pip install -r requirements.txt
```

## 快速開始

```bash
# 1. 產生測試資料:模擬 NDVI 場(10 m 解析度)+ 反向映射處方圖
#    NDVI 高(綠,健康)-> 8 L/ha;NDVI 低(紅,受逆境)-> 16 L/ha
#    產出 ndvi.tif + prescription.tif + field_boundary.geojson
python3 test/make_test_data.py

# 2. 生成兩機任務(--tank 15 會順帶估算各機用藥量與加藥趟數;
#    --pwm-step 100 將 PWM 量化以合併相近噴量、減少航點數)
python3 src/vra_mission_gen.py \
    --prescription data/prescription.tif \
    --boundary data/field_boundary.geojson \
    --drones 2 --spray-width 5 --alt 3 --speed 5 --heading 90
# 產出 mission_drone1.plan / mission_drone2.plan
```

## SITL 驗證流程(WSL2)

```bash
# Tools/autotest/locations.txt 加一行:
#   YunlinField=23.7000,120.4300,50,0

sim_vehicle.py -v ArduCopter -I 0 --sysid 1 -L YunlinField --out udp:127.0.0.1:14550
sim_vehicle.py -v ArduCopter -I 1 --sysid 2 -L YunlinField --out udp:127.0.0.1:14550
```

QGC(Windows 原生)會同時看到兩台機:分別載入對應的 `.plan`、
上傳、切 Auto 起飛。Plan 畫面可直接在衛星底圖上核對分區航線。

觀察噴灑指令:MAVLink Inspector 看 `SERVO_OUTPUT_RAW` 的 servo9,
應隨航線經過不同處方分區在 1200/1550/1900 之間切換,轉場時回 1000。

## 即時監控儀表板(vra_monitor.py)

處方圖 + 機位 + 實噴軌跡 + 合規判定 + **藥箱模擬**的即時視覺化。原理:監聽
MAVLink 的 `GLOBAL_POSITION_INT`(位置)與 `SERVO_OUTPUT_RAW`
(servo9 PWM → 反推實噴量),同時在處方圖上取樣該位置的處方量,
兩者比對(預設容差 15%)。

```bash
# SITL 每台多開一路輸出給監控器(14552):
sim_vehicle.py -v ArduCopter -I 0 --sysid 1 -L YunlinField \
    --out udp:127.0.0.1:14550 --out udp:127.0.0.1:14552
sim_vehicle.py -v ArduCopter -I 1 --sysid 2 -L YunlinField \
    --out udp:127.0.0.1:14550 --out udp:127.0.0.1:14552

python3 src/vra_monitor.py --prescription data/prescription.tif \
    --boundary data/field_boundary.geojson
# 瀏覽器開 http://127.0.0.1:5000
```

畫面:NDVI 慣例配色的處方分區底圖(**綠=NDVI 高=少噴 → 紅=NDVI
低=多噴**)、機位箭頭(偏差/藥盡時轉紅)、實噴軌跡點(顏色=實噴量,
紅圈=偏差點,灰=泵關)。右側每機一張卡:位置/高度/地速/PWM、
**處方 vs 實噴雙條對照**(兩條等長即合規),以及**藥箱條 + 電量條**。

### 自動補給調度(supervisor 閉環)

監控器不只監看,還會對機隊下指令。任務中(AUTO+已解鎖)當
**藥量 ≤ `--tank-rtl`(預設 0.5 L)** 或 **電量 ≤ `--batt-rtl`
(預設 25%)** 時,自動執行:

1. 記錄當前任務航點(MISSION_CURRENT)
2. **關泵 + RTL** 返回起飛點(關泵與 RTL 每 2 秒重送直到落地,
   防止模式切換瞬間任務又把泵打開的競態)
3. 落地上鎖後開始整備(加藥/換電池,模擬時長 `--service-time`,
   預設 10 s;藥箱與電池同時回滿)
4. 復飛:GUIDED → 解鎖 → 起飛至 `--alt` → 跳回記錄的航點
   (MISSION_SET_CURRENT)→ AUTO 續飛,每步確認回報、2 秒重試

電池為內部模擬:滿電飛行時間 `--flight-time`(預設 15 分鐘),
解鎖時線性放電。`--no-supervise` 可切回純監看模式。

**不接 SITL 的閉環測試**:`fake_vehicle.py` 是一台會回應
指令的迷你模擬機(RTL 會飛回家降落上鎖、GUIDED 起飛、AUTO 續飛):

```bash
python3 src/vra_monitor.py --prescription data/prescription.tif \
    --boundary data/field_boundary.geojson \
    --tank 0.5 --tank-rtl 0.35 --service-time 3   # 小藥箱快速觸發
python3 test/fake_vehicle.py 1 14552               # sysid=1
# 儀表板上會看到 任務 -> 返航補給 -> 加藥中 -> 復飛中 -> 任務 循環
```

**PoC 誠實註記**:①復飛是跳回「中斷時的目標航點」,中斷點到該
航點之間的未噴段會被跳過(精確斷點續噴要記錄座標、插入臨時航點);
②電池是時間模擬,實機應改讀 `BATTERY_STATUS` 遙測;③調度器與
QGC 同時操作同一台機時模式指令可能互搶,展示時擇一操作。

每機獨立藥箱,預設 15 L(`--tank` 可調)。消耗 = 實噴量(L/ha)×
噴幅(`--spray-width`,m)× 地速(m/s)÷ 10⁴,隨遙測即時積分。
藥箱見底但泵指令仍在噴 → 狀態「**藥盡**」(紅色警示,現實中代表
斷藥空噴)。補藥與換電由上述 supervisor 自動觸發執行。
藥箱低於 15%、電量低於 25% 時量條轉紅。

狀態判定:PWM ≤ off+50 → 轉場;藥箱空且指令在噴 → 藥盡;
在處方圖外噴灑 → 偏差;|實噴−處方|/處方 ≤ `--tol` → 合規,否則偏差。

不接 SITL 也能先看效果:`python3 test/fake_telemetry.py` 會模擬兩台
機飛越田區。實機階段把 UAV 端 mavlink-router 加一個 endpoint
指向監控器(筆電 IP:14552)即可,程式不用改。

注意:PWM↔噴量映射(`--pwm-off/min/max`)必須與
`vra_mission_gen.py` 生成任務時一致。PoC 用 PWM 反推噴量,
量產版應改接流量計回饋才是真正的 as-applied 資料。

## 事後飛行報告(post_flight_review.py)

SITL(或實機)飛完之後,解析飛行紀錄產出靜態 HTML 報告:處方圖
底圖 + 實際飛行軌跡(拖曳滑桿可回放)+ 合規率統計 + 事件時間軸
(模式切換、解鎖/上鎖、任務序號變化)。跟即時監控互補——現場看
`vra_monitor.py`,留存審查看這份報告。

**支援兩種紀錄格式**:

| 格式 | 副檔名 | 來源 | 驗證狀態 |
|---|---|---|---|
| MAVLink tlog | `.tlog` | QGC / MAVProxy 記錄的原始封包 | **已在本環境完整測試**(合成 tlog 跑過完整流程 + 單元測試驗證合規判定邏輯) |
| ArduPilot dataflash | `.bin` | SITL 預設寫在 `logs/` 下 | **best-effort**,依公開文件的欄位命名實作,本環境沒有 ArduPilot 建置環境,未對照真實 log 驗證過,第一次用請先拿 QGC 自己的繪圖對照一次 |

```bash
python3 src/post_flight_review.py \
    --log flight.tlog \
    --prescription data/prescription.tif \
    --boundary data/field_boundary.geojson \
    --out report.html
```

`test/sample_logs/` 附一份用假飛控錄製的範例 tlog 與已產出的
`sample_report.html`,不用跑 SITL 也能先看效果——直接用瀏覽器開
`sample_report.html`。

參數與 `vra_monitor.py` 對齊(`--servo`/`--pwm-off/min/max`/`--tol`/
`--spray-width`/`--tank`),務必跟生成任務時 `vra_mission_gen.py`
用的值一致,否則 PWM→噴量的反推會算錯。

## 主要參數

| 參數 | 預設 | 說明 |
|---|---|---|
| `--drones` | 2 | 機數,掃描線連續分塊,各機負責自己的半場 |
| `--spray-width` | 5 m | 噴幅 = 掃描線間距 |
| `--heading` | 90 | 航線方向(自北起算,90 = 東西向) |
| `--sample-step` | 10 m | 沿線取樣處方圖的間隔,連續同噴量自動合併 |
| `--servo` | 9 | 泵伺服編號(AUX1) |
| `--pwm-off/min/max` | 1000/1200/1900 | 噴量→PWM 線性映射範圍 |

## PoC 已知簡化(之後再處理)

- 掃描線連續分塊 = 各機半場;尚未按各半場面積均衡工作量
- PWM 與噴量為線性映射;實泵要按流量標定曲線改 `rate_to_pwm()`
- 未做返航加藥的斷點續噴(resume)邏輯
- 未設 geofence;實機測試前先在 QGC 加上田區圍欄
- 更精細的做法是飛控跑 Lua script 即時查處方圖,本 PoC 用
  離線 mission 內嵌 servo 指令,對驗證分區邏輯已足夠
