# Garmin FIT Editor

修復指定跑步活動的 FIT 檔，包括距離跳變、恢復段 GPS、分圈類型及最快距離紀錄。

> **此程式不是通用 FIT 修復工具。** 目前的檢查條件與修正方式針對特定活動；處理其他檔案前，必須先確認資料並調整程式，不能只修改檔名。

## 環境

需要 Python 3 和 Garmin FIT SDK。以下使用曾驗證的 SDK 版本：

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install garmin-fit-sdk==21.222.0
```

## 使用方式

將原始活動檔放在專案目錄，預設檔名為 `24788353096_ACTIVITY.fit`。執行：

```sh
python garminFitEditor.py
```

預設輸出為 `24788353096_ACTIVITY_records_corrected.fit`。也可指定輸入與輸出路徑：

```sh
python garminFitEditor.py --input 24788353096_ACTIVITY.fit --output corrected.fit
```

程式不會覆寫既有檔案；如果輸出檔已存在，請指定新的輸出檔名。匯入 Garmin Connect 前，請保留原始檔並檢查修復結果。

## 修復內容

- 修正指定恢復圈中五次距離跳變，並同步更新相關距離及平均速度。
- 以恢復段首尾 GPS 位置和記錄速度估算直線路徑；這不是原始軌跡。計時器暫停事件會保留。
- 依 `LAP_GROUPS` 設定圈別，並重新計算檔案內的最快距離紀錄；無法達到的距離紀錄會移除。
- 移除原本分類錯誤的間歇摘要，並修正受距離跳變影響的跑走摘要。Garmin Connect 不一定會重新產生間歇摘要。

## 調整圈別與其他檔案

在 [garminFitEditor.py](./garminFitEditor.py) 的 `LAP_GROUPS` 設定圈號：`interval` 是跑步、`cooldown` 是緩和、`rest` 是休息、`recovery` 是恢復。圈號從 1 開始，每圈必須恰好列在一個類別中。

`GPS_REPAIR_LAPS` 控制 GPS 重建和距離跳變檢查的圈別，**不會**隨 `LAP_GROUPS` 自動改變。

目前程式要求 16 圈、1 個 session、1,625 筆記錄及五次符合條件的跳變，也依賴此檔案中 113 訊息的欄位與距離順序。解析器不支援壓縮時間戳。對其他活動，應先核對原始訊息、圈別與異常，再評估及修改這些假設；僅放寬檢查可能產生錯誤資料。

## 測試

測試需要專案目錄中存在原始的 `24788353096_ACTIVITY.fit`：

```sh
python -m unittest -v test_garminFitEditor
```

## 隱私

FIT 檔可能包含位置、健康與裝置資料。`.gitignore` 會忽略 FIT 檔，但**不會停止追蹤已加入 Git 的檔案，也不會移除 Git 歷史**；分享儲存庫前請檢查已追蹤內容與歷史。
