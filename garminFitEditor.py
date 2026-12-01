"""修復指定活動的距離、恢復段 GPS 與最快紀錄。

此程式針對這筆活動的資料格式與異常設計，並非通用 FIT 修復工具。
處理其他檔案前，應先解析並確認分圈、訊息欄位、異常位置及預期結果，
再調整下方的檔名、分圈索引、檢查條件和各修正步驟。
可使用 --input 和 --output 指定路徑；輸出檔若已存在，程式不會覆寫。
"""

import argparse
import struct
from collections import defaultdict
from pathlib import Path

from garmin_fit_sdk import CrcCalculator, Decoder, Stream, convert_datetime_to_timestamp


# 預設輸入與輸出；命令列的 --input / --output 可覆蓋這兩個路徑。
SOURCE = Path(__file__).with_name("24788353096_ACTIVITY.fit")
OUTPUT = SOURCE.with_name("24788353096_ACTIVITY_records_corrected.fit")
# 圈號從 1 開始；每一圈都必須恰好列在一個類別中。
LAP_GROUPS = {
    "interval": {1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15},  # 跑步
    "cooldown": {16},  # 緩和
    "rest": set(),  # 休息
    "recovery": {4, 8, 12},  # 恢復
}
# GPS 重建和距離跳變是本檔專屬修正，不會隨圈別分類自動變更。
GPS_REPAIR_LAPS = {4, 8, 12}
# 此活動的間歇摘要分類有誤，程式會移除這些類型而非重建摘要。
INTERVAL_SPLITS = {"interval_active", "interval_recovery", "interval_cooldown"}


def decode(path):
    """透過 Garmin SDK 解碼並檢查錯誤，回傳依訊息類型分組的資料。"""
    messages, errors = Decoder(Stream.from_file(str(path))).read()
    if errors:
        raise ValueError(f"FIT decode errors: {errors}")
    return messages


def raw_messages(data):
    """定位原始欄位與訊息範圍，以便修改特定值並保留未知訊息。

    此解析器不支援壓縮時間戳；其他檔案若使用該格式，會直接報錯。
    """
    header_size = data[0]
    end = header_size + struct.unpack_from("<I", data, 4)[0]
    if end + 2 != len(data):
        raise ValueError("Unexpected FIT file length")
    definitions = {}
    messages = defaultdict(list)
    position = header_size
    while position < end:
        start = position
        header = data[position]
        position += 1
        if header & 0x80:
            raise ValueError("Compressed timestamp headers are not supported")
        local = header & 0x0F
        if header & 0x40:
            architecture = data[position + 1]
            if architecture not in (0, 1):
                raise ValueError("Invalid FIT architecture")
            endian = "<" if architecture == 0 else ">"
            number = struct.unpack_from(endian + "H", data, position + 2)[0]
            count = data[position + 4]
            position += 5
            fields = []
            for _ in range(count):
                fields.append(tuple(data[position : position + 3]))
                position += 3
            developer_sizes = []
            if header & 0x20:
                count = data[position]
                position += 1
                for _ in range(count):
                    developer_sizes.append(data[position + 1])
                    position += 3
            definitions[local] = (number, endian, fields, developer_sizes)
            continue
        number, endian, fields, developer_sizes = definitions[local]
        locations = {}
        for field_number, size, base_type in fields:
            locations[field_number] = (position, size, base_type)
            position += size
        position += sum(developer_sizes)
        if position > end:
            raise ValueError("FIT message exceeds data boundary")
        messages[number].append((start, position, endian, locations))
    if position != end:
        raise ValueError("Invalid FIT data boundary")
    return messages


def set_field(data, raw, field_number, value):
    """按訊息定義的位元組順序寫入單一欄位；僅支援 formats 列出的型別。"""
    _, _, endian, locations = raw
    position, size, base_type = locations[field_number]
    formats = {0: "B", 2: "B", 132: "H", 133: "i", 134: "I"}
    fmt = formats.get(base_type)
    if fmt is None or struct.calcsize(fmt) != size:
        raise ValueError(f"Unexpected FIT field layout: {field_number}")
    struct.pack_into(endian + fmt, data, position, value)


def update_distance_and_speed(data, raw, distance_field, speed_fields, distance, timer):
    """以距離（公尺）和計時秒數更新 FIT 距離及平均速度欄位。"""
    if distance < 0 or timer <= 0:
        raise ValueError("Invalid corrected distance or timer")
    set_field(data, raw, distance_field, round(distance * 100))
    for speed_field in speed_fields:
        set_field(data, raw, speed_field, round(distance / timer * 1000))


def fastest_effort(records, distances, target):
    """從每個記錄點起算，找出達到指定距離所需的最短經過時間（包含暫停）。"""
    best = None
    for i, start in enumerate(records):
        finish_distance = distances[i] + target
        for j in range(i + 1, len(records)):
            before, after = distances[j - 1], distances[j]
            if before < finish_distance <= after:
                # 終點可能落在兩個記錄點之間；依距離比例估算到達時間。
                previous = records[j - 1]["timestamp"]
                current = records[j]["timestamp"]
                seconds = (current - previous).total_seconds()
                if seconds > 1 and after != before:
                    raise ValueError("Cannot interpolate distance across a recording gap")
                elapsed = (previous - start["timestamp"]).total_seconds()
                elapsed += seconds * (finish_distance - before) / (after - before)
                if best is None or elapsed < best[0]:
                    best = (elapsed, start["timestamp"])
                break
    return best


def repair_efforts(data, raw_efforts, efforts, records, corrected_distances):
    """修正最快紀錄，並回傳需要移除的訊息範圍。"""
    # 本檔案的 113 訊息觀察到預先計算的最快紀錄：欄位 2 為距離（公分），
    # 欄位 3 為經過時間（毫秒），欄位 4 為起點的 FIT 時間戳。
    # 這些欄位不保證適用於其他檔案，修改前應先核對原始訊息。
    # 必須使用修正後距離重算，否則匯入時仍會出現原本的錯誤成績。
    # 此檢查限定本檔的 1 公里、1609 公尺及 5 公里紀錄與順序。
    if [effort[2] for effort in efforts] != [100000, 160900, 500000]:
        raise ValueError("Unexpected best-effort records")
    remove = []
    for i, effort in enumerate(efforts):
        result = fastest_effort(records, corrected_distances, effort[2] / 100)
        if result is None:
            # 無法達到指定距離時移除紀錄；本檔的 5 公里即屬此情況。
            remove.append(raw_efforts[i][:2])
            continue
        elapsed, start = result
        set_field(data, raw_efforts[i], 3, round(elapsed * 1000))
        set_field(data, raw_efforts[i], 4, convert_datetime_to_timestamp(start))
    return remove


def classify_laps(data, raw_laps, laps, lap_groups):
    """依使用者指定的圈號更新 FIT 圈別，並檢查遺漏或重複。"""
    intensity = {"interval": 5, "cooldown": 3, "rest": 1, "recovery": 4}
    if set(lap_groups) != set(intensity):
        raise ValueError(f"圈別類型必須為 {', '.join(intensity)}")
    classification = {}
    for kind, numbers in lap_groups.items():
        for number in numbers:
            if not isinstance(number, int) or isinstance(number, bool) or not 1 <= number <= len(laps):
                raise ValueError(f"無效的圈號：{number}")
            if number in classification:
                raise ValueError(f"圈號 {number} 被重複分類")
            classification[number] = kind
    missing = set(range(1, len(laps) + 1)) - classification.keys()
    if missing:
        raise ValueError(f"尚未分類的圈號：{sorted(missing)}")
    for number, kind in classification.items():
        set_field(data, raw_laps[number - 1], 23, intensity[kind])


def repair_splits(data, raw, splits, summaries, corrections):
    """移除舊間歇摘要，並同步修正跑走摘要中受跳變影響的距離。"""
    remove = []
    cumulative = sum(amount for _, amount in corrections)

    def correction_between(start, end):
        return sum(amount for timestamp, amount in corrections if start <= timestamp <= end)

    # 本檔預先計算的間歇摘要誤分第 9、10、12 圈，因此移除而非沿用。
    # Garmin Connect 是否重新產生摘要無法保證；其他檔案應先確認是否需要移除。
    corrected_split_distances = defaultdict(list)
    for i, split in enumerate(splits):
        kind = split.get("split_type")
        if kind in INTERVAL_SPLITS:
            remove.append(raw[312][i][:2])
            continue
        distance = split.get("total_distance")
        if distance is None:
            continue
        correction = correction_between(split["start_time"], split["end_time"])
        if correction:
            distance -= correction
            update_distance_and_speed(
                data, raw[312][i], 3, (4,), distance, split["total_timer_time"]
            )
        corrected_split_distances[kind].append(distance)

    for i, summary in enumerate(summaries):
        kind = summary.get("split_type")
        if kind in INTERVAL_SPLITS:
            remove.append(raw[313][i][:2])
        elif kind == "rwd_walk":
            distances = corrected_split_distances[kind]
            if not distances:
                raise ValueError("Missing walking split distances")
            distance = summary["total_distance"] - cumulative
            update_distance_and_speed(
                data, raw[313][i], 5, (6,), distance, summary["total_timer_time"]
            )
            set_field(data, raw[313][i], 60, round(max(distances) * 100))
    return remove


def repair(source, output, lap_groups=None):
    """依本活動的已知異常修復副本，原始檔保持不變。"""
    original = decode(source)
    laps = original["lap_mesgs"]
    records = original["record_mesgs"]
    splits = original["split_mesgs"]
    summaries = original["split_summary_mesgs"]
    sessions = original["session_mesgs"]
    # 檔案專屬防護：其他活動的圈數、session 數與記錄筆數通常不同。
    # 調整之前，應先確認下方修復假設都適用，不能只放寬此檢查。
    if len(laps) != 16 or len(sessions) != 1 or len(records) != 1625:
        raise ValueError("This repair is only intended for the identified activity")

    data = bytearray(source.read_bytes())
    raw = raw_messages(data)
    # 核對解碼結果與原始訊息筆數，避免依索引修改錯誤的訊息。
    for number, items in ((19, laps), (20, records), (312, splits), (313, summaries), (18, sessions), (113, original["113"])):
        if len(raw[number]) != len(items):
            raise ValueError(f"FIT message count mismatch: {number}")
    if lap_groups is None:
        lap_groups = LAP_GROUPS
    classify_laps(data, raw[19], laps, lap_groups)

    # 此活動有五次在一秒內增加超過 100 公尺的距離跳變，且都在恢復圈。
    # 用前後速度的平均值估算該秒距離，將多出的距離從後續累積距離扣除。
    # 門檻、所在圈及預期五次均為本檔假設，其他活動須重新檢查。
    corrections = []
    corrected_distances = []
    cumulative = 0.0
    for i, record in enumerate(records):
        if i:
            previous = records[i - 1]
            seconds = (record["timestamp"] - previous["timestamp"]).total_seconds()
            delta = record["distance"] - previous["distance"]
            if seconds == 1 and delta > 100:
                lap_index = max(j for j, lap in enumerate(laps) if lap["start_time"] <= record["timestamp"])
                if lap_index + 1 not in GPS_REPAIR_LAPS:
                    raise ValueError("Unexpected distance jump outside a recovery lap")
                estimated = (previous["enhanced_speed"] + record["enhanced_speed"]) / 2
                correction = delta - estimated
                cumulative += correction
                corrections.append((record["timestamp"], correction))
        corrected_distance = record["distance"] - cumulative
        distance_cm = round(corrected_distance * 100)
        corrected_distances.append(distance_cm / 100)
        set_field(data, raw[20][i], 5, distance_cm)
    if len(corrections) != 5:
        raise ValueError(f"Expected five distance jumps, found {len(corrections)}")

    # 用恢復圈首尾座標畫出估算直線，依原始速度分配各點的位置。
    # 計時器暫停期間不增加移動；路徑是估算值，不是還原的實際軌跡。
    # 此步假設逐秒記錄，且較長的記錄間隔恰好對應計時器暫停。
    timer_events = [event for event in original["event_mesgs"] if event.get("event") == "timer"]
    pauses = {
        (stop["timestamp"], start["timestamp"])
        for stop, start in zip(timer_events, timer_events[1:])
        if stop["event_type"] == "stop_all" and start["event_type"] == "start"
    }
    for lap_number in sorted(GPS_REPAIR_LAPS):
        lap_index = lap_number - 1
        indexes = [
            i for i, record in enumerate(records)
            if laps[lap_index]["start_time"] <= record["timestamp"] < laps[lap_index + 1]["start_time"]
        ]
        if len(indexes) < 2:
            raise ValueError(f"Missing GPS records in lap {lap_index + 1}")
        first, last = indexes[0], indexes[-1]
        progress_distances = [0.0]
        for a, b in zip(indexes, indexes[1:]):
            previous, current = records[a], records[b]
            seconds = (current["timestamp"] - previous["timestamp"]).total_seconds()
            if seconds == 1:
                movement = (previous["enhanced_speed"] + current["enhanced_speed"]) / 2
            elif (previous["timestamp"], current["timestamp"]) in pauses:
                movement = 0
            else:
                raise ValueError(f"Unexpected time gap in lap {lap_index + 1}: {seconds}")
            progress_distances.append(progress_distances[-1] + movement)
        if progress_distances[-1] <= 0:
            raise ValueError(f"Missing walking speed in lap {lap_index + 1}")
        for i, travelled in zip(indexes, progress_distances):
            progress = travelled / progress_distances[-1]
            for field, name in ((0, "position_lat"), (1, "position_long")):
                start = records[first][name]
                end = records[last][name]
                set_field(data, raw[20][i], field, round(start + (end - start) * progress))

    def correction_between(start, end):
        return sum(amount for timestamp, amount in corrections if start <= timestamp <= end)

    # 距離跳變圈與第 16 圈的距離及平均速度需修正，與圈別分類分開處理。
    for i, lap in enumerate(laps):
        if i + 1 in GPS_REPAIR_LAPS or i == 15:
            end = laps[i + 1]["start_time"] if i < 15 else records[-1]["timestamp"]
            distance = lap["total_distance"] - correction_between(lap["start_time"], end)
            update_distance_and_speed(data, raw[19][i], 9, (13, 110), distance, lap["total_timer_time"])

    # 同步修正整段活動的距離與平均速度，避免摘要保留原本的跳變距離。
    session = sessions[0]
    update_distance_and_speed(
        data, raw[18][0], 9, (14, 124),
        session["total_distance"] - cumulative, session["total_timer_time"],
    )

    remove = repair_efforts(data, raw[113], original["113"], records, corrected_distances)
    remove.extend(repair_splits(data, raw, splits, summaries, corrections))

    # 從後往前刪除，避免前面的訊息位移；之後更新 FIT 長度與 CRC。
    for start, end in sorted(remove, reverse=True):
        del data[start:end]
    header_size = data[0]
    struct.pack_into("<I", data, 4, len(data) - header_size - 2)
    if header_size == 14:
        struct.pack_into("<H", data, 12, CrcCalculator.calculate_crc(data, 0, 12))
    struct.pack_into("<H", data, len(data) - 2, CrcCalculator.calculate_crc(data, 0, len(data) - 2))
    # 排他建立輸出檔，避免覆寫原檔或先前的修復結果。
    with output.open("xb") as file:
        file.write(data)

    repaired = decode(output)
    if len(repaired["record_mesgs"]) != len(records) or len(repaired["lap_mesgs"]) != len(laps):
        raise ValueError("Repaired FIT did not retain all records and laps")
    print(f"修復完成：{output}")
    print(f"修正 {len(corrections)} 次距離跳變，減少 {cumulative:.2f} 公尺。")
    print(f"第 {sorted(GPS_REPAIR_LAPS)} 圈的 GPS 路徑依起點和終點估算為穿越田徑場的直線。")
    print(f"圈別分類：{ {kind: sorted(numbers) for kind, numbers in lap_groups.items()} }；原本的暫停時間保持不變。")
    print("已重新計算最快 1 公里及 1 英里，並移除不再成立的 5 公里紀錄。")
    print("已移除分類錯誤的間歇摘要；Garmin Connect 是否重新產生摘要取決於平台。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=SOURCE)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    repair(args.input, args.output)


if __name__ == "__main__":
    main()
