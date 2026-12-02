#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fix_fit.py — 修復「田徑場間歇跑」FIT 檔中，因步行穿越場中而造成的距離／GPS 亂跳。

【問題成因】
Garmin 手錶在「田徑跑步 (Track Run)」模式下，會把位置「吸附」到跑道上。
當人從終點步行穿過田徑場中央回起點時，吸附結果會在跑道兩側直線之間來回彈跳
（本例每次約 73.7 m），同時距離欄位在 1 秒內暴增約 256 m。
Connect 的「最快 1 公里 / 1 英里」就是由這些假距離算出 2:00 / 4:50。
此外，手錶還把這些「最佳距離成績」存在 113 號訊息裡，Connect 直接讀它來顯示個人記錄。

【本腳本修改的項目】（只改數值，不改任何欄位長度，所以未知訊息都原樣保留）
 1. record (20)   ：distance 欄位的瞬間暴增 → 以「速度×時間」取代
 2. record (20)   ：步行段的經度(x)彈跳 → 改成從段首到段尾的平滑直線
 3. lap (19)      ：受影響 lap 的 total_distance / avg_speed 重算；
                    步行 lap 的 intensity 改為 recovery(4)，最後一圈改為 cooldown(3)
 4. session (18)  ：total_distance / avg_speed 重算
 5. split (312) 與 split_summary (313)：手錶自動產生的 run/walk、間歇分段，距離同步扣除
 6. 113 號訊息    ：手錶存的「各距離最佳成績」→ 用修正後資料重算；超過總距離者(如 5 km)整筆刪除
 7. 140 號訊息 36 號欄位：剛好等於舊的總距離(cm) → 更新為新的總距離（推測用途，見下方註解）
 8. 重算檔頭 CRC 與檔尾 CRC

用法：
    python3 fix_fit.py 原始.fit 輸出.fit
    python3 fix_fit.py 原始.fit 輸出.fit --walk-laps 4 8 12 --cooldown-lap 16

只需要 Python 3 與 numpy，不需要 garmin-fit-sdk。
"""
import argparse
import struct
import numpy as np

# ======================================================================================
# 第一部分：最小化的 FIT 二進位解析器
#   FIT 檔結構： [檔頭 12/14 bytes] [資料區 data_size bytes] [檔尾 CRC 2 bytes]
#   資料區是一連串「訊息」：每則訊息 = 1 byte 記錄標頭 + 內容。
#   - 定義訊息 (definition)：宣告某個 local type 對應哪個全域訊息編號、有哪些欄位 (編號/大小/型別)
#   - 資料訊息 (data)      ：依照先前的定義，按欄位順序排列的原始 bytes
#   這裡的做法是「原地修改 bytes」，所以不會弄丟任何未知／專有訊息。
# ======================================================================================

def crc16(data, crc=0):
    """FIT 官方的 CRC-16 (查表法，每個 byte 拆成兩個 nibble 處理)。"""
    tbl = [0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
           0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400]
    for b in data:
        tmp = tbl[crc & 0xF]; crc = (crc >> 4) & 0x0FFF; crc = crc ^ tmp ^ tbl[b & 0xF]
        tmp = tbl[crc & 0xF]; crc = (crc >> 4) & 0x0FFF; crc = crc ^ tmp ^ tbl[(b >> 4) & 0xF]
    return crc


class Msg:
    """一則「資料訊息」在檔案中的位置資訊。"""
    __slots__ = ('hdr_off', 'data_off', 'size', 'gnum', 'fields', 'arch')
    # hdr_off : 記錄標頭所在的檔案位移（刪除訊息時要從這裡開始切）
    # data_off: 資料內容起點
    # size    : 資料內容總長度（含 developer fields）
    # gnum    : 全域訊息編號（20=record, 19=lap, 18=session, 312=split, 113=最佳成績 ...）
    # fields  : {欄位編號: (相對位移, 大小, base_type)}
    # arch    : '<' 小端 / '>' 大端


def parse(buf):
    """掃過整個資料區，回傳所有資料訊息的位置清單（依檔案順序）。"""
    hsize = buf[0]                                  # 檔頭長度：12 或 14
    data_size = struct.unpack_from('<I', buf, 4)[0]  # 資料區長度
    end = hsize + data_size
    pos = hsize
    defs = {}      # local type (0~15) -> (全域編號, 欄位清單, 資料總長, 端序)
    msgs = []
    while pos < end:
        h = buf[pos]; hdr_off = pos; pos += 1
        if h & 0x80:                       # 壓縮時間戳標頭（bit7=1）：local type 在 bit5-6
            d = defs[(h >> 5) & 3]
        elif h & 0x40:                     # 定義訊息（bit6=1）
            lt = h & 0x0F                  # local type
            has_dev = bool(h & 0x20)       # 是否帶 developer fields
            arch = buf[pos + 1]            # pos 處是 reserved byte，下一個才是端序
            e = '>' if arch else '<'
            gnum = struct.unpack_from(e + 'H', buf, pos + 2)[0]
            nf = buf[pos + 4]; pos += 5
            fields, off = [], 0
            for _ in range(nf):            # 每個欄位定義 3 bytes：編號、大小、型別
                fn, sz, bt = buf[pos], buf[pos + 1], buf[pos + 2]; pos += 3
                fields.append((fn, off, sz, bt)); off += sz
            if has_dev:                    # developer fields 只需要累加長度
                nd = buf[pos]; pos += 1
                for _ in range(nd):
                    off += buf[pos + 1]; pos += 3
            defs[lt] = (gnum, fields, off, e)
            continue
        else:                              # 一般資料訊息
            d = defs[h & 0x0F]
        gnum, fields, size, e = d
        m = Msg()
        m.hdr_off, m.data_off, m.size, m.gnum = hdr_off, pos, size, gnum
        m.fields = {fn: (off, sz, bt) for fn, off, sz, bt in fields}
        m.arch = e
        msgs.append(m)
        pos += size
    assert pos == end, "解析結束位置與資料區長度不符，檔案可能已損毀"
    return msgs


# FIT base_type（取低 5 bits）→ struct 格式字元
_FMT = {0: 'B', 1: 'b', 2: 'B', 3: 'h', 4: 'H', 5: 'i', 6: 'I', 10: 'B', 11: 'H', 12: 'I'}
INV32, INV16 = 0xFFFFFFFF, 0xFFFF   # uint32 / uint16 的「無效值」標記


def getf(buf, m, fn):
    """讀取訊息 m 的第 fn 號欄位原始整數值（尚未套用 scale）；欄位不存在則回傳 None。"""
    if fn not in m.fields:
        return None
    off, sz, bt = m.fields[fn]
    return struct.unpack_from(m.arch + _FMT[bt & 0x1F], buf, m.data_off + off)[0]


def setf(buf, m, fn, val):
    """寫入訊息 m 的第 fn 號欄位（原始整數值，長度不變）。"""
    off, sz, bt = m.fields[fn]
    struct.pack_into(m.arch + _FMT[bt & 0x1F], buf, m.data_off + off, int(val))


def valid(v, inv):
    """欄位存在且不是「無效值」才回傳 True（避免把 0xFFFF... 當成真實數據改掉）。"""
    return v is not None and v != inv


def fix_crc(buf):
    """重算檔尾 CRC（涵蓋檔頭 + 資料區）。"""
    end = buf[0] + struct.unpack_from('<I', buf, 4)[0]
    struct.pack_into('<H', buf, end, crc16(bytes(buf[:end])))


# ======================================================================================
# 第二部分：修復流程
#   使用到的欄位編號（來自 Garmin FIT Profile）：
#     record(20)        253 時間戳 | 0 緯度 | 1 經度(semicircles) | 5 distance(cm) | 73 enhanced_speed(mm/s)
#     lap(19)           2 start_time | 8 timer_time(ms) | 9 total_distance(cm) | 13 avg_speed | 110 enhanced_avg_speed | 23 intensity
#     session(18)       8 timer_time | 9 total_distance | 14 avg_speed | 124 enhanced_avg_speed
#     split(312)        0 split_type | 2 timer_time | 3 total_distance | 4 avg_speed | 9 start_time | 27 end_time
#     split_summary(313)0 split_type | 4 timer_time | 5 total_distance | 6 avg_speed | 60 max_distance
#     113 (未公開)      2 距離(cm) | 3 最佳耗時(ms) | 4 該區間起點時間戳 | 5 旗標(推測為「刷新個人記錄」)
#     140 (未公開)      36 活動總距離(cm)（推測）
# ======================================================================================

SC = 180.0 / 2 ** 31   # 1 semicircle = SC 度


def main(src, dst, walk_laps, cooldown_lap):
    buf = bytearray(open(src, 'rb').read())
    msgs = parse(buf)
    M = lambda g: [m for m in msgs if m.gnum == g]   # 依全域編號取出所有訊息

    # ---------- 1. 偵測並移除 record 距離的瞬間暴增 -------------------------------------
    recs = M(20)
    ts = np.array([getf(buf, m, 253) for m in recs])           # 絕對時間戳（秒）
    d = np.array([getf(buf, m, 5) for m in recs]) / 100.0       # 距離（公尺）
    v = np.array([getf(buf, m, 73) for m in recs]) / 1000.0     # 速度（m/s）
    dd = np.diff(d, prepend=d[0])                               # 每筆相對上一筆的距離增量
    dt = np.diff(ts, prepend=ts[0])                             # 每筆相對上一筆的時間差

    # 1 秒內增加超過 20 m 在此活動不可能發生（最高速約 4.7 m/s、正常最大單步 8.8 m）→ 視為跳動
    jumps = [i for i in range(1, len(d)) if dd[i] > 20.0]
    # 以「速度×時間」取代該筆增量；excess = 被移除的假距離
    excess = {i: dd[i] - v[i] * dt[i] for i in jumps}
    cum = np.zeros(len(d))                                       # 累積被移除的距離
    for i, e in excess.items():
        cum[i:] += e
    new_d = d - cum                                              # 修正後的累積距離
    for m, nd in zip(recs, new_d):
        setf(buf, m, 5, round(nd * 100))
    print("距離跳動(相對秒, 移除公尺):",
          [(int(ts[i] - ts[0]), round(float(excess[i]), 2)) for i in jumps],
          "合計", round(float(sum(excess.values())), 2))

    # 絕對時間戳 -> 該秒移除的距離；後面 lap / session / split 都用它來「扣除」
    jt = {int(ts[i]): float(excess[i]) for i in jumps}

    def removed_between(t0, t1):
        """時間區間 [t0, t1]（含端點）內被移除的假距離總和。"""
        return sum(e for t, e in jt.items() if t0 <= t <= t1)

    # ---------- 2. lap：重算受影響圈的距離與平均速度 -----------------------------------
    laps = M(19)
    starts = [getf(buf, m, 2) for m in laps]
    for k, m in enumerate(laps):
        t0 = starts[k]
        t1 = starts[k + 1] - 1 if k + 1 < len(laps) else 10 ** 12   # 這圈涵蓋到下一圈開始前
        rem = removed_between(t0, t1)
        if rem > 0:
            old = getf(buf, m, 9) / 100.0
            new = old - rem
            setf(buf, m, 9, round(new * 100))
            timer = getf(buf, m, 8) / 1000.0
            # avg_speed = 距離 / 計時時間；只有欄位有效時才寫入
            if valid(getf(buf, m, 110), INV32):
                setf(buf, m, 110, round(new / timer * 1000))
            if valid(getf(buf, m, 13), INV16):
                setf(buf, m, 13, round(new / timer * 1000))
            print(f"lap {k+1}: {old:.2f} m -> {new:.2f} m")

    # intensity 列舉：0 active, 1 rest, 2 warmup, 3 cooldown, 4 recovery, 5 interval
    # 原檔 16 圈全是 5(interval)；步行圈改為 4(recovery)，最後的緩和圈改為 3(cooldown)
    for n in walk_laps:
        setf(buf, laps[n - 1], 23, 4)
    setf(buf, laps[cooldown_lap - 1], 23, 3)

    # ---------- 3. session：重算總距離與平均速度 ----------------------------------------
    s = M(18)[0]
    old_total_raw = getf(buf, s, 9)                    # 舊總距離(cm)，後面 140 號訊息要比對
    old = old_total_raw / 100.0
    new = old - sum(jt.values())
    setf(buf, s, 9, round(new * 100))
    timer = getf(buf, s, 8) / 1000.0
    if valid(getf(buf, s, 124), INV32):
        setf(buf, s, 124, round(new / timer * 1000))
    if valid(getf(buf, s, 14), INV16):
        setf(buf, s, 14, round(new / timer * 1000))
    new_total_raw = round(new * 100)
    print(f"session: {old:.2f} -> {new:.2f} m")

    # ---------- 4. split(312) / split_summary(313)：手錶自動偵測的 run/walk、間歇分段 ----
    splits, summ = M(312), M(313)
    removed_by_type = {}                                # split_type -> 該類型被扣掉的距離
    for m in splits:
        st = getf(buf, m, 0)
        t0, t1 = getf(buf, m, 9), getf(buf, m, 27)
        td = getf(buf, m, 3)
        if not valid(td, INV32) or t0 is None or t1 is None:
            continue
        rem = removed_between(t0, t1)
        if rem > 0:
            new_td = td / 100.0 - rem
            setf(buf, m, 3, round(new_td * 100))
            tmr = getf(buf, m, 2) / 1000.0
            if valid(getf(buf, m, 4), INV32):
                setf(buf, m, 4, round(new_td / tmr * 1000))
            removed_by_type[st] = removed_by_type.get(st, 0) + rem
    for m in summ:                                      # 摘要 = 同類型分段的加總
        st = getf(buf, m, 0)
        if st in removed_by_type:
            new_sum = getf(buf, m, 5) / 100.0 - removed_by_type[st]
            setf(buf, m, 5, round(new_sum * 100))
            tmr = getf(buf, m, 4) / 1000.0
            if valid(getf(buf, m, 6), INV32):
                setf(buf, m, 6, round(new_sum / tmr * 1000))
            if valid(getf(buf, m, 60), INV32):          # max_distance = 該類型最大的單段距離
                setf(buf, m, 60, max(getf(buf, x, 3) for x in splits
                                     if getf(buf, x, 0) == st and valid(getf(buf, x, 3), INV32)))

    # ---------- 5. GPS：把步行段的經度彈跳改成平滑直線 ----------------------------------
    la = np.array([getf(buf, m, 0) for m in recs], float)
    lo = np.array([getf(buf, m, 1) for m in recs], float)
    mx = SC * 111320 * np.cos(np.radians(la[0] * SC))   # 每 semicircle 經度對應的公尺數
    x = (lo - lo[0]) * mx                                # 以第一筆為原點的東西向座標(m)
    dist_fixed = np.round(new_d * 100) / 100.0           # 修正後的距離，用來當「走了多少比例」
    newx = x.copy()
    for n in walk_laps:
        t0, t1 = starts[n - 1], starts[n]                # 該步行圈 [起, 下一圈起)
        idx = np.where((ts >= t0) & (ts < t1))[0]
        dsub = dist_fixed[idx] - dist_fixed[idx[0]]
        if dsub[-1] <= 0:
            continue
        f = np.clip(dsub / dsub[-1], 0, 1)               # 0 -> 1：依距離比例推進
        # 從段首 x 線性走到段尾 x（本例約 75 m → 0 m，即從終點斜穿回起跑線）
        newx[idx] = x[idx[0]] + (x[idx[-1]] - x[idx[0]]) * f
    for m, dx, ol in zip(recs, newx - x, lo):
        if abs(dx) > 1e-9:
            setf(buf, m, 1, round(ol + dx / mx))         # 只改經度；緯度(y)維持原值

    # ---------- 6. 113 號訊息：手錶存的各距離最佳成績 ----------------------------------
    # 時間基準用「計時時間」：相鄰紀錄時間差 > 2 秒視為暫停，不計入
    dtt = np.diff(ts)
    tt = np.concatenate([[0], np.cumsum(np.where(dtt <= 2, dtt, 0))]).astype(float)
    dmono = np.maximum.accumulate(dist_fixed)            # 距離序列（單調不減，供二分搜尋）

    def best_effort(D):
        """滑動視窗：對每個起點 i 找最早累積 >= D 公尺的點 k，終點時間用線性內插，取耗時最短者。"""
        b = None
        for i in range(len(dmono)):
            k = np.searchsorted(dmono, dmono[i] + D, side='left')
            if k >= len(dmono):
                break
            f = ((dmono[i] + D - dmono[k - 1]) / (dmono[k] - dmono[k - 1])
                 if (k > i and dmono[k] != dmono[k - 1]) else 1)
            T = tt[k - 1] + f * (tt[k] - tt[k - 1]) - tt[i]
            if b is None or T < b[0]:
                b = (T, i)
        return b                                          # (耗時秒, 起點索引)

    to_delete = []
    for m in M(113):
        dist_cm = getf(buf, m, 2)
        if dist_cm / 100.0 > dist_fixed[-1]:              # 修正後整趟都不到這個距離 → 不可能有此成績
            to_delete.append(m)
            print(f"113: 刪除 {dist_cm/100:.0f} m 最佳成績（修正後總距離僅 {dist_fixed[-1]:.0f} m）")
            continue
        D = 1609.344 if dist_cm == 160900 else dist_cm / 100.0   # 手錶把 1 英里存成 160900 cm
        T, i = best_effort(D)
        print(f"113: {D:.0f} m  {getf(buf, m, 3)/1000:.2f}s -> {T:.2f}s")
        setf(buf, m, 3, round(T * 1000))                  # 最佳耗時(ms)
        setf(buf, m, 4, int(ts[i]))                       # 該區間起點時間戳
        setf(buf, m, 5, 0)                                # 旗標歸零：原本只有被灌水的成績為 1，推測是「刷新個人記錄」

    # ---------- 7. 140 號訊息 36 號欄位 ------------------------------------------------
    # 該欄位原值恰為 570000 (= 舊總距離 5700.00 m)，旁邊 35 號欄位則是總經過時間(ms)。
    # 只有「值與舊總距離完全相等」時才更新，避免改到無關資料。（用途為推測，非官方文件）
    for m in M(140):
        if getf(buf, m, 36) == old_total_raw:
            setf(buf, m, 36, new_total_raw)
            print(f"140/36: {old_total_raw} -> {new_total_raw}")

    # ---------- 8. 刪除不合理的 113 訊息並重算長度與 CRC ------------------------------
    for m in sorted(to_delete, key=lambda x: -x.hdr_off):   # 由後往前刪，位移才不會錯
        a, b = m.hdr_off, m.data_off + m.size
        del buf[a:b]
        struct.pack_into('<I', buf, 4, struct.unpack_from('<I', buf, 4)[0] - (b - a))
    if buf[0] == 14:                                       # 14 bytes 檔頭帶有自己的 CRC（前 12 bytes）
        struct.pack_into('<H', buf, 12, crc16(bytes(buf[:12])))
    fix_crc(buf)

    open(dst, 'wb').write(buf)
    print("完成 ->", dst)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description="修復田徑間歇 FIT 檔的距離／GPS 亂跳與最佳成績")
    ap.add_argument('src', help="原始 .fit")
    ap.add_argument('dst', help="輸出 .fit")
    ap.add_argument('--walk-laps', type=int, nargs='+', default=[4, 8, 12],
                    help="步行(恢復)圈的編號，從 1 起算（預設 4 8 12）")
    ap.add_argument('--cooldown-lap', type=int, default=16,
                    help="緩和圈的編號（預設 16）")
    a = ap.parse_args()
    main(a.src, a.dst, a.walk_laps, a.cooldown_lap)
