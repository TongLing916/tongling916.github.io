#!/usr/bin/env python3
"""Build the JSON data used by the phone-case article charts.

Unlike the gold/semiconductor scripts, this dataset is not a long price
series from the local LLM Wiki. The article is a one-off industry note, so
the numbers are kept here as an explicit, auditable ledger: every constant
below has a source and an as-of date in the comment next to it. Re-run with:

    python3 scripts/build_phone_case_chart_data.py

Output: assets/data/phone-case/*.json
"""

from __future__ import annotations

import json
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "assets" / "data" / "phone-case"
GENERATED_AT = "2026-12-13"
AS_OF = "2026-12-10"

# 2025-12-31 close -> 2026-12-10 close. Eastmoney kline API, qfq (前复权).
# HK names are in HKD; the percentage return is currency-neutral.
YTD = [
    ("杰美特", "300868", 31.70, 44.08),
    ("绿联科技", "301606", 58.14, 65.98),
    ("安克创新", "300866", 111.89, 121.21),
    ("小米集团", "01810.HK", 39.30, 24.28),
    ("名创优品", "09896.HK", 35.66, 19.36),
    ("领益智造", "002600", 15.50, 10.73),
    ("沪深300", "000300.SH", 4629.94, 4016.95),
]

# 杰美特 300868: month-end closes plus the 2026-06-22 intraday-high close.
# Source: Eastmoney kline API, qfq; 2025-12-31 close = 31.70.
JAME_BASE = 31.70
JAME_PATH = [
    ("2025-12-31", 31.70),  # baseline, 2025-12-31=100
    ("2026-01-30", 32.36),
    ("2026-02-27", 34.30),
    ("2026-03-31", 54.06),
    ("2026-04-30", 72.49),
    ("2026-05-29", 106.35),
    ("2026-06-22", 159.79),  # 2026 high, close
    ("2026-06-30", 146.71),
    ("2026-07-31", 69.35),
    ("2026-08-31", 89.51),
    ("2026-09-30", 72.71),
    ("2026-10-30", 47.58),
    ("2026-11-30", 46.97),
    ("2026-12-10", 44.08),
]

# IDC global smartphone shipments, 亿台. 2019-2025 actual, 2026-2028 forecast.
# 2025 12.59亿 (+1.61%), 2026E 10.90亿 (-13.49%), 2027E 10.78亿 (-1.10%),
# 2028E 11.37亿 (+5.50%). Earlier years are IDC's published actuals.
SHIPMENTS = [
    ("2019", 13.71),
    ("2020", 12.92),
    ("2021", 13.54),
    ("2022", 12.06),
    ("2023", 11.64),
    ("2024", 12.37),
    ("2025", 12.59),
    ("2026E", 10.90),
    ("2027E", 10.78),
    ("2028E", 11.37),
]

# 2025 annual gross/net margin, except 戴尔蒙德 = one month consolidated
# (2026-05-31 to 2026-06-30): revenue 2,791.14万元, net profit 685.54万元.
MARGINS = {
    "categories": ["杰美特（壳代工）", "戴尔蒙德（精密刀具）", "绿联（配件品牌）", "安克（配件品牌）"],
    "gross": [22.98, 44.89, 37.01, 45.07],
    "net": [-9.80, 24.56, 7.41, 8.58],
}


def ytd_payload() -> dict:
    rows = []
    for name, code, base, end in YTD:
        rows.append({"name": name, "code": code, "base": base, "end": end,
                     "return": round((end / base - 1) * 100, 1)})
    return {
        "title": "2026 年手机壳相关公司：谁在涨，谁在跌",
        "subtitle": f"2025-12-31 至 {AS_OF}；区间收益，港股为 HKD",
        "type": "bar",
        "yFormat": "percent",
        "source": "东方财富行情（前复权）；数据截至 2026-12-10",
        "categories": [row["name"] for row in rows],
        "series": [{"name": "2026 年至今收益", "data": [row["return"] for row in rows]}],
        "rows": rows,
    }


def path_payload() -> dict:
    data = [[date, round(close / JAME_BASE * 100, 2)] for date, close in JAME_PATH]
    return {
        "title": "杰美特 2026 年：从 31.70 到 159.79，再回到 44.08",
        "subtitle": "2025-12-31=100；月采样，并标注 2026-06-22 高点",
        "type": "line",
        "yFormat": "index",
        "source": "东方财富行情（前复权）；数据截至 2026-12-10",
        "series": [{"symbol": "300868", "name": "杰美特", "data": data}],
    }


def shipments_payload() -> dict:
    return {
        "title": "全球智能手机出货量：2026 年预计 -13.5%",
        "subtitle": "亿台；2019-2025 实际，2026-2028 为 IDC 预测",
        "type": "bar",
        "yFormat": "index",
        "source": "IDC；2026-2028 为预测值，数据截至 2026-12-10",
        "categories": [year for year, _ in SHIPMENTS],
        "series": [{"name": "全球智能手机出货量（亿台）", "data": [value for _, value in SHIPMENTS]}],
    }


def margins_payload() -> dict:
    return {
        "title": "同样叫「手机壳公司」，毛利率差一倍",
        "subtitle": "2025 年毛利率/净利率；戴尔蒙德为 2026 年 6 月并表一个月口径",
        "type": "bar",
        "yFormat": "percent",
        "source": "杰美特 2025 年报、2026 半年报；绿联/安克 2025 年报；净利率为含少数股东损益口径",
        "categories": MARGINS["categories"],
        "series": [
            {"name": "毛利率", "data": MARGINS["gross"]},
            {"name": "净利率", "data": MARGINS["net"]},
        ],
    }


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    payloads = {
        "ytd-returns.json": ytd_payload(),
        "stock-paths.json": path_payload(),
        "shipments.json": shipments_payload(),
        "margins.json": margins_payload(),
    }
    for filename, payload in payloads.items():
        payload["generatedAt"] = GENERATED_AT
        path = OUT / filename
        path.write_text(
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
            encoding="utf-8",
        )
        print(f"[write] {path}  {path.stat().st_size / 1024:.1f} KiB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
