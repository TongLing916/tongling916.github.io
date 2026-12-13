#!/usr/bin/env python3
"""Build the JSON data used by the interactive AI-compute charts.

The source data lives in the LLM Wiki (outside this repository):

    <wiki>/workbench/data/ai_compute/bars/{symbol}_{后复权|前复权}.csv
    <wiki>/workbench/data/ai_compute/benchmarks/{000300,399006}.csv

Run this after refreshing the wiki data, then commit the generated JSON files:

    ~/Documents/GitHub/llm_wiki/.venv/bin/python scripts/build_ai_compute_chart_data.py
    ~/Documents/GitHub/llm_wiki/.venv/bin/python scripts/build_ai_compute_chart_data.py \
        --source ~/Documents/GitHub/llm_wiki/workbench/data/ai_compute

The output is weekly (one point every 5 trading days) to keep the JSON small
enough for mobile while still giving the ECharts dataZoom something to explore.
The article's key numbers come from the full daily data / analysis CSVs.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import pandas as pd

# symbol, name, lane, kind
UNIVERSE = [
    ("300308", "中际旭创", "光互联", "stock"),
    ("300502", "新易盛", "光互联", "stock"),
    ("300394", "天孚通信", "光互联", "stock"),
    ("002130", "沃尔核材", "光互联", "stock"),
    ("002463", "沪电股份", "PCB/CCL", "stock"),
    ("300476", "胜宏科技", "PCB/CCL", "stock"),
    ("600183", "生益科技", "PCB/CCL", "stock"),
    ("601138", "工业富联", "服务器/整机", "stock"),
    ("000977", "浪潮信息", "服务器/整机", "stock"),
    ("000938", "紫光股份", "服务器/整机", "stock"),
    ("002837", "英维克", "散热/电源/IDC", "stock"),
    ("002851", "麦格米特", "散热/电源/IDC", "stock"),
    ("002335", "科华数据", "散热/电源/IDC", "stock"),
    ("300442", "润泽科技", "散热/电源/IDC", "stock"),
    ("688008", "澜起科技", "存储/接口", "stock"),
    ("603986", "兆易创新", "存储/接口", "stock"),
    ("301308", "江波龙", "存储/接口", "stock"),
    ("688256", "寒武纪", "国产算力芯片", "stock"),
    ("688041", "海光信息", "国产算力芯片", "stock"),
    ("002230", "科大讯飞", "大模型/应用", "stock"),
    ("688111", "金山办公", "大模型/应用", "stock"),
    ("300418", "昆仑万维", "大模型/应用", "stock"),
    ("515880", "通信ETF", "投资工具", "etf"),
    ("159819", "人工智能ETF", "投资工具", "etf"),
    ("512480", "半导体ETF", "投资工具", "etf"),
]

LANE_ORDER = [
    "光互联",
    "PCB/CCL",
    "服务器/整机",
    "散热/电源/IDC",
    "存储/接口",
    "国产算力芯片",
    "大模型/应用",
    "投资工具",
]

# Short labels for the bar chart's x axis; the full names stay in the article.
SHORT_LABELS = {
    "光互联": "光互联",
    "PCB/CCL": "PCB",
    "服务器/整机": "服务器",
    "散热/电源/IDC": "散热",
    "存储/接口": "存储",
    "国产算力芯片": "国产芯片",
    "大模型/应用": "应用",
    "投资工具": "工具",
    "全样本等权": "等权",
}

# One representative per lane, used by the normalised line chart.
REPS = {
    "光互联": "300308",
    "PCB/CCL": "002463",
    "服务器/整机": "601138",
    "散热/电源/IDC": "002837",
    "存储/接口": "688008",
    "国产算力芯片": "688256",
    "大模型/应用": "688111",
    "投资工具": "515880",
}

START = "2015-01-01"
END = "2026-12-10"
REP_START = "2020-07-20"   # 寒武纪上市日：所有车道代表都有数据
EQ_START = "2022-08-05"    # 江波龙上市日：22 只股票都有数据
YTD_BASE = "2025-12-31"
STEP = 5

# 515880 / 512480 had share-split conversions; the data note says use qfq.
YTD_ADJUST = {"515880": "前复权", "512480": "前复权"}

NAMES = {symbol: name for symbol, name, _, _ in UNIVERSE}
LANES = {symbol: lane for symbol, _, lane, _ in UNIVERSE}
KINDS = {symbol: kind for symbol, _, _, kind in UNIVERSE}


def read_close(path: Path) -> pd.Series:
    df = pd.read_csv(path, encoding="utf-8-sig")
    df["日期"] = pd.to_datetime(df["日期"], errors="coerce")
    df["收盘"] = pd.to_numeric(df["收盘"], errors="coerce")
    df = df.dropna(subset=["日期", "收盘"]).sort_values("日期")
    series = df.set_index("日期")["收盘"]
    return series[~series.index.duplicated(keep="last")]


def read_benchmark(path: Path) -> pd.Series:
    df = pd.read_csv(path, encoding="utf-8-sig")
    df["trade_date"] = pd.to_datetime(df["trade_date"], errors="coerce")
    df["close"] = pd.to_numeric(df["close"], errors="coerce")
    df = df.dropna(subset=["trade_date", "close"]).sort_values("trade_date")
    series = df.set_index("trade_date")["close"]
    return series[~series.index.duplicated(keep="last")]


def weekly(series: pd.Series) -> list[list]:
    if series.empty:
        return []
    picked = series.iloc[::STEP]
    if picked.index[-1] != series.index[-1]:
        picked = pd.concat([picked, series.iloc[[-1]]])
    return [[idx.strftime("%Y-%m-%d"), round(float(value), 2)] for idx, value in picked.items()]


def normalise(series: pd.Series, start: str) -> pd.Series:
    series = series.loc[series.index >= pd.Timestamp(start)]
    if series.empty:
        return series
    return series / series.iloc[0] * 100


def ytd(series: pd.Series) -> float | None:
    base = series.loc[series.index <= pd.Timestamp(YTD_BASE)]
    end = series.loc[series.index <= pd.Timestamp(END)]
    if base.empty or end.empty:
        return None
    return (float(end.iloc[-1]) / float(base.iloc[-1]) - 1) * 100


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source",
        default=str(Path.home() / "Documents/GitHub/llm_wiki/workbench/data/ai_compute"),
        help="path to the ai_compute data folder",
    )
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent.parent / "assets/data/ai-compute"),
    )
    args = parser.parse_args()

    source = Path(args.source).expanduser()
    out = Path(args.out)
    bars = source / "bars"
    bench = source / "benchmarks"
    if not bars.is_dir() or not bench.is_dir():
        raise SystemExit(f"source data not found under {source}")

    out.mkdir(parents=True, exist_ok=True)

    prices: dict[str, pd.Series] = {}
    for symbol, name, _, _ in UNIVERSE:
        adjust = YTD_ADJUST.get(symbol, "后复权")
        path = bars / f"{symbol}_{adjust}.csv"
        if not path.is_file():
            print(f"[skip] {symbol} {name}: {path} missing")
            continue
        prices[symbol] = read_close(path)

    if not prices:
        raise SystemExit("no price series found")

    # ---- chart 1: eight lane representatives + ChiNext, 2020-07-20 = 100 ----
    rep_series = {}
    for lane in LANE_ORDER:
        symbol = REPS[lane]
        series = prices.get(symbol)
        if series is None:
            continue
        normalised = normalise(series, REP_START)
        if normalised.empty:
            continue
        rep_series[lane] = normalised

    chi_next = normalise(read_benchmark(bench / "399006.csv"), REP_START)
    lane_payload = {
        "title": "八条车道：复权净值",
        "subtitle": "2020-07-20=100；每条车道一个代表 + 创业板指，周采样",
        "type": "line",
        "yFormat": "index",
        "source": "LLM Wiki AI 算力研究；个股后复权，通信ETF 前复权；数据截至 2026-12-10",
        "series": [
            {"symbol": REPS[lane], "name": f"{NAMES[REPS[lane]]}", "data": weekly(series)}
            for lane, series in rep_series.items()
        ]
        + [{"symbol": "399006", "name": "创业板指", "data": weekly(chi_next)}],
    }

    # ---- chart 2: lane equal-weight YTD returns, bar chart ----
    values: dict[str, float] = {}
    for symbol, series in prices.items():
        value = ytd(series)
        if value is not None:
            values[symbol] = value

    lane_returns = []
    for lane in LANE_ORDER:
        members = [values[s] for s, l in LANES.items() if l == lane and s in values]
        if not members:
            continue
        lane_returns.append([SHORT_LABELS[lane], round(sum(members) / len(members), 1)])

    stock_values = [values[s] for s, k in KINDS.items() if k == "stock" and s in values]
    if stock_values:
        lane_returns.append([SHORT_LABELS["全样本等权"], round(sum(stock_values) / len(stock_values), 1)])

    ytd_payload = {
        "title": "八条车道：2026 年至今收益",
        "subtitle": "车道内等权；个股后复权，折价 ETF 前复权；数据截至 2026-12-10",
        "type": "bar",
        "yFormat": "percent",
        "source": "LLM Wiki AI 算力研究；2026 年至今，基期 2025-12-31",
        "categories": [name for name, _ in lane_returns],
        "series": [
            {
                "name": "2026 年至今收益",
                "data": [value for _, value in lane_returns],
            }
        ],
    }

    # ---- chart 3: 22-stock equal weight vs ChiNext / CSI 300, 2022-08-05 = 100 ----
    stock_series = {}
    for symbol, kind in KINDS.items():
        if kind != "stock" or symbol not in prices:
            continue
        normalised = normalise(prices[symbol], EQ_START)
        if normalised.empty:
            continue
        stock_series[symbol] = normalised

    if stock_series:
        frame = pd.concat(stock_series.values(), axis=1, sort=True).ffill()
        equal_weight = frame.mean(axis=1).dropna()
    else:
        equal_weight = pd.Series(dtype=float)

    chain_payload = {
        "title": "A 股算力链等权 vs 主要指数",
        "subtitle": "2022-08-05=100；22 只股票等权，周采样",
        "type": "line",
        "yFormat": "index",
        "source": "LLM Wiki AI 算力研究；股票后复权，指数为价格指数；数据截至 2026-12-10",
        "series": [
            {"symbol": "EQUAL", "name": "A 股算力链等权", "data": weekly(equal_weight)},
            {
                "symbol": "399006",
                "name": "创业板指",
                "data": weekly(normalise(read_benchmark(bench / "399006.csv"), EQ_START)),
            },
            {
                "symbol": "000300",
                "name": "沪深300",
                "data": weekly(normalise(read_benchmark(bench / "000300.csv"), EQ_START)),
            },
        ],
    }

    payloads = {
        "lane-returns.json": lane_payload,
        "ytd-returns.json": ytd_payload,
        "chain-vs-index.json": chain_payload,
    }
    for filename, payload in payloads.items():
        payload["generatedAt"] = END
        path = out / filename
        path.write_text(
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
            encoding="utf-8",
        )
        points = sum(len(series["data"]) for series in payload["series"])
        print(
            f"[write] {path}  series={len(payload['series'])} points={points}  "
            f"{path.stat().st_size / 1024:.0f} KiB"
        )

    if stock_values:
        import statistics

        print(
            f"[check] YTD stocks={len(stock_values)} "
            f"mean={statistics.fmean(stock_values):.1f}% "
            f"median={statistics.median(stock_values):.1f}% "
            f"min={min(stock_values):.1f}% max={max(stock_values):.1f}%"
        )
    for lane, value in lane_returns:
        print(f"[lane] {lane}: {value:+.1f}%")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
