#!/usr/bin/env python3
"""Build the JSON data used by the interactive semiconductor charts.

The source data lives in the LLM Wiki (outside this repository):

    <wiki>/workbench/data/semiconductor/bars/{symbol}_{后复权|前复权}.csv
    <wiki>/workbench/data/semiconductor/benchmarks/000688.csv

Run this after refreshing the wiki data, then commit the generated JSON files:

    ~/Documents/GitHub/llm_wiki/.venv/bin/python scripts/build_semiconductor_chart_data.py
    ~/Documents/GitHub/llm_wiki/.venv/bin/python scripts/build_semiconductor_chart_data.py \
        --source ~/Documents/GitHub/llm_wiki/workbench/data/semiconductor

The output is weekly (one point every 5 trading days) to keep the JSON small
enough for mobile while still giving the ECharts dataZoom something to explore.
The article's key numbers come from the full daily data / analysis CSVs.
"""

from __future__ import annotations

import argparse
import json
import statistics
from pathlib import Path

import pandas as pd

# symbol, name, stage, kind, note
UNIVERSE = [
    ("603501", "韦尔股份", "设计", "stock", "CIS 图像传感器"),
    ("603986", "兆易创新", "设计", "stock", "存储/MCU"),
    ("688008", "澜起科技", "设计", "stock", "内存接口芯片"),
    ("688256", "寒武纪", "设计", "stock", "AI 芯片"),
    ("688041", "海光信息", "设计", "stock", "CPU/DCU"),
    ("300661", "圣邦股份", "设计", "stock", "模拟芯片"),
    ("688981", "中芯国际", "制造", "stock", "晶圆代工"),
    ("688347", "华虹公司", "制造", "stock", "晶圆代工"),
    ("600460", "士兰微", "制造", "stock", "IDM/功率"),
    ("600584", "长电科技", "封测", "stock", "封测龙头"),
    ("002156", "通富微电", "封测", "stock", "封测"),
    ("002185", "华天科技", "封测", "stock", "封测"),
    ("002371", "北方华创", "设备/材料", "stock", "半导体设备"),
    ("688012", "中微公司", "设备/材料", "stock", "刻蚀设备"),
    ("688072", "拓荆科技", "设备/材料", "stock", "薄膜沉积"),
    ("688126", "沪硅产业", "设备/材料", "stock", "硅片"),
    ("688019", "安集科技", "设备/材料", "stock", "CMP 材料"),
    ("512480", "半导体ETF", "投资工具", "etf", "中证全指半导体 ETF"),
    ("159995", "芯片ETF", "投资工具", "etf", "国证半导体芯片 ETF"),
]

STAGE_ORDER = ["设计", "制造", "封测", "设备/材料", "投资工具"]

SHORT_STAGE = {
    "设计": "设计",
    "制造": "制造",
    "封测": "封测",
    "设备/材料": "设备材料",
    "投资工具": "工具",
    "全样本等权": "等权",
    "科创50": "科创50",
}

SHORT_NAME = {
    "603501": "韦尔",
    "603986": "兆易",
    "688008": "澜起",
    "688256": "寒武纪",
    "688041": "海光",
    "300661": "圣邦",
    "688981": "中芯",
    "688347": "华虹",
    "600460": "士兰微",
    "600584": "长电",
    "002156": "通富",
    "002185": "华天",
    "002371": "北方华创",
    "688012": "中微",
    "688072": "拓荆",
    "688126": "沪硅",
    "688019": "安集",
}

START = "2015-01-01"
END = "2026-12-10"
STAGE_START = "2022-08-12"  # 海光上市日；华虹 2023-08 上市后纳入
YTD_BASE = "2025-12-31"
STEP = 5

# 512480 had a share-split conversion; use qfq. 159995's hfq bar was patched.
YTD_ADJUST = {"512480": "前复权"}

NAMES = {symbol: name for symbol, name, _, _, _ in UNIVERSE}
STAGES = {symbol: stage for symbol, _, stage, _, _ in UNIVERSE}
KINDS = {symbol: kind for symbol, _, _, kind, _ in UNIVERSE}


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


def stage_series(prices: dict[str, pd.Series], stage: str, start: str) -> pd.Series:
    series = {}
    for symbol, member_stage in STAGES.items():
        if member_stage != stage or symbol not in prices:
            continue
        normalised = normalise(prices[symbol], start)
        if not normalised.empty:
            series[symbol] = normalised
    if not series:
        return pd.Series(dtype=float)
    frame = pd.concat(series.values(), axis=1, sort=True).ffill()
    return frame.mean(axis=1).dropna()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source",
        default=str(Path.home() / "Documents/GitHub/llm_wiki/workbench/data/semiconductor"),
        help="path to the semiconductor data folder",
    )
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent.parent / "assets/data/semiconductor"),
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
    for symbol, name, _, _, _ in UNIVERSE:
        adjust = YTD_ADJUST.get(symbol, "后复权")
        path = bars / f"{symbol}_{adjust}.csv"
        if not path.is_file():
            print(f"[skip] {symbol} {name}: {path} missing")
            continue
        prices[symbol] = read_close(path)

    if not prices:
        raise SystemExit("no price series found")

    # ---- chart 1: five-stage equal weight + STAR 50, 2022-08-12 = 100 ----
    stage_lines = {}
    for stage in STAGE_ORDER:
        series = stage_series(prices, stage, STAGE_START)
        if not series.empty:
            stage_lines[stage] = series

    star50 = normalise(read_benchmark(bench / "000688.csv"), STAGE_START)
    stage_payload = {
        "title": "五个阶段：等权复权净值",
        "subtitle": "2022-08-12=100；阶段内等权，晚上市公司从上市日起纳入，周采样",
        "type": "line",
        "yFormat": "index",
        "source": "LLM Wiki 半导体研究；个股后复权，512480 前复权；数据截至 2026-12-10",
        "series": [
            {
                "symbol": f"STAGE:{stage}",
                "name": stage,
                "data": weekly(series),
            }
            for stage, series in stage_lines.items()
        ]
        + [{"symbol": "000688", "name": "科创50", "data": weekly(star50)}],
    }

    # ---- chart 2: stage equal-weight YTD returns, bar chart ----
    values: dict[str, float] = {}
    for symbol, series in prices.items():
        value = ytd(series)
        if value is not None:
            values[symbol] = value

    stage_returns = []
    for stage in STAGE_ORDER:
        members = [values[s] for s, st in STAGES.items() if st == stage and s in values]
        if not members:
            continue
        stage_returns.append([SHORT_STAGE[stage], round(statistics.fmean(members), 1)])

    stock_values = [values[s] for s, kind in KINDS.items() if kind == "stock" and s in values]
    if stock_values:
        stage_returns.append([SHORT_STAGE["全样本等权"], round(statistics.fmean(stock_values), 1)])

    star50_values = ytd(read_benchmark(bench / "000688.csv"))
    if star50_values is not None:
        stage_returns.append([SHORT_STAGE["科创50"], round(star50_values, 1)])

    stage_bar_payload = {
        "title": "五个阶段：2026 年至今收益",
        "subtitle": "阶段内等权；个股后复权，512480 前复权；数据截至 2026-12-10",
        "type": "bar",
        "yFormat": "percent",
        "source": "LLM Wiki 半导体研究；2026 年至今，基期 2025-12-31",
        "categories": [name for name, _ in stage_returns],
        "series": [
            {
                "name": "2026 年至今收益",
                "data": [value for _, value in stage_returns],
            }
        ],
    }

    # ---- chart 3: top five + bottom five stocks by YTD ----
    stock_rank = sorted(
        ((symbol, value) for symbol, value in values.items() if KINDS.get(symbol) == "stock"),
        key=lambda item: item[1],
        reverse=True,
    )
    head = stock_rank[:5]
    tail = stock_rank[-5:]
    focus = head + tail
    focus_payload = {
        "title": "首尾十只：2026 年至今收益",
        "subtitle": "涨幅前五 + 跌幅前五；后复权，数据截至 2026-12-10",
        "type": "bar",
        "yFormat": "percent",
        "source": "LLM Wiki 半导体研究；2026 年至今，基期 2025-12-31",
        "categories": [SHORT_NAME.get(symbol, NAMES[symbol]) for symbol, _ in focus],
        "series": [
            {
                "name": "2026 年至今收益",
                "data": [round(value, 1) for _, value in focus],
            }
        ],
    }

    payloads = {
        "stage-returns.json": stage_payload,
        "stage-ytd.json": stage_bar_payload,
        "stock-dispersion.json": focus_payload,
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
        print(
            f"[check] stocks={len(stock_values)} mean={statistics.fmean(stock_values):.1f}% "
            f"median={statistics.median(stock_values):.1f}% "
            f"min={min(stock_values):.1f}% max={max(stock_values):.1f}%"
        )
    for stage, value in stage_returns:
        print(f"[stage] {stage}: {value:+.1f}%")
    print("[focus]", ", ".join(f"{NAMES[s]} {v:+.1f}%" for s, v in focus))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
