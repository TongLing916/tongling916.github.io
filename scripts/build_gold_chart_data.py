#!/usr/bin/env python3
"""Build the JSON data used by the interactive gold charts.

The source data lives in the LLM Wiki (outside this repository):

    <wiki>/14-量化交易入门/notebooks/{symbol}_后复权.csv
    <wiki>/14-量化交易入门/12-黄金板块价值投资研究/data/benchmarks/AU9999.csv

Run this after refreshing the wiki data, then commit the generated JSON files:

    python3 scripts/build_gold_chart_data.py
    python3 scripts/build_gold_chart_data.py --source ~/somewhere/14-量化交易入门

The output is intentionally weekly (one point every 5 trading days) to keep the
JSON small enough for mobile while still giving the ECharts dataZoom something
to explore. The article's key numbers come from the full daily data.
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path

import pandas as pd

UNIVERSE = [
    ("600547", "山东黄金", "stock"),
    ("600489", "中金黄金", "stock"),
    ("601899", "紫金矿业", "stock"),
    ("600988", "赤峰黄金", "stock"),
    ("000975", "山金国际", "stock"),
    ("002155", "湖南黄金", "stock"),
    ("601069", "西部黄金", "stock"),
    ("001337", "四川黄金", "stock"),
    ("600612", "老凤祥", "stock"),
    ("002867", "周大生", "stock"),
    ("605599", "菜百股份", "stock"),
    ("600916", "中国黄金", "stock"),
    ("002345", "潮宏基", "stock"),
    ("518880", "华安黄金ETF", "etf"),
    ("159934", "易方达黄金ETF", "etf"),
    ("517400", "黄金股ETF国泰", "etf"),
]
MINERS = {"600547", "600489", "601899", "600988", "000975", "002155", "601069", "001337"}
START = "2015-01-01"
END = "2026-12-10"
GOLD_START = "2017-01-01"
STEP = 5  # trading days between points


def read_close(path: Path, date_col: str, close_col: str) -> pd.Series:
    df = pd.read_csv(path, encoding="utf-8-sig")
    df[date_col] = pd.to_datetime(df[date_col], errors="coerce")
    df[close_col] = pd.to_numeric(df[close_col], errors="coerce")
    df = df.dropna(subset=[date_col, close_col]).sort_values(date_col)
    series = df.set_index(date_col)[close_col]
    return series[~series.index.duplicated(keep="last")]


def weekly(series: pd.Series) -> list[list]:
    if series.empty:
        return []
    picked = series.iloc[::STEP]
    if picked.index[-1] != series.index[-1]:
        picked = pd.concat([picked, series.iloc[[-1]]])
    return [[idx.strftime("%Y-%m-%d"), round(float(value), 2)] for idx, value in picked.items()]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source",
        default=str(Path.home() / "Documents/GitHub/llm_wiki/14-量化交易入门"),
        help="path to the 14-量化交易入门 folder",
    )
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent.parent / "assets/data/gold"),
    )
    args = parser.parse_args()

    source = Path(args.source).expanduser()
    out = Path(args.out)
    notebooks = source / "notebooks"
    bench = source / "12-黄金板块价值投资研究/data/benchmarks/AU9999.csv"
    if not notebooks.is_dir() or not bench.is_file():
        raise SystemExit(f"source data not found under {source}")

    out.mkdir(parents=True, exist_ok=True)

    prices: dict[str, pd.Series] = {}
    names: dict[str, str] = {}
    for symbol, name, _ in UNIVERSE:
        path = notebooks / f"{symbol}_后复权.csv"
        if not path.is_file():
            print(f"[skip] {symbol} {name}: {path} missing")
            continue
        series = read_close(path, "日期", "收盘")
        series = series.loc[(series.index >= START) & (series.index <= END)]
        if series.empty:
            print(f"[skip] {symbol} {name}: no rows in range")
            continue
        prices[symbol] = series
        names[symbol] = name

    if not prices:
        raise SystemExit("no price series found")

    normalized = {symbol: series / series.iloc[0] * 100 for symbol, series in prices.items()}
    drawdowns = {symbol: (series / series.cummax() - 1) * 100 for symbol, series in prices.items()}

    def line_payload(title: str, subtitle: str, y_format: str, data: dict[str, pd.Series]) -> dict:
        return {
            "title": title,
            "subtitle": subtitle,
            "type": "line",
            "yFormat": y_format,
            "source": "LLM Wiki 黄金板块研究；后复权收盘，数据截至 2026-12-10",
            "series": [
                {
                    "symbol": symbol,
                    "name": names[symbol],
                    "data": weekly(series),
                }
                for symbol, series in data.items()
            ],
        }

    sector = line_payload(
        "黄金产业链：复权净值",
        "2015=100；16 个标的，周采样，可拖动/缩放",
        "index",
        normalized,
    )
    drawdown = line_payload(
        "黄金产业链：从各自高点的回撤",
        "单位 %；负值表示距历史高点回撤，周采样",
        "percent",
        drawdowns,
    )

    sge = read_close(bench, "trade_date", "close")
    sge = sge.loc[(sge.index >= GOLD_START) & (sge.index <= END)]
    sge_norm = sge / sge.iloc[0] * 100
    miner_series = {}
    for symbol in MINERS:
        series = prices.get(symbol)
        if series is None:
            continue
        series = series.loc[series.index >= GOLD_START]
        if series.empty:
            continue
        miner_series[symbol] = series / series.iloc[0] * 100
    if miner_series:
        eq = pd.concat(miner_series.values(), axis=1, sort=True).mean(axis=1)
        eq = eq.dropna()
    else:
        eq = pd.Series(dtype=float)

    gold_vs_miners = {
        "title": "上海金 vs A 股金矿等权组合",
        "subtitle": "2017=100；周采样，可拖动/缩放",
        "type": "line",
        "yFormat": "index",
        "source": "SGE Au99.99 与 8 只 A 股金矿等权组合；数据截至 2026-12-10",
        "series": [
            {"symbol": "AU9999", "name": "上海金 Au99.99", "data": weekly(sge_norm)},
            {"symbol": "MINERS", "name": "A 股金矿等权", "data": weekly(eq)},
        ],
    }

    payloads = {
        "sector-returns.json": sector,
        "drawdowns.json": drawdown,
        "gold-vs-miners.json": gold_vs_miners,
    }
    for filename, payload in payloads.items():
        payload["generatedAt"] = datetime.now().strftime("%Y-%m-%d")
        path = out / filename
        path.write_text(json.dumps(payload, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
        points = sum(len(series["data"]) for series in payload["series"])
        print(f"[write] {path}  series={len(payload['series'])} points={points}  {path.stat().st_size/1024:.0f} KiB")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
