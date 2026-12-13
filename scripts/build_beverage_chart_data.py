#!/usr/bin/env python3
"""Build the JSON data used by the interactive milk-tea / coffee charts.

Data source: Eastmoney push2his K-line (fqt=1, forward-adjusted) for HK,
A-share and US-listed names; 瑞幸 is OTC and not covered by Eastmoney, so its
daily closes come from Tencent's proxy finance endpoint. The article's numbers
use the full daily series; the charts sample every fifth trading day to stay
small on mobile.

Universe (16 names, matching the article):
  加盟茶饮 5: 蜜雪集团、古茗、茶百道、沪上阿姨、霸王茶姬
  直营茶饮 1: 奈雪的茶
  咖啡     3: 瑞幸咖啡、星巴克、Tims 中国
  上游供应 4: 佳禾食品、熊猫乳品、恒鑫生活、海融科技
  瓶装饮料 3: 农夫山泉、东鹏饮料、康师傅
Benchmarks: 恒生指数 (HSI), 沪深 300 (000300.SH).

Notes:
- 茶百道 (02555.HK) has been suspended since 2026-10-13; its last trading day
  is 2026-10-12. The sector chart stops its line there; the equal-weight
  composite carries the last price forward and says so.
- 瑞幸 is OTC (LKNCY), so its liquidity is not comparable to HK/US-listed
  peers; it is fetched separately from Tencent's proxy endpoint.
- Forward-adjusted prices are used for returns and drawdowns. The suspension
  means 茶百道's 2026 YTD return is measured to 2026-10-12, not 12-10.

Usage (the repo has no pandas; use the llm_wiki venv):
  ~/Documents/GitHub/llm_wiki/.venv/bin/python scripts/build_beverage_chart_data.py
"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

import pandas as pd

# symbol, display name, group
UNIVERSE = [
    ("02097.HK", "蜜雪集团", "加盟茶饮"),
    ("01364.HK", "古茗", "加盟茶饮"),
    ("02555.HK", "茶百道", "加盟茶饮"),
    ("02589.HK", "沪上阿姨", "加盟茶饮"),
    ("CHA.US", "霸王茶姬", "加盟茶饮"),
    ("02150.HK", "奈雪的茶", "直营茶饮"),
    ("LKNCY", "瑞幸咖啡", "咖啡"),
    ("SBUX.US", "星巴克", "咖啡"),
    ("THCH.US", "Tims 中国", "咖啡"),
    ("605300.SH", "佳禾食品", "上游供应链"),
    ("300898.SZ", "熊猫乳品", "上游供应链"),
    ("301501.SZ", "恒鑫生活", "上游供应链"),
    ("300915.SZ", "海融科技", "上游供应链"),
    ("09633.HK", "农夫山泉", "瓶装饮料"),
    ("605499.SH", "东鹏饮料", "瓶装饮料"),
    ("00322.HK", "康师傅", "瓶装饮料"),
]

BENCH = {"HSI": "恒生指数", "000300.SH": "沪深 300"}

SECID = {
    "02097.HK": "116.02097",
    "01364.HK": "116.01364",
    "02555.HK": "116.02555",
    "02589.HK": "116.02589",
    "CHA.US": "105.CHA",
    "02150.HK": "116.02150",
    "SBUX.US": "105.SBUX",
    "THCH.US": "105.THCH",
    "605300.SH": "1.605300",
    "300898.SZ": "0.300898",
    "301501.SZ": "0.301501",
    "300915.SZ": "0.300915",
    "09633.HK": "116.09633",
    "605499.SH": "1.605499",
    "00322.HK": "116.00322",
    "HSI": "100.HSI",
    "000300.SH": "1.000300",
}
START = "2025-12-01"
END = "2026-12-10"
YTD_BASE = "2025-12-31"
STEP = 5

GROUPS = {
    "加盟茶饮": ["蜜雪集团", "古茗", "茶百道", "沪上阿姨", "霸王茶姬"],
    "咖啡与直营": ["奈雪的茶", "瑞幸咖啡", "星巴克", "Tims 中国"],
    "上游供应链": ["佳禾食品", "熊猫乳品", "恒鑫生活", "海融科技"],
}

UA = (
    "Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) "
    "AppleWebKit/537.36 (KHTML, like Gecko) Chrome/120.0 Safari/537.36"
)


def curl_json(url: str) -> dict:
    last = ""
    for attempt in range(4):
        try:
            result = subprocess.run(
                ["/usr/bin/curl", "-sS", "--noproxy", "*", "--max-time", "30",
                 "-H", f"User-Agent: {UA}", url],
                capture_output=True, timeout=40,
            )
            if result.returncode == 0 and result.stdout.strip():
                return json.loads(result.stdout.decode("utf-8", errors="replace"))
            last = result.stderr.decode("utf-8", errors="replace") or f"rc={result.returncode}"
        except Exception as exc:  # noqa: BLE001
            last = str(exc)
        time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"request failed: {last}")


def fetch_eastmoney(secid: str, start: str, end: str) -> list[str]:
    url = (
        "https://push2his.eastmoney.com/api/qt/stock/kline/get?"
        f"secid={secid}&fields1=f1,f2,f3,f4,f5,f6"
        "&fields2=f51,f52,f53,f54,f55,f56,f57,f58"
        f"&klt=101&fqt=1&beg={start.replace('-', '')}&end={end.replace('-', '')}"
    )
    data = curl_json(url)
    rows = ((data.get("data") or {}).get("klines")) or []
    if not rows:
        raise RuntimeError(f"{secid}: empty rows")
    return rows


def fetch_luckin(start: str, end: str) -> list[list]:
    """Luckin (LKNCY) is OTC; Eastmoney has no K-line. Tencent's proxy does."""
    url = (
        "https://proxy.finance.qq.com/ifzqgtimg/appstock/app/fqkline/get?"
        f"param=usLKNCY.PS,day,{start},{end},400,qfq"
    )
    data = curl_json(url)
    node = (data.get("data") or {}).get("usLKNCY.PS") or {}
    rows = node.get("qfqday") or node.get("day") or []
    if not rows:
        raise RuntimeError("LKNCY: empty rows")
    return rows


def read_close(symbol: str) -> pd.Series:
    if symbol == "LKNCY":
        rows = fetch_luckin(START, END)
        triples = [r[:3] for r in rows]
    else:
        rows = fetch_eastmoney(SECID[symbol], START, END)
        triples = [[r.split(",")[0], r.split(",")[1], r.split(",")[2]] for r in rows]
    frame = pd.DataFrame(triples, columns=["date", "open", "close"])
    frame["date"] = pd.to_datetime(frame["date"], errors="coerce")
    frame["close"] = pd.to_numeric(frame["close"], errors="coerce")
    frame = frame.dropna(subset=["date", "close"]).sort_values("date")
    series = frame.set_index("date")["close"]
    return series[~series.index.duplicated(keep="last")]


def base_value(series: pd.Series) -> float | None:
    eligible = series.loc[series.index <= pd.Timestamp(YTD_BASE)]
    if eligible.empty:
        return None
    return float(eligible.iloc[-1])


def ytd_series(series: pd.Series) -> pd.Series:
    eligible = series.loc[series.index <= pd.Timestamp(YTD_BASE)]
    if eligible.empty:
        return pd.Series(dtype=float)
    base_date = eligible.index[-1]
    base = float(eligible.iloc[-1])
    series = series.loc[series.index >= base_date]
    return series / base * 100


def drawdown_series(series: pd.Series) -> pd.Series:
    series = series.loc[series.index >= pd.Timestamp("2026-01-01")]
    if series.empty:
        return series
    return (series / series.cummax() - 1) * 100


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
        "--out",
        default=str(Path(__file__).resolve().parent.parent / "assets/data/beverage"),
    )
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    closes: dict[str, pd.Series] = {}
    names: dict[str, str] = {}
    groups: dict[str, str] = {}
    for code, name, group in UNIVERSE + [(c, n, "指数") for c, n in BENCH.items()]:
        series = read_close(code)
        time.sleep(0.6)
        closes[code] = series
        names[code] = name
        groups[code] = group
        print(f"[fetch] {code:12s} {name:6s} {len(series):3d} rows  {series.index[0].date()} .. {series.index[-1].date()}")

    # YTD table / sanity checks
    rows = []
    for code, name, group in UNIVERSE:
        series = closes[code]
        base = base_value(series)
        last_date = series.index[-1].date()
        last = float(series.iloc[-1])
        ret = (last / base - 1) * 100 if base else float("nan")
        high = series.loc[series.index >= pd.Timestamp("2026-01-01")].max()
        high_date = series.loc[series.index >= pd.Timestamp("2026-01-01")].idxmax().date()
        drawdown = (last / high - 1) * 100 if high else float("nan")
        rows.append(
            {
                "code": code,
                "name": name,
                "group": group,
                "base": round(base, 4) if base else None,
                "last": round(last, 4),
                "last_date": str(last_date),
                "ytd": round(ret, 2),
                "high": round(float(high), 4),
                "high_date": str(high_date),
                "drawdown": round(float(drawdown), 2),
            }
        )
    table = pd.DataFrame(rows).sort_values("ytd", ascending=False)
    print("\n== 2026 YTD ==")
    print(table.to_string(index=False))
    valid = table["ytd"].dropna()
    print(f"\nmedian {valid.median():.1f}%  mean {valid.mean():.1f}%  max {valid.max():.1f}%  min {valid.min():.1f}%  spread {valid.max()-valid.min():.1f}pp")
    print("\n== benchmarks ==")
    for code, name in BENCH.items():
        series = closes[code]
        base = base_value(series)
        print(f"{name}: {(float(series.iloc[-1])/base-1)*100:.1f}% YTD")

    # Sector returns: every name, own dates, 2026-01-01 = 100
    sector_series = []
    for code, name, group in UNIVERSE:
        values = ytd_series(closes[code])
        sector_series.append(
            {"symbol": code, "name": name, "group": group, "data": weekly(values)}
        )
    sector = {
        "title": "奶茶咖啡产业链：复权净值",
        "subtitle": "2025-12-31=100；16 个标的，周采样；茶百道 10-12 后停牌",
        "type": "line",
        "yFormat": "index",
        "source": "腾讯 K 线前复权收盘；数据截至 2026-12-10（茶百道截至 2026-10-12）",
        "series": sector_series,
    }

    drawdowns = []
    for code, name, group in UNIVERSE:
        values = drawdown_series(closes[code])
        drawdowns.append(
            {"symbol": code, "name": name, "group": group, "data": weekly(values)}
        )
    drawdown_payload = {
        "title": "奶茶咖啡产业链：从 2026 年高点的回撤",
        "subtitle": "单位 %；负值表示距 2026 年内高点回撤，周采样",
        "type": "line",
        "yFormat": "percent",
        "source": "腾讯 K 线前复权收盘；数据截至 2026-12-10（茶百道截至 2026-10-12）",
        "series": drawdowns,
    }

    # Equal-weight composites on the HSI calendar; suspended names carry forward.
    calendar = closes["HSI"].index
    composite_lines = []
    for label, members in GROUPS.items():
        member_series = []
        for member in members:
            code = next(c for c, n, _ in UNIVERSE if n == member)
            series = closes[code].reindex(calendar).ffill()
            values = ytd_series(series)
            if not values.empty:
                member_series.append(values)
        if not member_series:
            continue
        frame = pd.concat(member_series, axis=1)
        equal = frame.mean(axis=1).dropna()
        composite_lines.append({"symbol": label, "name": label, "data": weekly(equal)})
    hsi = ytd_series(closes["HSI"])
    composite_lines.append({"symbol": "HSI", "name": "恒生指数", "data": weekly(hsi)})
    composite = {
        "title": "三种生意：加盟茶饮 vs 咖啡与直营 vs 上游供应链",
        "subtitle": "2025-12-31=100；组内等权，停牌股按最后价计入；周采样",
        "type": "line",
        "yFormat": "index",
        "source": "腾讯 K 线前复权收盘；数据截至 2026-12-10",
        "series": composite_lines,
    }

    payloads = {
        "sector-returns.json": sector,
        "drawdowns.json": drawdown_payload,
        "brand-vs-supply.json": composite,
    }
    for filename, payload in payloads.items():
        payload["generatedAt"] = datetime.now().strftime("%Y-%m-%d")
        path = out / filename
        path.write_text(
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
            encoding="utf-8",
        )
        points = sum(len(series["data"]) for series in payload["series"])
        print(f"[write] {path}  series={len(payload['series'])} points={points}  {path.stat().st_size/1024:.0f} KiB")

    table.to_csv("/tmp/beverage_ytd.csv", index=False, encoding="utf-8-sig")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
