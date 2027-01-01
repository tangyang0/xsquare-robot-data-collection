"""Standalone report, no JavaScript or network access."""
from html import escape


def report(groups):
    html = ["""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>双臂数采 · 任务质量报告</title><style>
body{font:15px/1.6 system-ui;color:#173536;background:#eff5f3;max-width:1180px;margin:auto;padding:3vw}
h1{margin:0}h2{font-size:24px;margin:0 0 10px}p{color:#506867}section{background:white;border:1px solid #dce7e4;padding:23px;border-radius:16px;margin:18px 0;overflow:auto}
table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums}
th,td{padding:8px;border-bottom:1px solid #e3ece9;text-align:right;white-space:nowrap}th{color:#42655b;background:#eff7f4}td:first-child,th:first-child{text-align:left}
i{display:inline-block;height:9px;background:#11846f;border-radius:4px}.bad{background:#fff5df;color:#8c4805}.bad i{background:#d99025}
strong{color:#086855}summary{cursor:pointer}details{text-align:left;max-width:340px;white-space:normal}
</style><h1>双臂数采 · 任务质量报告</h1>
<p>按任务合并统计，各条记录保持独立。质量提示来自数据流和采集告警，任务成败以人工标注为准。</p>"""]
    for g in groups:
        success = f'{g["success_rate"]:.1%}（已标注 {g["labeled"]} 条）' if g["labeled"] else "未标注"
        html.append(f"""<section><h2>{escape(g['task'])}</h2>
<strong>{g['count']} 条记录　·　{g['frames']:,} 帧　·　{g['seconds']:.2f} 秒　·　{g['flagged']} 条有提示</strong>
<p>成功率　{success}</p><table><tr><th>来源</th><th>帧数</th><th>时长（秒）</th><th>相对时长</th><th>采样质量</th></tr>""")
        peak = max(e["seconds"] for e in g["episodes"]) or 1
        for e in g["episodes"]:
            issues = e["warnings"] or []
            missing = e["missing"]
            flag = bool(issues or missing)
            note = "无提示"
            if flag:
                title = f"{len(missing)} 路缺帧" if missing else f"{len(issues)} 条提示"
                text = [f"{k} 缺 {v} 帧" for k,v in missing.items()] + issues
                note = f"<details><summary>{title}</summary>" + "<br>".join(map(escape,text)) + "</details>"
            html.append(f"""<tr class="{'bad' if flag else ''}"><td>{escape(e['source'])}</td>
<td>{e['frames']}</td><td>{e['seconds']:.2f}</td><td><i style="width:{120*e['seconds']/peak:.1f}px"></i></td>
<td>{note}</td></tr>""")
        html.append("""</table></section><section><h2>关节与夹爪位置分布</h2>
<p>按有效样本加权，排除空值。位置采用原始 CSV 单位。</p>
<table><tr><th>通道</th><th>有效样本</th><th>最小值</th><th>平均值</th><th>标准差</th><th>最大值</th></tr>""")
        for key, v in g["positions"].items():
            html.append(f"<tr><td>{escape(key)}</td><td>{v['samples']:,}</td>" +
                        "".join(f"<td>{v[k]:.5f}</td>" for k in ("min","mean","std","max")) + "</tr>")
        html.append("</table></section>")
    return "".join(html) + "</html>"
