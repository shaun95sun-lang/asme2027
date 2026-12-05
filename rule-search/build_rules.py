"""從規則 PDF 產生 rules.json（條文搜尋頁的資料）。

用法：python build_rules.py ../rule-review/files/ASME2027_rules_zh_1128.pdf
產出 rules.json，並把資料嵌進同資料夾的 index.html。
需要 PyMuPDF（pip install pymupdf）。規則改版時換 PDF 重跑即可。
"""
import json
import os
import re
import sys
import unicodedata

import fitz  # PyMuPDF

HEADER = {"ASME 學生設計競賽", "2027 台灣國內賽中文版規則"}
RE_CLAUSE = re.compile(r"^(\d{1,2}(?:\.\d{1,2})?-\d{1,2})\s+(.*)$")
RE_SECTION = re.compile(r"^(\d{1,2}\.\d{1,2})\s+([^\d\s].*)$")
RE_CHAPTER = re.compile(r"^(\d{1,2})\.\s*([^\d\s.].*)$")
PSEUDO = {"重要須知", "簡介與宗旨"}
LABEL_RE = re.compile(r"^[一-鿿]{2,8}：$")


def is_cjk(ch):
    return ch and unicodedata.east_asian_width(ch) in ("W", "F")


def width(s):
    return sum(2 if is_cjk(c) else 1 for c in s)


def join_lines(lines, pad=0):
    """把 PDF 斷行接回段落：寬度接近整行的行視為自動換行，短行視為段落或表格儲存格結尾。"""
    out = ""
    for i, ln in enumerate(lines):
        if not out:
            out = ln
            continue
        prev = lines[i - 1]
        if LABEL_RE.match(ln):  # 「場地與佈局：」這類小標自成一行
            out += "\n" + ln
            continue
        # 第一行前面被拿掉了條號，量寬度時補回來
        if width(prev) + (pad if i == 1 else 0) >= 56:  # 自動換行，接回去
            if out.endswith("-") or is_cjk(out[-1]) or is_cjk(ln[0]):
                out += ln
            else:
                out += " " + ln
        else:
            out += "\n" + ln
    return out



# ---------- 表格：PDF 抽出來是一格一行，這裡還原成表格 ----------
TERM_RE = re.compile(r"^[\u4e00-\u9fff]{1,8}(\s*\([^)]*\)?)?$")
EN_RE = re.compile(r"^\(?[A-Za-z][A-Za-z \-]*\)?$")
INLINE_RE = re.compile(r"^([\u4e00-\u9fff]{1,8}\s*\([^)]*\))\s+(\S.*)$")
LEVEL_RE = re.compile(r"^(警告|輕微罰則|無效回合|正式警告|比賽取消資格|活動取消資格) \(")


def cjk_join(parts):
    out = ""
    for p in parts:
        p = p.strip()
        if not p:
            continue
        if p[0] == "(" and out:
            out += " " + p
        elif not out or out.endswith("-") or is_cjk(out[-1]) or is_cjk(p[0]) or p[0] in "（）)":
            out += p
        else:
            out += " " + p
    return out


def parse_defs(lines, headers):
    rows, term, dfn = [], [], []
    for ln in lines:
        if ln in headers:
            continue
        if not dfn:
            m = INLINE_RE.match(ln)
            if m and not TERM_RE.match(ln):
                term.append(m.group(1))
                dfn.append(m.group(2))
            elif TERM_RE.match(ln) or EN_RE.match(ln):
                term.append(ln)
                continue
            else:
                dfn.append(ln)
        else:
            dfn.append(ln)
        if dfn and dfn[-1].endswith("。"):
            rows.append([cjk_join(term), cjk_join(dfn)])
            term, dfn = [], []
    assert not term and not dfn, (term, dfn)
    return rows


def parse_checklist(lines):
    rows, item, rule = [], [], []
    for ln in lines:
        if ln.startswith("規則"):
            rule.append(ln)
        elif rule and (ln[0].isdigit() or ln[0] == "("):
            rule.append(ln)
        else:
            if rule:
                rows.append([cjk_join(item), cjk_join(rule)])
                item, rule = [], []
            item.append(ln)
    rows.append([cjk_join(item), cjk_join(rule)])
    return rows


def parse_penalties(lines):
    chunks = []
    for ln in lines:
        if LEVEL_RE.match(ln):
            chunks.append([ln])
        else:
            chunks[-1].append(ln)
    rows = []
    for ch in chunks:
        name = []
        rest = []
        for ln in ch:
            if not rest and (not name or EN_RE.match(ln)):
                if ")" in ln and not ln.rstrip().endswith(")"):
                    i = ln.index(")") + 1
                    name.append(ln[:i])
                    rest.append(ln[i:])
                else:
                    name.append(ln)
            else:
                rest.append(ln)
        body = cjk_join(rest)
        i = body.index("。") + 1
        rows.append([cjk_join(name), body[:i], body[i:]])
    return rows


def parse_objects(lines):
    rows = []
    for ln in lines:
        if ln in ("重物", "球", "沙包"):
            rows.append([ln, "", []])
        elif not rows[-1][1]:
            used, spec = ln.split(" ", 1)
            rows[-1][1] = used
            rows[-1][2].append(spec)
        else:
            rows[-1][2].append(ln)
    return [[a, b, cjk_join(c)] for a, b, c in rows]


def parse_overview(lines):
    rows = []
    for ln in lines:
        if re.match(r"^12\.\d", ln):
            rows.append([[ln], []])
        elif EN_RE.match(ln) and not rows[-1][1]:
            rows[-1][0].append(ln)
        elif len(ln) == 1 and rows[-1][1]:
            rows[-1][1][-1] += ln
        else:
            rows[-1][1].append(ln)
    out = []
    for name, cells in rows:
        assert len(cells) == 3, cells
        out.append([cjk_join(name)] + cells)
    return out


def chunked(lines, n):
    assert len(lines) % n == 0, lines
    return [lines[i:i + n] for i in range(0, len(lines), n)]


# 每個含表格的條目：表頭所在的那一行、表頭欄位、解析方式
TABLES = {
    "3.1": ("用語", ["用語", "定義"], lambda L: parse_defs(L, {"用語", "定義"})),
    "3.2": ("角色", ["角色", "定義"], lambda L: parse_defs(L, {"角色", "定義"})),
    "3.3": ("用語", ["用語", "定義"], lambda L: parse_defs(L, {"用語", "定義"})),
    "8.1": ("項目", ["項目", "相關規則"], lambda L: parse_checklist(L)),
    "10.1": ("等級", ["等級", "影響", "典型觸發條件"], lambda L: parse_penalties(L)),
    "11.2": ("元素", ["元素", "用於", "規格"], lambda L: parse_objects(L)),
    "12": ("項目", ["項目", "靈感來源", "工程焦點", "最高分"], lambda L: parse_overview(L)),
    "12.1": ("項目", ["項目", "分數"], lambda L: chunked(L, 2)),
    "12.2": ("重物", ["重物", "20cm 置物台(x1)", "40cm 置物台(x2)", "60cm 置物台(x3)"], lambda L: chunked(L, 4)),
    "12.5": ("蜂鳴器響起時握住的最高處", ["蜂鳴器響起時握住的最高處", "在人員操作階段達到", "在自主階段達到 (x1.5)"],
             lambda L: chunked(L, 3)),
}


def squash(s):
    return re.sub(r"\s+", "", s)


def build_blocks(eid, lines, pad):
    """回傳 [{"p": 段落} | {"table": {...}}]，並確認表格內容和原文逐字相同。"""
    if eid not in TABLES:
        return [{"p": join_lines(lines, pad)}] if lines else []
    marker, head, parse = TABLES[eid]
    whole = squash("".join(head))
    start = next(i for i, l in enumerate(lines) if l == marker or squash(l) == whole)
    before, tbl = lines[:start], lines[start:]
    # 跳過表頭本身（可能一行或多行）
    joined_head = squash("".join(head))
    k, acc = 0, ""
    while squash(acc) != joined_head:
        acc += tbl[k]
        k += 1
        assert len(squash(acc)) <= len(joined_head), (eid, acc)
    body = tbl[k:]
    rows = parse(body)
    got = squash("".join(c for r in rows for c in r))
    want = squash("".join(h for h in body if h not in head))
    assert got == want, f"{eid} 表格內容和原文不符\n{got}\n{want}"
    blocks = []
    if before:
        blocks.append({"p": join_lines(before, pad)})
    blocks.append({"table": {"head": head, "rows": rows}})
    return blocks


def kind_of(cid):
    if "-" in cid:
        return "條"
    if "." in cid:
        return "節"
    return "章"


def main(pdf):
    doc = fitz.open(pdf)
    entries = []
    cur = None
    in_toc = False
    for pno, page in enumerate(doc, start=1):
        for raw in page.get_text().splitlines():
            ln = raw.strip()
            if not ln or ln in HEADER or ln == str(pno):
                continue
            if ln == "內容大綱":
                in_toc = True
                continue
            if in_toc:
                if ln in PSEUDO and "...." not in ln:
                    in_toc = False
                else:
                    continue
            m = None
            if ln in PSEUDO:
                cur = {"id": "", "title": ln, "page": pno, "lines": []}
                entries.append(cur)
                continue
            for rx in (RE_CLAUSE, RE_SECTION, RE_CHAPTER):
                m = rx.match(ln)
                if m:
                    cid, rest = m.group(1), m.group(2).strip()
                    if int(cid.split(".")[0].split("-")[0]) > 16:
                        m = None
                    break
            if m:
                # 條文沒有獨立標題（中文小標在 PDF 裡不是粗體，無從辨認），整句保留在內文
                title, body = (rest, "") if kind_of(cid) != "條" else ("", rest)
                cur = {"id": cid, "title": title, "page": pno, "lines": [body] if body else [],
                       "pad": width(cid) + 1}
                entries.append(cur)
                continue
            if cur is not None:
                cur["lines"].append(ln)

    # 同一個節號出現兩次時（例如第 12 節的項目總表），前一次是表格列，不是標題：併回所屬章
    seen = {}
    final = []
    for e in entries:
        if e["id"] and e["id"] in seen:
            fake = seen[e["id"]]
            final.remove(fake)
            parent = next(x for x in reversed(final) if x["id"] == e["id"].split(".")[0])
            parent["lines"] += [f"{fake['id']} {fake['title']}"] + fake["lines"]
        if e["id"]:
            seen[e["id"]] = e
        final.append(e)

    out = []
    for e in final:
        blocks = build_blocks(e["id"], [l for l in e["lines"] if l], e.get("pad", 0))
        out.append({
            "id": e["id"],
            "kind": kind_of(e["id"]) if e["id"] else "",
            "title": e["title"],
            "page": e["page"],
            "blocks": blocks,
        })
    return out


if __name__ == "__main__":
    data = main(sys.argv[1])
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "rules.json"), "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=0)
    # 嵌進 index.html，頁面不需另外載入資料（離線、file:// 也能用）
    page = os.path.join(here, "index.html")
    html = open(page, encoding="utf-8").read()
    blob = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    html, n = re.subn(r'(<script id="rules-data" type="application/json">).*?(</script>)',
                      lambda m: m.group(1) + blob + m.group(2), html, count=1, flags=re.S)
    assert n == 1, "index.html 找不到 rules-data 區塊"
    with open(page, "w", encoding="utf-8", newline="\n") as f:
        f.write(html)
    print(len(data), "entries ->", page)
