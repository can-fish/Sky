"""Fit the board's eight detector bytes. The caller supplies disjoint, labelled splits."""
from collections import Counter
from dataclasses import dataclass
from statistics import median_low

from cone import detect


def _check(samples):
    if not samples:
        raise ValueError("请先添加已标注的图片，空场图也要确认无锥桶。")
    for name, raw, boxes in samples:
        if len(raw) != 188 * 80:
            raise ValueError(f"{name} 需要 188×80 灰度原图。")
        if boxes is None:
            raise ValueError(f"{name} 尚未标注。")
        for x, y, w, h in boxes:
            if not (0 <= x < x+w <= 188 and 0 <= y < y+h <= 80):
                raise ValueError(f"{name} 的标注框越界或面积为零。")


def _iou(a, b):
    x, y, w, h = a
    u, v, m, n = b
    dx = min(x+w, u+m) - max(x, u)
    dy = min(y+h, v+n) - max(y, v)
    overlap = dx*dy if dx > 0 and dy > 0 else 0
    return overlap / (w*h + m*n - overlap)


def _match(truth, found):
    """Maximum one-to-one matches at IoU >= 0.5, preferring closer boxes."""
    edges = []
    best = []
    for pred in found:
        options = [(_iou(pred, box), i) for i, box in enumerate(truth)]
        edges.append([i for score, i in sorted(options, reverse=True) if score >= .5])
        best.append(max(options, default=(0, -1))[0])
    pairs = {}

    def assign(j, seen):
        for i in edges[j]:
            if i in seen:
                continue
            seen.add(i)
            if i not in pairs or assign(pairs[i], seen):
                pairs[i] = j
                return True
        return False

    for j in sorted(range(len(found)), key=best.__getitem__, reverse=True):
        assign(j, set())
    return pairs


def _percent(n, d):
    return f"{n/d:.1%}" if d else "无数据"


@dataclass
class _Counts:
    tp: int = 0
    fp: int = 0
    fn: int = 0
    empty: int = 0
    alarms: int = 0
    overlap: float = 0

    def rank(self):
        # Training always has labelled cones. Prefer recall at equal micro F1.
        return (2*self.tp / (2*self.tp + self.fp + self.fn),
                self.tp, -self.alarms, -self.fp, self.overlap)

    def report(self, title, n):
        hits = self.tp
        lines = [
            f"{title}共 {n} 张，含空场 {self.empty} 张，标注锥桶 {hits+self.fn} 个。",
            f"命中 {hits} 个，误检 {self.fp} 个，漏检 {self.fn} 个（IoU ≥ 0.5，一对一匹配）。",
            f"精确率 {_percent(hits, hits+self.fp)}，召回率 {_percent(hits, hits+self.fn)}，"
            f"F1 {_percent(2*hits, 2*hits+self.fp+self.fn)}。",
        ]
        if self.empty:
            lines.append(f"空场误报 {self.alarms}/{self.empty} 张（{_percent(self.alarms, self.empty)}）。")
        else:
            lines.append("缺少空场图，无法衡量无锥桶时的误报。")
        if self.empty == n:
            lines.append("本组只有空场图，无法评估锥桶召回率。")
        elif n - self.empty < 5:
            lines.append("含锥桶的图片较少，建议补充不同距离、光照和背景的画面。")
        return "\n".join(lines)


def _evaluate(samples, params, rows=None, progress=None):
    counts = _Counts()
    last = 0
    for k, (name, raw, truth) in enumerate(samples, 1):
        found = detect(raw, params)
        pairs = _match(truth, found)
        tp = len(pairs)
        fp, fn = len(found)-tp, len(truth)-tp
        counts.tp += tp
        counts.fp += fp
        counts.fn += fn
        counts.overlap += sum(_iou(truth[i], found[j]) for i, j in pairs.items())
        if not truth:
            counts.empty += 1
            counts.alarms += bool(found)
        if rows is not None:
            missed = [b for i, b in enumerate(truth) if i not in pairs]
            extra = [b for j, b in enumerate(found) if j not in pairs.values()]
            # A file name might otherwise become a formula when opened in Excel.
            if name.lstrip().startswith(("=", "+", "-", "@")):
                name = "'" + name
            rows.append([name, len(truth), len(found), tp, fp, fn,
                         str(extra), str(missed), str(truth), str(found), str(list(params))])
        pct = k*100 // len(samples)
        if progress and pct != last:
            progress(pct)
            last = pct
    return counts


def validate(samples, params, progress):
    """Evaluate frozen parameters on every supplied image, with no search or fitting."""
    _check(samples)
    progress(0)
    rows = [["图片", "标注数", "检测数", "命中", "误检", "漏检", "误检框(x,y,w,h)",
             "漏检框(x,y,w,h)", "全部标注框(x,y,w,h)", "全部检测框(x,y,w,h)", "检测参数(8字节)"]]
    counts = _evaluate(samples, params, rows, progress)
    report = counts.report("验证集", len(samples))
    if not params[0]:
        report += "\n当前参数关闭了锥桶检测，所有图片均无检测框。"
    return report, rows


def _subset(samples):
    # Bound coarse search cost while retaining both classes and spanning the run.
    positive = [s for s in samples if s[2]]
    negative = [s for s in samples if not s[2]]
    if not positive:
        raise ValueError("训练集只有空场图，请至少框出一个锥桶。")
    if len(samples) <= 64:
        return samples
    n = min(len(positive), max(32, 64-len(negative)))

    def spaced(group, count):
        return [group[(2*i+1)*len(group)//(2*count)] for i in range(count)]

    return spaced(positive, n) + spaced(negative, 64-n)


def _thresholds(samples):
    # A fixed grid can miss a low-contrast cone. Also try midpoints between
    # each box's centre column and its immediate background on both sides.
    levels = Counter()
    for _, raw, boxes in samples:
        for x, y, w, h in boxes:
            centre = raw[y*188+x+w//2:(y+h)*188:188]
            sides = [raw[r*188+c] for c in (x-1, x+w) if 0 <= c < 188
                     for r in range(y, y+h)]
            if sides:
                fg, bg = median_low(centre), median_low(sides)
                mid = (fg + bg + (fg > bg)) // 2
                levels[max(1, min(254, mid))] += 1
    return sorted({1, 128, 254, *range(8, 255, 16),
                   *(v for v, _ in levels.most_common(12))})


def train(samples, progress):
    """Tune on training images only. Re-score finalists on the full training split."""
    _check(samples)
    subset = _subset(samples)
    progress(0)
    boxes = [box for _, _, group in subset for box in group]
    heights = [h for x, y, w, h in boxes]
    ratios = [round(100*w/h) for x, y, w, h in boxes]
    low, high = min(heights), max(heights)
    thin, wide = min(ratios), max(ratios)
    prior = (max(4, min(70, low*3//4)), min(80, max(8, high*3//2)),
             max(10, min(200, thin*2//3)), min(220, max(20, wide*3//2)), 125)
    broad = (4, 80, 10, 220, 90)
    levels = _thresholds(subset)
    cache = {}

    def score(p):
        if p not in cache:
            cache[p] = _evaluate(subset, p)
        return cache[p].rank()

    def sweep(p, index, values):
        choices = [p]
        for v in values:
            q = p[:index] + bytes([v]) + p[index+1:]
            if q[3] <= q[4] and q[5] <= q[6]:
                choices.append(q)
        return max(choices, key=score)

    finalists = []
    for polarity in (0, 1):
        start = polarity*40
        seeds = []
        for i, level in enumerate(levels, 1):
            for shape in (prior, broad):
                seeds.append(bytes((1, polarity, level, *shape)))
                score(seeds[-1])
            progress(start + i*18//len(levels))
        # Use the middle of a tied threshold plateau, away from its edges.
        top = max(map(score, seeds))
        tied = [p for p in seeds if score(p) == top]
        mid = median_low([p[2] for p in tied])
        p = next(p for p in tied if p[2] == mid)
        finalists.append(p)
        p = sweep(p, 2, range(max(1, mid-15), min(254, mid+15)+1))
        progress(start+26)
        finalists.append(p)
        for i, (index, values) in enumerate((
            (7, range(90, 241, 10)),
            (3, [*range(4, 71, 5), min(70, max(4, low)), prior[0]]),
            (4, [*range(80, 3, -5), max(4, high), prior[1]]),
            (5, [*range(10, 201, 10), min(200, max(10, thin)), prior[2]]),
            (6, [*range(220, 9, -10), min(220, max(10, wide)), prior[3]]),
            (2, range(max(1, p[2]-6), min(254, p[2]+6)+1)),
        )):
            p = sweep(p, index, values)
            progress(start+28+i*2)
        finalists.append(p)
        progress(start+40)

    results = {}
    finalists = list(dict.fromkeys(finalists))
    for i, p in enumerate(finalists, 1):
        results[p] = cache[p] if subset is samples else _evaluate(samples, p)
        progress(80 + i*20//len(finalists))
    best = max(results, key=lambda p: results[p].rank())
    counts = results[best]
    if not counts.tp:
        raise ValueError("训练中没有命中任何标注框，请检查标注范围、锥桶大小及与背景的灰度差。")
    report = counts.report("训练集", len(samples))
    report += (f"\n用 {len(subset)} 张图搜索了 {len(cache)} 组参数，按全部训练图的 F1 选优。"
               "\n训练成绩仅供调参，请另用未参与训练的图片验证。")
    return best, report
