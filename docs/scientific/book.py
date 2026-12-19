"""Run with python book.py NEW.pdf after reviewing the design catalog and rig data."""

from pathlib import Path
from itertools import groupby
from functools import lru_cache
import json
import sys
import math
import re
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import ImageReader


import fig_optics
import fig_meter
import fig_physics

base = Path(__file__).resolve().parent

rows = json.load(open(base.parents[1] / "engine/milli_scientific/tasks.json"))
W = 1120
H = 792
dest = Path(sys.argv[1])
if dest.exists():
    raise FileExistsError(dest)
c = Canvas(str(dest), pagesize=(W, H), pageCompression=1)
c.setTitle("MILLI Scientific | 科研精细操作 · 30 项设计与成功判据")
c.setAuthor("MILLI  /  Scientific")
for k, v in {
    "zh": "droid/DroidSansFallbackFull",
    "bold": "dejavu/DejaVuSans-Bold",
    "regular": "dejavu/DejaVuSans",
    "mono": "dejavu/DejaVuSansMono",
}.items():
    fm.registerFont(TTFont(k, "/usr/share/fonts/truetype/" + v + ".ttf"))
pal = dict(
    ink="#102F32",
    teal="#08786D",
    mid="#4C6769",
    amber="#B85712",
    white="#FFFFFF",
    mint="#D7EFE7",
    fog="#E8EDEB",
    paper="#F7F8F5",
    line="#C9D6D2",
    cream="#FFF0D9",
    dark="#102F32",
    orange="#FFB974",
    silver="#BCD4D0",
)
page = 0


@lru_cache(None)
def color(k):
    return HexColor(pal.get(k, k))


def rect(x, y, w, h, col):
    c.setFillColor(color(col))
    c.rect(x, H - y - h, w, h, stroke=0, fill=1)


def line(x, y, xx, yy, col="line", w=0.8):
    c.setLineWidth(w)
    c.setStrokeColor(color(col))
    c.line(x, H - y, xx, H - yy)


@lru_cache(None)
def face(ch, style):
    for f in (style, "regular", "zh"):
        if ord(ch) in fm.getFont(f).face.charToGlyph:
            return f
    raise ValueError((ch, ord(ch)))


@lru_cache(None)
def cw(ch, style):
    return fm.stringWidth(ch, face(ch, style), 1)


def width(s, size, style="regular"):
    return size * sum(cw(ch, style) for ch in s)


def text(x, y, s, size=13, col="ink", style="regular", align="l", limit=0):
    s = str(s)
    ww = width(s, size, style)
    if limit and ww > limit:
        if ww / limit > 1.36:
            print("narrow", page, s, ww, limit)
        size *= limit / ww
        ww = limit
    if align == "c":
        x -= ww / 2
    if align == "r":
        x -= ww
    assert x >= -0.1 and x + ww <= W + 0.2 and y >= size * 0.7 and y <= H, (
        page,
        x,
        y,
        s,
    )
    c.setFillColor(color(col))
    c.setStrokeColor(color(col))
    for f, it in groupby(s, key=lambda ch: face(ch, style)):
        word = "".join(it)
        obj = c.beginText(x, H - y)
        obj.setFont(f, size)
        if style == "bold" and f == "zh":
            c.saveState()
            c.setLineWidth(size * 0.026)
            obj.setTextRenderMode(2)
        obj.textOut(word)
        c.drawText(obj)
        if style == "bold" and f == "zh":
            c.restoreState()
        x += fm.stringWidth(word, f, size)


def wrap(s, w, size, style="regular"):
    seq = re.findall(
        r"(?:[±≤≥+−]?\d+(?:[.]\d+)?(?:[–×]\d+(?:[.]\d+)?)?\s?(?:mm/s|°/s|mm|ms|μm|nm|°|N|%|g|s|m|×)?|[A-Za-z]+(?:[.\-][0-9A-Za-z]+)*|.)[，。）、！]?",
        s,
    )
    a = []
    q = ""
    for item in seq:
        if width(q + item, size, style) > w and q:
            if item in "，。）、；！°%．」" and len(q) > 1 and not q[-1].isascii():
                a.append(q[:-1])
                q = q[-1:]
            else:
                a.append(q.rstrip())
                q = ""
        if q or item.strip():
            q += item
    if q:
        a.append(q.rstrip())
    return a


def block(x, y, w, h, s, size=14, col="ink", ratio=1.46, style="regular"):
    start = size
    while True:
        parts = wrap(s, w, size, style)
        if (len(parts) - 1) * ratio * size + size <= h and all(
            width(t, size, style) <= w + 0.1 for t in parts
        ):
            break
        size -= 0.2
        assert size >= 8, (page, s, w, h)
    if size < start * 0.86:
        print("small", page, round(size, 1), s[:20])
    for i, t in enumerate(parts):
        text(x, y + size + ratio * size * i, t, size, col, style)


def link(x, y, w, h, ref):
    box = (x, H - y - h, x + w, H - y)
    if ref.startswith("http"):
        c.linkURL(ref, box, relative=0, thickness=0)
    else:
        c.linkRect("", ref, box, relative=0, thickness=0)


def photo(path, x, y, w, h, center=0.5):
    img = ImageReader(str(path))
    iw, ih = img.getSize()
    s = max(w / iw, h / ih)
    c.saveState()
    a = c.beginPath()
    a.rect(x, H - y - h, w, h)
    c.clipPath(a, stroke=0)
    c.drawImage(
        img, x + (w - iw * s) * center, H - y - h + (h - ih * s) * 0.5, iw * s, ih * s
    )
    c.restoreState()


def start(key, title, bg="paper", level=0):
    global page
    page += 1
    c.bookmarkPage(key)
    c.addOutlineEntry(title, key, level=level, closed=False)
    rect(0, 0, W, H, bg)


def header(section, right):
    text(42, 37, "MILLI", 17, "teal", "bold")
    text(109, 37, "SCIENTIFIC", 14, "ink", "bold")
    line(218, 23, 218, 39, "mid")
    text(235, 37, section, 12, "mid", "mono")
    text(1078, 37, right, 12, "mid", "mono", "r")
    line(42, 54, 1078, 54)


def end(return_to=None):
    line(42, 747, 1078, 747)
    text(42, 771, "MILLI   /   SCIENTIFIC      •      P0 + P1", 10, "mid", "mono")
    if return_to:
        text(
            535,
            771,
            "返回目录" if return_to == "cover" else "返回本组矩阵",
            11,
            "teal",
            "bold",
            "c",
        )
        link(458, 751, 154, 28, return_to)
    else:
        text(535, 771, "查看任务矩阵", 11, "teal", "bold", "c")
        link(458, 751, 154, 28, "g0")
    text(1078, 772, f"{page:02}    /    39", 11, "ink", "mono", "r")
    c.showPage()


def img(stem):
    return base / (stem + ".png")


class Figure:
    def __init__(self, x, y, s):
        self.x = x
        self.y = y
        self.s = s

    def pos(self, x, y):
        return self.x + x * self.s, self.y + y * self.s

    def line(self, x1, y1, x2, y2, c="ink", w=1.6):
        line(*self.pos(x1, y1), *self.pos(x2, y2), c, w * self.s)

    def paint(self, fill, stroke, w):
        c.setLineWidth(w * self.s)
        if fill:
            c.setFillColor(color(fill))
        if stroke:
            c.setStrokeColor(color(stroke))
        return dict(fill=int(bool(fill)), stroke=int(bool(stroke)))

    def rect(self, x, y, width, height, fill="fog", stroke="ink", w=1.2):
        xx, yy = self.pos(x, y + height)
        c.rect(
            xx, H - yy, width * self.s, height * self.s, **self.paint(fill, stroke, w)
        )

    def circle(self, x, y, r, fill="fog", stroke="ink", w=1.2):
        xx, yy = self.pos(x, y)
        c.circle(xx, H - yy, r * self.s, **self.paint(fill, stroke, w))

    def poly(self, pts, fill="fog", stroke="ink", w=1.2):
        path = c.beginPath()
        for i, p in enumerate(pts):
            x, y = self.pos(*p)
            (path.lineTo if i else path.moveTo)(x, H - y)
        path.close()
        c.drawPath(path, **self.paint(fill, stroke, w))

    def arrow(self, x1, y1, x2, y2, c="amber", w=1.5):
        a = math.atan2(y2 - y1, x2 - x1)
        self.line(x1, y1, x2, y2, c, w)
        self.poly(
            [(x2, y2)]
            + [
                (x2 - 7 * math.cos(a + i), y2 - 7 * math.sin(a + i))
                for i in [-0.42, 0.42]
            ],
            c,
            None,
        )

    def text(self, x, y, s, size=11, c="ink", align="l"):
        text(*self.pos(x, y), s, size * self.s, c, "regular", align)


groups = [
    "光学实验",
    "显微与成像",
    "精密计量",
    "电子测量",
    "材料与力学测试",
    "基础物理与称量",
]
titles = [
    "OPTICS",
    "MICROSCOPY & IMAGING",
    "DIMENSIONAL METROLOGY",
    "ELECTRICAL MEASUREMENTS",
    "MATERIALS TESTING",
    "PHYSICS & WEIGHING",
]
subs = [
    "从机械定位到光路验证，逐项核对锁紧、通光与撤手保持。",
    "显微画面由仪器显示，机械臂通过现有机载相机观察。",
    "用量块、标准片和已知台阶复测，排除表针碰巧指零的情况。",
    "分别记录针尖、套筒、钩喉、夹片和邻近导体的接触。",
    "装夹任务截止于试验准备。扫查与加载任务保留完整时序。",
    "平衡、起摆、配重与调平都需要在撤手后复查。",
]
stage = {"A": "机构与接触", "B": "仪器信号", "C": "光学与成像"}
axes = {
    "mounting": "安装",
    "insertion": "插接",
    "locking": "锁紧",
    "loosening": "松脱",
    "inspection": "主动检验",
}


def code(r):
    return "S%02d" % r["id"]


def hand(r):
    return "双臂" if r["arms"] == 2 else "单臂"


def cover():
    start("cover", "Scientific  /  科研精细操作", "ink")
    photo(img("hero"), 0, 0, W, 488)
    text(
        44,
        535,
        "MILLI    /    SCIENTIFIC                                     DESIGN REVIEW     01",
        13,
        "silver",
        "mono",
    )
    text(42, 611, "科研精细操作", 55, "white", "bold")
    text(45, 659, "30 项任务矩阵与微机构验收设计", 24, "white")
    text(
        46,
        722,
        "P0   共享框架验证      /      P1   设备、图纸、精度与判据",
        15,
        "silver",
    )
    text(
        46,
        762,
        "图为光学台视觉样张。机构门槛待标定，30 项均未计入正式评测。",
        12,
        "silver",
    )
    line(700, 531, 700, 749, "mid")
    for i, g in enumerate(groups):
        y = 550 + i * 37
        text(730, y, f"{5 * i + 1:02} – {5 * i + 5:02}", 13, "orange", "mono")
        text(833, y, g, 16, "white", "bold")
        text(1075, y, "P. %02d" % (4 + i), 12, "silver", "mono", "r")
        link(710, y - 23, 372, 34, "g" + str(i))
    c.showPage()


def evidence():
    start("p0", "P0  资格台架与评测边界")
    header("P0     /     QUALIFICATION", "ENGINEERING EVIDENCE")
    text(42, 107, "先验证测量，再制作示教", 32, "ink", "bold")
    text(
        43,
        142,
        "基线 51f2c2c    /    MuJoCo 3.16.0    /    新增项目独立登记，原有 63 项评分协议保持不变。",
        14,
        "mid",
    )
    for i, (v, s) in enumerate(
        [
            ("6", "机器人本体"),
            ("59", "相机组件接触与分离探针"),
            ("225", "既有任务与机器人组合"),
            ("30", "新增设计，尚未开放评测"),
        ]
    ):
        x = 42 + i * 264
        line(x, 171, x + 240, 171, "teal", 2)
        text(x, 225, v, 39, "teal", "bold")
        text(x, 251, s, 14, "ink")
    rect(42, 282, 536, 35, "ink")
    for x, t in zip(
        [55, 214, 300, 409, 500], ["本体", "臂数", "开口上限", "相机", "探针"]
    ):
        text(x, 305, t, 12, "white", "bold")
    rigs = json.load(open(base / "rigs.json"))
    pretty = {
        "ac": "AC-One",
        "piper": "PiPER",
        "l5": "L5",
        "panda": "Panda",
        "dual_piper": "Dual PiPER",
        "tianji": "Marvin Pro",
    }
    for i, r in enumerate(rigs):
        y = 317 + i * 43
        if i % 2 == 0:
            rect(42, y, 536, 43, "white")
        for x, v in zip(
            [55, 214, 300, 409, 500],
            [
                pretty[r["robot"]],
                str(len(r["clearance"])),
                str(next(iter(r["clearance"].values()))["max_opening_mm"]) + " mm",
                str(len(r["cameras"])),
                str(r["contact_and_release"]),
            ],
        ):
            text(x, y + 27, v, 13, "ink", "bold" if x == 55 else "regular")
        line(42, y + 43, 578, y + 43)
    for i, (h, b) in enumerate(
        [
            (
                "同一物理时钟记录接触与精度",
                "两路探针必须同时达标。逐积分步记录分件接触、压入量与冲量，末态另验。用整数纳秒处理 12.5 μs 等细步长。",
            ),
            (
                "六机复播与负例",
                "每台本体保持待机指令，独立测头受重力落座。记录 200 个物理步，再从初态重放。离线复分一致，错误行程均拒绝。",
            ),
            (
                "改动后的复检范围",
                "物理、实际布局、动作、停止条件改变时重跑。证据完整且停止条件不变时可离线复分。闭环策略输入变化需重跑。",
            ),
            (
                "候选范围",
                "22 项单臂操作可初筛六机，8 项双臂操作初筛三机。共 156 个候选组合，逐项可达性、受力与视野留到工位阶段核实。",
            ),
        ]
    ):
        y = 296 + i * 105
        text(615, y + 3, h, 16, "teal", "bold")
        block(615, y + 12, 458, 77, b, 13.5)
    rect(42, 608, 536, 102, "mint")
    text(56, 634, "本轮实测边界", 14, "teal", "bold")
    block(
        56,
        647,
        504,
        57,
        "原两域的 225 个组合完成四种控制接口检查。台架验证了采证与回放一致性，未让机器人执行这 30 项新任务。",
        13.5,
    )
    end()


def look():
    start("art", "实验室环境与材料")
    header("P1     /     ART DIRECTION", "OPTICS LAB      •      VISUAL STUDY")
    text(42, 104, "冷色侧窗、海松绿柜体与琥珀读数", 30, "ink", "bold")
    photo(img("wide"), 42, 131, 696, 393)
    for i, (tone, s, desc) in enumerate(
        [
            ("#194F49", "海松绿", "吸光帘、柜体与实验台边缘"),
            ("#DFE3DC", "柔和瓷白", "仪器搪瓷壳体与遮光罩"),
            ("#293338", "石墨黑", "阳极氧化镜座、压圈与探头"),
            ("#AAB9B8", "拉丝银", "孔阵台面、导轨和量具"),
            ("#E1A457", "琥珀光", "仪表读数与必要警示"),
        ]
    ):
        y = 144 + i * 77
        rect(767, y, 40, 48, tone)
        text(821, y + 17, s, 15, "ink", "bold")
        text(1075, y + 17, tone, 10.5, "mid", "mono", "r")
        text(821, y + 41, desc, 12, "mid")
    text(
        43,
        545,
        "S01   /   滤光轮光学台    ·    Blender Cycles 视觉样张，未绑定机器人动作或碰撞模型。",
        11,
        "mid",
    )
    for i, (h, b) in enumerate(
        [
            (
                "工作位置决定布局",
                "窗边为精密计量区，光路区有吸光帘，电子台配仪器架与扎束线。保留检验标签、试样托盘和使用痕迹。工作面留出进臂空间。",
            ),
            (
                "材质随光线可读",
                "用倒角、局部粗糙度和加工方向区分金属、玻璃与橡胶。相机原始画面复核孔缘、刻度、接触缝，不能靠后期锐化补细节。",
            ),
            (
                "装饰与物理分层",
                "远景柜体、墙面与光源可只渲染。触及范围内的线缆、支架和台缘都要有代理。按钮、槽肩和光学面单独验距与受力。",
            ),
        ]
    ):
        x = 42 + i * 355
        line(x, 575, x + 322, 575, "teal", 1.5)
        text(x, 606, h, 16, "teal", "bold")
        block(x, 620, 324, 106, b, 13.5)
    end()


def matrix(i):
    start("g" + str(i), "%02d  " % (i + 1) + groups[i])
    header("P1     /     TASK MATRIX", titles[i])
    text(42, 105, groups[i], 32, "ink", "bold")
    text(1078, 104, f"S{i * 5 + 1:02}   —   S{i * 5 + 5:02}", 19, "teal", "mono", "r")
    text(43, 139, subs[i] + "    点击任务名可进入机构详页。", 13.5, "mid")
    bounds = [42, 228, 425, 644, 862, 1078]
    rect(42, 165, 1036, 35, "ink")
    for x, s in zip(
        bounds,
        [
            "任务与配置",
            "设备与图纸",
            "关键机构",
            "操作精度 · 拟议值",
            "通过条件 · 拟议值",
        ],
    ):
        text(x + 10, 188, s, 12.5, "white", "bold")
    for j, r in enumerate(rows[i * 5 : i * 5 + 5]):
        y = 200 + j * 95
        if j % 2 == 0:
            rect(42, y, 1036, 95, "white")
        text(
            52,
            y + 21,
            code(r) + ("    /    PILOT" if r["pilot"] else ""),
            11,
            "teal",
            "mono",
        )
        text(52, y + 47, r["name"], 15, "ink", "bold", limit=167)
        text(
            52,
            y + 74,
            hand(r) + "   /   " + r["tier"] + "   " + stage[r["tier"]],
            11.3,
            "mid",
        )
        block(238, y + 10, 172, 49, r["device"], 12.8)
        text(
            238,
            y + 74,
            r["coverage"] + "    ·    " + str(len(r["sources"])) + " 条来源",
            11.4,
            "teal" if r["coverage"] != "同类参考" else "amber",
            "bold",
        )
        for k, key in enumerate(("module", "precision", "success")):
            block(
                bounds[k + 2] + 10,
                y + 9,
                bounds[k + 3] - bounds[k + 2] - 19,
                78,
                r[key],
                12.6,
                "ink",
                1.38,
            )
        link(42, y, 1036, 95, code(r))
        line(42, y + 95, 1078, y + 95)
    text(43, 706, "图纸范围", 12, "teal", "bold")
    text(
        115,
        706,
        "核心开放 2 项    /    局部开放 12 项    /    同类参考 16 项。开放子件的许可范围不延伸到商用整机。",
        12,
        "mid",
    )
    text(43, 728, "判读方式", 12, "teal", "bold")
    text(
        115,
        728,
        "设备原始规格与仿真验收分列。精度和时间均为拟议基线，需经实物核对、扰动扫描与半步长复核。",
        12,
        "mid",
    )
    end("cover")


def detail(r):
    n = r["id"]
    key = code(r)
    idx = (n - 1) // 5
    start(key, key + "  " + r["name"])
    header("P1     /     " + titles[idx], "MECHANISM STUDY        " + key)
    text(42, 107, key, 29, "teal", "bold")
    text(145, 107, r["name"], 29, "ink", "bold")
    text(
        1077,
        104,
        hand(r)
        + "    /    "
        + r["tier"]
        + "   "
        + stage[r["tier"]]
        + "    /    "
        + r["coverage"],
        14,
        "teal",
        "bold",
        "r",
    )
    text(43, 139, r["device"], 15, "ink", "bold")
    text(
        1078,
        137,
        "拟评能力     " + "  ·  ".join(axes[k] for k in r["axes"]),
        12,
        "mid",
        "regular",
        "r",
    )
    rect(42, 161, 414, 229, "white")
    p = Figure(49, 174, 1)
    [fig_optics, fig_meter, fig_physics][(n - 1) // 10].draw(n, p)
    text(43, 410, "机构原理示意     /     非比例图，细部按拟建方案表达", 11, "mid")
    for j, (label, s) in enumerate(
        [
            ("原机依据", r["fact"]),
            ("接触与传动", r["module"]),
            ("操作顺序", r["sequence"]),
        ]
    ):
        y = 162 + j * 84
        line(485, y, 1078, y)
        text(486, y + 26, label, 14, "teal", "bold")
        block(593, y + 9, 478, 68, s, 14.0, "ink", 1.42)
    rect(42, 427, 1036, 104, "ink")
    for x, k, title in [(58, "precision", "精度门槛"), (564, "success", "物理验收")]:
        text(x, 452, title + "    /    P1 拟议", 12, "orange", "bold")
        block(x, 461, 487, 60, r[k], 13.0, "white", 1.39)
    line(546, 443, 546, 515, "mid")
    for i, (k, title) in enumerate(
        [
            ("reject", "失败反例"),
            ("test", "扰动与复核"),
            ("feedback", "仪器反馈"),
            ("scene", "真实布景"),
        ]
    ):
        x = 42 + i % 2 * 527
        y = 543 + int(i / 2) * 58
        text(x, y + 15, title, 12.5, "teal", "bold")
        block(x + 92, y, 411, 52, r[k], 12.4, "ink", 1.35)
    line(42, 661, 1078, 661)
    text(42, 682, "图纸边界", 12.2, "amber", "bold")
    block(133, 668, 936, 31, r["gap"], 12.1, "ink", 1.24)
    text(42, 717, "点击查阅", 11.5, "mid")
    x = 133
    lens = [width(ref["label"], 11, "bold") + 19 for ref in r["sources"]]
    for k, (ref, w) in enumerate(zip(r["sources"], lens)):
        title = ref["label"]
        text(x, 717, title, 11, "teal", "bold")
        line(x, 722, x + w - 19, 722, "teal", 0.5)
        link(x - 2, 699, w - 10, 27, ref["url"])
        x += w
    assert x <= 1100
    # Scope of referenced open designs, distinct from manufacturer facts.
    scopes = "   /   ".join(
        t["scope"]
        for t in r["sources"]
        if re.search("GPL|OHL|CC0|CC BY|CERN|MIT|公有领域|Apache|许可|授权", t["scope"])
    )
    text(
        133, 739, scopes or r["sources"][-1]["scope"], 9.5, "mid", "regular", limit=930
    )
    end("g" + str(idx))


cover()
evidence()
look()
for i in range(6):
    matrix(i)
for r in rows:
    detail(r)
assert page == 39
c.save()
print("PDF", page, "pages", dest.stat().st_size)
