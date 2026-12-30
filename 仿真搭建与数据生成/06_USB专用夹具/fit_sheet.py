"""A4 bench gauge and trial assembly guide. Distances on the page use physical mm."""

from pathlib import Path

from matplotlib.figure import Figure
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Circle, Polygon, Rectangle

OUT = Path(__file__).resolve().parent / "outputs"
INK, GREY, GREEN, RED, WHITE = "#163442", "#4b626c", "#057568", "#a53d28", "white"


def print_sheet() -> None:
    fig = Figure(figsize=(210 / 25.4, 297 / 25.4))
    a = fig.add_axes((0, 0, 1, 1), xlim=(0, 210), ylim=(297, 0))
    a.axis("off")

    def text(x, y, value, pt=9.5, color=INK, bold=False, align="left"):
        font = FontProperties(family="Noto Sans CJK JP", size=pt, weight="bold" if bold else "normal")
        a.text(x, y, value, fontproperties=font, color=color, ha=align, va="center")

    def line(x, y, u, v, color=GREY, width=0.65):
        a.plot([x, u], [y, v], color=color, linewidth=width, solid_capstyle="butt")

    def rect(x, y, w, h, fill, stroke="none"):
        a.add_patch(Rectangle((x, y), w, h, facecolor=fill, edgecolor=stroke, lw=0.65))

    def stage(y, title):
        line(14, y - 6, 196, y - 6, "#ccd9d9")
        text(14, y, title, 12, GREEN, True)

    text(
        14,
        13,
        "FR5    /    EPG40-050    /    USB-A                                            FDM-01     ·     试装版",
        10,
        GREEN,
        True,
    )
    text(14, 24, "固定夹具  |  台面试装核对单", 20, INK, True)
    text(14, 34, "A4 纸按 100% 实际大小打印，关闭“适应页面”。用卡尺先核对右侧校尺。", 9, GREY)
    line(146, 33, 196, 33, INK, 1.2)
    for x in (146, 171, 196):
        line(x, 31, x, 35, INK)
    text(171, 28, "50 mm", 9, INK, True, "center")
    stage(48, "01   对孔   /   无出线窄面，四个固定螺孔")
    x, y = 21, 59
    profile = [
        (0, 0),
        (10.2, 0),
        (10.2, 19.9),
        (24.6, 19.9),
        (24.6, 0),
        (34.8, 0),
        (34.8, 49.4),
        (24.6, 49.4),
        (24.6, 27.9),
        (10.2, 27.9),
        (10.2, 49.4),
        (0, 49.4),
    ]
    a.add_patch(Polygon([(x + i, y + j) for i, j in profile], facecolor="#e6f3f0", edgecolor=INK, lw=0.65))
    for i in (x + 5.4, x + 29.4):
        for j in (y + 6.4, y + 41.4):
            a.add_patch(Circle((i, j), 1.75, facecolor=WHITE, edgecolor=INK, lw=0.7))
            line(i - 2.5, j, i + 2.5, j)
            line(i, j - 2.5, i, j + 2.5)
    text(38.4, 55, "腕部方向 ↑", 8.5, GREY, False, "center")
    text(38.4, 113, "1∶1    孔距 24 × 35 mm", 8.5, INK, True, "center")
    text(68, 60, "先印 00 孔距片 × 1 及 01 定位半盒 × 2。", 11, INK, True)
    text(68, 68, "确认两根黑色延长指可拆，原厂滑块保留。确认安装面与图纸一致。")
    text(68, 76, "孔距片厚 2.4 mm，只比对四个中心。中间的定位孔不用。")
    text(68, 84, "确认机身为 M3、标称孔深 4 mm，实际有效牙深以现场为准。")
    text(68, 92, "孔位、拆装条件或螺纹存疑时，停在试片阶段。", 9.5, RED, True)
    text(68, 100, "不能用长螺钉穿试片试拧，不能把侧架固定在活动滑块上。", 9.5, RED)
    text(68, 109, "实测横距 ______ mm     竖距 ______ mm     可用牙深 ______ mm", 9, GREY)
    stage(126, "02   试合   /   两片同形，槽口相对，前后方向一致")
    text(14, 136, "金属朝前，白色绝缘件按当前插孔方向放置。线尾走后端窄槽，红壳后肩贴近两侧后挡。")
    text(14, 144, "红壳名义宽 13.7、长 13.5、厚 6.2 mm。内腔为 14.1 × 13.8 × 6.8 mm，先测实际打印件。")
    text(14, 152, "上下各两条软垫，分布在前后两端。0.30 mm 是压后参考厚度。按实测选配，左右可加薄垫。")
    text(14, 160, "台面检查前后窜动、上下俯仰和左右摇摆。合缝翘起、挤压金属、压线或仍有松动均不通过。")
    text(
        14,
        169,
        "实测红壳厚 ______ mm      盒腔厚 ______ mm      垫片厚 ______ mm      盒前端至尖端 ______ mm",
        9,
        GREY,
    )
    rect(14, 176, 182, 19, "#fff1e5")
    text(18, 181.5, "0.8 mm 薄前唇是关键风险点，检查切片中是否有连续路径。", 10, RED, True)
    text(18, 189, "尖端应露出约 11.05 mm。按插深 10.5 mm 仅余 0.55 mm，靠近面板前需实测确认。", 9.5, RED)
    stage(206, "03   侧架   /   两片试合通过后，再印 02 侧架 × 1")
    for k, (where, spec, reason) in enumerate(
        [
            ("机身侧面", "M3 × 35   共 4 颗", "配 0.5 mm 垫圈，名义伸入 3.1 mm，核对实际尺寸并防止顶底。"),
            ("靠侧架一边", "M3 × 30   共 2 颗", "从下向上穿过下半盒、上半盒和侧架，顶端用垫圈及螺母。"),
            ("远离侧架一边", "M3 × 18   共 2 颗", "只穿两片定位盒。共备 12 个薄垫圈和 4 个 M3 螺母。"),
        ]
    ):
        v = 217 + k * 9
        text(14, v, where, 9, INK, True)
        text(42, v, spec, 9.2, GREEN, True)
        text(79, v, reason, 8.9)
    text(
        14, 245, "台面预装完毕，复核无摇摆、前唇完整、滑块净空和两腕视野，再记录实测总质量及尖端位置。", 9.3
    )
    line(14, 252, 196, 252, "#ccd9d9")
    text(14, 259, "实机前还需重新验收负载、基线、工具偏置、外参和整条路径净空。", 10.4, RED, True)
    text(14, 267, "固定后不再开合夹爪。就位即结束，禁止沿用旧录像中上抬脱离插头的动作。", 9.5, RED)
    text(
        14,
        275,
        "试装件未经强度、疲劳或实机验证。仅在设备按现场规程隔离能源后安装，勿用手对运行中的工具施力。",
        8.8,
        GREY,
    )
    text(
        14,
        285,
        "记录人 __________________    日期 ________________    实测质量 __________ g    试装结论 __________________",
        8.8,
        GREY,
    )
    assert abs(fig.get_figwidth() * 25.4 - 210) < 1e-6
    OUT.mkdir(exist_ok=True)
    fig.savefig(
        OUT / "FDM-01_试装核对单.pdf",
        metadata={"Title": "USB-A 固定夹具台面试装核对单", "CreationDate": None},
    )


if __name__ == "__main__":
    print_sheet()
