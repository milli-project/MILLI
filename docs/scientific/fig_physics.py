"""Scientific S21–30. Kinematic sketches in the local 400 × 200 panel."""


def draw(n, p):
    line, box, dot, poly, text, arrow = (
        p.line,
        p.rect,
        p.circle,
        p.poly,
        p.text,
        p.arrow,
    )

    def key(x, y):
        dot(x, y, 4, "amber", "white", 1)

    def guide(x1, y1, x2, y2):
        line(x1, y1, x2, y2, "mid", 0.9)

    def tag(right, low, label, x, y):
        side = 384 if right else 16
        top = 184 if low else 23
        corner = side + (-60 if right else 60)
        level = top - 14 if low else top + 5
        text(side, top, label, 11, "ink", "r" if right else "l")
        guide(side, level, corner, level)
        guide(corner, level, x, y)
        key(x, y)

    def axis(x, y1, y2):
        for y in range(y1, y2, 7):
            guide(x, y, x, min(y + 3, y2))

    if n == 21:
        box(77, 130, 246, 12)
        for x in range(83, 320, 6):
            guide(x, 131, x, 138 if x % 30 == 5 else 135)
        for x in (132, 268):
            box(x - 25, 114, 50, 16, "mint", "teal")
            dot(x, 107, 14)
            dot(x, 107, 4, "white")
        box(77, 82, 246, 11, "mint", "teal")
        box(185, 25, 30, 25)
        dot(200, 55, 14)
        arrow(228, 28, 228, 66)
        axis(200, 69, 128)
        key(268, 93)
        arrow(186, 121, 162, 121)
        arrow(214, 121, 238, 121)
        tag(False, False, "跨中压辊", 200, 69)
        tag(False, True, "支承点", 132, 93)
        tag(True, True, "滑座锁紧", 282, 122)

    elif n == 22:
        poly(
            [
                (180, 25),
                (220, 25),
                (220, 68),
                (209, 82),
                (209, 118),
                (220, 132),
                (220, 175),
                (180, 175),
                (180, 132),
                (191, 118),
                (191, 82),
                (180, 68),
            ],
            "mint",
            "teal",
        )
        axis(200, 15, 187)
        for y in (48, 152):
            for x in (148, 220):
                box(x, y - 17, 32, 34)
                for j in range(-12, 13, 6):
                    line(x + 8, y + j, x + 24, y + j, "mid", 0.7)
            box(252, y - 5, 44, 10)
            for x in range(254, 294, 6):
                guide(x, y + 5, x + 4, y - 5)
            box(296, y - 14, 14, 28, "mint", "teal")
            key(220, y)
        arrow(270, 74, 235, 74)
        arrow(267, 126, 235, 126)
        tag(False, False, "上端夹区", 180, 48)
        tag(False, True, "下端夹区", 180, 152)
        tag(True, True, "下夹旋钮", 303, 152)
        tag(True, False, "螺旋进给", 277, 48)

    elif n == 23:
        box(64, 115, 272, 30)
        for x in (88, 144, 200, 256, 312):
            poly(
                [
                    (x - 11, 115),
                    (x + 11, 115),
                    (x + 5, 124),
                    (x + 5, 142),
                    (x - 5, 142),
                    (x - 5, 124),
                ],
                "white",
            )
            guide(x - 4, 119, x + 4, 119)
        box(144, 45, 112, 22)
        for x in (148, 210):
            box(x, 67, 42, 42, "mint", "teal")
            for k in range(5):
                line(x + 7, 76 + 6 * k, x + 35, 76 + 6 * k, "teal", 2)
            box(x, 109, 42, 6, "mid")
        box(190, 67, 20, 35)
        arrow(139, 31, 262, 31)
        tag(False, False, "发射线圈", 169, 81)
        tag(True, False, "接收线圈", 231, 81)
        tag(False, True, "左滑靴贴面", 169, 115)
        tag(True, True, "右滑靴贴面", 231, 115)

    elif n == 24:
        box(65, 150, 267, 9)
        box(267, 70, 12, 80)
        for y in range(80, 144, 6):
            guide(267, y + 4, 279, y)
        box(251, 126, 44, 7, "mint", "teal")
        poly([(80, 136), (294, 50), (298, 60), (84, 146)], "fog")
        dot(83, 143, 7)
        poly([(129, 116), (245, 69), (238, 52), (122, 99)], "fog")
        poly([(146, 89), (219, 60), (209, 35), (136, 64)], "mint", "teal")
        poly([(119, 120), (129, 116), (121, 96), (111, 100)])
        arrow(167, 37, 106, 62)
        arrow(310, 122, 310, 78)
        tag(False, False, "试块接触面", 160, 84)
        tag(True, False, "升降顶块", 273, 70)
        tag(False, True, "铰轴", 83, 143)

    elif n == 25:
        box(102, 150, 196, 12)
        box(114, 34, 17, 116)
        box(114, 25, 139, 15)
        box(187, 40, 50, 24, "mint", "teal")
        text(212, 56, "力计", 10, "teal", "c")
        box(206, 64, 12, 11)
        box(169, 75, 86, 10)
        for j in range(5):
            y = 85 + j * 13
            line(186, y, 238, y + 6, "ink", 3)
            line(238, y + 6, 186, y + 13, "teal", 3)
        for y in (85, 150):
            line(186, y, 238, y, "teal", 3)
        axis(212, 86, 150)
        arrow(270, 56, 270, 104)
        tag(False, False, "压头接触", 186, 85)
        tag(True, True, "底圈落座", 238, 150)

    elif n == 26:
        box(110, 16, 180, 168)
        box(124, 29, 152, 142, "white", "mid")
        guide(200, 29, 200, 171)
        guide(124, 100, 276, 100)
        for j, (x, y) in enumerate(
            ((200, 100), (162, 65), (238, 65), (238, 135), (162, 135))
        ):
            dot(x, y, 15, "mint", "teal")
            dot(x, y, 10, "white", "teal")
            text(x, y + 4, str(j + 1), 11, "ink", "c")
        for a, b, c, d in (
            (187, 87, 175, 77),
            (180, 65, 219, 65),
            (238, 83, 238, 117),
            (220, 135, 181, 135),
        ):
            arrow(a, b, c, d)
        tag(False, False, "盘面中心", 186, 100)
        tag(True, True, "象限中心", 250, 144)

    elif n == 27:
        for j, x in enumerate((135, 231, 172)):
            y = 51 + j * 44
            box(88, y, 226, 14)
            step = 24 if j < 2 else 5
            for a in range(99, 310, step):
                if j < 2:
                    poly([(a - 5, y), (a, y + 6), (a + 5, y)], "white", "mid", 0.8)
                else:
                    guide(a, y, a, y + (8 if a % 25 == 24 else 4))
            k = x + 12 if j < 2 else x
            box(k - 10, y - 18, 20, 18, "mint", "teal")
            if j < 2:
                poly([(k - 5, y), (k, y + 6), (k + 5, y)], "mint", "teal")
            key(k, y + (6 if j < 2 else 0))
        box(80, 43, 8, 118)
        box(314, 43, 8, 118)
        arrow(181, 118, 228, 118)
        line(322, 102, 354, 102)
        line(361, 87, 361, 117)
        line(355, 102, 370, 102)
        tag(False, False, "百克槽底", 147, 57)
        tag(True, False, "十克槽底", 243, 101)
        tag(False, True, "细码滑面", 172, 139)

    elif n == 28:
        box(151, 18, 98, 9)
        dot(200, 27, 4, "ink")
        line(200, 27, 144, 108, "mid", 1)
        dot(144, 108, 14, "white", "mid", 1)
        line(200, 27, 200, 126)
        dot(200, 126, 14, "mint", "teal")
        box(92, 154, 216, 10)
        for x in (92, 294):
            box(x, 100, 14, 54)
        for x in range(106, 292, 9):
            line(x, 126, x + 6, 126, "amber", 2)
        arrow(161, 100, 180, 109)
        tag(False, False, "静止释放", 144, 108)
        tag(True, False, "球心过束", 200, 126)
        tag(True, True, "接收端", 294, 126)

    elif n == 29:
        dot(200, 100, 30, "fog")
        box(48, 95, 304, 10)
        for x in (91, 309):
            box(x - 20, 79, 40, 42, "mint", "teal")
            box(x - 4, 68, 8, 27)
            box(x - 11, 63, 22, 6)
            axis(x, 122, 151)
        dot(200, 100, 9, "white")
        dot(200, 100, 3, "ink")
        axis(200, 130, 154)
        arrow(191, 144, 96, 144)
        arrow(209, 144, 304, 144)
        text(145, 160, "左半径", 10, "mid", "c")
        text(255, 160, "右半径", 10, "mid", "c")
        tag(False, False, "左紧定件", 91, 95)
        tag(True, False, "右紧定件", 309, 95)
        text(200, 53, "转轴", 11, "ink", "c")
        guide(200, 59, 200, 86)

    elif n == 30:
        box(86, 146, 228, 10)
        box(106, 80, 188, 25, "fog")
        for x in (131, 269):
            box(x - 6, 105, 12, 32)
            for y in range(107, 133, 5):
                guide(x - 6, y + 3, x + 6, y)
            box(x - 17, 123, 34, 11, "mint", "teal")
            box(x - 20, 137, 40, 9)
        dot(200, 56, 37, "mint", "teal")
        dot(200, 56, 16, "white", "teal")
        dot(210, 49, 12, "white", "mid")
        arrow(208, 50, 200, 56)
        arrow(100, 114, 100, 138)
        arrow(300, 138, 300, 114)
        tag(False, False, "气泡中心", 210, 49)
        tag(True, False, "标圈边界", 215, 62)
        tag(False, True, "左支点", 131, 146)
        tag(True, True, "右支点", 269, 146)
    else:
        raise ValueError(n)
