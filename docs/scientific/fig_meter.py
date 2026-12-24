"""Contact schematics, Scientific 11–20. All geometry is illustrative."""

from math import cos, pi, sin


def draw(n, p):
    line, rect, circ = p.line, p.rect, p.circle
    poly, text, arrow = p.poly, p.text, p.arrow

    def label(s, y, x1, y1, right=False):
        x, end = (386, 310) if right else (14, 90)
        text(x, y, s, 11, "ink", "r" if right else "l")
        line(x, y + 5, end, y + 5, "mid", 0.8)
        line(end, y + 5, x1, y1, "mid", 0.8)
        circ(x1, y1, 2.2, "teal", "white", 0.6)

    def touch(x, y):
        circ(x, y, 4.2, "amber", "white", 1)

    def dial(x, y, r, hand=-1.28):
        circ(x, y, r, "mint", "teal", 2)
        circ(x, y, r - 4, "white", "ink", 1)
        for j in range(40):
            a = j * pi / 20
            u, v = cos(a), sin(a)
            k = r - (12 if j % 5 == 0 else 8)
            line(x + k * u, y + k * v, x + (r - 5) * u, y + (r - 5) * v, "mid", 0.9)
        line(x, y, x + (r - 8) * cos(hand), y + (r - 8) * sin(hand), "amber", 2)
        circ(x, y, 2.8, "ink")

    def spring(x, y, w, h):
        for i in range(8):
            z = y + (h if i % 2 == 0 else -h)
            line(x + i * w / 8, z, x + (i + 1) * w / 8, 2 * y - z, "teal", 1.5)

    def tip(x, y, a):
        poly(
            [(x - 6, y - 37), (x + 6, y - 37), (x + 2, y - 5), (x, y), (x - 2, y - 5)],
            "white",
        )
        rect(x - 11, y - 98, 22, 61, "mint")
        rect(x - 17, y - 46, 34, 7, a)
        for i in range(5):
            line(x - 9, y - 89 + 6 * i, x + 9, y - 89 + 6 * i, "teal", 0.8)
        touch(x, y)

    if n == 11:
        rect(101, 162, 186, 14, "fog")
        rect(141, 135, 104, 27, "mint")
        rect(188, 87, 10, 42, "white")
        rect(181, 87, 24, 24, "fog")
        circ(193, 129, 6)
        dial(193, 55, 43, -pi / 2)
        circ(207, 63, 7, "fog")
        line(207, 63, 210, 59, "teal")
        arrow(159, 112, 159, 126)
        arrow(226, 127, 226, 109)
        touch(193, 135)
        label("可转零刻线", 23, 190, 15)
        label("测杆复位", 87, 202, 106, True)
        label("标准量块", 143, 147, 148)
        label("球头落点", 146, 200, 134, True)

    elif n == 12:
        poly(
            [
                (75, 67),
                (96, 67),
                (96, 131),
                (222, 131),
                (222, 68),
                (246, 68),
                (246, 140),
                (230, 157),
                (92, 157),
                (75, 140),
            ],
            "fog",
        )
        rect(95, 71, 32, 18, "white")
        circ(163, 80, 36, "mint", "teal")
        circ(163, 80, 15, "white")
        rect(199, 71, 83, 18, "white")
        for x in range(216, 260, 5):
            line(x, 72, x + 4, 88, "mid", 0.75)
        rect(259, 59, 23, 42, "mint")
        for y in (59, 73, 87):
            poly([(282, y), (291, y + 7), (282, y + 14)], "mint")
        poly(
            [
                (293, 59),
                (308, 59),
                (308, 101),
                (293, 101),
                (293, 94),
                (284, 87),
                (293, 80),
                (284, 73),
                (293, 66),
            ],
            "fog",
        )
        rect(308, 63, 55, 34, "white")
        spring(313, 80, 44, 11)
        arrow(250, 52, 212, 52)
        touch(127, 80)
        touch(199, 80)
        touch(291, 74)
        label("测砧", 23, 112, 71)
        label("棘轮越齿", 23, 286, 65, True)
        label("外圈测量面", 175, 138, 105)
        label("弹簧预紧", 135, 340, 88, True)

    elif n == 13:
        poly(
            [
                (117, 44),
                (198, 44),
                (198, 65),
                (133, 65),
                (133, 156),
                (199, 156),
                (199, 175),
                (117, 175),
                (104, 162),
                (104, 57),
            ],
            "fog",
        )
        rect(187, 50, 10, 69, "white")
        rect(174, 115, 36, 10, "mint")
        rect(174, 136, 36, 20, "mint")
        rect(149, 125, 176, 11, "white", "teal")
        poly([(188, 89), (235, 78), (303, 43), (308, 54), (241, 88), (189, 99)], "fog")
        circ(236, 84, 6, "mint")
        dial(192, 45, 33)
        arrow(278, 35, 278, 53)
        arrow(219, 113, 219, 96)
        arrow(296, 112, 257, 112)
        touch(192, 125)
        touch(192, 136)
        label("陶瓷测面", 91, 177, 121)
        label("抬杆支点", 88, 236, 84, True)
        label("试片送入", 161, 277, 131, True)

    elif n == 14:
        rect(57, 142, 286, 22, "fog")
        rect(94, 133, 91, 9, "mint", "teal")
        for x, y in ((139, 133), (260, 142)):
            rect(x - 14, y - 92, 28, 70, "mint")
            rect(x - 18, y - 38, 36, 8, "fog")
            rect(x - 12, y - 22, 24, 22, "white")
            line(x, y - 83, x, y - 5, "mid", 0.8)
            arrow(x + 28, y - 68, x + 28, y - 34)
            touch(x - 10, y)
            touch(x + 10, y)
        arrow(174, 29, 243, 29, "teal")
        arrow(243, 41, 174, 41, "teal")
        label("直探头轴线", 36, 139, 63)
        label("标定箔", 104, 111, 135)
        label("端面贴合", 89, 276, 139, True)
        label("裸钢基板", 175, 284, 154, True)

    elif n == 15:
        rect(38, 165, 326, 13, "fog")
        for x in (110, 147):
            rect(x, 16, 11, 127, "white")
        rect(86, 143, 94, 22, "fog")
        rect(98, 42, 75, 52, "mint")
        dial(134, 68, 25)
        poly(
            [
                (173, 62),
                (209, 62),
                (209, 93),
                (286, 93),
                (286, 105),
                (197, 105),
                (197, 75),
                (173, 75),
            ],
            "fog",
        )
        poly(
            [
                (208, 165),
                (208, 145),
                (235, 145),
                (235, 125),
                (261, 125),
                (261, 105),
                (304, 105),
                (304, 165),
            ],
            "mint",
            "teal",
        )
        arrow(184, 111, 184, 139)
        touch(281, 105)
        label("升降滑架", 24, 99, 53)
        label("底座贴合", 129, 110, 162)
        label("测尖底面", 45, 278, 98, True)
        label("目标阶面", 130, 297, 107, True)

    elif n == 16:
        rect(76, 133, 248, 17, "mint", "teal")
        for x in (114, 153, 191, 210, 247, 286):
            rect(x - 8, 127, 16, 6, "fog" if x not in (153, 247) else "amber")
        tip(153, 127, "amber")
        tip(247, 127, "ink")
        arrow(173, 59, 173, 88)
        arrow(227, 59, 227, 88)
        label("绝缘护套", 38, 138, 84)
        label("针尖接触", 77, 157, 120)
        label("独立针身", 42, 251, 94, True)
        label("禁触邻点", 168, 210, 129, True)
        text(160, 182, "两点同时导通", 11, "teal", "c")

    elif n == 17:
        for x, closed in ((131, False), (267, True)):
            y = 113 if closed else 78
            rect(x - 6, 39, 12, 93, "white")
            poly(
                [
                    (x - 6, 103),
                    (x - 6, 136),
                    (x + 4, 147),
                    (x + 24, 147),
                    (x + 35, 137),
                    (x + 35, 120),
                    (x + 24, 120),
                    (x + 24, 132),
                    (x + 20, 136),
                    (x + 8, 136),
                    (x + 6, 131),
                    (x + 6, 103),
                ],
                "white",
            )
            rect(x - 18, y - 56, 54, 56, "mint", "teal")
            rect(x - 24, y - 53, 66, 9, "fog")
            circ(x + 15, 125, 11, "fog")
            if closed:
                touch(x + 15, 114)
                touch(x + 15, 136)
            else:
                arrow(x + 50, 110, x + 50, 66)
                arrow(x + 54, 125, x + 33, 125)
            text(x + 10, 177, "回扣并夹持" if closed else "推套露钩", 11, "teal", "c")
        label("滑动套筒", 37, 116, 52)
        label("钩喉", 122, 138, 140)
        label("套口止挡", 77, 301, 110, True)
        label("线桥截面", 153, 288, 126, True)

    elif n == 18:
        for center, sign in ((154, 1), (246, -1)):

            def jaw(points):
                return [(center + sign * x, y) for x, y in points]

            poly(
                jaw(
                    [
                        (-83, 55),
                        (-73, 48),
                        (-22, 94),
                        (11, 78),
                        (27, 78),
                        (27, 90),
                        (15, 90),
                        (-25, 111),
                    ]
                ),
                "fog",
            )
            poly(
                jaw(
                    [
                        (-83, 147),
                        (-73, 154),
                        (-22, 107),
                        (11, 122),
                        (27, 122),
                        (27, 110),
                        (15, 110),
                        (-25, 90),
                    ]
                ),
                "mint",
            )
            circ(center - sign * 23, 101, 7, "white")
            circ(center + sign * 18, 100, 10, "white")
            touch(center + sign * 18, 90)
            touch(center + sign * 18, 110)
            arrow(center - sign * 61, 78, center - sign * 61, 92)
            arrow(center - sign * 61, 124, center - sign * 61, 109)
        label("电流触片", 22, 167, 82)
        label("电压触片", 173, 167, 118)
        label("夹体转轴", 22, 271, 94, True)
        label("端子截面", 173, 231, 103, True)

    elif n == 19:
        rect(69, 136, 260, 26, "fog")
        for x in range(79, 326, 6):
            line(x, 136, x, 148 if (x - 79) % 30 == 0 else 142, "mid", 0.9)
        line(67, 127, 331, 127, "teal", 3)
        for x in (67, 331):
            rect(x - 6, 119, 12, 17, "mint")
        circ(131, 64, 33, "white", "teal", 1.8)
        for j in range(-4, 5):
            a = j * pi / 15
            line(
                131 + 21 * sin(a),
                64 - 21 * cos(a),
                131 + 27 * sin(a),
                64 - 27 * cos(a),
                "mid",
                1,
            )
        circ(131, 64, 3, "ink")
        line(131, 64, 131, 39, "amber", 2)
        line(164, 64, 216, 64, "mid")
        rect(216, 27, 24, 65, "mint")
        poly([(222, 92), (234, 92), (228, 127)], "white")
        arrow(198, 106, 168, 106)
        arrow(255, 106, 285, 106)
        touch(228, 127)
        label("指针零线", 21, 131, 37)
        label("滑触探针", 35, 236, 63, True)
        label("电阻丝", 180, 130, 127)
        label("有效接触", 177, 235, 127, True)

    elif n == 20:
        rect(91, 130, 217, 35, "fog")
        rect(119, 111, 66, 35, "mint")
        rect(119, 111, 22, 22, "teal")
        rect(163, 111, 22, 22, "teal")
        rect(141, 30, 22, 56, "mint")
        poly(
            [(146, 86), (158, 86), (162, 112), (162, 126), (142, 126), (142, 112)],
            "white",
        )
        touch(141, 116)
        touch(163, 122)
        arrow(128, 51, 128, 85)
        rect(209, 43, 102, 65, "ink", "teal", 2)
        for x in range(220, 306, 14):
            line(x, 48, x, 102, "mid", 0.7)
        for y in (58, 75, 92):
            line(214, y, 306, y, "mid", 0.7)
        pts = [
            (214, 91),
            (225, 91),
            (225, 59),
            (247, 59),
            (247, 91),
            (270, 91),
            (270, 59),
            (292, 59),
            (292, 91),
            (306, 91),
        ]
        for a, b in zip(pts, pts[1:]):
            line(*a, *b, "mint", 1.8)
        label("调节棒", 30, 145, 42)
        label("槽壁啮合", 93, 137, 116)
        label("方波平台", 21, 278, 58, True)
        label("补偿转子", 172, 180, 143, True)
    else:
        raise ValueError(n)
