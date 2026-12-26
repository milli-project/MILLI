"""Complete visual room assemblies. Authoring units are mm like the native workcells.

The task's table top is Z=0. The robot looks towards +X. All random choices,
including small furnishings, are recorded here before a renderer is started.
"""
import math

WHITE = "ECEFEB"
DARK = "23303A"
METAL = "BEC7C9"
OAK = "B7804D"
WALNUT = "84573A"


def _rgb(hex_color):
    return [(v / 255.) ** 2.2 for v in bytes.fromhex(hex_color)]


class Room:
    def __init__(self, preset, rng):
        self.p = preset
        self.rng = rng
        self.props = []
        self.side = int(rng.choice([-1, 1]))
        self.shift = int(rng.integers(-90, 91))

    def add(self, x, y, z, sx, sy, sz, color, finish="paint", edge=2,
            *, shape="box", rot=None, role=None):
        item = dict(position=[x / 1000., y / 1000., z / 1000.],
                    size=[sx / 1000., sy / 1000., sz / 1000.],
                    color=_rgb(color), finish=finish, bevel=edge / 1000.)
        if shape != "box":
            item["shape"] = shape
        if rot:
            item["rotation"] = list(rot)
        if role:
            item["role"] = role
        self.props.append(item)

    def shell(self, category):
        a, p = self.add, self.p
        half, height = p["width_mm"]/2, p["ceiling_mm"]
        back, front = 2130, 2130 - p["depth_mm"]
        mid, span = (back + front)/2, back - front
        z, h = (height - 730)/2, height + 730
        a(mid, 0, -755, span, 2*half, 50, p["floor"], p["floor_finish"], 0, role="floor")
        a(mid, 0, height+20, span, 2*half, 40, "F1F1EB", "plaster", 0, role="ceiling")
        for x, sign, role in ((back, 1, "rear"), (front, -1, "front")):
            a(x+sign*30, 0, z, 60, 2*half, h, p["wall"], "plaster", 0, role=role)
            a(x-sign*9, 0, -678, 18, 2*half, 104, p["trim"])
        for sign, role in ((-1, "right"), (1, "left")):
            y = sign * half
            a(mid, y+sign*30, z, span, 60, h, p["wall"], "plaster", 0, role=role)
            a(mid, y-sign*9, -678, span, 18, 104, p["trim"])
        # Recessed window, glazing, mullions and sill. The luminous glass
        # supplies indirect daylight even in projections facing away from it.
        y = half * self.side
        a(340, y*.985, 625, 2630, 65, 1640, p["trim"], edge=7)
        a(340, y*.967, 625, 2520, 18, 1530, p["daylight"], "window")
        for x in (-912, -285, 340, 965, 1592):
            a(x, y*.958, 625, 29, 52, 1550, p["trim"])
        for level in (-140, 812, 1390):
            a(340, y*.958, level, 2520, 46, 32, p["trim"])
        a(340, y*.94, -181, 2720, 235, 40, OAK if category == "home" else p["trim"], edge=4)
        # Door on opposite wall and ceiling diffusers.
        a(-745, -y*.99, 330, 1010, 65, 2120, p["trim"])
        a(-745, -y*.97, 304, 910, 48, 2068, WALNUT if category in ("home", "office")
          else "91A7B1", "wood" if category in ("home", "office") else "paint")
        a(-402, -y*.943, 237, 146, 41, 24, METAL, "metal", 9)
        for dx in (-540, 1190):
            for dy in (-790, 790):
                a(dx, dy, height-24, 1080, 310, 45, p["trim"], edge=5)
                a(dx, dy, height-50, 1028, 266, 10, p["daylight"], "diffuser", 3)

    def plant(self, x, y, base, scale):
        a, u = self.add, self.rng.uniform
        a(x, y, base+.124*scale, .31*scale, .31*scale, .248*scale, "CC8863",
          "stone", 2, shape="pot")
        a(x, y, base+.246*scale, .28*scale, .28*scale, .014*scale, "372C21", shape="cylinder")
        for i in range(17):
            angle = i*137.5
            tilt = 17 + 52*i/17
            length = scale*u(.72, .91)*(1-.48*i/17)
            spread = .5*length*math.sin(math.radians(tilt))
            color = ("608441", "2B653E", "649353", "326640", "779945")[i % 5]
            a(x+spread*math.cos(math.radians(angle)), y+spread*math.sin(math.radians(angle)),
              base+.23*scale+.5*length*math.cos(math.radians(tilt)), .044*scale, .135*scale,
              length, color, "leaf", 0, shape="leaf", rot=(0, tilt, angle))

    def books(self, x, y, base, count):
        palette = ("A95339", "BCC8C6", "294E57", "D4AA65", "463F49", "40767A", "F5E3C6")
        for i in range(count):
            w = int(self.rng.integers(24, 50))
            h = int(self.rng.integers(188, 282))
            y += w/2
            self.add(x, y, base+h/2, 184, w, h, str(self.rng.choice(palette)), "fabric", 2)
            self.add(x-93, y, base+h-42, 2, w*.75, 5, "E9D8AD")
            self.add(x-93, y, base+24, 2, w*.9, 2, "DEC5A1")
            y += w/2 + 1

    def cupboards(self, y, n, width, color, top):
        a = self.add
        a(1840, y, -346, 565, n*width, 765, color)
        a(1825, y, 57, 606, n*width+20, 42, top, "stone", 5)
        for i in range(n):
            cy = y+(i-(n-1)/2)*width
            for j in range(4):
                z = -61-178*j
                a(1547, cy, z, 20, width-6, 171, color, "paint", 4)
                a(1517, cy, z+46, 36, width*.5, 14, METAL, "metal", 4)
            a(1546, cy, -696, 24, width, 64, DARK)

    def home(self):
        a, s, y = self.add, self.side, self.shift
        # Low mid-century sofa, welted seat cushions, loose pillows and an area rug.
        a(1250, y, -724, 1630, 2680, 11, "D1A36E", "fabric", 4)
        for i in range(12):
            a(1250, y-1210+220*i, -718, 1570, 16, 2, "F1D7A9", "fabric", 0)
        for x in (1320, 1920):
            for side in (-1, 1):
                a(x, y+side*843, -642, 60, 60, 170, WALNUT, "wood", 5)
        cloth = str(self.rng.choice(["668678", "829883", "678987"]))
        a(1632, y, -474, 814, 2000, 190, cloth, "fabric", 56)
        for side in (-1, 1):
            a(1632, y+side*927, -220, 826, 162, 552, cloth, "fabric", 66)
        for i in (-1, 0, 1):
            cy = y + 560*i
            a(1535, cy, -307, 633, 552, 171, cloth, "fabric", 65)
            a(1219, cy, -299, 7, 437, 6, "B7C1AD", "fabric", 2)
            a(1901, cy, -91, 226, 553, 646, cloth, "fabric", 78, rot=(0, 9, 0))
        for i, (off, tint) in enumerate(((599, "D36837"), (316, "EDC583"), (-531, "F4E2BF"))):
            a(1622-i*27, y+off*s, -25, 194, 375, 402, tint, "fabric", 91,
              shape="pillow", rot=(s*(12-10*i), 15, -s*off/24))
        # Framed geometric art and oak battens.
        for i in (-1, 0, 1):
            cy = y + i*558
            a(2106, cy, 750, 44, 504, 750, WALNUT, "wood", 3)
            a(2081, cy, 750, 10, 468, 712, "F6E9CC")
            a(2073, cy-38, 818, 266, 266, 6, ("D98554","365B58","DDA24A")[i+1],
              shape="cylinder", rot=(0,90,0))
            a(2068, cy+26, 632, 5, 301, 218, ("386C63","C47754","709895")[i+1], edge=0)
        for i in range(18):
            a(2106, (1090+52*i)*s, 553, 40, 28, 2560, OAK, "wood", 3)
        self.plant(1350, -s*1260, -730, 1135)
        a(1460, s*1220, -711, 343, 343, 38, DARK, shape="cylinder")
        a(1460, s*1220, -43, 32, 32, 1322, "B58B46", "metal", shape="cylinder")
        a(1460, s*1220, 421, 440, 440, 364, "FFE1AE", "lamp", 3, shape="shade")

    def laboratory(self):
        a, s = self.add, self.side
        self.cupboards(0, 7, 495, "D7E4EB", "F3F7F4")
        # Ceramic splashback with contrasting joints.
        a(2116, 0, 406, 26, 3540, 660, "B1CBD3")
        for i in range(5):
            for j in range(14):
                a(2096, (j-6.5)*250, 145+132*i, 14, 247, 129, "E4F2F5", "ceramic", 2)
        for j in range(6):
            y=(j-2.5)*576
            a(1950, y, 1065, 350, 571, 628, self.p["accent"], edge=5)
            a(1767, y, 1065, 24, 539, 598, "EDF5F6")
            a(1743, y+219, 905, 26, 12, 150, METAL, "metal")
            a(1801, y, 746, 52, 532, 11, "EAFAFF", "diffuser")
        # Oscilloscope on the bench, readout bezel, trace and rotary controls.
        y = s*372 + self.shift
        a(1753, y, 242, 355, 577, 328, "D7E3E6", edge=19)
        a(1569, y, 242, 21, 548, 297, "96B2C5", edge=9)
        a(1555, y+78, 241, 12, 347, 244, DARK, edge=5)
        for i in range(35):
            a(1546, y-70+i*8.8, 240+58*math.sin(i*.47), 5, 8, 11,
              "60EDE4", "screen", 1)
        for dy in (-142,-217):
            for dz in (162,242,322):
                a(1540, y+dy, dz, 45, 45, 45, WHITE if dz!=162 else "264B65",
                  shape="cylinder", rot=(0,90,0))
        # Rack of individually capped sample tubes.
        y = -s*293
        for dz in (90,172):
            a(1660,y,dz,152,422,19,"E1F2F2")
        for dy in (-202,202):
            a(1660,y+dy,129,152,17,102,"4B929F")
        for j in range(9):
            cy = y+(j-4)*43
            color = str(self.rng.choice(["057BA1", "BF6940", "2F9E8B", "F8BC33"]))
            a(1625,cy,167,27,27,139,"B0DDDD","ceramic",shape="cylinder")
            a(1625,cy,241,32,32,25,color,shape="cylinder")
        for i in range(11):
            cy = (715+169*(i%6)) * (s if i<6 else -s)
            h = int(self.rng.integers(157,277))
            col = ("883F20","C8E3E5","ABD6DE")[i%3]
            a(1720,cy,78+h/2,122,122,h,col,"ceramic",9,shape="cylinder")
            a(1720,cy,78+h*.52,124,124,h*.45,"F1F4E8",shape="cylinder")
            a(1720,cy,98+h,78,78,44,"185899",shape="cylinder")
        # Clean-room partition panels and side cabinets.
        for i in range(3):
            x = 425+i*630
            a(x,-s*1950,270,620,560,2000,"EDF5F6",edge=5)
            a(x,-s*1650,615,535,24,1020,"386E7F","ceramic")

    def factory(self):
        a, s = self.add, self.side
        self.cupboards(0, 4, 558, "B83927", "525C62")
        # Perforated tool wall, chevron guard, combination wrenches and drivers.
        a(2074,0,587,86,2280,1103,DARK,edge=11)
        a(2012,0,595,48,2186,1050,"495760","pegboard",5)
        a(1973,0,550,28,1955,49,METAL,"metal")
        for i in range(8):
            y = s*(130+i*114)
            length = 217+27*i
            a(1940,y,535-length/2,18,28,length,"C7CDD0","metal",6)
            for z in (535,535-length):
                a(1940,y,z,69,69,20,METAL,"metal",3,shape="ring",rot=(0,90,0))
        for i in range(6):
            y = -s*(123+i*77)
            a(1942,y,507,16,16,448,METAL,"metal",shape="cylinder")
            a(1942,y,220,46,46,165,"E98818" if i%2 else "25292C",edge=10,shape="cylinder")
        for j in range(2):
            cy = -s*(660+223*j)
            a(1736,cy,197,290,211,237,"E5AA24" if j else "336782",edge=12)
            for k in range(6):
                a(1588,cy,113+33*k,11,193,6,DARK)
            a(1580,cy,331,40,190,41,DARK,edge=11)
        for side in (-1,1):
            cy = side*1630
            for y in (cy-442,cy+442):
                for x in (1390,2034):
                    a(x,y,395,60,58,2250,"255875","metal")
            for row in range(5):
                z = -583+462*row
                a(1720,cy,z,656,906,56,self.p["accent"])
                for col in (-1,0,1):
                    y = cy+col*286
                    tint = str(self.rng.choice(["DB7A29","226897","A98356","326A82"]))
                    a(1690,y,z+155,532,263,254,tint,edge=8)
                    a(1417,y,z+179,19,180,55,"E7DEBD")
            for i in range(4):
                a(1354,cy-442,-333+93*i,10,58,41,"E6BE3B",edge=0)
        for i in range(6):
            a(-390+i*408,-s*2310,211,60,246,1860,DARK,"metal")
        for j in range(3):
            a(-1140+j*1260,0,2260,89,4820,191,DARK,"metal")
        for y in (-1270,1270):
            a(265,y,-728,2690,66,3,self.p["accent"])

    def office(self):
        a, s = self.add, self.side
        # Return desk and monitor with a landscape screen.
        a(1710, 0, 4, 715, 2220, 48, WALNUT, "wood", 6)
        for y in (-994,994):
            a(1710,y,-375,611,60,710,DARK,"metal")
        y = s*305 + self.shift
        a(1802,y,42,220,340,28,DARK,edge=10)
        a(1893,y,167,56,63,238,DARK)
        a(1837,y,335,69,701,410,DARK,edge=12)
        a(1800,y,339,8,670,374,"334A68","screen",edge=2)
        a(1790,y+94,383,147,147,5,"F7B583","screen",shape="cylinder",rot=(0,90,0))
        for i in range(3):
            a(1784-6*i,y,175+i*29,6,668,44,("699B9B","588A8B","416E80")[i],"screen",0)
        a(1502,y,41,168,412,26,DARK,edge=9)
        for j in range(5):
            a(1502,-s*411,44+32*j,253,365,31,"E0D9CD",edge=1,rot=(0,0,3-j))
            a(1502,-s*411,60+32*j,253,369,4,"8B5B3F",edge=1,rot=(0,0,3-j))
        # Shelving filled with cloth-bound volumes, magazine files and greenery.
        for sign in (-1,1):
            cy = sign*1510
            a(2075,cy,361,80,746,2182,WALNUT,"wood")
            for off in (-354,354):
                a(1890,cy+off,362,408,43,2184,WALNUT,"wood")
            for row in range(6):
                z = -615+383*row
                a(1890,cy,z,408,686,38,OAK,"wood")
                if row in (1,2,3):
                    self.books(1808,cy-298,z+19,8)
                    for off in (84,161,238):
                        a(1830,cy+off,z+163,240,71,287,"E0DCC8")
                        a(1709,cy+off,z+128,6,44,78,"294556")
                else:
                    a(1876,cy,z+142,301,485,246,"A39176","fabric",8)
                    a(1720,cy,z+161,9,95,39,DARK)
        self.plant(1750,-s*879,28,505)
        # Swivel chair seen from behind, facing its own desk.
        cy = -s*220
        a(1165,cy,-478,72,72,482,METAL,"metal",shape="cylinder")
        for i in range(3):
            a(1165,cy,-691,539,45,54,DARK,edge=9,rot=(0,0,60*i))
        a(1174,cy,-236,460,479,85,"2A3C4A","fabric",37)
        a(967,cy,66,101,470,587,"384B57","fabric",45,rot=(0,-7,0))
        a(901,cy,33,32,74,384,DARK,edge=13,rot=(0,-7,0))
        a(895,cy,209,28,314,43,DARK,edge=9)
        for i in range(5):
            a(2076, -s*(300+128*i), 592, 47, 112, 790,
              ("D6CBAC","799996","D08860")[i%3], "fabric", 9)
        # Wall clock with tick marks and two hands above the monitor.
        a(2097, y, 942, 441, 441, 59, DARK, "metal", shape="cylinder", rot=(0,90,0))
        a(2066, y, 942, 400, 400, 8, "F4ECDD", shape="cylinder", rot=(0,90,0))
        for i in range(12):
            t = math.radians(30*i)
            a(2059, y-168*math.sin(t), 942+168*math.cos(t), 6, 9, 30, DARK, rot=(30*i,0,0))
        for length, angle in ((137, -60), (95, 53)):
            t = math.radians(angle)
            a(2052, y-length/2*math.sin(t), 942+length/2*math.cos(t),
              8, 13, length, DARK, rot=(angle,0,0))
        a(2046, y, 942, 28, 28, 9, "D36837", shape="cylinder", rot=(0,90,0))


def assemble(category, preset, rng):
    room = Room(preset, rng)
    room.shell(category)
    builders = {"laboratory": room.laboratory, "factory": room.factory,
                "office": room.office, "home": room.home}
    builders[category]()
    return room.props
