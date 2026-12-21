"""ScopeFocus v2.0 case - Fusion script.

How to run: in Fusion, Utilities > Add-Ins > Scripts and Add-Ins (Shift+S), click "+" next to
"My Scripts" (or "Add a script"), pick the folder that holds this file, select ScopeFocusCase and
click Run. A new design opens with two bodies, "Case" and "Lid", and a timeline you can edit.
To change sizes: edit the values in P below and run the script again.
Generated from hardware/case-v2.0 in github.com/speetb/scopefocus.
"""
# ---- ScopeFocus v2.0 case: geometry -------------------------------------------------
# Units: mm. Origin: centre of the motor axis at the open end of the sleeve.
# X to the right and Y up, as you look at the component side of the board (same view as
# hardware/pcb-v2.0-top.png). Z runs from the motor (0) towards the lid.
# The case slides over the back of a Nema 17 motor. The board lies flat with its parts
# facing the lid. The case is printed with the open sleeve end on the bed; the lid flat.

P = dict(
    motor=42.3,       # Nema 17 body width
    fit=0.3,          # extra width of the sleeve opening (both sides together)
    wall=2.0,         # wall thickness
    sleeve=14.0,      # how far the case slides over the motor
    floor=2.0,        # floor between motor and electronics
    post=3.0,         # height of the board supports above the floor
    space=17.0,       # free height above the board, up to the lid
    lid=2.0,          # lid thickness
    lip=2.0,          # depth of the lid's centring lip
    xiao_lift=8.5,    # XIAO bottom above the board: 8.5 on female headers, 2.5 on male pins
    usb_w=13.0, usb_h=7.5,      # opening for the USB-C plug (fits the plug's overmould)
    jack_d=11.0, jack_z=6.5,    # opening for the barrel plug; jack centre above the board
    slot_w=18.0, slot_up=8.0,   # motor cable slot: width, and how far it reaches above the floor
    boss_r=2.6, screw_hole=2.5, screw_clear=3.4, screw_depth=10.0,  # 3 x M3 lid screws
    set_hole=2.5,     # M3 set screw that holds the case on the motor
    vent_d=2.5,       # vent holes in the lid, over the driver
)

BOARD_W, BOARD_H = 34.4, 35.6


def build_ops(P):
    """Returns the list of operations: (body, kind, axis, s0, s1, shapes, name).
    kind: new / join / cut. The solid runs along 'axis' from s0 to s1.
    Shapes are given in the two other world coordinates: axis z -> (x, y), y -> (x, z), x -> (y, z).
    ('rect', u0, v0, u1, v1) or ('circle', u, v, r)."""
    ops = []
    def op(body, kind, axis, s0, s1, shapes, name):
        ops.append((body, kind, axis, float(s0), float(s1), shapes, name))

    a = (P['motor'] + P['fit']) / 2          # half inner width
    o = a + P['wall']                         # half outer width
    z_floor = P['sleeve']
    z_post = z_floor + P['floor']             # floor top
    z_board = z_post + P['post']              # board underside
    z_top = z_board + 1.6                     # board top (component side)
    z_wall = z_top + P['space']               # top of the walls = lid underside
    # board placement: right edge 0.3 mm from the right wall (barrel jack), top edge so that
    # the USB socket (1.25 mm beyond the board edge) is 0.25 mm from the top wall
    bx = a - 0.3 - BOARD_W
    by = a - 1.25 - 0.25
    def B(x, y):                              # board coordinates (KiCad, y down) -> case
        return (bx + x, by - y)

    # ---- case
    op('Case', 'new', 'z', 0, z_wall, [('rect', -o, -o, o, o)], 'Outer shell')
    op('Case', 'cut', 'z', -1, z_floor, [('rect', -a, -a, a, a)], 'Sleeve for the motor')
    op('Case', 'cut', 'z', z_post, z_wall + 1, [('rect', -a, -a, a, a)], 'Electronics room')
    # board supports, at places without pads or parts
    s1 = B(10.6, 1.6); s2 = B(26.5, 22.85); s4 = B(33.6, 29.5)
    r0 = B(1.5, 33.2); r1 = B(7.2, 35.0)
    op('Case', 'join', 'z', z_post, z_board,
       [('circle', s1[0], s1[1], 1.2), ('circle', s2[0], s2[1], 1.25), ('circle', s4[0], s4[1], 1.1),
        ('rect', r0[0], r1[1], r1[0], r0[1])], 'Board supports')
    # lid screw bosses in three free corners
    d = P['boss_r'] - 0.2
    bosses = [(-a + d, a - d), (-a + d, -a + d), (a - d, -a + d)]
    op('Case', 'join', 'z', z_post, z_wall, [('circle', x, y, P['boss_r']) for x, y in bosses], 'Screw bosses')
    op('Case', 'cut', 'z', z_wall - P['screw_depth'], z_wall + 1,
       [('circle', x, y, P['screw_hole'] / 2) for x, y in bosses], 'Screw holes')
    # motor cable: slot in the left wall from the open end to above the floor
    w = P['slot_w'] / 2
    op('Case', 'cut', 'x', -o - 1, -a + 0.5, [('rect', -w, -1, w, z_post + P['slot_up'])], 'Motor cable slot')
    # USB-C opening in the top wall
    ux = B(25.05, 0)[0]
    uz = z_top + P['xiao_lift'] + 1.0 + 1.6
    op('Case', 'cut', 'y', a - 0.5, o + 1,
       [('rect', ux - P['usb_w'] / 2, uz - P['usb_h'] / 2, ux + P['usb_w'] / 2, uz + P['usb_h'] / 2)], 'USB opening')
    # barrel jack opening in the right wall
    jy = B(0, 30.51)[1]
    op('Case', 'cut', 'x', a - 0.5, o + 1, [('circle', jy, z_top + P['jack_z'], P['jack_d'] / 2)], 'Power jack opening')
    # set screw: thicker pad on the right wall of the sleeve
    op('Case', 'join', 'x', o, o + 3, [('rect', -4, 0, 4, 11)], 'Set screw pad')
    op('Case', 'cut', 'x', a - 0.5, o + 4, [('circle', 0, 6, P['set_hole'] / 2)], 'Set screw hole')

    # ---- lid
    zl = z_wall
    op('Lid', 'new', 'z', zl, zl + P['lid'], [('rect', -o, -o, o, o)], 'Lid plate')
    li = a - 0.2
    op('Lid', 'join', 'z', zl - P['lip'], zl, [('rect', -li, -li, li, li)], 'Lip')
    op('Lid', 'cut', 'z', zl - P['lip'] - 1, zl, [('rect', -li + 1.2, -li + 1.2, li - 1.2, li - 1.2)], 'Lip inside')
    op('Lid', 'cut', 'z', zl - P['lip'] - 1, zl, [('circle', x, y, P['boss_r'] + 0.4) for x, y in bosses], 'Lip notches')
    # clamps that hold the board down on its supports
    op('Lid', 'join', 'z', z_top, zl,
       [('circle', s2[0], s2[1], 1.25), ('rect', r0[0], r1[1], r1[0], r0[1])], 'Board clamps')
    op('Lid', 'cut', 'z', zl - 1, zl + P['lid'] + 1,
       [('circle', x, y, P['screw_clear'] / 2) for x, y in bosses], 'Screw holes')
    hx, hy = B(8.1, 10.8)                      # driver heatsink centre
    op('Lid', 'cut', 'z', zl - 1, zl + P['lid'] + 1,
       [('circle', hx + i * 4, hy + j * 4, P['vent_d'] / 2) for i in (-1.5, -0.5, 0.5, 1.5) for j in (-1.5, -0.5, 0.5, 1.5)],
       'Vents over the driver')
    return ops


def board_model(P):
    """Board and parts as boxes and cylinders, for the fit check only: (name, axis, s0, s1, shape)."""
    a = (P['motor'] + P['fit']) / 2
    bx = a - 0.3 - BOARD_W; by = a - 1.5
    zb = P['sleeve'] + P['floor'] + P['post']; zt = zb + 1.6
    def R(x0, y0, x1, y1, z0, z1, n): return (n, 'z', zt + z0, zt + z1, ('rect', bx + x0, by - y1, bx + x1, by - y0))
    def C(x, y, r, z0, z1, n): return (n, 'z', zt + z0, zt + z1, ('circle', bx + x, by - y, r))
    L = P['xiao_lift']
    return [
        ('board', 'z', zb, zt, ('rect', bx, by - BOARD_H, bx + BOARD_W, by)),
        R(16.2, 1.9, 18.7, 19.7, 0, L, 'XIAO header L'), R(31.4, 1.9, 33.9, 19.7, 0, L, 'XIAO header R'),
        R(16.1, 0.25, 34.0, 21.35, L, L + 1.0, 'XIAO'), R(20.5, -1.25, 29.6, 6.25, L + 1.0, L + 4.2, 'USB-C'),
        R(0.5, 0.6, 3.0, 20.9, 0, 8.5, 'driver header L'), R(13.2, 0.6, 15.7, 20.9, 0, 8.5, 'driver header R'),
        R(0.45, 0.55, 15.78, 20.97, 8.5, 10.1, 'driver module'), R(3.6, 6.3, 12.6, 15.3, 10.1, 15.1, 'heatsink'),
        R(1.61, 21.5, 19.47, 24.09, 0, 2.5, 'J2/J3 header'), R(2.0, 22.5, 19.0, 23.1, 2.5, 8.5, 'J2/J3 pins'),
        C(2.69, 29.0, 3.15, 0, 12.0, 'C1'), C(9.4, 30.2, 1.4, 0, 8.0, 'D1'),
        R(18.81, 26.0, 34.41, 35.0, 0, 11.0, 'J1 jack'),
    ]


# ---- Fusion part: builds the operations above as sketches and extrusions ---------------
import adsk.core, adsk.fusion, traceback

_PLANE = {'z': 'xYConstructionPlane', 'y': 'xZConstructionPlane', 'x': 'yZConstructionPlane'}


def _point(axis, s, u, v):
    """World mm -> Fusion Point3D in cm."""
    if axis == 'z': x, y, z = u, v, s
    elif axis == 'y': x, y, z = u, s, v
    else: x, y, z = s, u, v
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def _apply(root, body, kind, axis, s0, s1, shapes, name):
    mid = (s0 + s1) / 2.0
    base = getattr(root, _PLANE[axis])
    n = base.geometry.normal
    sign = {'x': n.x, 'y': n.y, 'z': n.z}[axis]          # +1 or -1: direction of the plane normal
    if abs(mid) > 1e-9:
        ci = root.constructionPlanes.createInput()
        ci.setByOffset(base, adsk.core.ValueInput.createByReal(mid / 10.0 * sign))
        plane = root.constructionPlanes.add(ci)
        plane.isLightBulbOn = False
        plane.name = name
    else:
        plane = base
    sk = root.sketches.add(plane)
    sk.name = name
    sk.isComputeDeferred = True
    for sh in shapes:
        if sh[0] == 'rect':
            _, u0, v0, u1, v1 = sh
            sk.sketchCurves.sketchLines.addTwoPointRectangle(
                sk.modelToSketchSpace(_point(axis, mid, u0, v0)), sk.modelToSketchSpace(_point(axis, mid, u1, v1)))
        else:
            _, u, v, r = sh
            sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(_point(axis, mid, u, v)), r / 10.0)
    sk.isComputeDeferred = False
    profiles = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profiles.add(p)
    ops = {'new': adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
           'join': adsk.fusion.FeatureOperations.JoinFeatureOperation,
           'cut': adsk.fusion.FeatureOperations.CutFeatureOperation}
    extrudes = root.features.extrudeFeatures
    ei = extrudes.createInput(profiles, ops[kind])
    ei.setSymmetricExtent(adsk.core.ValueInput.createByReal((s1 - s0) / 10.0), True)
    if kind != 'new':
        ei.participantBodies = [root.bRepBodies.itemByName(body)]
    f = extrudes.add(ei)
    f.name = name
    if kind == 'new':
        f.bodies.item(0).name = body


def run(context):
    ui = None
    step = 'start'
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent
        for o in build_ops(P):
            step = o[6]
            _apply(root, *o)
        app.activeViewport.fit()
        ui.messageBox('ScopeFocus case v2.0 is built: bodies "Case" and "Lid".\n'
                      'Sizes are at the top of the script. Export each body as STL or 3MF to print it.')
    except:
        if ui:
            ui.messageBox('Building the case failed at step "{}":\n{}'.format(step, traceback.format_exc()))
