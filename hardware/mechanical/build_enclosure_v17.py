# /// script
# requires-python = ">=3.11,<3.14"
# dependencies = ["cadquery==2.6.1", "pillow>=11,<12"]
# ///
"""Low-profile controller enclosure. Coordinates are left/front/bottom in mm."""
import json
import math

import cadquery as cq

import build_enclosure as base
from build_enclosure import OUT, P, LAYOUT, box, cyl, cyl_x, fuse, _overlap
from build_enclosure_v15 import LCD_RECESS_OFFSET, contacts, preview, slots

WIDTH, DEPTH, HEIGHT, WALL = 160, 150, 72, 3
LCD_DROP = 20
PCB_TOP = 8
PCB_THICKNESS = 1.6
# Each board's local long axis runs from front to rear.
LAY_FLAT = {'A': (4,31,13), 'B': (91,32,17)}
REAR_PORTS = ((114,27), (141,28), (89,48))
USB_X, USB_Z = 86.6, 21
SWITCH_X, SWITCH_Z = 114, 52
SWITCH_CUTOUT_WIDTH, SWITCH_CUTOUT_HEIGHT = 13.2, 19.2
SWITCH_PANEL_WEB = 1.4
SWITCH_REAR_ENVELOPE = 24


def flat(shape, group):
    x, y, old_z = LAY_FLAT[group]
    old_x, _, face = LAYOUT['assembly'][group + '_board_origin_x_y_d_mm']
    # (x, y, z) -> (z, x, y), preserving handedness and exposing the component side.
    return (shape.rotate((0,0,0), (1,0,0), 90)
            .rotate((0,0,0), (0,0,1), 90)
            .translate((x-old_z, y-old_x, PCB_TOP-face)))


def z_cylinder(x, y, z, radius, length):
    return cq.Workplane(obj=cq.Solid.makeCylinder(radius,length,cq.Vector(x,y,z)))


def clip_lid(shell, lid, width=WIDTH, underside=HEIGHT-WALL):
    arm_width = 7
    arm_thickness = 1.6
    hook_width = 7
    arm_x = 3.55
    arm_top = underside
    latches = []
    for y in (22,126):
        arm = box(arm_x,y,arm_top-12,arm_thickness,arm_width,12.5)
        hook = (cq.Workplane('XZ',origin=(0,y+hook_width,arm_top-97))
                .polyline([(3.7,85),(1.9,87.6),(1.9,89),(3.7,89)])
                .close().extrude(hook_width))
        # Taper the inside of the root into the lid to spread the load
        # while keeping the free section thin enough to deflect.
        inner_x = arm_x+arm_thickness
        root = (cq.Workplane('XZ',origin=(0,y+arm_width,0))
                .polyline([(inner_x-.2,arm_top-2.2),(inner_x+1.4,arm_top+.2),
                           (inner_x-.2,arm_top+.2)])
                .close().extrude(arm_width))
        clip = fuse([arm,hook,root])
        pivot = (arm_x+arm_thickness/2,y,arm_top)
        released = [shape.rotate(pivot,(pivot[0],y+1,arm_top),-10)
                    for shape in (arm,hook,root)]
        window = box(-.1,y-.3,arm_top-12.3,WALL+.2,hook_width+.6,4.65)
        mirror_plane = (width/2,0,0)
        right_clip = clip.mirror('YZ',mirror_plane)
        lid = fuse([lid,clip,right_clip])
        shell = shell.cut(window).cut(window.mirror('YZ',mirror_plane))
        right_released = [shape.mirror('YZ',mirror_plane) for shape in released]
        latches.extend([(clip,released),(right_clip,right_released)])
    return shell, lid, latches



def vent_walls(shell):
    width, length = 3.2, 13
    radius = width/2
    for x in (-.1, WIDTH-WALL-.1):
        for z in (8, 41):
            for i in range(10):
                y = 33+6.4*i
                shell = shell.cut(box(x,y-radius,z+radius,WALL+.2,width,length-width))
                for end in (z+radius,z+length-radius):
                    shell = shell.cut(cyl_x(x,y,end,radius,WALL+.2))
    return shell


def edge_mounts(shell, boards, top=PCB_TOP, floor=WALL):
    """Four seats and two replaceable quarter-turn retainers per PCB."""
    clips = []
    for group, board in boards.items():
        bounds = board.val().BoundingBox()
        for side, x in enumerate((bounds.xmin+2.7,bounds.xmax-2.7)):
            for end, (edge, sign) in enumerate(((bounds.ymin,-1),(bounds.ymax,1))):
                pivot_y = edge+sign*2.9
                low_y = min(edge+sign*5.25,edge-sign*1.35)
                seat = box(x-2.5,low_y,floor-.1,5,6.6,top-PCB_THICKNESS-floor+.1)
                boss_y = min(edge+sign*5.25,edge+sign*.25)
                boss = box(x-2.5,boss_y,floor-.1,5,5,top+.35-floor+.1)
                shell = fuse([shell,seat,boss])
                if side != end:
                    # Wrap the two free corners. One diagonal pair stops both
                    # in-plane axes while the rotating clips stop vertical lift.
                    x_edge = bounds.xmin if side == 0 else bounds.xmax
                    x_sign = -1 if side == 0 else 1
                    pt_x = x_edge+x_sign*.30
                    outer_x = min(pt_x,pt_x+x_sign*2.2)
                    wrap_y = min(edge+sign*2.4,edge-sign*4.4)
                    side_stop = box(outer_x,wrap_y,floor-.1,2.2,6.8,top+.6-floor+.1)
                    bridge_x = min(x-2.5,outer_x)
                    bridge_width = max(x+2.5,outer_x+2.2)-bridge_x
                    bridge_y = min(edge+sign*.25,edge+sign*2.4)
                    end_stop = box(bridge_x,bridge_y,floor-.1,bridge_width,2.15,top+.6-floor+.1)
                    shell = fuse([shell,side_stop,end_stop])
                    continue
                z = top+.35
                spindle = z_cylinder(x,pivot_y,z-.1,1.45,3.05)
                cap = cq.Workplane(obj=cq.Solid.makeCone(1.45,2.0,.55,cq.Vector(x,pivot_y,z+2.70)))
                cap = cap.union(z_cylinder(x,pivot_y,z+3.20,2.0,.65))
                shell = fuse([shell,spindle,cap])
                clip = z_cylinder(x,pivot_y,z,2.9,2.6)
                # Square off the split-ring tips so each jaw ends at full width.
                jaw_y = min(pivot_y,pivot_y+sign*1.6)
                trim_y = pivot_y+1.6 if sign == 1 else pivot_y-3.1
                clip = clip.cut(box(x-3.1,trim_y,z-.1,6.2,1.5,2.8))
                clip = clip.union(box(x-2.65,jaw_y,z,5.3,1.6,2.6))
                finger_y = min(pivot_y,edge-sign*1.6)
                clip = clip.union(box(x-1.6,finger_y,z,3.2,4.5,2.6))
                clip = clip.cut(z_cylinder(x,pivot_y,z-.1,1.55,2.8))
                mouth_y = min(pivot_y,pivot_y+sign*3.1)
                clip = clip.cut(box(x-1.21,mouth_y,z-.1,2.42,3.1,2.8))
                open_angle = -90 if group == 'B' else 90*sign
                clips.append((group,clip,(x,pivot_y,z),open_angle))
    return shell, clips



def light_sensor_mount(shell, lid):
    """Blind optical recess and rigid top-loading rails for the BH1750 breakout."""
    config = P['light_sensor']
    cx, source_z = config['center_x_z_mm']
    cz = source_z-LCD_DROP-.5
    width, height, thickness = config['module_pcb_mm']
    left = cx-width/2
    bottom, top = cz-height/2, cz+height/2
    membrane = config['membrane_mm']
    recess = (cq.Workplane('YZ',origin=(cx-4.2,0,0))
              .polyline([(membrane,cz-4.2),(WALL+.15,cz-4.2),
                         (WALL+.15,cz+6.6),(membrane,cz+4.2)])
              .close().extrude(8.4))
    shell = shell.cut(recess)
    board_y = 7
    for edge, sign in ((left,1),(left+width,-1)):
        lo = min(edge-sign*3.4,edge+sign*1.1)
        rail = box(lo,WALL-.3,WALL-.1,4.5,8,top-WALL+.1)
        groove_x = min(edge-sign*.3,edge+sign*1.12)
        groove = box(groove_x,board_y-.3,bottom,1.42,thickness+.6,height+.1)
        shell = shell.union(rail.cut(groove))
        pad_x = edge if sign == 1 else edge-2.8
        lid = lid.union(box(pad_x,board_y-.25,top+.55,2.8,thickness+.5,HEIGHT-WALL-top))
    pcb = box(left,board_y,bottom,width,thickness,height)
    package = box(cx-1.5,board_y-.8,cz-.8,3,.8,1.6)
    probe = box(cx-.5,0,cz-.5,1,WALL+.1,1)
    assert math.isclose(_overlap(probe,shell),membrane,abs_tol=1e-6)
    assert _overlap(pcb.translate((0,0,.8)),lid)>.1
    return shell, lid, {'pcb':pcb,'package':package}



def cut_switch_opening(shell, x, rear, z):
    """Vertical KCD1 aperture with an interior pocket for its snap-in hooks."""
    pocket_width, pocket_height = 18, 24
    shell = shell.cut(box(x-pocket_width/2,rear-WALL-.1,z-pocket_height/2,
                          pocket_width,WALL-SWITCH_PANEL_WEB+.1,pocket_height))
    return shell.cut(box(x-SWITCH_CUTOUT_WIDTH/2,rear-WALL-.1,z-SWITCH_CUTOUT_HEIGHT/2,
                         SWITCH_CUTOUT_WIDTH,WALL+.2,SWITCH_CUTOUT_HEIGHT))


def rear_switch_reference(x=SWITCH_X, z=SWITCH_Z):
    """KCD1-101 size envelope. The HUAREW sample still needs a physical fit check."""

    envelope_start = DEPTH-WALL-SWITCH_REAR_ENVELOPE
    body = box(x-6.4,envelope_start,z-9.4,12.8,DEPTH-envelope_start+.05,18.8)
    bezel = box(x-7.5,DEPTH,z-10.5,15,2,21)
    rocker = (cq.Workplane('YZ',origin=(x-5.8,0,0))
              .polyline([(DEPTH+1.98,z-8.8),(DEPTH+2.7,z-8.8),
                         (DEPTH+4.4,z+8.8),(DEPTH+1.98,z+8.8)])
              .close().extrude(11.6))
    return [
        dict(name='SW1_KCD1_101_HOUSING',shape=body.union(bezel),
             color=(.10,.10,.11),group='rear',physical=True),
        dict(name='SW1_KCD1_101_ROCKER',shape=rocker,
             color=(.045,.045,.05),group='rear',physical=True),
    ]



def build():
    shell = box(0,0,0,WIDTH,DEPTH,HEIGHT-WALL).edges('|Z').fillet(4)
    shell = shell.cut(box(WALL,WALL,WALL,WIDTH-2*WALL,DEPTH-2*WALL,HEIGHT))
    lid = box(0,0,HEIGHT-WALL,WIDTH,DEPTH,WALL).edges('|Z').fillet(4)
    shell = vent_walls(shell)
    shell, lid, lid_latches = clip_lid(shell, lid)

    win = P['lcd_window_mm']
    wx = win['center_x']-win['width']/2
    wz = win['center_z']-LCD_DROP-win['height']/2
    rim = box(wx-2,WALL-.1,wz-2,win['width']+4,LCD_RECESS_OFFSET+.1,win['height']+4)
    shell = shell.union(rim).cut(box(wx,-.1,wz,win['width'],WALL+LCD_RECESS_OFFSET+.2,win['height']))
    enc_x, enc_y = LAYOUT['assembly']['encoder_center_x_y_mm']
    shell = shell.cut(cyl(enc_x,-.1,base.H-enc_y-LCD_DROP,3.6,WALL+.2))
    usb = P['usb_service']
    shell = shell.cut(cyl(USB_X,DEPTH-WALL-.1,USB_Z,usb['hole_diameter_mm']/2,WALL+.2))
    shell = cut_switch_opening(shell,SWITCH_X,DEPTH,SWITCH_Z)

    shell, lid, sensor = light_sensor_mount(shell,lid)
    lcd_face = 15.1+LCD_RECESS_OFFSET
    shell = fuse([shell,*slots(8,98,lcd_face,28-LCD_DROP,60,PCB_THICKNESS,lcd=True)])
    shell = fuse([shell,box(4.5,2.8,2.9,2.3,12.4,64),
                        box(107,2.8,2.9,3,12.4,64)])
    for x in (13,93):
        lid = lid.union(box(x,lcd_face-PCB_THICKNESS-.7,68.6,8,2.7,1))

    for port, (x,z) in zip(P['bulkheads'],REAR_PORTS,strict=True):
        shell = shell.cut(cyl(x,DEPTH-WALL-.1,z,port['hole_diameter_mm']/2,WALL+.2))
        if port.get('counterbore_diameter_mm'):
            web = port['mounting_web_mm']
            shell = shell.cut(cyl(x,DEPTH-WALL+web,z,port['counterbore_diameter_mm']/2,WALL-web+.1))

    base.add_electronics()
    parts, boards = [], {}
    for part in base.PARTS:
        group, name, shape = part['group'], part['name'], part['shape']
        if not part['physical']:
            continue
        if group in LAY_FLAT:
            shape = flat(shape,group)
            if name == 'PCB_'+group:
                boards[group] = shape
        elif group == 'LCD':
            shape = shape.translate((0,LCD_RECESS_OFFSET if name.startswith('LCD_') else 0,-LCD_DROP))
        elif group == 'rear':
            index = 0 if 'POWER' in name else 1 if 'HEATER' in name else 2
            old = P['bulkheads'][index]
            x,z = REAR_PORTS[index]
            shape = shape.translate((x-old['center_x_mm'],DEPTH-base.D,z-old['center_z_mm']))
        elif name == 'USB_C_PANEL_DATA_EXTENSION_TBD':
            shape = (shape.rotate((0,0,0),(0,0,1),90)
                     .translate((USB_X+usb['center_depth_mm'],DEPTH-base.W,
                                 USB_Z-usb['center_z_mm'])))
        elif name == 'USB_C_DEVKIT_MALE_PLUG_TBD':
            shape = flat(shape,'A')
        parts.append(dict(part,shape=shape))

    parts.extend(rear_switch_reference())
    shell, clips = edge_mounts(shell,boards)
    printed = [
        ('01_Coque_plate',shell.clean(),'shell','shell'),
        ('02_Couvercle_clipse',lid.clean(),'rear','lid'),
    ]
    for index, (group, clip, pivot, angle) in enumerate(clips,1):
        printed.append((f'Clip_{group}_{index}',clip,'tray','clip'))
    print_parts = [dict(name=name,shape=shape,color=base.COLORS[color],group=group,physical=True)
                   for name,shape,color,group in printed]
    for key in ('pcb','package'):
        parts.append(dict(name='BH1750_'+key,shape=sensor[key],color=base.COLORS['pcb'],group='light',physical=True))
    return print_parts, parts, clips, lid_latches


def validate(print_parts, parts, clips, lid_latches):
    hardware = print_parts+parts
    fit = contacts(print_parts,hardware)
    fit += contacts([p for p in parts if p['group']=='A'],[p for p in parts if p['group']=='B'])
    fit += contacts([p for p in parts if p['group'] in ('A','B')], [p for p in parts if p['group']=='rear'])
    switch_parts = [p for p in parts if p['name'].startswith('SW1_')]
    rear_neighbors = [p for p in parts if p not in switch_parts
                      and (p['group']=='rear' or p['name']=='USB_C_PANEL_DATA_EXTENSION_TBD')]
    fit += contacts(switch_parts,rear_neighbors)
    # Reserve room for installed cosse lugs and the cable departure. This is
    # a service envelope, so remove the leads before lifting a PCB.
    switch_lugs = box(SWITCH_X-10, DEPTH-WALL-SWITCH_REAR_ENVELOPE-9, SWITCH_Z-12,
                      20,9,24)
    switch_lug_clearance = contacts([dict(name='SW1_WIRED_LUG_SPACE',shape=switch_lugs)],
                                    [p for p in hardware if p not in switch_parts])
    fixed = [p for p in hardware if p['group'] not in ('A','B','clip','lid')
             and p['name']!='USB_C_DEVKIT_MALE_PLUG_TBD']
    planar_stops = {}
    shell = print_parts[0]['shape']
    for group in ('A','B'):
        pcb = next(p['shape'] for p in parts if p['name']=='PCB_'+group)
        planar_stops[group] = {}
        for direction, delta in {'left':(-.6,0,0),'right':(.6,0,0),
                                 'front':(0,-.6,0),'rear':(0,.6,0)}.items():
            engagement = _overlap(shell,pcb.translate(delta))
            assert engagement > .1, (group,direction)
            planar_stops[group][direction] = round(engagement,3)
    rotation = {}
    open_clips = []
    rotation_obstacles = [part for part in hardware if part['group'] != 'clip']
    for part, (group, shape, pivot, angle) in zip(print_parts[2:], clips, strict=True):
        axis_end = (pivot[0],pivot[1],pivot[2]+1)
        states = [dict(part,shape=shape.rotate(pivot,axis_end,angle*step/18)) for step in range(1,19)]
        rotation[part['name']] = contacts(states,rotation_obstacles)
        open_clips.append(states[-1])
        pcb = next(p for p in parts if p['name']=='PCB_'+group)
        assert _overlap(shape,pcb['shape'].translate((0,0,.7)))>.1, part['name']
    fixed.extend(open_clips)
    stages = {}
    for group in ('LCD','A','B','light'):
        moving = [p for p in parts if p['group']==group and (group!='LCD' or p['name'].startswith('LCD_'))]
        travel = HEIGHT+1-min(p['shape'].val().BoundingBox().zmin for p in moving)
        sweep = [dict(p,shape=swept) for p in moving
                 for swept in base.translation_prisms(p['shape'],(0,0,travel))]
        obstacles = [p for p in fixed if p not in moving]
        if group == 'LCD':
            names = {p['name']:p['shape'].val().BoundingBox() for p in moving}
            pcb = names['LCD_PCB_98x60_TBD']
            bezel = names['LCD_front_bezel_TBD']
            flush = box(pcb.xmin,bezel.ymin,bezel.zmin,pcb.xlen,bezel.ylen,bezel.zlen)
            sweep.extend(dict(name='LCD flush-width bezel proxy',shape=swept)
                         for swept in base.translation_prisms(flush,(0,0,travel)))
        stages[group] = contacts(sweep,obstacles)
        if group != 'LCD':
            fixed.extend(moving)

    board = next(b for b in LAYOUT['boards'] if b['name']=='pcb_b_temperature')
    bx,by,face = LAYOUT['assembly']['B_board_origin_x_y_d_mm']
    service, tools = {}, []
    for row in board['components']:
        ref = row['reference']
        if ref not in ('J2','J3'):
            continue
        ox,oy = row['origin_mm']
        angle = math.radians(row['rotation_deg'])
        obstacles = [p for p in hardware if p['group']!='lid' and p['name']!='B_'+ref+'_ENVELOPE']
        for pin in range(2):
            pitch = pin*5.08
            x = bx+ox+pitch*math.cos(angle)
            z = base.H-by-oy+pitch*math.sin(angle)
            y = face+row['height_mm']+.02
            shaft = cyl(x,y,z,3,75)
            handle = cyl(x,y+74.9,z,13,70)
            name = f'{ref}.{pin+1}'
            tool = dict(name=name,shape=flat(shaft.union(handle),'B'),color=(.92,.47,.12))
            service[name] = contacts([tool],obstacles)
            if pin == 0:
                tools.append(tool)
    plugs = {}
    jst = P['JST_service']
    for group, board_spec in zip(('A','B'), LAYOUT['boards'],strict=True):
        ax,ay,face = LAYOUT['assembly'][group + '_board_origin_x_y_d_mm']
        for row in board_spec['components']:
            ref = row['reference']
            if ref not in ('J1','J6','J7'):
                continue
            circuits = {'J1':2,'J6':3,'J7':6}[ref]
            x,y,w,h = row['bounds_mm']
            margin = jst['envelope_margin_each_side_mm']
            plug_width = (circuits-1)*jst['pitch_mm']+jst['width_end_allowance_mm']+2*margin
            plug_depth = jst['depth_mm']+2*margin
            # The footprint rotation determines which footprint axis is along the pin row.
            if abs(math.sin(math.radians(row['rotation_deg']))) > .5:
                plug_width, plug_depth = plug_depth, plug_width
            corridor = box(ax+x+w/2-plug_width/2,face+row['height_mm']+.02,
                           base.H-ay-y-h/2-plug_depth/2,
                           plug_width,35,plug_depth)
            name = group+'_'+ref
            obstacles = [p for p in hardware if p['group']!='lid' and p['name']!=name+'_ENVELOPE']
            plugs[name] = contacts([dict(name=name,shape=flat(corridor,group))],obstacles)
    # Test the axial placement of the existing 16 x 16 mm planning envelope,
    # including release from the front wall before tilting or lifting the body.
    encoder = next(p for p in parts if p['name']=='Encoder_body_TBD')
    bounds = encoder['shape'].val().BoundingBox()
    encoder_travel = box(bounds.xmin,bounds.ymin,bounds.zmin,bounds.xlen,bounds.ylen+18,bounds.zlen)
    encoder_fixed = [p for p in hardware if p['group']!='lid' and not p['name'].startswith('Encoder_')]
    encoder_fit = contacts([dict(name='Encoder_manual_insertion_proxy',shape=encoder_travel)],encoder_fixed)
    enc_x, enc_y = LAYOUT['assembly']['encoder_center_x_y_mm']
    bushing = cyl(enc_x,-.05,base.H-enc_y-LCD_DROP,3.5,WALL+.1)
    assert _overlap(bushing,print_parts[0]['shape'])<1e-5, 'M7 bushing must pass through facade'
    lid_latch_obstacles = [p for p in hardware if p['group']!='lid']
    lid_snap = {}
    for index, (engaged, released) in enumerate(lid_latches,1):
        name = f'lid_latch_{index}'
        sweep = [dict(name=name,shape=shape) for solid in released
                 for shape in base.translation_prisms(solid,(0,0,15))]
        overlap = _overlap(engaged.translate((0,0,.7)),shell)
        assert overlap > .1, f'{name} must hold against the window rim'
        lid_snap[name] = dict(released_vertical_sweep_collisions_mm3=contacts(sweep,lid_latch_obstacles),
                              engaged_window_overlap_at_0_7_mm_lift_mm3=round(overlap,3))
    report = dict(case_mm=dict(width=WIDTH,depth=DEPTH,height=HEIGHT),
                  nominal_interboard_gap_mm=12, fit_collisions_mm3=fit,
                  lid_latch_checks=lid_snap,
                  vertical_insertion_collisions_mm3=stages, screwdriver_collisions_mm3=service,
                  JST_axial_corridor_collisions_mm3=plugs, clip_rotation_collisions_mm3=rotation,
                  corner_stop_overlap_at_0_6_mm_mm3=planar_stops,
                  BH1750_integral_membrane_mm=P['light_sensor']['membrane_mm'],
                  encoder_axial_insertion_collisions_mm3=encoder_fit,
                  switch_lug_clearance_collisions_mm3=switch_lug_clearance,
                  switch_panel_web_mm=SWITCH_PANEL_WEB, switch_cutout_width_height_mm=(SWITCH_CUTOUT_WIDTH,SWITCH_CUTOUT_HEIGHT),
                  rear_panel_center_x_z_mm=dict(USB_C=(USB_X,USB_Z), NTC=REAR_PORTS[2],
                                               SW1=(SWITCH_X,SWITCH_Z), POWER_24V=REAR_PORTS[0],
                                               HEATER=REAR_PORTS[1]))
    return report, tools


def export(print_parts, parts, tools, clips):
    folder = OUT/'parts_v17'
    folder.mkdir(exist_ok=True)
    for part in print_parts[:2]+[print_parts[2]]:
        name = '03_Clip_pivotant_x4' if part['group']=='clip' else part['name']
        shape = part['shape']
        assert len(shape.val().Solids())==1 and shape.val().isValid(), name
        if part['group']=='clip':
            bounds = shape.val().BoundingBox()
            shape = shape.translate((-bounds.xmin,-bounds.ymin,-bounds.zmin))
        for extension in ('step','stl'):
            cq.exporters.export(shape,str(folder/f'{name}.{extension}'),tolerance=.1)

    # Print the same wall cross-section upright before committing to a full shell.
    coupon = box(0,9,0,28,WALL,28).union(box(0,0,0,28,12,3))
    coupon = cut_switch_opening(coupon,14,12,14)
    cq.exporters.export(coupon,str(folder/'90_Gabarit_essai_KCD1_101.stl'),tolerance=.1)

    for suffix, items in [('flat_layout',print_parts+parts),('printed_parts',print_parts)]:
        assembly = cq.Assembly(name='Enclosure_v17_'+suffix)
        for part in items:
            assembly.add(part['shape'],name=part['name'],color=cq.Color(*part['color']))
        path = OUT/f'enclosure_v17_{suffix}.step'
        assembly.export(str(path))
        assert cq.importers.importStep(str(path)).val().isValid(), path
    open_parts = [p for p in print_parts+parts if p['group']!='lid']
    preview('preview_v17_open.png',open_parts,(235,300,330),(81,77,30))
    preview('preview_v17_closed.png',print_parts+parts,(245,-220,165),(81,77,33))
    preview('preview_v17_lid_clips.png',[print_parts[1]],(235,-190,10),(80,75,64))
    preview('preview_v17_rear.png',print_parts+parts,(179,400,137),(82,135,35))
    sensor_crop = box(110.5,0,0,31,14,69)
    local_shell = dict(print_parts[0],shape=print_parts[0]['shape'].intersect(sensor_crop))
    preview('preview_v17_BH1750.png',[local_shell]+[p for p in parts if p['group']=='light'],
            (164,65,91),(126,5,35))
    preview('preview_v17_screwdriver.png',open_parts+tools,(270,290,320),(81,90,75))
    clip_parts = []
    for part, (_, shape, pivot, angle) in zip(print_parts[2:], clips, strict=True):
        if part['name'].startswith('Clip_B'):
            shape = shape.rotate(pivot,(pivot[0],pivot[1],pivot[2]+1),angle)
        clip_parts.append(dict(part,shape=shape))
    preview('preview_v17_clip_positions.png',
            [p for p in open_parts if p['group']!='clip']+clip_parts,
            (180,205,370),(80,76,15))


if __name__=='__main__':
    printed, components, clips, lid_latches = build()
    results, tools = validate(printed, components, clips, lid_latches)
    (OUT/'validation_v17.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
    assert not results['fit_collisions_mm3'], results
    assert not any(results['vertical_insertion_collisions_mm3'].values()), results
    assert not any(results['screwdriver_collisions_mm3'].values()), results
    assert not any(results['JST_axial_corridor_collisions_mm3'].values()), results
    assert not any(results['clip_rotation_collisions_mm3'].values()), results
    assert not results['encoder_axial_insertion_collisions_mm3'], results
    assert not results['switch_lug_clearance_collisions_mm3'], results
    assert not any(check['released_vertical_sweep_collisions_mm3']
                   for check in results['lid_latch_checks'].values()), results
    export(printed,components,tools,clips)
