import bpy

obj = bpy.data.objects['Camera']
cam = obj.data

camera_shift = -0.02188 # -0.021
translation = 30 # 35
focal_length = 50 # 25
height = 30 # 0
offset_object = False
keyframe_options = { 'INSERTKEY_NEEDED' }#'INSERTKEY_CYCLE_AWARE' }
cyclic_group = "cyclic_group"

anim_len = 40
frame_count = anim_len / 4
frame_start = 1

offset = obj.location if offset_object else [0,0,height]
frame = frame_start

cam.lens = focal_length

def ins(x, y):
    global frame
    
    if (x):
        cam.shift_x = x * translation * camera_shift
        cam.keyframe_insert(data_path='shift_x', frame=frame, options=keyframe_options, group=cyclic_group)
    if (y):
        cam.shift_y = y * translation * camera_shift
        cam.keyframe_insert(data_path='shift_y', frame=frame, options=keyframe_options, group=cyclic_group)
    
    loc = obj.location
    
    if (x):
        obj.location[0] = x * translation + offset[0]
        obj.keyframe_insert(data_path='location', frame=frame, options=keyframe_options, group=cyclic_group, index=0)
    if (y):
        obj.location[1] = y * translation + offset[1]
        obj.keyframe_insert(data_path='location', frame=frame, options=keyframe_options, group=cyclic_group, index=1)

    obj.keyframe_insert(data_path='location', frame=frame, options=keyframe_options, group=cyclic_group, index=2)
    
    frame += frame_count
    
ins(1, 0)
ins(0, 1)
ins(-1, 0)
ins(0, -1)
ins(1, 0)
ins(0, 1)

anim_obj = obj.animation_data
act_obj = anim_obj.action
anim_cam = cam.animation_data
act_cam = anim_cam.action

act_cam.use_frame_range = act_obj.use_frame_range = True
act_cam.frame_start = act_obj.frame_start = frame_start
act_cam.frame_end = act_obj.frame_end = frame_start + anim_len
act_cam.use_cyclic = act_obj.use_cyclic = True

def enable_cycles_modifiers(action):
    for fcurve in action.fcurves:
        modifiers = fcurve.modifiers

        if not len(modifiers):
            modifier = modifiers.new('CYCLES')
            continue
        
        if modifiers[0].type == 'CYCLES':
            continue
        
        print(f'Cannot add Cycles modifier to {action.name} F-curve {fcurve.data_path}[{fcurve.array_index}]')

enable_cycles_modifiers(act_obj)
enable_cycles_modifiers(act_cam)

#anim_cam.action_extrapolation = 'MAKE_CYCLIC'
#anim_obj.action_extrapolation ='MAKE_CYCLIC'
#for window in bpy.context.window_manager.windows:
#    screen = window.screen
#    for area in screen.areas:
#        if area.type == 'DOPESHEET_EDITOR':
#            with bpy.context.temp_override(window=window, area=area):
#                bpy.ops.action.extrapolation_type(type='MAKE_CYCLIC')
