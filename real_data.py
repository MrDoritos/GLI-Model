import bpy
import math
import os
import mathutils
from mathutils import Matrix, Vector

FILE="/media/ian/Storage/Projects/cpp-projects/VCDS-log/logs/combined.txt range 0 to 64140(1).csv"
#FILE="/media/ian/Storage/Projects/cpp-projects/VCDS-log/logs/sensors202506212.txt range 0 to 63454.csv"

car = None #bpy.data.objects['car']
plumbob = bpy.data.objects['plumbob']

rpmneedle = None
rpmneedlelocal = None
mphneedle = None
gyros_s = [f'Gyroscope {x} Empty' for x in range(1,4)]
accels_s = [f'Accelerometer {x}' for x in range(1,4)]
gyros = []
accels=[]
debug=False

if 'RPM Needle Empty' in bpy.data.objects:
    rpmneedle = bpy.data.objects['RPM Needle Empty']
    rpmneedlelocal = rpmneedle.matrix_local.to_3x3()

if 'MPH Needle Empty' in bpy.data.objects:
    mphneedle = bpy.data.objects['MPH Needle Empty']

if 'Car Orientation' in bpy.data.objects:
    car = bpy.data.objects['Car Orientation']

for gyro in gyros_s:
    if gyro in bpy.data.objects:
        gyros.append(bpy.data.objects[gyro])

for accel in accels_s:
    if accel in bpy.data.objects:
        accels.append(bpy.data.objects[accel])


scene = bpy.context.scene
#keyframe_options = { 'INSERTKEY_NEEDED' }
keyframe_options = set()

scene_fps = bpy.context.scene.render.fps
frame_start = scene.frame_start
frame_end = scene.frame_end

class Log:
    def __init__(self,stream):
        self.parse_log(stream)
        self.parse_log_info()

    def parse_log_info(self):
        self.seconds=seconds=self.samples[self.header[0]]
        self.sample_count=len(seconds)
        self.set_range(seconds[0], seconds[-1])
        #self.seconds_min=seconds[0]
        #self.seconds_max=seconds[-1]
        #self.seconds_range=self.seconds_max-self.seconds_min

    def index_seconds_r(self, time, start=0, end=-1, depth=0):
        if depth > 30:
            raise Exception("Too much recursion")
            
        _range=end-start
        mid=start+(_range//2)
        row=self.seconds[mid]
        
        if _range < 2:
            return start
        elif row < time:
            return self.index_seconds_r(time, mid, end, depth+1)
        else:
            return self.index_seconds_r(time, start, mid, depth+1)
        
    def index_seconds(self, time):
        count = self.sample_count
        index = self.index_seconds_r(time, end=count)
        s_min,s_max=index-1,index+2
        if index < 1: s_min,s_max=0,3
        elif index + 2 > self.sample_count: s_min,s_max=count-3,count
        
        min_time,min_index=time-self.seconds[s_min],s_min
        for i in range(s_min,s_max):
            t = time - self.seconds[i]
            if t < min_time and t >= 0:
                min_time,min_index=t,i
                
        return min_index

    def interp_samples_index(self, samples, start_index, end_index):
        _range=end_index-start_index
        if _range < 1:
            return samples[start_index]
        sum=0
        for i in range(start_index, end_index):
            sum += samples[i]
        return sum/_range

    def interp_field_index(self, field, start_index, end_index):
        return self.interp_samples_index(self.samples[field], start_index, end_index)
        
    def interp_field_time(self, field, start_time, end_time):
        start_index=self.index_seconds(start_time)
        end_index=self.index_seconds(end_time)
        return self.interp_field_index(field,start_index,end_index)
        

    def parse_log(self, stream):
        lines = stream.readlines()

        header = [x.strip() for x in lines[0].split(',')]
        lines = lines[1:]
        samples = {}
        for head in header:
            samples[head] = []

        for line in lines:
            for i,field in enumerate(line.split(',')):
                samples[header[i]].append(float(field))
            #rows.append(list(map(float,line.split(','))))

        self.header = header
        self.samples = samples
    
    def set_range(self, seconds_min, seconds_max):
        self.seconds_min = seconds_min
        self.seconds_max = seconds_max
        self.seconds_range = seconds_max - seconds_min    
    
    def str_info(self):
        return [
            f"seconds_min: {self.seconds_min}",
            f"seconds_max: {self.seconds_max}",
            f"seconds_range: {self.seconds_range}",
            f"sample_count: {self.sample_count}",
        ]
        
    def str_header(self):
        return [f"{i:>2} : {header}" for i,header in enumerate(self.header)]

"""
function measure(lat1, lon1, lat2, lon2){  // generally used geo measurement function
    var R = 6378.137; // Radius of earth in KM
    var dLat = lat2 * Math.PI / 180 - lat1 * Math.PI / 180;
    var dLon = lon2 * Math.PI / 180 - lon1 * Math.PI / 180;
    var a = Math.sin(dLat/2) * Math.sin(dLat/2) +
    Math.cos(lat1 * Math.PI / 180) * Math.cos(lat2 * Math.PI / 180) *
    Math.sin(dLon/2) * Math.sin(dLon/2);
    var c = 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1-a));
    var d = R * c;
    return d * 1000; // meters

    Equatorial radius: a = (6378.1370 km)
    Polar radius: b = (6356.7523 km)
}
"""

eqr=6378.1370
por=6356.7523
#gps_origin_lla=[34.49438533745706, -117.22839334979653, 858]
#gps_origin_lla=[34.49428710155189, -117.22832704894245, 865]
gps_origin_lla=[34.4942977046594, -117.22833425737917, 866.0]
gps_sf=1/0.000010756
gps_origin=[0,0,0]

def llaN(rlat):
    asq=eqr ** 2
    bsq=por ** 2
    denom=math.sqrt((asq * (math.cos(rlat) ** 2)) + (bsq * (math.sin(rlat) ** 2)))
    return asq/denom

def llatoECEF(lat, long, alt):
    #lat -= gps_origin[0]
    #long -= gps_origin[1]
    #alt -= gps_origin[2]
    
    radius = 6378.137
    rLat = lat * math.pi / 180
    rLon = long * math.pi / 180
    #kAlt = alt * 0.001 + eqr
    kAlt=0#eqr
    #kAlt=alt*0.001
    rLatN = llaN(rLat)
    bis=rLatN + kAlt
    X=bis * math.cos(rLat) * math.cos(rLon)
    Y=bis * math.cos(rLat) * math.sin(rLon)
    Z=(((por ** 2)/(eqr ** 2)) * rLatN + kAlt) * math.sin(rLat)
    m = 1000#0.001
    return [
        X * m - gps_origin[0],
        Y * m - gps_origin[1],
        Z * m - gps_origin[2],
    ]

mx=.980
my=1.28

fields = [
    "Accelerometer - X",
    "Accelerometer - Y",
    "Accelerometer - Z",
    "Gyroscope - X",
    "Gyroscope - Y",
    "Gyroscope - Z",
    "Linear Acceleration - X",
    "Linear Acceleration - Y",
    "Linear Acceleration - Z",
    "Gyroscope Uncalibrated - X",
    "Gyroscope Uncalibrated - Y",
    "Gyroscope Uncalibrated - Z",
    "Engine Speed - (G28)",
    "GPS - speed",
]

accfields=[fields[2],fields[1],fields[0]]
gyrofields=[fields[4],fields[5],fields[3]]
#accfields=[fields[8],fields[7],fields[6]]
#gyrofields=[fields[10],fields[11],fields[9]]

def llatoxyz(lat, long, alt):
    return [
        lat * my  * gps_sf - gps_origin[0],
        -long * mx * gps_sf - gps_origin[1],
        alt - gps_origin[2],
    ]

gps_origin = llatoxyz(*gps_origin_lla)

def gpspos(log, index_start, index_end):
    gpsfields = [
        "GPS - latitude",
        "GPS - longitude",
        "GPS - altitude",
    ]
    
    pos = [0,0,0]
    for i in range(3):
        pos[i] = log.interp_field_index(gpsfields[i], index_start, index_end)
        
    pos = llatoxyz(*pos)
    return pos
    

def gpsgen(log, frame, index_start, index_end):
    pos = gpspos(log, index_start, index_end)
        
    #if debug:
    #    print(f"[{frame}] gps_coords: {pos}")
        
    #pos = llatoxyz(*pos)
    #pos[0],pos[1]=pos[1],pos[0]
    
    if debug:
        print(f"[{frame}] gps_pos: {pos}")
    pos[2] = 0
    
    plumbob.location = pos
    plumbob.keyframe_insert(data_path='location', frame=frame, options=keyframe_options)

def rpmgen(log, frame, index_start, index_end):
    rpmfield = "Engine Speed - (G28)"
    
    rpm = log.interp_field_index(rpmfield, index_start, index_end)
    
    if debug:
        print(f"[{frame}] rpm: {rpm}")
    rpm_8k=((257.8/180)*math.pi)/8000
    rot = rpm * rpm_8k
    
    #R=rpmneedlelocal
    #R=Matrix.Rotation(rot,3,'Z')
    R=Matrix.Rotation(0,3,'X')
    R.rotate(mathutils.Euler([0,0,-rot], "XYZ"))
    rpmneedle.rotation_euler=R.to_euler()
    rpmneedle.keyframe_insert(data_path='rotation_euler', frame=frame, options=keyframe_options)
    
def mphgen(log, frame, sec_start, sec_end):
    mphfield = "GPS - speed"
    gps_lag=0.3
    sec_start+=gps_lag
    sec_end+=gps_lag
    
    mph = log.interp_field_time(mphfield, sec_start, sec_end)
    mph *= 2.23694
    
    if debug:
        print(f"[{frame}] mph: {mph}")
    mph_180=((260/180) * math.pi) / 180
    rot = mph * mph_180
    
    R=Matrix.Rotation(0,3,'X')
    R.rotate(mathutils.Euler([0,0,-rot], "XYZ"))
    mphneedle.rotation_euler=R.to_euler()
    mphneedle.keyframe_insert(data_path="rotation_euler", frame=frame, options=keyframe_options)

gyrorots=[0,0,0]

def gyrogen(log, frame, index_start, index_end, sec_diff):
    gyrofields=[fields[4],fields[5],fields[3]]
    
    for i in range(3):
        gyro=gyros[i]
        
        #for j in range(3):
        rotation = log.interp_field_index(gyrofields[i], index_start, index_end)
        gyrorots[i] += rotation * sec_diff
        
        rot=[0,0,0]
        rot[i] = gyrorots[i]
        
        gyro.rotation_euler = mathutils.Euler(rot, "XYZ")
        gyro.keyframe_insert(data_path="rotation_euler", frame=frame, options=keyframe_options)
        
def accelgen(log, frame, index_start, index_end):
    for i in range(3):
        accel=accels[i]
        dta=log.interp_field_index(accfields[i], index_start, index_end)
        accel.location = [0,0,0]
        dta-=[0,0,9.8][i]
        accel.location[[0,1,1][i]] = dta * 0.008 * [1,-1,-1][i]
        accel.keyframe_insert(data_path="location", frame=frame, options=keyframe_options)

carpos=[0,0,0]
carloc=[0,0,0]
carrot=[0,0,0]
carvel=[0,0,0]
carrads=[0,0,0]
caracc=[0,0,0]
#cardrift=[0.0,0.0,9.8]
cardrift=[0,0,0]
#R=mathutils.RotationMatrix(0,3,'X')
loc_scale=1 #0.01

def gpsdirvec(log, index_start, index_end):
    start=gpspos(log, index_start, index_start+1)
    end=gpspos(log, index_end-1, index_end)
    
    diff=Vector(end)-Vector(start)
    return diff

def getaccel(log, index_start, index_end):
    ret=[0,0,0]
    for i in range(3):
        ret[i] = log.interp_field_index(accfields[i], index_start, index_end)
    ret[2] -= 9.8
    return Vector(ret) * Vector([1,-1,-1])

def cargen(log, frame, index_start, index_end, sec_diff):
    upvec=[0,0,1]
    frontvec=[-1,0,0]
    mag=gpsdirvec(log, index_start, index_end)
    dir=mag.normalized()
    R=car.matrix_world.to_3x3()
    rightvec=dir.cross(Vector(upvec))
    
    #if debug:
    print(f"[{frame}] mag: {mag} {mag.length}, dir: {dir} {dir.length}")
    
    if mag.length > .2:
        dir*=Vector([-1,-1,1])
        angle=math.atan2(dir.y,dir.x)
        anglem=angle
        #angle=dir.angle(frontvec)
        #anglem=(math.pi)-angle
        #anglem=angle-(math.pi)
        #if angle < 
        #anglem=angle
        #if angle > math.pi/2:
        #    anglem=(math.pi/2)-angle
        #else:
        #    anglem=(math.pi/2)+angle
        if debug:
            print(f"angle: {angle}, anglem: {anglem}")
        e=mathutils.Euler([0,0,anglem], "XYZ")
        R=e.to_matrix()
    
    T=None
    gpos = Vector(gpspos(log, index_start, index_end))
    gpos[2] = 0
    T=R.to_4x4() @ Matrix.Translation(getaccel(log,index_start,index_end)*sec_diff)
    #T=Matrix.Translation(gpos)
    T+=Matrix.Translation(gpos)
    
    for j in range(3):
        continue
        acceleration = log.interp_field_index(accfields[j], index_start, index_end)
        acceleration = (acceleration - cardrift[j]) * sec_diff
        carvel[j] += acceleration
        carpos[j] += carvel[j] * sec_diff
        carloc[j] = carpos[j] * loc_scale
        
        rotation = log.interp_field_index(gyrofields[j], index_start, index_end)
        carrot[j] += rotation * sec_diff
    
        carloc[2]=0
        vP = mathutils.Vector(loc)
        t=Matrix.Translation(vP)
        R=Matrix.Rotation(0,3,'X')
        #R.rotate(mathutils.Euler(rot))
        #T.rotate(R)
        T=R.to_4x4() @ t
            
        #print(f"rot: {rot}", f"vP: {vP}", f"t:{t}", f"R:{R}", f"T:{T}", sep='\n')
            
    car.location=T.to_translation()
    car.rotation_euler=R.to_euler()
    car.keyframe_insert(data_path='location', frame=frame, options=keyframe_options)
    car.keyframe_insert(data_path='rotation_euler', frame=frame, options=keyframe_options)


def keygen(log):
    frame_start=0
    frame_count=int(log.seconds_range*scene_fps)
    frame_end=scene.frame_end=frame_count-1
    log_sec_start=log.seconds_min
    seconds_step=1.0/scene_fps
    
    print(f"frame_start: {frame_start}", 
          f"frame_end: {frame_end}",
          f"frame_count: {frame_count}",
          f"seconds_step: {seconds_step}", sep='\n')
    
    do_rpmgen = rpmneedle and rpmneedlelocal and fields[12] in log.header
    do_mphgen = mphneedle is not None and fields[13] in log.header
    do_gyrogen = len(gyros) > 2
    do_accelgen = len(accels) > 2
    do_cargen = car is not None
    
    print(log.header)
    print(f"drift: {cardrift}", sep='\n')
    
    for i in range(frame_start, frame_end):
        sec_start=i * seconds_step + log_sec_start
        sec_end=(i + 1) * seconds_step + log_sec_start
        sec_diff=sec_end-sec_start
        index_start=log.index_seconds(sec_start)
        index_end=log.index_seconds(sec_end)
        
        gpsgen(log, i, index_start, index_end)
        
        if do_rpmgen:
            rpmgen(log, i, index_start, index_end)
            
        if do_mphgen:
            mphgen(log, i, sec_start, sec_end)
            
        if do_gyrogen:
            gyrogen(log, i, index_start, index_end, sec_diff)
            
        if do_accelgen:
            accelgen(log, i, index_start, index_end)
        
        if do_cargen:
            cargen(log, i, index_start, index_end, sec_diff)
        
    print(f"final_pos: {carpos}",
          f"final_vel: {carvel}",
          f"final_rot: {carrot}", sep='\n')
          
    print("Done")


log=None

with open(FILE) as stream:
    log=Log(stream)
    
#log.set_range(145,200)
#log.set_range(292,307)
#log.set_range(72,522)
#log.set_range(340,405)
#log.set_range(310, 340)
#log.set_range(190, 440)
#log.set_range(105, 300)
log.set_range(120,150)
#log.set_range(90, 120)
print(*log.str_info(),sep='\n')
keygen(log)
print(*log.str_header(),sep='\n')
print(f"gps_start: {gps_origin_lla}\ngps_origin: {gps_origin}")
print(f"needle: {rpmneedle}\nrpm: {rpmneedlelocal}")
print(f"needle: {mphneedle}\nmph: {0}")