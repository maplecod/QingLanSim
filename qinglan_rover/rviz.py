"""生成与当前启用设备一致的 RViz 订阅布局。"""
import json

def rviz(cfg):
    ds=[{'Class':'rviz_default_plugins/Grid','Name':'Grid','Enabled':True,'Cell Size':1.0,'Plane Cell Count':24},
        {'Class':'rviz_default_plugins/TF','Name':'TF','Enabled':True,'Show Names':True,'Marker Scale':.28}]
    def add(topic,title,cls,enabled=True,size=.04,color='22; 190; 227'):
        obj={'Class':'rviz_default_plugins/'+cls,'Name':title,'Enabled':enabled,
             'Topic':{'Value':topic,'Reliability Policy':'Best Effort','Durability Policy':'Volatile',
                      'History Policy':'Keep Last','Depth':4}}
        if cls in ('LaserScan','PointCloud2'):
            obj.update({'Style':'Spheres','Size (m)':size,'Color Transformer':'FlatColor','Color':color,
                        'Position Transformer':'XYZ','Decay Time':0.0})
        ds.append(obj)
    for s in cfg['sensors']:
        k,n,t=s['kind'],s['name'],s['topic']
        if k=='lidar':
            if s['vertical_samples']==1:add(t+'/scan',n,'LaserScan')
            add(t+'/points',n+' cloud','PointCloud2',s['vertical_samples']>1)
        elif k=='mmwave':
            add(t+'/detections',n,'PointCloud2',True,.095,'255; 162; 52')
        else:
            add(t+'/points',n+' XYZ','PointCloud2',False,.012,'105; 226; 137')
            add(t+'/image',n+' RGB','Image',False)
            add(t+'/depth_image',n+' depth','Image',False)
    return json.dumps({'Panels':[{'Class':'rviz_common/Displays','Name':'Displays'}],
        'Visualization Manager':{'Class':'','Enabled':True,'Global Options':{
        'Background Color':'34; 44; 53','Fixed Frame':'base_link','Frame Rate':30},'Displays':ds,
        'Views':{'Current':{'Class':'rviz_default_plugins/Orbit','Distance':9.0,'Pitch':.88,'Yaw':2.5,
                            'Target Frame':'base_link'}}}},ensure_ascii=False,indent=2)+'\n'
