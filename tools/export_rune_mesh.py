import json, struct, numpy as np, os

# 数据源：Rust 模拟器 at_vision_simulator 的能量机关模型
# 产物：ring_glow.obj（发光环带）、plate_dark.obj（靶面底板）
SRC='/home/twy/at_vision_simulator/src/assets/POWER.glb'
OUT=os.path.dirname(os.path.abspath(__file__))
with open(SRC,'rb') as f:
    f.read(12); clen,_=struct.unpack('<II',f.read(8)); gltf=json.loads(f.read(clen))
    blen,_=struct.unpack('<II',f.read(8)); bin_data=f.read(blen)
acc,bvs,meshes,nodes=gltf['accessors'],gltf['bufferViews'],gltf['meshes'],gltf['nodes']
CT={5120:('b',1),5121:('B',1),5122:('h',2),5123:('H',2),5125:('I',4),5126:('f',4)}
NC={'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4,'MAT4':16}
def read_acc(idx):
    a=acc[idx]; bv=bvs[a['bufferView']]
    off=bv.get('byteOffset',0)+a.get('byteOffset',0)
    fmt,sz=CT[a['componentType']]; n=NC[a['type']]; cnt=a['count']
    stride=bv.get('byteStride') or (sz*n)
    if stride==sz*n:
        dt=np.float32 if fmt=='f' else np.int64
        return np.frombuffer(bin_data,dtype=dt if fmt=='f' else np.dtype(fmt),count=cnt*n,offset=off).reshape(cnt,n).astype(np.float64)
    out=np.empty((cnt,n))
    for i in range(cnt): out[i]=struct.unpack_from('<'+fmt*n,bin_data,off+i*stride)
    return out

def collect(name, want_mat, drop_rotation=True):
    """导出指定节点的指定材质；减去节点 translation（让网格以靶心为原点），
    可选丢弃节点 rotation（让靶面正对 +Z）。"""
    n=next(x for x in nodes if x.get('name')==name)
    t=np.array(n.get('translation',[0,0,0]))
    vs=[];fs=[];base=0
    for p in meshes[n['mesh']]['primitives']:
        if p.get('material')!=want_mat: continue
        v=read_acc(p['attributes']['POSITION'])
        if not drop_rotation and n.get('rotation'):
            x,y,z,w=n['rotation']
            R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            v=v@R.T
        v = v  # 保持模型自身坐标系，不做 translation 补偿（环是绕靶心的）
        idx=read_acc(p['indices']).reshape(-1) if 'indices' in p else np.arange(len(v))
        vs.append(v); fs.append(idx.reshape(-1,3)+base); base+=len(v)
    return np.vstack(vs), np.vstack(fs)

def write_obj(path,v,f):
    with open(path,'w') as fh:
        fh.write('# from POWER.glb (single target)\n')
        for x in v: fh.write('v %.5f %.5f %.5f\n'%(x[0],x[1],x[2]))
        for t in f: fh.write('f %d %d %d\n'%(t[0]+1,t[1]+1,t[2]+1))
    return os.path.getsize(path)

# 环带：TARGET_1_ACTIVE 的材质 1（发光），丢弃 rotation 让它正对 +Z
v,f = collect('FACE_1_TARGET_1_ACTIVE', 1, drop_rotation=True)
c = v.mean(axis=0)
sz = write_obj(os.path.join(OUT,'ring_glow.obj'), v, f)
print('ring_glow.obj  verts=%d tris=%d  %.2f MB  中心=(%.3f,%.3f,%.3f)  半径 %.3f~%.3f' % (
    len(v),len(f),sz/1e6,c[0],c[1],c[2],
    np.linalg.norm(v[:,:2],axis=1).min(), np.linalg.norm(v[:,:2],axis=1).max()))

# 靶面底板：TARGET_1_DISABLED（材质 0）
v2,f2 = collect('FACE_1_TARGET_1_DISABLED', 0, drop_rotation=True)
c2=v2.mean(axis=0)
sz2=write_obj(os.path.join(OUT,'plate_dark.obj'), v2, f2)
print('plate_dark.obj verts=%d tris=%d  %.2f MB  中心=(%.3f,%.3f,%.3f) 半径 %.3f~%.3f' % (
    len(v2),len(f2),sz2/1e6,c2[0],c2[1],c2[2],
    np.linalg.norm(v2[:,:2],axis=1).min(), np.linalg.norm(v2[:,:2],axis=1).max()))
