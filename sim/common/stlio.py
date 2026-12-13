import numpy as np
def load_stl(p):
    d=open(p,'rb').read()
    if d[:5]==b'solid' and b'facet' in d[:400]:
        import re
        v=np.array(re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)',d),dtype=float)
        return v.reshape(-1,3,3)
    n=np.frombuffer(d[80:84],'<u4')[0]
    rec=np.frombuffer(d[84:84+n*50],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))
    return rec['v'].astype(np.float64)
def area(t): return 0.5*np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1)
