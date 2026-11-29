import numpy as np
from scipy.spatial.transform import Rotation as R
a=[0,0,0,0.0825,-0.0825,0,0.088]; d=[0.333,0,0.316,0,0.384,0,0]; al=[0,-np.pi/2,np.pi/2,np.pi/2,-np.pi/2,np.pi/2,np.pi/2]
LO=np.array([-2.9007,-1.8361,-2.9007,-3.0770,-2.8763,0.4398,-3.0508]); HI=np.array([2.9007,1.8361,2.9007,-0.1169,2.8763,4.6216,3.0508])
def T(a,al,d,t):
    ca,sa,ct,st=np.cos(al),np.sin(al),np.cos(t),np.sin(t)
    return np.array([[ct,-st,0,a],[st*ca,ct*ca,-sa,-d*sa],[st*sa,ct*sa,ca,d*ca],[0,0,0,1]])
def chain(q):
    M=np.eye(4);out=[]
    for i in range(7): M=M@T(a[i],al[i],d[i],q[i]); out.append(M.copy())
    F=np.eye(4);F[2,3]=0.107
    return out,M@F
def make_tool(conv):
    Rm=R.from_euler(conv,[-90,0,45] if conv.islower() else [-90,0,45],degrees=True).as_matrix()
    X=np.eye(4);X[:3,:3]=Rm;X[:3,3]=[0.1078,-0.2457,0.064]
    Z=np.eye(4);Z[2,3]=-0.265
    return X@Z
