import numpy as np
def fit(A,B,goals,limit=.25):
    A,B=np.asarray(A,float),np.asarray(B,float)
    if A.shape!=B.shape or len(A)<3 or np.linalg.matrix_rank(A-A.mean(0))<2:raise ValueError('Need at least three non-collinear pairs')
    U,_,V=np.linalg.svd((A-A.mean(0)).T@(B-B.mean(0)))
    R=U@np.diag([1,np.linalg.det(U@V)])@V
    t=B.mean(0)-A.mean(0)@R
    if np.max(np.linalg.norm(A@R+t-B,axis=1))>limit:raise ValueError('Landmark residual above tolerance')
    return np.asarray(goals)@R+t
if __name__=='__main__':
    import sys
    pairs,goals=[np.loadtxt(f,delimiter=',',ndmin=2) for f in sys.argv[1:]]
    np.savetxt(sys.stdout,fit(pairs[:,:2],pairs[:,2:],goals),delimiter=',',fmt='%.4f')
