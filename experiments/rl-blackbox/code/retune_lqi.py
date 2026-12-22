"""Recompute project LQI from CAD parameters, and retune one known payload."""
import json
import numpy as np
from scipy.linalg import expm,solve_discrete_are
from car_env import ROOT,REPO

baseline=json.loads((REPO/"experiments/lqi-tune-20261206/baseline-design.json").read_text())
A=np.array(baseline["A"]);B=np.array(baseline["B"])
def gain(A,B):
    res=[]
    for LA,LB,q in ((A[:4,:4],B[:4,:1],[100,160,50,.25,25]),
                    (A[4:,4:],B[4:,1:],[80,2,1])):
        n=len(LA)
        z=np.zeros((n+1,n+1))
        z[:n,:n]=LA;z[:n,n:]=LB
        E=expm(z*.005)
        C=np.zeros((n+1,n+1));C[:n,:n]=E[:n,:n]
        C[n,n]=1;C[n,0]=-.005
        D=np.r_[E[:n,n],[0]][:,None]
        P=solve_discrete_are(C,D,np.diag(q),np.array([[.5]]))
        res.extend(np.linalg.solve(.5+D.T@P@D,D.T@P@C)[0])
    return np.array(res)
nom= gain(A,B)
firmware=np.array([-19.8166654,-20.6545678,-25.2785753,-2.18492532,6.00280605,
                   11.5096077,2.08049614,-1.26071747])
np.testing.assert_allclose(nom,firmware,atol=3e-7)
p=baseline["parameters"];M=.347;r=p["wheel_radius"];h=np.hypot(.040,.005)
J=.00041;mi=p["wheel_mass"];iw=p["wheel_inertia"]
D=np.array([[M+2*mi+2*iw/r**2,M*h],[M*h,J+M*h*h]])
A[[1,3],2]=np.linalg.solve(D,[0,M*p["gravity"]*h])
B[[1,3],0]=np.linalg.solve(D,[1/r,-1])*p["Kt"]
B[5,1]*=p["yaw_inertia"]/(p["yaw_inertia"]+.00011)
out=gain(A,B)
folder=ROOT/"runs";folder.mkdir(exist_ok=True)
np.savetxt(folder/"retuned_payload.csv",out[None],delimiter=",")
np.savetxt(folder/"retuned_payload_with_trim.csv",np.r_[out,-np.arctan2(.005,.040)][None],delimiter=",")
print("nominal max gain error",max(abs(nom-firmware)),"payload gains",out)
