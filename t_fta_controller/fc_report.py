import numpy as np, sys; a=np.load(sys.argv[1]); xs=np.unique(a[:,1]); ys=np.unique(a[:,2])
M=np.full((len(ys),len(xs)),np.nan)
for v,x,y in a: M[np.searchsorted(ys,y),np.searchsorted(xs,x)]=v
X,Y=np.meshgrid(xs,ys); bg=np.median(M); P=M-bg
iy,ix=np.unravel_index(np.nanargmax(M),M.shape)
w=np.where(P>0.1*np.nanmax(P),P,0)
print('peak',int(M[iy,ix]),'at',xs[ix],ys[iy],'| bg',bg,'| n sat',int((M>=4095).sum()),'| weighted centre x=%.0f y=%.0f'%((w*X).sum()/w.sum(),(w*Y).sum()/w.sum()))
j=(np.abs(ys-ys[iy])<=40); k=(np.abs(xs-xs[ix])<=60)
print('y\\x   '+' '.join(f'{v:5d}' for v in xs[k]))
for yy,r in zip(ys[j][::-1],M[j][:,k][::-1]): print(yy, ' '.join(f'{v:5.0f}' for v in r))
