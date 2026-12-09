import numpy as np, sys
from scipy.optimize import curve_fit
a=np.load(sys.argv[1]); v=a[:,0].astype(float); x=a[:,1].astype(float); y=a[:,2].astype(float)
def g(XY, P0, x0, y0, wa, wb, th, bg):
    X,Y=XY; dx=X-x0; dy=Y-y0; c,s=np.cos(th),np.sin(th)
    u= c*dx+s*dy; w=-s*dx+c*dy
    return bg + P0*np.exp(-2*u**2/wa**2 - 2*w**2/wb**2)
i=v.argmax(); p0=[v.max()-25, x[i], y[i], 40, 25, 0.0, 25]
p,cov=curve_fit(g,(x,y),v,p0=p0,maxfev=20000); e=np.sqrt(np.diag(cov))
res=v-g((x,y),*p)
P0,x0,y0,wa,wb,th,bg=p
print(f"P0={P0:.0f}±{e[0]:.0f}  centre=({x0:.1f}±{e[1]:.1f}, {y0:.1f}±{e[2]:.1f})  bg={bg:.0f}")
print(f"1/e^2 radii: {abs(wa):.1f}±{e[3]:.1f} and {abs(wb):.1f}±{e[4]:.1f} counts, major-axis angle {np.degrees(th)%180:.0f} deg")
# equivalent axis-aligned widths
c,s=np.cos(th),np.sin(th); Sinv=np.array([[c,s],[-s,c]]).T@np.diag([4/wa**2,4/wb**2])@np.array([[c,s],[-s,c]])
S=np.linalg.inv(Sinv)  # covariance-like: P ~ exp(-0.5 r^T Sinv r) with Sinv=4/w^2
print(f"along DAC x: w_x={2*np.sqrt(S[0,0]):.1f}  along DAC y: w_y={2*np.sqrt(S[1,1]):.1f}  (projected 1/e^2 radii)")
print(f"FWHM ~ {1.177*abs(wa):.0f} x {1.177*abs(wb):.0f}; residual rms {res.std():.0f} counts ({100*res.std()/P0:.1f}% of peak), max |res| {abs(res).max():.0f}")
np.save(sys.argv[1].replace('.npy','_fit.npy'), p)
