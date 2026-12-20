"""Regenerate corrected plots from supplied recorded data (no Webots rerun).

Baseline constants are from page 15 of the original V1 technical report.
Does not modify CSV files or the original seven other enhanced plots.
Run from anywhere; paths resolve from this script's project location.
"""
from pathlib import Path
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parent.parent
U=ROOT/'results/enhanced'
G=ROOT/'results/graphs/enhanced'
G.mkdir(parents=True,exist_ok=True)
E=pd.read_csv(U/'enhanced_test_results.csv')
C=pd.read_csv(U/'convergence_data.csv')
P=E[E.status=='PASS'].sort_values(['test','trial']).copy()
assert len(P)==25 and len(C)==1104
plt.rcParams.update({'font.size':12,'axes.titleweight':'bold','axes.grid':True,'grid.alpha':.24,'axes.axisbelow':True})
fig,ax=plt.subplots(figsize=(11,6.4))
for t,g in C[C.trial==1].sort_values('elapsed_time_s').groupby('test'):
    assert (g.measured_error_m>0).all()
    ax.plot(g.elapsed_time_s,g.measured_error_m*1000,label=t,lw=2.2)
ax.axhline(1,color='red',ls='--',label='1 mm tolerance',lw=1.8)
ax.set(yscale='log',xlabel='Elapsed simulation time (s)',ylabel='Position error (mm)',title='Cartesian Error Convergence - Trial 1')
ax.set_ylim(bottom=1e-4)
ax.legend(loc='lower left',ncol=2,fontsize=10)
fig.tight_layout(); fig.savefig(G/'01_error_convergence.png',dpi=180); plt.close(fig)
base=[1.321992,1.378027,1.322463]; enh=[P.measured_error_m.mean()*1e6,P.measured_error_m.max()*1e6,np.sqrt(np.mean(P.measured_error_m**2))*1e6]
fig,ax=plt.subplots(figsize=(10.5,6.8))
x=np.arange(3)
b1=ax.bar(x-.18,base,.36,label='Baseline V1 (n=5)',color='#1f77b4'); b2=ax.bar(x+.18,enh,.36,label='Enhanced V2 (n=25)',color='#ff7f0e')
ax.set_xticks(x,['Mean error','Maximum error','RMSE']); ax.set_ylabel('Positioning error (µm)'); ax.set_title('Baseline vs Enhanced Experimental Results')
ax.set_ylim(0,2.12); ax.legend(loc='upper left',fontsize=10)
for bars in [b1,b2]: ax.bar_label(bars,fmt='%.3f',padding=3,fontsize=10)
fig.text(.5,.025,'Different trial counts and settling criteria; not a controlled accuracy comparison.',ha='center',fontsize=10)
fig.tight_layout(rect=[0,.08,1,1]); fig.savefig(G/'09_baseline_vs_enhanced.png',dpi=180); plt.close(fig)
