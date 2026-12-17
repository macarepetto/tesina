import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from pathlib import Path
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'mathtext.fontset':'dejavusans','svg.fonttype':'none'})
fig=plt.figure(figsize=(10,6.25),facecolor='white')
ax=fig.add_axes([.035,.055,.93,.90]); ax.set_xlim(-1.48,1.35); ax.set_ylim(-.08,6.06); ax.axis('off')
blue='#24668c'; gold='#9b6d25'; green='#28735a'; ink='#253646'; grey='#64748b'; light='#d5dde3'
ax.text(-.065,5.94,'Calibración inicial del RTC respecto del GNSS',ha='center',va='top',fontsize=16,weight='bold',color=ink)
ax.text(-.065,5.59,'Ejemplo de un RTC atrasado respecto de la referencia GNSS',ha='center',fontsize=11,color=grey)
# timing section: lag magnified, not to scale. t=0 chosen valid PPS.
left,right=-.99,1.13; d=.25
ax.text(-1.44,5.19,'Señales físicas',fontsize=12,weight='bold',color=ink,va='center')
ax.text(-1.44,4.45,'1PPS\n(GNSS)',color=blue,weight='bold',va='center')
ax.plot([left,0,0,.12,.12,1,1,right],[4.25,4.25,4.69,4.69,4.25,4.25,4.69,4.69],lw=2.4,color=blue,solid_joinstyle='miter')
ax.text(-1.44,3.48,'SQW\n(RTC, 1 Hz)',color=gold,weight='bold',va='center')
ax.plot([left,-.75,-.75,-.25,-.25,.25,.25,.75,.75,right],[3.72,3.72,3.27,3.27,3.72,3.72,3.27,3.27,3.72,3.72],lw=2.4,color=gold,solid_joinstyle='miter')
for x,c,top,bottom in [(0,blue,4.99,2.88),(-.75,gold,3.75,3.03),(.25,gold,3.75,2.88)]:
 ax.plot([x,x],[bottom,top],ls=(0,(3,3)),lw=1.05,color=c,alpha=.85,zorder=0)
ax.scatter([0],[4.25],s=30,color=blue,zorder=5); ax.scatter([-.75,.25],[3.27,3.27],s=26,color=gold,zorder=5)
ax.text(0,5.03,'PPS válido de calibración',color=blue,weight='bold',ha='center',fontsize=10.5)
ax.text(-.75,3.02,'Segundo local n−1',color=gold,ha='center',va='top',fontsize=9.4)
ax.text(.25,3.02,'Segundo local n',color=gold,ha='center',va='top',fontsize=9.4)
ax.annotate('',xy=(d,3.97),xytext=(0,3.97),arrowprops=dict(arrowstyle='<->',color=ink,lw=1.2,shrinkA=0,shrinkB=0))
ax.annotate(r'Desfase $\delta$',xy=(d/2,3.97),xytext=(.49,4.02),ha='left',va='center',color=ink,fontsize=10.5,arrowprops=dict(arrowstyle='-',color=grey,lw=.8))
# separator and computation
ax.plot([-1.44,1.29],[2.68,2.68],color=light,lw=1)
ax.text(-1.44,2.49,'Horas calculadas para el mismo PPS válido',fontsize=12,weight='bold',color=ink,va='center')
# three cards, top row before
for x,w,ec,fc,title,val in [(-1.43,1.29,blue,'#eff6fb','GNSS',r'$T_{\mathrm{GNSS}}=n$'),(-.04,1.30,gold,'#fbf6eb','RTC físico',r'$T_{\mathrm{RTC\ físico}}=n-\delta$')]:
 ax.add_patch(FancyBboxPatch((x,1.53),w,.68,boxstyle='round,pad=0.025,rounding_size=.055',facecolor=fc,edgecolor=ec,lw=1.1))
 ax.text(x+w/2,2.03,title,ha='center',va='center',color=ec,weight='bold',fontsize=11)
 ax.text(x+w/2,1.74,val,ha='center',va='center',color=ink,fontsize=13)
ax.text(-.085,1.23,r'$C_{\mathrm{inicial}}=T_{\mathrm{GNSS}}-T_{\mathrm{RTC\ físico}}=+\delta$',ha='center',va='center',fontsize=13,color=ink)
ax.annotate('',xy=(-.085,.94),xytext=(-.085,1.09),arrowprops=dict(arrowstyle='-|>',lw=1.1,color=green))
ax.add_patch(FancyBboxPatch((-1.26,.25),2.35,.65,boxstyle='round,pad=.025,rounding_size=.055',facecolor='#edf7f2',edgecolor=green,lw=1.2))
ax.text(-.085,.73,'RTC calibrado (corrección por software)',ha='center',va='center',fontsize=11,weight='bold',color=green)
ax.text(-.085,.46,r'$T_{\mathrm{RTC\ calibrado}}=T_{\mathrm{RTC\ físico}}+C_{\mathrm{inicial}}=n$',ha='center',va='center',fontsize=13,color=ink)
ax.text(-.085,.015,'La compensación es constante durante el ensayo; las señales físicas no se modifican.\nEsquema conceptual: desfase exagerado, señales no representadas a escala.',ha='center',va='center',fontsize=9,color=grey)
out=Path(__file__).parent
for ext in ('png','svg'):
 fig.savefig(out/f'Figura_4_8_calibracion_inicial_RTC.{ext}',dpi=300,facecolor='white')
