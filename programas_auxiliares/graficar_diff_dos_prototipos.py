from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

# Cantidades verificadas para las siete corridas seleccionadas.
# Orden de las categorías: 0, -1, +1, Otros (igual a la figura original).
cantidades = np.array([[282301, 4587, 4910, 0],
                       [311664, 6458, 6045, 58]])
totales = cantidades.sum(axis=1)
porcentajes = 100 * cantidades / totales[:, None]
colores = ['#2478aa', '#ed7d1b', '#329b49', '#c72d32']
leyenda = ['diff = 0', 'diff = −1', 'diff = +1', 'Otros']

fig, ax = plt.subplots(figsize=(9, 3.3), facecolor='white')
fig.subplots_adjust(left=0.275, right=0.975, top=0.72, bottom=0.31)
fig.text(0.5, 0.96, 'Distribución porcentual de diff', ha='center', va='top',
         fontsize=21, fontweight='bold', color='#1d2833')
fig.text(0.5, 0.853, 'Intervalos utilizados para actualizar Kalman', ha='center', va='top',
         fontsize=14, color='#4b5563')

y = [1, 0]
left = np.zeros(2)
for i, color in enumerate(colores):
    ax.barh(y, porcentajes[:, i], left=left, height=0.63, color=color,
            edgecolor='none', zorder=3)
    left += porcentajes[:, i]

for i, yi in enumerate(y):
    ax.text(-3.7, yi+0.15, f'Prototipo {i+1}', ha='right', va='center',
            fontsize=15, fontweight='bold', color='#1f2937', clip_on=False)
    n = f'{totales[i]:,}'.replace(',', '.')
    ax.text(-3.7, yi-0.20, f'n = {n}', ha='right', va='center',
            fontsize=13, color='#4b5563', clip_on=False)
    etiqueta = f'{porcentajes[i,0]:.2f}'.replace('.', ',') + ' %'
    ax.text(porcentajes[i,0]/2, yi, etiqueta, ha='center', va='center',
            fontsize=16, color='white', fontweight='bold', zorder=4)

ax.set_xlim(0, 100)
ax.set_ylim(-0.66, 1.66)
ax.set_yticks([])
ax.set_xticks([0, 25, 50, 75, 100])
ax.tick_params(axis='x', labelsize=12, length=0, pad=7)
ax.set_axisbelow(True)
ax.grid(axis='x', color='#dce5ec', linestyle=':', linewidth=1)
for lado in ['left', 'top', 'right']:
    ax.spines[lado].set_visible(False)
ax.spines['bottom'].set_color('#a0aab5')
ax.set_xlabel('Porcentaje de intervalos (%)', fontsize=14, color='#26333d', labelpad=10)
fig.legend(handles=[Patch(facecolor=c, label=l) for c,l in zip(colores, leyenda)],
           loc='lower center', bbox_to_anchor=(0.60,0.017), ncol=4, frameon=False,
           fontsize=12, handlelength=1.6, handletextpad=0.5, columnspacing=1.25)

ruta = Path(__file__).resolve().parent
plt.rcParams['svg.fonttype'] = 'none'
fig.savefig(ruta / 'Figura_5_6_diff_dos_prototipos.png', dpi=300, facecolor='white')
fig.savefig(ruta / 'Figura_5_6_diff_dos_prototipos.svg', facecolor='white')
plt.show()
