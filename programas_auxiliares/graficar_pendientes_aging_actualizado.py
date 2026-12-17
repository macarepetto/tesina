from pathlib import Path
import matplotlib.pyplot as plt

# Pendientes de las regresiones utilizadas en las Figuras 5.5 y 5.6.
aging = [-14, -13, -10, 0]
proto1 = [-0.161246023, 0.156194953, 0.542618899, 2.203369674]
proto2 = [0.410117308, 0.029559196, -0.734818630, -2.661972050]

fig, ax = plt.subplots(figsize=(9, 4.6))
ax.plot(aging, proto1, 'o-', color='#0072BD', linewidth=1.5,
        markersize=5.5, label='Prototipo 1')
ax.plot(aging, proto2, 'o-', color='#009900', linewidth=1.5,
        markersize=5.5, label='Prototipo 2')
ax.axhline(0, color='0.35', linestyle=':', linewidth=1.2,
           label='Pendiente ideal: 0')
ax.set_title('Comparación de pendientes del offset acumulado', fontsize=13)
ax.set_xlabel('Valor de aging', fontsize=12)
ax.set_ylabel('Pendiente (ms/h)', fontsize=12)
ax.set_xticks(aging)
ax.set_xlim(-14.8, 1.0)
ax.set_ylim(-3.2, 3.4)
ax.grid(True, color='0.8', linewidth=0.6, alpha=0.65)
ax.set_axisbelow(True)
ax.legend(loc='upper left', fontsize=10)
# Los segmentos solo conectan los valores ensayados como guía visual.
fig.tight_layout()
out = Path(__file__).resolve().parent
fig.savefig(out / 'Comparacion_pendientes_aging.png', dpi=300, bbox_inches='tight', facecolor='white')
fig.savefig(out / 'Comparacion_pendientes_aging.svg', bbox_inches='tight', facecolor='white')
plt.show()
