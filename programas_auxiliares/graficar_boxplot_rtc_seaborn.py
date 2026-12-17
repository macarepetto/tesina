from pathlib import Path
import pandas as pd
import seaborn as sns
import matplotlib.pyplot as plt

# El CSV debe estar en la misma carpeta que el script.
carpeta = Path(__file__).resolve().parent
modulos = list('ABCDEF')
datos = pd.read_csv(carpeta / 'Figura_5_3_datos_recuperados.csv')[modulos]

# Valor nominal y tolerancia de frecuencia del DS3231SN.
nominal = 32768
tolerancia = nominal * 2 / 1_000_000

# Estilo y tamaño del gráfico.
sns.set_theme(style='whitegrid', context='paper', font_scale=1.3)
plt.rcParams['svg.fonttype'] = 'none'
fig, ax = plt.subplots(figsize=(10, 5.5))

# Banda de tolerancia a escala real.
ax.axhspan(nominal - tolerancia, nominal + tolerancia,
           color='green', alpha=0.25, label='Tolerancia nominal (±2 ppm)',
           zorder=1)

# Línea del valor nominal esperado.
ax.axhline(nominal, color='black', linestyle='--', linewidth=1.2,
           label='Valor nominal (32.768 ticks/s)', zorder=2)

# Diagrama de cajas y bigotes (criterio de 1,5 veces el IQR).
sns.boxplot(data=datos, ax=ax, color='#91B9D8', width=0.45,
            whis=1.5, linewidth=1.3, fliersize=3,
            medianprops={'color': '#24577C', 'linewidth': 1.8},
            zorder=3)

ax.set_ylim(32660, 32780)
ax.set_yticks(range(32660, 32781, 10))
ax.set_xlabel('Módulo RTC')
ax.set_ylabel('Ticks contabilizados por segundo')
ax.set_title('Comparación del conteo de ticks de los seis módulos RTC')
ax.grid(axis='x', visible=False)
ax.grid(axis='y', alpha=0.25)
ax.set_axisbelow(True)
ax.legend(loc='center right', frameon=True)
sns.despine(ax=ax)
fig.tight_layout()

fig.savefig(carpeta / 'Figura_5_3_Boxplot_Seaborn.svg', bbox_inches='tight')
plt.show()
