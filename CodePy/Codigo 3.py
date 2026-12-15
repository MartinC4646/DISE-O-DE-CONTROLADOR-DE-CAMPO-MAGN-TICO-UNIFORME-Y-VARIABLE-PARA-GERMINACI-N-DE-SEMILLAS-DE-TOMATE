from pathlib import Path
import matplotlib.font_manager as fm
from matplotlib.patches import Circle
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.interpolate import griddata

# ==========================================================
# CONFIGURACION Y TIPOGRAFIA
# ==========================================================

CARPETA = Path(__file__).parent
ARCHIVO = CARPETA / "uniformidad a media altura v2.xlsx"

CARPETA_SALIDA = CARPETA / "Graficos Codigo 3"
CARPETA_SALIDA.mkdir(exist_ok=True)

fuentes_disponibles = {f.name for f in fm.fontManager.ttflist}
fuente = "Arial" if "Arial" in fuentes_disponibles else "DejaVu Sans"
plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": [fuente, "DejaVu Sans"],
    "font.size": 10.5,
})


def graficar_superficie_3d(x, y, z, titulo, ruta_salida):
  """Genera el gráfico 3D interpolado con proyección de contorno y anillo r <= 1."""
  r_max = max(2.0, float(np.max(np.sqrt(x**2 + y**2))))

  r_grid = np.linspace(0, r_max, 80)
  theta_grid = np.linspace(0, 2 * np.pi, 120)
  R, THETA = np.meshgrid(r_grid, theta_grid)
  XI = R * np.cos(THETA)
  YI = R * np.sin(THETA)

  ZI = griddata((x, y), z, (XI, YI), method="cubic")

  z_min_real = float(np.nanmin(z))
  z_max_real = float(np.nanmax(z))
  rango_z = max(z_max_real - z_min_real, 1.0)
  offset_z = z_min_real - 0.15 * rango_z
  zlim_max = z_max_real + 0.08 * rango_z

  fig = plt.figure(figsize=(8.8, 6.2), dpi=300)
  ax = fig.add_subplot(111, projection="3d")

  surf = ax.plot_surface(
      XI,
      YI,
      ZI,
      cmap="viridis",
      alpha=0.86,
      edgecolor="none",
      antialiased=True,
  )
  ax.scatter(
      x,
      y,
      z,
      color="#d62728",
      s=32,
      edgecolors="white",
      linewidth=0.5,
      label=f"Puntos medidos ({len(z)} nodos)",
      depthshade=False,
      zorder=10,
  )

  ax.contourf(
      XI,
      YI,
      ZI,
      zdir="z",
      offset=offset_z,
      cmap="viridis",
      alpha=0.45,
      levels=12,
  )

  th = np.linspace(0, 2 * np.pi, 100)
  ax.plot(
      np.cos(th),
      np.sin(th),
      zs=offset_z,
      zdir="z",
      color="black",
      linestyle="--",
      linewidth=1.2,
      label="Zona homogénea (r ≤ 1)",
  )

  ax.set_xlabel("Eje X", fontweight="bold", labelpad=8)
  ax.set_ylabel("Eje Y", fontweight="bold", labelpad=8)
  ax.set_zlabel("Campo magnético B", fontweight="bold", labelpad=8)
  ax.set_title(titulo, fontweight="bold", pad=14, fontsize=11.5)

  limite_xy = r_max + 0.2
  ax.set_xlim(-limite_xy, limite_xy)
  ax.set_ylim(-limite_xy, limite_xy)
  ax.set_zlim(offset_z, zlim_max)
  ax.set_xticks([-2, -1, 0, 1, 2])
  ax.set_yticks([-2, -1, 0, 1, 2])

  cbar = fig.colorbar(surf, shrink=0.58, aspect=14, pad=0.08)
  cbar.set_label("Campo magnético B", fontweight="bold")

  ax.view_init(elev=27, azim=-45)
  ax.legend(loc="upper left", frameon=True, framealpha=0.92, fontsize=9)

  plt.tight_layout()
  fig.savefig(ruta_salida, dpi=300, bbox_inches="tight")


# ==========================================================
# LECTURA DEL EXCEL
# ==========================================================

excel = pd.ExcelFile(ARCHIVO)

print("Hojas encontradas:", excel.sheet_names)


# ==========================================================
# PROCESAMIENTO DE CADA HOJA
# ==========================================================

for hoja in excel.sheet_names:
  df = pd.read_excel(ARCHIVO, sheet_name=hoja)

  # Normalizar nombres de columnas
  df.columns = [str(c).strip().lower() for c in df.columns]

  # Seleccionar columnas necesarias
  df = df[["x", "y", "b"]].dropna()

  x = df["x"].to_numpy()
  y = df["y"].to_numpy()
  b = df["b"].to_numpy()

  # ======================================================
  # GRAFICO 3D - ESTILO CODIGO 2
  # ======================================================

  graficar_superficie_3d(
      x,
      y,
      b,
      titulo=f"Superficie espacial del campo magnético - {hoja}",
      ruta_salida=CARPETA_SALIDA / f"3D_{hoja}.png",
  )

  # ======================================================
  # GRAFICO DE CONTORNO XY
  # ======================================================

  gx = np.linspace(min(x), max(x), 200)
  gy = np.linspace(min(y), max(y), 200)

  X, Y = np.meshgrid(gx, gy)

  Z = griddata((x, y), b, (X, Y), method="linear")

  fig2, ax2 = plt.subplots(figsize=(9, 8))

  contorno = ax2.contourf(X, Y, Z, levels=20, cmap="viridis")

  # Ubicación de las mediciones reales
  ax2.scatter(x, y, color="black", s=35, label="Puntos medidos")

  # ======================================================
  # LIMITE FISICO DE LA BOBINA
  # ======================================================

  radio_bobina = 2

  circunferencia = Circle(
      (0, 0),
      radio_bobina,
      fill=False,
      edgecolor="red",
      linewidth=2.0,
      linestyle="--",
      label="Límite físico de la bobina",
  )

  ax2.add_patch(circunferencia)

  ax2.set_xlabel("X")
  ax2.set_ylabel("Y")

  ax2.set_title(f"Distribución espacial del campo magnético - {hoja}")

  ax2.set_aspect("equal", adjustable="box")

  barra = fig2.colorbar(contorno, ax=ax2, orientation="horizontal", pad=0.15)

  barra.set_label("Campo magnético B")

  ax2.legend(loc="lower right", framealpha=0.9)

  plt.tight_layout()

  fig2.savefig(CARPETA_SALIDA / f"Contorno_{hoja}.png", dpi=300)

  # ==========================================================
  # ESTADISTICAS: AREA TOTAL Y CIRCULO PEQUEÑO
  # ==========================================================

  # Radio del círculo pequeño
  radio_estadistico = 1

  # Distancia de cada punto al origen
  distancias = np.sqrt(x**2 + y**2)

  # Selección de puntos dentro del círculo
  mascara_circulo = distancias <= radio_estadistico

  b_circulo = b[mascara_circulo]

  # ==========================================================
  # FUNCION DE ESTADISTICAS
  # ==========================================================

  def calcular_estadisticas(datos):
    media = np.mean(datos)
    minimo = np.min(datos)
    maximo = np.max(datos)

    varianza = np.var(datos, ddof=1)
    desviacion = np.std(datos, ddof=1)

    variacion_relativa = ((maximo - minimo) / media) * 100

    return media, minimo, maximo, varianza, desviacion, variacion_relativa

  # Estadísticas del área total
  estadisticas_total = calcular_estadisticas(b)

  # Estadísticas del círculo pequeño
  estadisticas_circulo = calcular_estadisticas(b_circulo)

  # ==========================================================
  # MOSTRAR RESULTADOS
  # ==========================================================

  print("\n========================================")
  print(f"HOJA: {hoja}")
  print("========================================")

  print("\n---------- CIRCULO PEQUEÑO ----------")

  print(f"Radio: {radio_estadistico}")
  print(f"Cantidad de puntos: {len(b_circulo)}")
  print(f"Media: {estadisticas_circulo[0]:.6f}")
  print(f"Mínimo: {estadisticas_circulo[1]:.6f}")
  print(f"Máximo: {estadisticas_circulo[2]:.6f}")
  print(f"Varianza: {estadisticas_circulo[3]:.6f}")
  print(f"Desviación estándar: {estadisticas_circulo[4]:.6f}")
  print(f"Variación relativa: {estadisticas_circulo[5]:.4f} %")

  print("\n---------- AREA TOTAL ----------")

  print(f"Cantidad de puntos: {len(b)}")
  print(f"Media: {estadisticas_total[0]:.6f}")
  print(f"Mínimo: {estadisticas_total[1]:.6f}")
  print(f"Máximo: {estadisticas_total[2]:.6f}")
  print(f"Varianza: {estadisticas_total[3]:.6f}")
  print(f"Desviación estándar: {estadisticas_total[4]:.6f}")
  print(f"Variación relativa: {estadisticas_total[5]:.4f} %")

  # ======================================================
  # MOSTRAR GRAFICOS
  # ======================================================

  plt.show()


print("\nGráficos generados.")
print("Ubicación:", CARPETA_SALIDA)